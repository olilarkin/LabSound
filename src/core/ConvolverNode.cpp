
// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "LabSound/core/ConvolverNode.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/extended/AudioContextLock.h"
#include "LabSound/extended/Registry.h"
#include "LabSound/extended/VectorMath.h"
#include <cmath>

#include <stdexcept>
#include <algorithm>
namespace lab
{

using std::isinf;
using std::isnan;

// from _SoundPipe_FFT.cpp
struct sp_conv;
struct sp_data;
struct sp_ftbl;
typedef float SPFLOAT;
int sp_create(sp_data ** spp);
int sp_destroy(sp_data ** spp);
int sp_conv_compute(sp_data * sp, sp_conv * p, SPFLOAT * in, SPFLOAT * out);
int sp_conv_create(sp_conv ** p);
int sp_conv_destroy(sp_conv ** p);
int sp_conv_init(sp_data * sp, sp_conv * p, sp_ftbl * ft, SPFLOAT iPartLen);
int sp_ftbl_destroy(sp_ftbl ** ft);
int sp_ftbl_bind(sp_data * sp, sp_ftbl ** ft, SPFLOAT * tbl, size_t size);

//------------------------------------------------------------------------------
// calculateNormalizationScale is adapted from webkit's Reverb.cpp, and carried the license:
// calculateNormalizationScale license: BSD 3 Clause, Copyright (C) 2010, Google Inc. All rights reserved.
//
// Empirical gain calibration tested across many impulse responses to ensure
// perceived volume is same as dry (unprocessed) signal
// The specification gives this constant as a linear gain of 0.00125.
const float GainCalibration = 0.00125f;
const float GainCalibrationSampleRate = 44100;

// A minimum power value to when normalizing a silent (or very quiet) impulse response
const float MinPower = 0.000125f;

static float calculateNormalizationScale(AudioBus * response)
{
    // Normalize by RMS power
    size_t numberOfChannels = response->numberOfChannels();
    int length = response->length();

    float power = 0;

    for (int i = 0; i < numberOfChannels; ++i)
    {
        float channelPower = 0;
        VectorMath::vsvesq(response->channel(i)->data(), 1, &channelPower, length);
        power += channelPower;
    }

    power = sqrt(power / (numberOfChannels * length));

    // Protect against accidental overload
    if (isinf(power) || isnan(power) || power < MinPower)
        power = MinPower;

    float scale = 1 / power;

    scale *= GainCalibration;  // calibrate to make perceived volume same as unprocessed

    // Scale depends on sample-rate.
    if (response->sampleRate())
        scale *= GainCalibrationSampleRate / response->sampleRate();

    // True-stereo compensation
    if (response->numberOfChannels() == Channels::Quad)
        scale *= 0.5f;

    return scale;
}

//------------------------------------------------------------------------------

ConvolverNode::ReverbKernel::ReverbKernel(ReverbKernel && rh) noexcept
    : conv(rh.conv)
    , ft(rh.ft)
    , head(std::move(rh.head))
    , history(std::move(rh.history))
    , historyIndex(rh.historyIndex)
    , impulse(std::move(rh.impulse))
{
    rh.conv = nullptr;
    rh.ft = nullptr;
}

float ConvolverNode::ReverbKernel::process(sp_data * sp, float in)
{
    float out = 0.f;

    // the head of the response, convolved directly
    const int n = static_cast<int>(head.size());
    if (n > 0)
    {
        history[historyIndex] = in;
        int index = historyIndex;
        for (int k = 0; k < n; ++k)
        {
            out += head[k] * history[index];
            index = index ? index - 1 : n - 1;
        }
        historyIndex = historyIndex + 1 < n ? historyIndex + 1 : 0;
    }

    // the rest of the response
    if (conv)
    {
        lab::SPFLOAT tailIn = in;
        lab::SPFLOAT tailOut = 0.f;
        lab::sp_conv_compute(sp, conv, &tailIn, &tailOut);
        out += tailOut;
    }

    return out;
}

ConvolverNode::ReverbKernel::~ReverbKernel()
{
    if (ft)
        lab::sp_ftbl_destroy(&ft);

    if (conv)
        lab::sp_conv_destroy(&conv);
}

//------------------------------------------------------------------------------

lab::AudioSettingDescriptor s_cSettings[] = {{"normalize", "NRML", SettingType::Bool},
                                             {"impulseResponse", "IMPL", SettingType::Bus}, nullptr};
AudioNodeDescriptor * ConvolverNode::desc()
{
    static AudioNodeDescriptor d {nullptr, s_cSettings, 1};
    return &d;
}

ConvolverNode::ConvolverNode(AudioContext& ac)
: AudioScheduledSourceNode(ac, *desc())
{
    _swap_ready = false;
    _contextSampleRate = ac.sampleRate();

    _normalize = setting("normalize");
    _normalize->setBool(true);
    _impulseResponseClip = setting("impulseResponse");

    addInput(std::unique_ptr<AudioNodeInput>(new AudioNodeInput(this)));

    // channelCount 2, clamped-max, as in the spec: input wider than stereo is
    // down-mixed.
    _self->m_channelCount = 2;
    _self->m_channelCountMode = ChannelCountMode::ClampedMax;
    _self->m_channelCountLimit = 2;
    _self->m_maxModeNotAllowed = true;
    _self->m_channelInterpretation = ChannelInterpretation::Speakers;

    lab::sp_create(&_sp);

    _impulseResponseClip->setValueChanged([this]() {
        this->_activateNewImpulse();
    });

    initialize();
}

ConvolverNode::~ConvolverNode()
{
    _kernels.clear();
    lab::sp_destroy(&_sp);
    uninitialize();
}

bool ConvolverNode::normalize() const
{
    return _normalize->valueBool();
}
void ConvolverNode::setNormalize(bool new_n)
{
    // As in the specification, the flag is read when an impulse response is
    // set; changing it does not alter the response already in use. (The stored
    // response is never modified, so getImpulse() returns what was set.)
    _normalize->setBool(new_n);
}

void ConvolverNode::setImpulse(std::shared_ptr<AudioBus> bus)
{
    if (!bus)
    {
        // No impulse response: the node outputs silence.
        _tailSeconds = 0;
        _impulseResponseClip->setBus(nullptr);
        return;
    }

    // NotSupportedError in the specification: mono, stereo or 4-channel
    // ("true stereo") responses only.
    const int channels = bus->numberOfChannels();
    if (channels != 1 && channels != 2 && channels != 4)
        throw std::invalid_argument("ConvolverNode: the impulse response must have 1, 2 or 4 channels");

    // NotSupportedError in the specification: the response is convolved sample
    // for sample, so one recorded at another rate would play at the wrong speed and
    // pitch. Convert it first, with AudioBus::createBySampleRateConverting() or the
    // MakeBusFromFile() overload that takes a target rate. (The rate is not known,
    // and not checked, on a node made before its context had a destination.)
    if (_contextSampleRate > 0 && bus->sampleRate() > 0 && bus->sampleRate() != _contextSampleRate)
        throw std::invalid_argument("ConvolverNode: the impulse response must have the sample rate of the context");

    /// @TODO setImpulse should return a promise of some sort, TBD, and when _activateNewImpulse
    /// has run, the promise should be fulfilled.

    {
        const double rate = bus->sampleRate() > 0 ? bus->sampleRate() : (_contextSampleRate > 0 ? _contextSampleRate : 44100.0);
        _tailSeconds = bus->length() / rate;
    }

    auto new_bus = AudioBus::createByCloning(bus.get());
    _impulseResponseClip->setBus(new_bus.get());    // setBus will invoke _activatNewImpulse()
}

void ConvolverNode::_activateNewImpulse()
{
    /// @TODO Create the kernels on the main work thread, activate should simply copy
    /// the data from the work thread.
    auto clip = _impulseResponseClip->valueBus();

    const int channels = clip ? static_cast<int>(clip->numberOfChannels()) : 0;
    const int len = clip ? clip->length() : 0;

    if (!clip || !len || (channels != 1 && channels != 2 && channels != 4))
    {
        std::unique_lock<std::mutex> kernel_guard(_kernel_mutex);
        _pending_kernels.clear();
        _pendingImpulseChannels = 0;
        _swap_ready = true;
        return;
    }

    // Work on a copy: the response that was set stays as it is.
    std::shared_ptr<AudioBus> scaled = AudioBus::createByCloning(clip.get());
    scaled->setSampleRate(clip->sampleRate());
    _scale = 1;
    if (normalize())
    {
        _scale = calculateNormalizationScale(scaled.get());
        for (int i = 0; i < channels; ++i)
        {
            float * data = scaled->channel(i)->mutableData();
            for (int j = 0; j < len; ++j)
                data[j] *= _scale;
        }
    }

    {
        std::unique_lock<std::mutex> kernel_guard(_kernel_mutex);
        _pending_kernels.clear();

        // a mono response serves both input channels
        const int kernelCount = channels == 1 ? 2 : channels;
        for (int i = 0; i < kernelCount; ++i)
        {
            ReverbKernel kernel;
            kernel.impulse = scaled;

            float * data = scaled->channel(channels == 1 ? 0 : i)->mutableData();

            const int headLength = std::min<int>(len, ReverbKernel::HeadLength);
            kernel.head.assign(data, data + headLength);
            kernel.history.assign(headLength, 0.f);

            if (len > ReverbKernel::HeadLength)
            {
                // ft doesn't own the data; it does retain a pointer to it.
                sp_ftbl_bind(_sp, &kernel.ft, data + ReverbKernel::HeadLength, len - ReverbKernel::HeadLength);

                sp_conv_create(&kernel.conv);
                sp_conv_init(_sp, kernel.conv, kernel.ft, ReverbKernel::HeadLength);
            }

            _pending_kernels.emplace_back(std::move(kernel));
        }
        _pendingImpulseChannels = channels;
        _swap_ready = true;
    }

    // (re)activate through the scheduler directly: this runs every time an
    // impulse is set, and the public start() is single-shot.
    _sourceStarted = true;
    _self->_scheduler.start(0);
}

std::shared_ptr<AudioBus> ConvolverNode::getImpulse() const
{
    return _impulseResponseClip->valueBus();
}

void ConvolverNode::process(ContextRenderLock & r, int bufferSize)
{
    if (_swap_ready) {
        // this could cause an audio hiccough when swapping, but it's necessary to avoid a race
        std::unique_lock<std::mutex> kernel_guard(_kernel_mutex);
        _swap_ready = false;
        std::swap(_kernels, _pending_kernels);
        _impulseChannels = _pendingImpulseChannels;
        _pending_kernels.clear();
    }

    AudioBus * outputBus = output(0)->bus(r);
    AudioBus * inputBus = input(0)->bus(r);

    if (!isInitialized() || !outputBus || !inputBus || !inputBus->numberOfChannels() || !_kernels.size())
    {
        if (outputBus)
            outputBus->zero();
        return;
    }

    // The input is mono or stereo (channelCount 2, clamped-max).
    const int numInputChannels = std::min(2, static_cast<int>(inputBus->numberOfChannels()));

    // A mono response gives as many output channels as there are input channels;
    // a stereo or true-stereo response always gives stereo.
    const int numOutputChannels = _impulseChannels == 1 ? numInputChannels : 2;
    if (outputBus->numberOfChannels() != numOutputChannels)
    {
        output(0)->setNumberOfChannels(r, numOutputChannels);
        outputBus = output(0)->bus(r);  // set number of channels invalidates the pointer
    }

    const int quantumFrameOffset = _self->_scheduler._renderOffset;
    const int nonSilentFramesToProcess = std::min(_self->_scheduler._renderLength, bufferSize - quantumFrameOffset);

    if (nonSilentFramesToProcess <= 0)
    {
        outputBus->zero();
        return;
    }

    const bool inputConnected = input(0)->isConnected();
    const float * inL = inputBus->channel(0)->data();
    const float * inR = numInputChannels > 1 ? inputBus->channel(1)->data() : inL;
    float * outL = outputBus->channel(0)->mutableData();
    float * outR = numOutputChannels > 1 ? outputBus->channel(1)->mutableData() : nullptr;

    for (int j = quantumFrameOffset; j < quantumFrameOffset + nonSilentFramesToProcess; ++j)
    {
        // an unconnected input is silence; the tail still rings out
        const float l = inputConnected ? inL[j] : 0.f;
        const float rgt = inputConnected ? inR[j] : 0.f;

        if (_impulseChannels == 4 && _kernels.size() >= 4)
        {
            // true stereo: response channels are LL, LR, RL, RR
            outL[j] = _kernels[0].process(_sp, l) + _kernels[2].process(_sp, rgt);
            outR[j] = _kernels[1].process(_sp, l) + _kernels[3].process(_sp, rgt);
        }
        else
        {
            outL[j] = _kernels[0].process(_sp, l);
            if (outR && _kernels.size() >= 2)
                outR[j] = _kernels[1].process(_sp, rgt);
        }
    }

    _now += double(nonSilentFramesToProcess) / r.context()->sampleRate();
    outputBus->clearSilentFlag();
}

void ConvolverNode::reset(ContextRenderLock &)
{
    // Forget the audio in flight, not the impulse response: build the kernels
    // again from it, to be swapped in at the next quantum. (This used to clear
    // the kernels, after which the node was silent until a new response was set.)
    _activateNewImpulse();
}

bool ConvolverNode::propagatesSilence(ContextRenderLock & r) const
{
    return !isPlayingOrScheduled() || hasFinished();
}

}  // lab::Sound
