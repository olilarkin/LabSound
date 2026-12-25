// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include <stdexcept>
#include "LabSound/core/AnalyserNode.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/core/AudioSetting.h"
#include "LabSound/extended/RealtimeAnalyser.h"
#include "LabSound/extended/Registry.h"
#include "internal/Assertions.h"
#include <algorithm>

namespace lab
{
struct AnalyserNode::Detail
{
    Detail() = default;
    ~Detail()
    {
        delete m_analyser;
    }
    RealtimeAnalyser * m_analyser = nullptr;

    std::shared_ptr<AudioSetting> _fftSize;
    std::shared_ptr<AudioSetting> _minDecibels;
    std::shared_ptr<AudioSetting> _maxDecibels;
    std::shared_ptr<AudioSetting> _smoothingTimeConstant;
};

static AudioSettingDescriptor s_AnalyserSettings[] = {
    {"fftSize",               "FFTS", SettingType::Integer},
    {"minDecibels",           "MNDB", SettingType::Float},
    {"maxDecibels",           "MXDB", SettingType::Float},
    {"smoothingTimeConstant", "STIM", SettingType::Float},
    {nullptr}};

AudioNodeDescriptor * AnalyserNode::desc()
{
    static AudioNodeDescriptor d {nullptr, s_AnalyserSettings, 1};
    return &d;
}

void AnalyserNode::shared_construction(int fftSize)
{
    _detail = new Detail;

    _detail->m_analyser = new RealtimeAnalyser((uint32_t) fftSize);

    _detail->_fftSize = setting("fftSize");
    _detail->_minDecibels = setting("minDecibels");
    _detail->_maxDecibels = setting("maxDecibels");
    _detail->_smoothingTimeConstant = setting("smoothingTimeConstant");

    _detail->_fftSize->setUint32(static_cast<uint32_t>(fftSize));
    _detail->_fftSize->setValueChanged(
        [this]() {
            // Resize in place. Replacing the analyser deleted the object the audio
            // thread may be writing to, lost the time-domain history and reset
            // smoothingTimeConstant to its default.
            _detail->m_analyser->setFftSize(static_cast<int>(_detail->_fftSize->valueUint32()));
        });

    _detail->_minDecibels->setFloat(-100.f);
    _detail->_minDecibels->setValueChanged(
        [this]() {
            _detail->m_analyser->setMinDecibels(_detail->_minDecibels->valueFloat());
        });

    _detail->_maxDecibels->setFloat(-30.f);
    _detail->_maxDecibels->setValueChanged(
        [this]() {
            _detail->m_analyser->setMaxDecibels(_detail->_maxDecibels->valueFloat());
        });

    _detail->_smoothingTimeConstant->setFloat(0.8f);
    _detail->_smoothingTimeConstant->setValueChanged(
        [this]() {
            _detail->m_analyser->setSmoothingTimeConstant(_detail->_smoothingTimeConstant->valueFloat());
        });

    // N.B.: inputs and outputs added by AudioBasicInspectorNode... not here.
    initialize();
}

AnalyserNode::AnalyserNode(AudioContext & ac, int fftSize)
: AudioBasicInspectorNode(ac, *desc())
{
    shared_construction(fftSize);
    initialize();
}

AnalyserNode::AnalyserNode(AudioContext & ac)
: AudioBasicInspectorNode(ac, *desc())
{
    shared_construction(2048u);
    initialize();
}

AnalyserNode::~AnalyserNode()
{
    uninitialize();
    // shared_construction() raw-news _detail (which owns the RealtimeAnalyser and its FFT
    // buffers); the destructor never freed it, leaking ~28KB per AnalyserNode. ~Detail
    // cascades the delete to m_analyser.
    delete _detail;
    _detail = nullptr;
}

void AnalyserNode::setMinDecibels(double k)
{
    // IndexSizeError in the specification
    if (!(k < maxDecibels()))
        throw std::out_of_range("AnalyserNode: minDecibels must be less than maxDecibels");

    _detail->_minDecibels->setFloat(static_cast<float>(k));
}
double AnalyserNode::minDecibels() const
{
    return _detail->m_analyser->minDecibels();
}

void AnalyserNode::setMaxDecibels(double k)
{
    if (!(k > minDecibels()))
        throw std::out_of_range("AnalyserNode: maxDecibels must be greater than minDecibels");

    _detail->_maxDecibels->setFloat(static_cast<float>(k));
}
double AnalyserNode::maxDecibels() const
{
    return _detail->m_analyser->maxDecibels();
}

void AnalyserNode::setSmoothingTimeConstant(double k)
{
    if (!(k >= 0 && k <= 1))
        throw std::out_of_range("AnalyserNode: smoothingTimeConstant must be between 0 and 1");

    _detail->_smoothingTimeConstant->setFloat(static_cast<float>(k));
}
double AnalyserNode::smoothingTimeConstant() const
{
    return _detail->m_analyser->smoothingTimeConstant();
}

static void checkFftSize(int sz)
{
    // IndexSizeError in the specification: a power of two from 32 to 32768
    if (sz < RealtimeAnalyser::MinFFTSize || sz > RealtimeAnalyser::MaxFFTSize || (sz & (sz - 1)) != 0)
        throw std::out_of_range("AnalyserNode: fftSize must be a power of two between 32 and 32768");
}

void AnalyserNode::setFftSize(ContextRenderLock &, int sz)
{
    checkFftSize(sz);

    _detail->_fftSize->setUint32(static_cast<uint32_t>(sz));
}
size_t AnalyserNode::fftSize() const
{
    return _detail->m_analyser->fftSize();
}

size_t AnalyserNode::frequencyBinCount() const
{
    return _detail->m_analyser->frequencyBinCount();
}
void AnalyserNode::getFloatFrequencyData(std::vector<float> & array)
{
    _detail->m_analyser->getFloatFrequencyData(array);
}
void AnalyserNode::getFloatTimeDomainData(std::vector<float> & array)
{
    _detail->m_analyser->getFloatTimeDomainData(array);
}
void AnalyserNode::getByteTimeDomainData(std::vector<uint8_t> & array)
{
    _detail->m_analyser->getByteTimeDomainData(array);
}

void AnalyserNode::getByteFrequencyData(std::vector<uint8_t> & array, bool resample)
{
    if (array.size() == frequencyBinCount())
        resample = false;

    _detail->m_analyser->getByteFrequencyData(array, resample);
}

void AnalyserNode::process(ContextRenderLock & r, int bufferSize)
{
    AudioBus * outputBus = output(0)->bus(r);
    AudioBus * inputBus = input(0)->bus(r);

    if (!isInitialized() || !inputBus)
    {
        if (outputBus)
           outputBus->zero();
        return;
    }

    if (!input(0)->isConnected())
    {
        // An unconnected input is silence, and the analyser has to see it: without
        // this the time-domain and frequency data stayed frozen on the last audio
        // that had passed through.
        _detail->m_analyser->writeInput(r, nullptr, bufferSize);
        if (outputBus)
            outputBus->zero();
        return;
    }

    // Give the analyser all the audio which is passing through this AudioNode.
    _detail->m_analyser->writeInput(r, inputBus, bufferSize);

    // The output is the input, unchanged: same channels, no mixing.
    if (outputBus && inputBus->numberOfChannels() != outputBus->numberOfChannels())
    {
        output(0)->setNumberOfChannels(r, inputBus->numberOfChannels());
        outputBus = output(0)->bus(r);
    }

    if (outputBus && inputBus != outputBus)
    {
        outputBus->copyFrom(*inputBus);
    }
}

void AnalyserNode::reset(ContextRenderLock &)
{
    _detail->m_analyser->reset();
}

}  // namespace lab
