// SPDX-License-Identifier: BSD-3-Clause
// Copyright (C) 2020, The LabSound Authors. All rights reserved.

#include <algorithm>
#include "LabSound/backends/AudioDevice_RtAudio.h"

#include "internal/Assertions.h"

#include "LabSound/core/AudioDevice.h"
#include "LabSound/core/AudioNode.h"

#include "LabSound/extended/Logging.h"
#include "LabSound/extended/VectorMath.h"

#include "RtAudio.h"

namespace lab
{

// there can only be one audio context. More than one introduces data races
// in internal RtAudio mutexes.

static RtAudio* g_rtaudio_ctx = nullptr;

int rt_audio_callback(
    void * outputBuffer, void * inputBuffer,
    unsigned int nBufferFrames, double streamTime,
    RtAudioStreamStatus status, void * userData)
{
    AudioDevice_RtAudio * device = reinterpret_cast<AudioDevice_RtAudio *>(userData);
    float * fltOutputBuffer = reinterpret_cast<float *>(outputBuffer);
    memset(fltOutputBuffer, 0, nBufferFrames * device->getOutputConfig().desired_channels * sizeof(float));
    device->render(device->sourceProvider(), nBufferFrames, fltOutputBuffer, inputBuffer);
    return 0;
}

// static
std::vector<AudioDeviceInfo>
AudioDevice_RtAudio::MakeAudioDeviceList() 
{
    std::vector<std::string> rt_audio_apis {
        "unspecified",
        "linux_alsa",
        "linux_pulse",
        "linux_oss",
        "unix_jack",
        "macos_coreaudio",
        "windows_wasapi",
        "windows_asio",
        "windows_directsound",
        "rtaudio_dummy" };

    if (!g_rtaudio_ctx)
        g_rtaudio_ctx = new RtAudio();

    if (g_rtaudio_ctx->getDeviceCount() <= 0)
        throw std::runtime_error("no rtaudio devices available!");

    const auto api_enum = g_rtaudio_ctx->getCurrentApi();
    LOG_INFO("using rtaudio api %s", rt_audio_apis[static_cast<int>(api_enum)].c_str());

    auto to_flt_vec = [](const std::vector<unsigned int> & vec) {
        std::vector<float> result;
        for (auto & i : vec) result.push_back(static_cast<float>(i));
        return result;
    };

    std::vector<AudioDeviceInfo> devices;
    for (uint32_t i = 0; i < g_rtaudio_ctx->getDeviceCount(); ++i)
    {
        RtAudio::DeviceInfo info = g_rtaudio_ctx->getDeviceInfo(i);

        if (info.probed)
        {
            AudioDeviceInfo lab_device_info;
            lab_device_info.index = i;
            lab_device_info.identifier = info.name;
            lab_device_info.num_output_channels = info.outputChannels;
            lab_device_info.num_input_channels = info.inputChannels;
            lab_device_info.supported_samplerates = to_flt_vec(info.sampleRates);
            lab_device_info.nominal_samplerate = static_cast<float>(info.preferredSampleRate);
            lab_device_info.is_default_output = info.isDefaultOutput;
            lab_device_info.is_default_input = info.isDefaultInput;

            devices.push_back(lab_device_info);
        }
        else
        {
            LOG_ERROR("probing failed %s", info.name.c_str());
        }
    }

    return devices;
}


/////////////////////////////
//   AudioDevice_RtAudio   //
/////////////////////////////

const float kLowThreshold = -1.0f;
const float kHighThreshold = 1.0f;
const bool kInterleaved = false;

void AudioDevice_RtAudio::createContext()
{
    if (!g_rtaudio_ctx)
        g_rtaudio_ctx = new RtAudio();
    
    if (g_rtaudio_ctx->getDeviceCount() < 1)
    {
        LOG_ERROR("no audio devices available");
    }
    
    // Ensure that input and output sample rates match
    if (_inConfig.device_index != -1 && _outConfig.device_index != -1)
    {
        ASSERT(_inConfig.desired_samplerate == _outConfig.desired_samplerate);
    }


    g_rtaudio_ctx->showWarnings(true);

    // Translate AudioStreamConfig into RTAudio-native data structures

    RtAudio::StreamParameters outputParams;
    outputParams.deviceId = _outConfig.device_index;
    outputParams.nChannels = _outConfig.desired_channels;
    LOG_INFO("using output device idx: %i", _outConfig.device_index);
    if (_outConfig.device_index >= 0)
        LOG_INFO("using output device name: %s", g_rtaudio_ctx->getDeviceInfo(outputParams.deviceId).name.c_str());

    RtAudio::StreamParameters inputParams;
    inputParams.deviceId = _inConfig.device_index;
    inputParams.nChannels = _inConfig.desired_channels;
    LOG_INFO("using input device idx: %i", _inConfig.device_index);
    if (_inConfig.device_index >= 0)
        LOG_INFO("using input device name: %s", g_rtaudio_ctx->getDeviceInfo(inputParams.deviceId).name.c_str());

    authoritativeDeviceSampleRateAtRuntime = _outConfig.desired_samplerate;

    if (_outConfig.desired_channels > 0 && _outConfig.desired_channels > 0) {
        if (_outConfig.desired_samplerate != _outConfig.desired_samplerate) {
            throw std::runtime_error("RtAudio can't handle differing input and output rates");
        }
    }

    if (_inConfig.desired_channels > 0)
    {
        auto inDeviceInfo = g_rtaudio_ctx->getDeviceInfo(inputParams.deviceId);
        if (inDeviceInfo.probed && inDeviceInfo.inputChannels > 0)
        {
            // ensure that the number of input channels buffered does not exceed the number available.
            inputParams.nChannels = (inDeviceInfo.inputChannels < _inConfig.desired_channels) ?
                inDeviceInfo.inputChannels : _inConfig.desired_channels;
            _inConfig.desired_channels = inputParams.nChannels;
            LOG_INFO("[AudioDevice_RtAudio] adjusting number of input channels: %i ", inputParams.nChannels);
        }
        authoritativeDeviceSampleRateAtRuntime = _inConfig.desired_samplerate;
    }

    RtAudio::StreamOptions options;
    // RTAUDIO_MINIMIZE_LATENCY tells RtAudio to use the hardware's minimum buffer size
    // which is not desirable as the minimum way be too small, and a non-power of 2.
    //options.flags = RTAUDIO_MINIMIZE_LATENCY;
    if (!kInterleaved) options.flags |= RTAUDIO_NONINTERLEAVED;

    // Note! RtAudio has a hard limit on a power of two buffer size, non-power of two sizes will result in
    // heap corruption, for example, when dac.stopStream() is invoked.
    uint32_t bufferFrames = AudioNode::ProcessingSizeInFrames;

    samplingInfo.epoch[0] = samplingInfo.epoch[1] = std::chrono::high_resolution_clock::now();

    try
    {
        g_rtaudio_ctx->openStream(
                (outputParams.nChannels > 0) ? &outputParams : nullptr,
                (inputParams.nChannels > 0) ? &inputParams : nullptr,
                RTAUDIO_FLOAT32,
                static_cast<unsigned int>(authoritativeDeviceSampleRateAtRuntime),
                &bufferFrames,
                &rt_audio_callback,
                this,
                &options);
    }
    catch (const RtAudioError & e)
    {
        LOG_ERROR(e.getMessage().c_str());
    }
}

AudioDevice_RtAudio::AudioDevice_RtAudio(
    const AudioStreamConfig & _inputConfig,
    const AudioStreamConfig & _outputConfig)
: AudioDevice(_inputConfig, _outputConfig)
{
    createContext();
}

AudioDevice_RtAudio::~AudioDevice_RtAudio()
{
    if (g_rtaudio_ctx) {
        if (g_rtaudio_ctx->isStreamOpen())
            g_rtaudio_ctx->closeStream();

        delete g_rtaudio_ctx;
        g_rtaudio_ctx = nullptr;
    }
}

void AudioDevice_RtAudio::backendReinitialize()
{
    if (g_rtaudio_ctx) {
        if (g_rtaudio_ctx->isStreamOpen())
            g_rtaudio_ctx->closeStream();

        delete g_rtaudio_ctx;
        g_rtaudio_ctx = nullptr;
    }
    createContext();
}


void AudioDevice_RtAudio::start()
{
    ASSERT(g_rtaudio_ctx);
    ASSERT(authoritativeDeviceSampleRateAtRuntime != 0.f);  // something went very wrong
    try
    {
        if (!g_rtaudio_ctx->isStreamRunning())
            g_rtaudio_ctx->startStream();
    }
    catch (const RtAudioError & e)
    {
        LOG_ERROR(e.getMessage().c_str());
    }
}

void AudioDevice_RtAudio::stop()
{
    ASSERT(g_rtaudio_ctx);
    try
    {
        if (g_rtaudio_ctx->isStreamRunning())
            g_rtaudio_ctx->stopStream();
    }
    catch (const RtAudioError & e)
    {
        LOG_ERROR(e.getMessage().c_str());
    }
}

bool AudioDevice_RtAudio::isRunning() const
{
    ASSERT(g_rtaudio_ctx);
    try
    {
        return g_rtaudio_ctx->isStreamRunning();
    }
    catch (const RtAudioError & e)
    {
        LOG_ERROR(e.getMessage().c_str());
        return false;
    }
}


// called by RtAudio periodically to get audio data.
// Pulls on our provider to get rendered audio stream.
//
// The graph renders quanta of AudioNode::ProcessingSizeInFrames frames and nothing
// else, but the host decides how many frames a callback asks for: the size given
// to openStream() is a request, and devices do change it. So the graph renders
// into a bus of one quantum, and the callback is served from that, rendering
// another quantum whenever it has been used up.
void AudioDevice_RtAudio::render(
    AudioSourceProvider* provider,
    int numberOfFrames, void * outputBuffer, void * inputBuffer)
{
    const int kRenderQuantum = AudioNode::ProcessingSizeInFrames;
    const int outChannels = static_cast<int>(_outConfig.desired_channels);
    const int inChannels = static_cast<int>(_inConfig.desired_channels);

    float * fltOutputBuffer = reinterpret_cast<float *>(outputBuffer);
    float * fltInputBuffer = reinterpret_cast<float *>(inputBuffer);

    if (outChannels && !_renderBus)
    {
        _renderBus.reset(new AudioBus(outChannels, kRenderQuantum, true));
        _renderBus->setSampleRate(authoritativeDeviceSampleRateAtRuntime);
    }

    if (inChannels && !_inputBus)
    {
        _inputBus.reset(new AudioBus(inChannels, kRenderQuantum, true));
        _inputBus->setSampleRate(authoritativeDeviceSampleRateAtRuntime);
    }

    int position = 0;  // frames of this callback that have been served
    while (position < numberOfFrames)
    {
        if (_remainder <= 0)
        {
            // The input for this quantum is what the callback holds from here on.
            // When fewer than a quantum of frames are left (the callback size is
            // not a multiple of the quantum) the rest is silence.
            if (inChannels && _inputBus)
            {
                const int available = std::min(kRenderQuantum, numberOfFrames - position);
                for (int i = 0; i < inChannels; ++i)
                {
                    float * dst = _inputBus->channel(i)->mutableData();
                    if (fltInputBuffer)
                    {
                        if (kInterleaved)
                            VectorMath::vclip(fltInputBuffer + position * inChannels + i, inChannels, &kLowThreshold, &kHighThreshold, dst, 1, available);
                        else
                            VectorMath::vclip(fltInputBuffer + i * numberOfFrames + position, 1, &kLowThreshold, &kHighThreshold, dst, 1, available);
                    }
                    for (int f = fltInputBuffer ? available : 0; f < kRenderQuantum; ++f)
                        dst[f] = 0.f;
                }
            }

            // The quantum about to be rendered starts at current_sample_frame.
            // epoch[] is indexed by the parity of the quantum.
            const int index = static_cast<int>((samplingInfo.current_sample_frame / kRenderQuantum) & 1);
            samplingInfo.sampling_rate = authoritativeDeviceSampleRateAtRuntime;
            samplingInfo.current_time = samplingInfo.current_sample_frame / static_cast<double>(samplingInfo.sampling_rate);
            samplingInfo.epoch[index] = std::chrono::high_resolution_clock::now();

            // Pull on the graph
            auto dn = _destinationNode; // up the ref count
            if (dn && _renderBus)
                dn->render(provider, _inputBus.get(), _renderBus.get(), kRenderQuantum, samplingInfo);

            samplingInfo.current_sample_frame += kRenderQuantum;
            _remainder = kRenderQuantum;
        }

        // Then deliver the rendered audio back to rtaudio
        const int count = std::min(_remainder, numberOfFrames - position);
        const int from = kRenderQuantum - _remainder;
        if (outChannels && _renderBus && fltOutputBuffer)
        {
            // Clamp values at 0db (i.e., [-1.0, 1.0]) and also copy result to the DAC output buffer
            for (int i = 0; i < outChannels; ++i)
            {
                const float * src = _renderBus->channel(i)->data() + from;
                if (kInterleaved)
                    VectorMath::vclip(src, 1, &kLowThreshold, &kHighThreshold, fltOutputBuffer + position * outChannels + i, outChannels, count);
                else
                    VectorMath::vclip(src, 1, &kLowThreshold, &kHighThreshold, fltOutputBuffer + i * numberOfFrames + position, 1, count);
            }
        }

        _remainder -= count;
        position += count;
    }
}

}  // namespace lab
