// License: BSD 2 Clause
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "LabSound/core/WaveShaperNode.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/extended/Registry.h"
#include "internal/Assertions.h"
#include <algorithm>
#include <memory>
#include <stdexcept>
#include <vector>
#include "internal/UpSampler.h" //ouch..how to hide internal from calling application?
#include "internal/DownSampler.h"

namespace lab {
struct OverSamplingArrays
{
    std::shared_ptr<AudioFloatArray> m_tempBuffer;
    std::shared_ptr<AudioFloatArray> m_tempBuffer2;
    std::shared_ptr<UpSampler> m_upSampler;
    std::shared_ptr<DownSampler> m_downSampler;
    std::shared_ptr<UpSampler> m_upSampler2;
    std::shared_ptr<DownSampler> m_downSampler2;
};

typedef std::vector<std::unique_ptr<OverSamplingArrays>> OverSamplingArraysPerChannel;

static OverSamplingArrays * createOversamplingArrays()
{
    struct OverSamplingArrays * osa = new struct OverSamplingArrays;
    int renderQuantumSize = 128;  // from https://www.w3.org/TR/webaudio/#render-quantum-size
    osa->m_tempBuffer = std::make_shared<AudioFloatArray>(renderQuantumSize * 2);
    osa->m_tempBuffer2 = std::make_shared<AudioFloatArray>(renderQuantumSize * 4);
    osa->m_upSampler = std::make_shared<UpSampler>(renderQuantumSize);
    osa->m_downSampler = std::make_shared<DownSampler>(renderQuantumSize * 2);
    osa->m_upSampler2 = std::make_shared<UpSampler>(renderQuantumSize * 2);
    osa->m_downSampler2 = std::make_shared<DownSampler>(renderQuantumSize * 4);
    return osa;
}

AudioNodeDescriptor * WaveShaperNode::desc()
{
    static AudioNodeDescriptor d {nullptr, nullptr, 1};
    return &d;
}
    
WaveShaperNode::WaveShaperNode(AudioContext& ac)
: AudioNode(ac, *desc())
{
    addInput(std::unique_ptr<AudioNodeInput>(new AudioNodeInput(this)));
    initialize();
}
    
WaveShaperNode::WaveShaperNode(AudioContext & ac, AudioNodeDescriptor const & desc)
: AudioNode(ac, desc)
{
    addInput(std::unique_ptr<AudioNodeInput>(new AudioNodeInput(this)));
    initialize();
}

WaveShaperNode::~WaveShaperNode()
{
    delete (OverSamplingArraysPerChannel *) m_oversamplingArrays;
}

void WaveShaperNode::setCurve(std::vector<float> & curve)
{
    // An empty curve clears the curve (the spec's null); anything else needs at
    // least two points to interpolate between.
    if (curve.size() == 1)
        throw std::invalid_argument("WaveShaperNode curve must have at least 2 points");

    std::lock_guard<std::mutex> lock(_curveMutex);

    // InvalidStateError in the specification: a curve cannot be replaced by
    // another one directly; it has to be cleared (set to an empty curve) first.
    if (m_curveIsSet && !curve.empty())
        throw std::logic_error("WaveShaperNode: the curve is already set; clear it with an empty curve before setting another");

    m_curveIsSet = !curve.empty();
    m_newCurve = curve;
    _newCurveReady = 1;
}

void WaveShaperNode::processCurve(const float* source, float* destination, int framesToProcess)
{
    float const* curveData = m_curve.data();
    int curveLength = static_cast<int>(m_curve.size());

    // No curve: pass the input through unmodified.
    if (!curveData || !curveLength)
    {
        memcpy(destination, source, sizeof(float) * framesToProcess);
        return;
    }

    // Apply waveshaping curve:
    //   v = (N - 1) / 2 * (x + 1), k = floor(v), f = v - k
    //   y = c[0] if v < 0, c[N-1] if v >= N - 1, else (1 - f) * c[k] + f * c[k+1]
    const float lastIndex = static_cast<float>(curveLength - 1);
    for (int i = 0; i < framesToProcess; ++i)
    {
        const float v = 0.5f * lastIndex * (source[i] + 1.f);

        if (!(v > 0.f))  // also catches NaN
            destination[i] = curveData[0];
        else if (v >= lastIndex)
            destination[i] = curveData[curveLength - 1];
        else
        {
            const int k = static_cast<int>(v);
            const float f = v - static_cast<float>(k);
            destination[i] = (1.f - f) * curveData[k] + f * curveData[k + 1];
        }
    }
}
// https://github.com/WebKit/WebKit/blob/main/Source/WebCore/Modules/webaudio/WaveShaperDSPKernel.cpp
void WaveShaperNode::processCurve2x(const float * source, float * destination, int framesToProcess)
{
    OverSamplingArrays * osa = (OverSamplingArrays *) m_activeOversamplingArrays;
    
    auto hold_buffer_pointer = osa->m_tempBuffer;
    auto hold_sampler = osa->m_upSampler;
    float * tempP = osa->m_tempBuffer->data();

    osa->m_upSampler->process(source, tempP, framesToProcess);

    // Process at 2x up-sampled rate.
    processCurve(tempP, tempP, framesToProcess * 2);

    osa->m_downSampler->process(tempP, destination, framesToProcess * 2);
}

void WaveShaperNode::processCurve4x(const float * source, float * destination, int framesToProcess)
{
    OverSamplingArrays * osa = (OverSamplingArrays *) m_activeOversamplingArrays;

    auto hold_buffer_pointer = osa->m_tempBuffer;
    auto hold_buffer_pointer2 = osa->m_tempBuffer2;
    auto hold_sampler = osa->m_upSampler;
    auto hold_sampler2 = osa->m_upSampler2;

    
    float * tempP = osa->m_tempBuffer->data();
    float * tempP2 = osa->m_tempBuffer2->data();

    osa->m_upSampler->process(source, tempP, framesToProcess);
    osa->m_upSampler2->process(tempP, tempP2, framesToProcess * 2);

    // Process at 4x up-sampled rate.
    processCurve(tempP2, tempP2, framesToProcess * 4);

    osa->m_downSampler2->process(tempP2, tempP, framesToProcess * 4);
    osa->m_downSampler->process(tempP, destination, framesToProcess * 2);
}

// Oversampling passes the signal through linear-phase filters on the way up and
// on the way down; their delay is the node's latency.
double WaveShaperNode::latencyTime(ContextRenderLock & r) const
{
    const OverSampleType type = m_oversample;
    if (type == OverSampleType::NONE || !r.context() || !(r.context()->sampleRate() > 0))
        return 0;

    // in frames at the rate each filter runs at; they do not depend on the node
    static const double up = static_cast<double>(UpSampler(AudioNode::ProcessingSizeInFrames).latencyFrames());
    static const double down = static_cast<double>(DownSampler(AudioNode::ProcessingSizeInFrames * 2).latencyFrames());

    // 2x: up to twice the rate and back. 4x: the same pair again inside it, at
    // twice the rate, so half as long in frames of the context.
    double frames = up + down;
    if (type == OverSampleType::_4X)
        frames += (up + down) / 2;

    return frames / r.context()->sampleRate();
}

void WaveShaperNode::process(ContextRenderLock & r, int bufferSize)
{
    if (_newCurveReady)
    {
        // this could cause a pop, but setting a curve should be extremely rare
        std::lock_guard<std::mutex> lock(_curveMutex);
        std::swap(m_curve, m_newCurve);
        _newCurveReady = 0;
    }

    AudioBus* destinationBus = output(0)->bus(r);
    if (!isInitialized())
    {
        destinationBus->zero();
        return;
    }

    AudioBus* sourceBus = input(0)->bus(r);
    if (!input(0)->isConnected())
    {
        // No input is equivalent to a zero input. A curve that maps zero to a
        // non-zero value therefore produces DC even with nothing connected.
        float zeroInput = 0.f;
        float shaped = 0.f;
        if (!m_curve.empty())
            processCurve(&zeroInput, &shaped, 1);

        if (shaped == 0.f)
        {
            destinationBus->zero();
            return;
        }

        for (int i = 0; i < destinationBus->numberOfChannels(); ++i)
        {
            float * destination = destinationBus->channel(i)->mutableData();
            std::fill(destination, destination + bufferSize, shaped);
        }
        destinationBus->clearSilentFlag();
        return;
    }

    int srcChannelCount = sourceBus->numberOfChannels();
    int dstChannelCount = destinationBus->numberOfChannels();
    if (srcChannelCount != dstChannelCount)
    {
        output(0)->setNumberOfChannels(r, srcChannelCount);
        destinationBus = output(0)->bus(r);
    }
    if (m_oversample != OverSampleType::NONE)
    {
        // The up/down-samplers carry filter history from block to block, so every
        // channel needs its own set; sharing one set mixes the channels together.
        if (!m_oversamplingArrays)
            m_oversamplingArrays = new OverSamplingArraysPerChannel();
        OverSamplingArraysPerChannel * perChannel = (OverSamplingArraysPerChannel *) m_oversamplingArrays;
        while (static_cast<int>(perChannel->size()) < srcChannelCount)
            perChannel->emplace_back(createOversamplingArrays());
    }

    for (int i = 0; i < srcChannelCount; ++i)
    {
        const float * source = sourceBus->channel(i)->data();
        float * destination = destinationBus->channel(i)->mutableData();
        int framesToProcess = bufferSize;

        if (m_oversamplingArrays && i < static_cast<int>(((OverSamplingArraysPerChannel *) m_oversamplingArrays)->size()))
            m_activeOversamplingArrays = (*(OverSamplingArraysPerChannel *) m_oversamplingArrays)[i].get();

        // With no curve the node passes its input through unmodified; there is
        // nothing to oversample.
        switch (m_curve.empty() ? OverSampleType::NONE : m_oversample.load())
        {
            case OverSampleType::NONE:
                processCurve(source, destination, framesToProcess);
                break;
            case OverSampleType::_2X :
                processCurve2x(source, destination, framesToProcess);
                break;
            case OverSampleType::_4X :
                processCurve4x(source, destination, framesToProcess);
                break;

            default:
                ASSERT_NOT_REACHED();
        }

        //processCurve( sourceBus->channel(i)->data(), destinationBus->channel(i)->mutableData(), bufferSize);
    }
}

}  // namespace lab
