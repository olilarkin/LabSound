// License: BSD 3 Clause
// Copyright (C) 2011, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "internal/DynamicsCompressor.h"
#include "internal/Assertions.h"
#include "internal/AudioUtilities.h"

#include "LabSound/core/AudioBus.h"
#include "LabSound/extended/AudioContextLock.h"

#include "LabSound/core/Macros.h"

namespace lab
{

using namespace AudioUtilities;

DynamicsCompressor::DynamicsCompressor(unsigned numberOfChannels)
    : m_numberOfChannels(numberOfChannels)
    , m_compressor(numberOfChannels)
{
    setNumberOfChannels(numberOfChannels);
    initializeParameters();
}

void DynamicsCompressor::setParameterValue(unsigned parameterID, float value)
{
    ASSERT(parameterID < ParamLast);
    if (parameterID < ParamLast)
        m_parameters[parameterID] = value;
}

void DynamicsCompressor::initializeParameters()
{
    // Initializes compressor to default values.

    m_parameters[ParamThreshold] = -24;  // dB
    m_parameters[ParamKnee] = 30;  // dB
    m_parameters[ParamRatio] = 12;  // unit-less
    m_parameters[ParamAttack] = 0.003f;  // seconds
    m_parameters[ParamRelease] = 0.250f;  // seconds
    m_parameters[ParamPreDelay] = 0.006f;  // seconds

    // Release zone values 0 -> 1.
    m_parameters[ParamReleaseZone1] = 0.09f;
    m_parameters[ParamReleaseZone2] = 0.16f;
    m_parameters[ParamReleaseZone3] = 0.42f;
    m_parameters[ParamReleaseZone4] = 0.98f;

    m_parameters[ParamPostGain] = 0;  // dB
    m_parameters[ParamReduction] = 0;  // dB

    // Linear crossfade (0 -> 1).
    m_parameters[ParamEffectBlend] = 1;
}

float DynamicsCompressor::parameterValue(unsigned parameterID)
{
    ASSERT(parameterID < ParamLast);
    return m_parameters[parameterID];
}

void DynamicsCompressor::process(ContextRenderLock & r, const AudioBus * sourceBus, AudioBus * destinationBus, int bufferSize, int offset, int count)
{
    int numberOfDestChannels = destinationBus->numberOfChannels();
    int numberOfSourceChannels = sourceBus->numberOfChannels();

    if (!numberOfSourceChannels)
    {
        destinationBus->zero();
        return;
    }

    if (numberOfDestChannels != m_numberOfChannels)
    {
        setNumberOfChannels(numberOfSourceChannels);
        numberOfDestChannels = numberOfSourceChannels;
        for (int i = 0; i < numberOfDestChannels; ++i)
        {
            m_sourceChannels[i] = sourceBus->channel(i)->data();
            m_destinationChannels[i] = destinationBus->channel(i)->mutableData();
        }
    }

    for (int i = 0; i < numberOfDestChannels; ++i)
    {
        m_sourceChannels[i] = sourceBus->channel(i)->data();
        m_destinationChannels[i] = destinationBus->channel(i)->mutableData();
    }

    float dbThreshold = parameterValue(ParamThreshold);
    float dbKnee = parameterValue(ParamKnee);
    float ratio = parameterValue(ParamRatio);
    float attackTime = parameterValue(ParamAttack);
    float releaseTime = parameterValue(ParamRelease);
    float preDelayTime = parameterValue(ParamPreDelay);

    // This is effectively a master volume on the compressed signal (pre-blending).
    float dbPostGain = parameterValue(ParamPostGain);

    // Linear blending value from dry to completely processed (0 -> 1)
    // 0 means the signal is completely unprocessed.
    // 1 mixes in only the compressed signal.
    float effectBlend = parameterValue(ParamEffectBlend);

    float releaseZone1 = parameterValue(ParamReleaseZone1);
    float releaseZone2 = parameterValue(ParamReleaseZone2);
    float releaseZone3 = parameterValue(ParamReleaseZone3);
    float releaseZone4 = parameterValue(ParamReleaseZone4);

    m_compressor.process(r,
                         m_sourceChannels.get(),
                         m_destinationChannels.get(),
                         numberOfDestChannels,
                         bufferSize,
                         dbThreshold,
                         dbKnee,
                         ratio,
                         attackTime,
                         releaseTime,
                         preDelayTime,
                         dbPostGain,
                         effectBlend,
                         releaseZone1,
                         releaseZone2,
                         releaseZone3,
                         releaseZone4);

    // Update the compression amount.
    setParameterValue(ParamReduction, m_compressor.meteringGain());
}

void DynamicsCompressor::reset()
{
    m_compressor.reset();
}

void DynamicsCompressor::setNumberOfChannels(unsigned numberOfChannels)
{
    if (m_sourceChannels && m_numberOfChannels == numberOfChannels)
        return;

    m_sourceChannels = std::unique_ptr<const float * []>(new const float *[numberOfChannels]);
    m_destinationChannels = std::unique_ptr<float * []>(new float *[numberOfChannels]);

    m_compressor.setNumberOfChannels(numberOfChannels);
    m_numberOfChannels = numberOfChannels;
}

double DynamicsCompressor::tailTime(ContextRenderLock & r) const
{
    return 0;
}
double DynamicsCompressor::latencyTime(ContextRenderLock & r) const
{
    return m_compressor.latencyFrames() / static_cast<double>(r.context()->sampleRate());
}

}  // namespace lab
