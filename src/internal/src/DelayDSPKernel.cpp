// License: BSD 2 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "LabSound/core/AudioNode.h"

#include "internal/Assertions.h"
#include "internal/AudioUtilities.h"
#include "internal/DelayDSPKernel.h"

#include <algorithm>
#include <cmath>

using namespace std;

namespace lab
{

const float SmoothingTimeConstant = 0.020f;  // 20ms

DelayDSPKernel::DelayDSPKernel(DelayProcessor * processor, float sampleRate)
    : AudioDSPKernel(processor)
    , m_writeIndex(0)
    , m_firstTime(true)
    , m_delayTimes(AudioNode::ProcessingSizeInFrames)
{
    ASSERT(processor);
    if (!processor)
        return;

    m_maxDelayTime = processor->maxDelayTime();
    ASSERT(m_maxDelayTime >= 0);
    if (m_maxDelayTime < 0)
        return;

    m_buffer.allocate((int) bufferLengthForDelay(m_maxDelayTime, sampleRate));
    m_buffer.zero();

    m_smoothingRate = AudioUtilities::discreteTimeConstantForSampleRate(SmoothingTimeConstant, sampleRate);
}

DelayDSPKernel::DelayDSPKernel(double maxDelayTime, float sampleRate)
    : AudioDSPKernel()
    , m_maxDelayTime(maxDelayTime)
    , m_writeIndex(0)
    , m_firstTime(true)
{
    ASSERT(maxDelayTime > 0.0);
    if (maxDelayTime <= 0.0)
        return;

    int bufferLength = (int) bufferLengthForDelay(maxDelayTime, sampleRate);
    if (!bufferLength)
        return;

    m_buffer.allocate(bufferLength);
    m_buffer.zero();

    m_smoothingRate = AudioUtilities::discreteTimeConstantForSampleRate(SmoothingTimeConstant, sampleRate);
}

size_t DelayDSPKernel::bufferLengthForDelay(double maxDelayTime, double sampleRate) const
{
    // Compute the length of the buffer needed to handle a max delay of |maxDelayTime|. One is
    // added to handle the case where the actual delay equals the maximum delay.
    // The buffer also has to hold a full render quantum, the shortest delay there
    // can be when the node is part of a cycle.
    const size_t frames = 1 + AudioUtilities::timeToSampleFrame(maxDelayTime, sampleRate);
    return std::max<size_t>(frames, AudioNode::ProcessingSizeInFrames + 1);
}

bool DelayDSPKernel::updateDelayTimes(ContextRenderLock & r, int framesToProcess)
{
    const float sampleRate = r.context()->sampleRate();
    const double maxTime = maxDelayTime();

    // delayTime is an a-rate parameter: with automation or a connected signal it
    // is evaluated for every frame, otherwise once for the quantum. There is no
    // smoothing: a new value applies at once.
    const bool sampleAccurate = delayProcessor() && delayProcessor()->delayTime()->hasSampleAccurateValues()
                                && framesToProcess <= m_delayTimes.size();

    if (sampleAccurate)
    {
        delayProcessor()->delayTime()->calculateSampleAccurateValues(r, m_delayTimes.data(), framesToProcess);
        return true;
    }

    double delayTime = delayProcessor() ? delayProcessor()->delayTime()->finalValue(r) : m_desiredDelayFrames / sampleRate;

    // Make sure the delay time is in a valid range.
    delayTime = min(maxTime, delayTime);
    delayTime = max(0.0, delayTime);

    m_currentDelayTime = delayTime;
    m_firstTime = false;
    return false;
}

void DelayDSPKernel::readQuantum(ContextRenderLock & r, float * destination, int framesToProcess)
{
    const size_t bufferLength = m_buffer.size();
    const float * buffer = m_buffer.data();
    if (!bufferLength || !destination)
        return;

    const float sampleRate = r.context()->sampleRate();
    const double maxTime = maxDelayTime();
    const bool sampleAccurate = updateDelayTimes(r, framesToProcess);
    const float * delayTimes = m_delayTimes.data();

    // Frame i of this quantum will be written at m_writeIndex + i, but has not
    // been yet: nothing newer than a quantum ago can be read.
    const double minDelayFrames = framesToProcess;
    const double maxDelayFrames = static_cast<double>(bufferLength - 1);

    for (int i = 0; i < framesToProcess; ++i)
    {
        double delayTime = m_currentDelayTime;
        if (sampleAccurate)
            delayTime = std::max(0.0, std::min(maxTime, static_cast<double>(delayTimes[i])));

        double delayFrames = delayTime * sampleRate;
        delayFrames = std::max(minDelayFrames, std::min(maxDelayFrames, delayFrames));

        double readPosition = static_cast<double>(m_writeIndex + i) + static_cast<double>(bufferLength) - delayFrames;
        readPosition = fmod(readPosition, static_cast<double>(bufferLength));

        const size_t readIndex1 = static_cast<size_t>(readPosition) % bufferLength;
        const size_t readIndex2 = (readIndex1 + 1) % bufferLength;
        const double interpolationFactor = readPosition - floor(readPosition);

        destination[i] = static_cast<float>((1.0 - interpolationFactor) * buffer[readIndex1] + interpolationFactor * buffer[readIndex2]);
    }
}

void DelayDSPKernel::writeQuantum(const float * source, int framesToProcess)
{
    const size_t bufferLength = m_buffer.size();
    float * buffer = m_buffer.data();
    if (!bufferLength)
        return;

    for (int i = 0; i < framesToProcess; ++i)
    {
        buffer[m_writeIndex] = source ? source[i] : 0.f;
        m_writeIndex = (m_writeIndex + 1) % static_cast<int>(bufferLength);
    }
}

void DelayDSPKernel::process(ContextRenderLock & r, const float * source, float * destination, int framesToProcess)
{
    size_t bufferLength = m_buffer.size();
    float * buffer = m_buffer.data();

    ASSERT(bufferLength);
    if (!bufferLength)
        return;

    ASSERT(source && destination);
    if (!source || !destination)
        return;

    float sampleRate = r.context()->sampleRate();
    double delayTime = 0;
    float * delayTimes = m_delayTimes.data();
    double maxTime = maxDelayTime();

    const bool sampleAccurate = updateDelayTimes(r, framesToProcess);
    delayTime = m_currentDelayTime;

    for (int i = 0; i < framesToProcess; ++i)
    {
        if (sampleAccurate)
        {
            delayTime = delayTimes[i];
            delayTime = std::min(maxTime, delayTime);
            delayTime = std::max(0.0, delayTime);
            m_currentDelayTime = delayTime;
        }

        double desiredDelayFrames = m_currentDelayTime * sampleRate;

        double readPosition = m_writeIndex + bufferLength - desiredDelayFrames;
        if (readPosition >= bufferLength)
            readPosition -= bufferLength;

        // Linearly interpolate in-between delay times.
        int readIndex1 = static_cast<int>(readPosition);
        int readIndex2 = (readIndex1 + 1) % bufferLength;
        double interpolationFactor = readPosition - readIndex1;

        double input = static_cast<float>(*source++);
        buffer[m_writeIndex] = static_cast<float>(input);
        m_writeIndex = (m_writeIndex + 1) % bufferLength;

        double sample1 = buffer[readIndex1];
        double sample2 = buffer[readIndex2];

        double output = (1.0 - interpolationFactor) * sample1 + interpolationFactor * sample2;

        *destination++ = static_cast<float>(output);
    }
}

void DelayDSPKernel::reset()
{
    m_firstTime = true;
    m_buffer.zero();
}

double DelayDSPKernel::tailTime(ContextRenderLock & r) const
{
    return m_maxDelayTime;
}

double DelayDSPKernel::latencyTime(ContextRenderLock & r) const
{
    return 0;
}

}  // namespace lab
