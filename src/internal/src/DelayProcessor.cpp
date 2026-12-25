// License: BSD 2 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/extended/AudioContextLock.h"
#include "internal/DelayProcessor.h"
#include "internal/AudioDSPKernelProcessor.h"
#include "internal/DelayDSPKernel.h"

using namespace std;

#include <algorithm>
#include <vector>
namespace lab
{


DelayProcessor::DelayProcessor(float sampleRate, double maxDelayTime, std::shared_ptr<AudioParam> t)
    : AudioDSPKernelProcessor()
    , m_maxDelayTime(maxDelayTime)
    , m_sampleRate(sampleRate)
    , m_delayTime(t)
{
}

DelayProcessor::~DelayProcessor()
{
    if (isInitialized())
        uninitialize();
}

bool DelayProcessor::delayIsAtLeast(ContextRenderLock & r, int frames)
{
    if (!m_delayTime || !r.context() || frames <= 0)
        return false;

    const double sampleRate = r.context()->sampleRate();
    const double needed = static_cast<double>(frames);

    // the buffer of a kernel must be able to hold it at all
    if (m_maxDelayTime * sampleRate < needed)
        return false;

    if (!m_delayTime->hasSampleAccurateValues())
        return std::min(m_maxDelayTime, static_cast<double>(m_delayTime->finalValue(r))) * sampleRate >= needed;

    if (m_delayTimeScratch.size() < static_cast<size_t>(frames))
        m_delayTimeScratch.resize(frames);

    m_delayTime->calculateSampleAccurateValues(r, m_delayTimeScratch.data(), frames);
    for (int i = 0; i < frames; ++i)
    {
        if (!(std::min(m_maxDelayTime, static_cast<double>(m_delayTimeScratch[i])) * sampleRate >= needed))
            return false;
    }
    return true;
}

void DelayProcessor::readOnly(ContextRenderLock & r, AudioBus * destination, int framesToProcess)
{
    if (!destination || !isInitialized())
        return;

    const size_t channels = destination->numberOfChannels();
    for (size_t i = 0; i < channels; ++i)
    {
        AudioChannel * channel = destination->channel(static_cast<int>(i));
        if (i < m_kernels.size())
            static_cast<DelayDSPKernel *>(m_kernels[i].get())->readQuantum(r, channel->mutableData(), framesToProcess);
        else
            channel->zero();  // nothing has been written to this channel yet
    }
}

void DelayProcessor::writeOnly(ContextRenderLock & r, const AudioBus * source, int framesToProcess)
{
    if (!source || !isInitialized())
        return;

    const size_t channels = source->numberOfChannels();
    while (m_kernels.size() < channels)
        m_kernels.push_back(std::unique_ptr<AudioDSPKernel>(createKernel()));

    for (size_t i = 0; i < m_kernels.size(); ++i)
    {
        // a channel the source no longer has is fed silence
        const float * data = i < channels ? source->channel(static_cast<int>(i))->data() : nullptr;
        static_cast<DelayDSPKernel *>(m_kernels[i].get())->writeQuantum(data, framesToProcess);
    }
}

AudioDSPKernel * DelayProcessor::createKernel()
{
    return new DelayDSPKernel(this, m_sampleRate);
}

}  // namespace lab
