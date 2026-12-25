// License: BSD 2 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#ifndef DelayProcessor_h
#define DelayProcessor_h

#include <vector>
#include "LabSound/core/AudioParam.h"
#include "LabSound/core/AudioSetting.h"

#include "internal/AudioDSPKernelProcessor.h"

namespace lab
{

class AudioDSPKernel;

class DelayProcessor : public AudioDSPKernelProcessor
{
    std::shared_ptr<AudioParam> m_delayTime;
    double m_maxDelayTime;
    float m_sampleRate;
    std::vector<float> m_delayTimeScratch;

public:
    DelayProcessor(float sampleRate, double maxDelayTime, std::shared_ptr<AudioParam> delayTime);

    virtual ~DelayProcessor();

    virtual AudioDSPKernel * createKernel();

    std::shared_ptr<AudioParam> delayTime() const { return m_delayTime; }

    double maxDelayTime() { return m_maxDelayTime; }

    // The two halves of process(), for a delay inside a cycle: first the output
    // of the quantum is read from the delay lines, later its input is written.
    // true if delayTime is at least `frames` sample-frames throughout the quantum
    bool delayIsAtLeast(ContextRenderLock &, int frames);
    void readOnly(ContextRenderLock &, AudioBus * destination, int framesToProcess);
    void writeOnly(ContextRenderLock &, const AudioBus * source, int framesToProcess);
};

}  // namespace lab

#endif  // DelayProcessor_h
