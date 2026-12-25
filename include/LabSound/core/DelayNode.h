// License: BSD 2 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#ifndef DelayNode_h
#define DelayNode_h

#include <cstdint>
#include "LabSound/core/AudioBasicProcessorNode.h"
#include "LabSound/core/Macros.h"

namespace lab
{

class AudioParam;
class DelayProcessor;

// TempoSync is commonly used by subclasses of DelayNode
enum TempoSync
{
    TS_32,
    TS_16T,
    TS_32D,
    TS_16,
    TS_8T,
    TS_16D,
    TS_8,
    TS_4T,
    TS_8D,
    TS_4,
    TS_2T,
    TS_4D,
    TS_2,
    TS_2D,
};

class DelayNode : public AudioBasicProcessorNode
{
    DelayProcessor * delayProcessor();

public:
    // default maximum delay of 100ms
    DelayNode(AudioContext & ac, double maxDelayTime = 1.0);

    virtual ~DelayNode() = default;

    static const char* static_name() { return "Delay"; }
    virtual const char* name() const override { return static_name(); }
    static AudioNodeDescriptor * desc();

    std::shared_ptr<AudioParam> delayTime();

    virtual void process(ContextRenderLock &, int bufferSize) override;
    virtual void postRender(ContextRenderLock &, int bufferSize) override;
    virtual bool breaksCycles() const override { return true; }
    virtual void enteredCycle(ContextRenderLock &) override;

protected:
    virtual void pullInputs(ContextRenderLock &, int bufferSize) override;

private:
    // true while this quantum's input is still to be pulled and written, in postRender()
    bool m_deferredInput = false;
    bool m_inCycle = false;             // found inside a cycle: the delay is at least one quantum
    uint64_t m_cycleGraphVersion = 0;   // the graph as it was when that was found
};

}  // namespace lab

#endif  // DelayNode_h
