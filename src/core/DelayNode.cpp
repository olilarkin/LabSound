// License: BSD 2 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/core/AudioContext.h"
#include "LabSound/extended/AudioContextLock.h"
#include <stdexcept>
#include "LabSound/core/DelayNode.h"
#include "LabSound/core/AudioBasicProcessorNode.h"
#include "LabSound/core/AudioProcessor.h"
#include "LabSound/extended/Registry.h"

#include "internal/AudioDSPKernel.h"
#include "internal/DelayProcessor.h"

namespace lab
{

// delayTime is an a-rate AudioParam. Its nominal range is [0, maxDelayTime]; the
// descriptor is static, so it carries the largest maxDelayTime the specification
// allows and the kernel clamps to the node's own maximum.
static AudioParamDescriptor s_delayTimeParams[] = {{"delayTime", "DELY", 0.0, 0.0, 180.0}, nullptr};

AudioNodeDescriptor * DelayNode::desc()
{
    static AudioNodeDescriptor d {s_delayTimeParams, nullptr, 1};
    return &d;
}

DelayNode::DelayNode(AudioContext& ac, double maxDelayTime)
    : AudioBasicProcessorNode(ac, *desc())
{
    // NotSupportedError in the specification: maxDelayTime must be greater than
    // zero and less than three minutes.
    if (!(maxDelayTime > 0 && maxDelayTime < 180))
        throw std::out_of_range("DelayNode: maxDelayTime must be greater than 0 and less than 180 seconds");

    m_processor = std::make_unique<DelayProcessor>(ac.sampleRate(), 
        maxDelayTime, param("delayTime"));

    initialize();
}

std::shared_ptr<AudioParam> DelayNode::delayTime()
{
    return delayProcessor()->delayTime();
}

// A DelayNode is what makes a cycle in the graph legal. As long as the delay is at
// least one render quantum, the output of a quantum depends only on input from
// earlier quanta, so it can be produced before the input of the quantum is
// known. That is what is done here: the output is read from the delay line
// without pulling the inputs, and the input is pulled and written once the rest of
// the graph has rendered the quantum (postRender). In a feedback loop the other
// nodes then get this quantum's output of the delay, and the delay gets this
// quantum's output of the loop. Pulling the input first, as every other node
// does, comes back round the loop to a node that is still processing and hands
// out its previous quantum, which made every trip round the loop 128 frames
// longer than delayTime.
//
// A delay shorter than a quantum needs its input first, and is processed in the
// ordinary way. (Inside a cycle the specification clamps such a delay to one
// quantum; here the trip then takes delayTime plus one quantum.)
void DelayNode::pullInputs(ContextRenderLock & r, int bufferSize)
{
    m_deferredInput = isInitialized() && delayProcessor() && r.context()
                      && delayProcessor()->delayIsAtLeast(r, bufferSize);

    if (!m_deferredInput)
        AudioNode::pullInputs(r, bufferSize);
}

void DelayNode::process(ContextRenderLock & r, int bufferSize)
{
    if (!m_deferredInput)
    {
        AudioBasicProcessorNode::process(r, bufferSize);
        return;
    }

    AudioBus * destinationBus = output(0)->bus(r);
    delayProcessor()->readOnly(r, destinationBus, bufferSize);
    destinationBus->clearSilentFlag();

    r.context()->deferPostRender(this);
}

void DelayNode::postRender(ContextRenderLock & r, int bufferSize)
{
    if (!m_deferredInput)
        return;

    m_deferredInput = false;

    AudioNode::pullInputs(r, bufferSize);

    AudioBus * sourceBus = input(0)->bus(r);
    if (!input(0)->isConnected())
        sourceBus->zero();

    // the output follows the input's channel count, as in AudioBasicProcessorNode
    if (sourceBus->numberOfChannels() != output(0)->numberOfChannels())
        output(0)->setNumberOfChannels(r, sourceBus->numberOfChannels());

    delayProcessor()->writeOnly(r, sourceBus, bufferSize);
}

DelayProcessor * DelayNode::delayProcessor()
{
    return static_cast<DelayProcessor *>(processor());
}

}  // lab
