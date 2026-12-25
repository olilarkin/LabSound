// License: BSD 2 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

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

DelayProcessor * DelayNode::delayProcessor()
{
    return static_cast<DelayProcessor *>(processor());
}

}  // lab
