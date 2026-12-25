// License: BSD 2 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include <stdexcept>
#include "LabSound/core/ChannelSplitterNode.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/extended/Registry.h"

#include "internal/Assertions.h"

namespace lab
{

AudioNodeDescriptor * ChannelSplitterNode::desc()
{
    static AudioNodeDescriptor d {nullptr, nullptr, 0};
    return &d;
}

ChannelSplitterNode::ChannelSplitterNode(AudioContext & ac, int numberOfOutputs_)
: AudioNode(ac, *desc())
{
    // IndexSizeError in the specification
    if (numberOfOutputs_ < 1 || numberOfOutputs_ > 32)
        throw std::out_of_range("ChannelSplitterNode: the number of outputs must be in [1, 32]");

    // The input has as many channels as there are outputs, explicitly, and is
    // mixed discretely: channel i of the source goes to output i whatever the
    // source's layout is, and missing channels are silent.
    _self->m_channelCount = numberOfOutputs_;
    _self->m_channelCountMode = ChannelCountMode::Explicit;
    _self->m_channelInterpretation = ChannelInterpretation::Discrete;
    _self->m_channelCountFixed = true;
    _self->m_channelCountModeFixed = true;
    _self->m_channelInterpretationFixed = true;

    addInput(std::unique_ptr<AudioNodeInput>(new AudioNodeInput(this)));
    ChannelSplitterNode::addOutputs(numberOfOutputs_);
    initialize();
}

void ChannelSplitterNode::addOutputs(int numberOfOutputs_)
{
    if (numberOfOutputs_ < 0 || numberOfOutputs() + numberOfOutputs_ > 32)
        throw std::out_of_range("ChannelSplitterNode: at most 32 outputs are supported");

    // keep the input as wide as the set of outputs
    if (numberOfOutputs() > 0)
        _self->m_channelCount = numberOfOutputs() + numberOfOutputs_;

    // Create a fixed number of outputs (able to handle the maximum number of channels fed to an input).
    for (int i = 0; i < numberOfOutputs_; ++i)
    {
        addOutput(std::unique_ptr<AudioNodeOutput>(new AudioNodeOutput(this, 1)));
    }
}

void ChannelSplitterNode::process(ContextRenderLock & r, int bufferSize)
{
    AudioBus * source = input(0)->bus(r);
    ASSERT(source);
    ASSERT_UNUSED(bufferSize, bufferSize == source->length());

    size_t numberOfSourceChannels = source->numberOfChannels();

    for (int i = 0; i < numberOfOutputs(); ++i)
    {
        AudioBus * destination = output(i)->bus(r);
        ASSERT(destination);

        if (i < numberOfSourceChannels)
        {
            // Split the channel out if it exists in the source.
            // It would be nice to avoid the copy and simply pass along pointers, but this becomes extremely difficult with fanout and fanin.
            destination->channel(0)->copyFrom(source->channel(i));
        }
        else if (output(i)->renderingFanOutCount() > 0)
        {
            // Only bother zeroing out the destination if it's connected to anything
            destination->zero();
        }
    }
}

void ChannelSplitterNode::reset(ContextRenderLock &)
{
}

}  // namespace lab
