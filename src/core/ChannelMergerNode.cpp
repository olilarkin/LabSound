// License: BSD 3 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include <stdexcept>
#include "LabSound/core/ChannelMergerNode.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/extended/Registry.h"

#include "internal/Assertions.h"

using namespace std;

namespace lab
{

AudioNodeDescriptor * ChannelMergerNode::desc()
{
    static AudioNodeDescriptor d {nullptr, nullptr, 1};
    return &d;
}

// IndexSizeError in the specification. Checked before any base or member is
// built from the value.
static int checkedMergerChannelCount(int n)
{
    if (n < 1 || n > 32)
        throw std::out_of_range("ChannelMergerNode: the number of inputs / output channels must be in [1, 32]");
    return n;
}

ChannelMergerNode::ChannelMergerNode(AudioContext & ac, int numberOfInputs_)
: AudioNode(ac, *desc())
, m_desiredNumberOfOutputChannels(checkedMergerChannelCount(numberOfInputs_))
{
    // Each input is mono: channelCount 1, channelCountMode explicit. A stereo
    // (or wider) connection is down-mixed to mono before it is merged, rather
    // than having everything but its first channel dropped.
    _self->m_channelCount = 1;
    _self->m_channelCountMode = ChannelCountMode::Explicit;
    _self->m_channelCountFixed = true;
    _self->m_channelCountModeFixed = true;
    _self->m_channelInterpretation = ChannelInterpretation::Speakers;

    addInputs(numberOfInputs_);
    initialize();
}

void ChannelMergerNode::setOutputChannelCount(int n)
{
    m_desiredNumberOfOutputChannels = checkedMergerChannelCount(n);
}

void ChannelMergerNode::addInputs(int n)
{
    if (n < 0 || numberOfInputs() + n > 32)
        throw std::out_of_range("ChannelMergerNode: at most 32 inputs are supported");

    // Create the requested number of inputs.
    for (int i = 0; i < n; ++i)
        addInput(std::unique_ptr<AudioNodeInput>(new AudioNodeInput(this)));
}

void ChannelMergerNode::process(ContextRenderLock & r, int bufferSize)
{
    auto output = this->output(0);
    ASSERT_UNUSED(bufferSize, bufferSize == output->bus(r)->length());

    if (m_desiredNumberOfOutputChannels != output->numberOfChannels())
    {
        output->setNumberOfChannels(r, m_desiredNumberOfOutputChannels);
    }

    // Merge all the the zero-etch channels from all the inputs into one output.
    /* Per the spec, a channel merge node takes a bunch of mono inputs.
    The processing should be as follows

    let a = number of input channels
    let b = number of output channels

    if a == b copy 1:1
    if a < b copy 1:1 up to a, then zero the other channels
    if b < a copy 1:1 up to b, then ignore the other channels
    */

    for (int i = 0; i < m_desiredNumberOfOutputChannels; ++i)
    {
        // initialize sum
        output->bus(r)->channel(i)->zero();
    }

    int in = numberOfInputs();
    for (int c = 0; c < m_desiredNumberOfOutputChannels; ++c)
    {
        AudioChannel * outputChannel = output->bus(r)->channel(c);
        if (c < in) 
        {
            auto input = this->input(c);
            if (input->isConnected())
            {
                AudioChannel * inputChannel = input->bus(r)->channel(0);
                outputChannel->sumFrom(inputChannel);
            }
        }
    }
}


}  // namespace lab
