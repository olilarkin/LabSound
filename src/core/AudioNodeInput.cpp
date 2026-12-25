// License: BSD 2 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioNode.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/core/Mixing.h"

#include "LabSound/extended/AudioContextLock.h"

#include "internal/Assertions.h"

#include <algorithm>
#include <mutex>

using namespace std;

namespace lab
{

AudioNodeInput::AudioNodeInput(AudioNode * node, int processingSizeInFrames)
    : AudioSummingJunction()
    , m_destinationNode(node)
{
    // Set to mono by default.
    m_internalSummingBus = std::unique_ptr<AudioBus>(new AudioBus(Channels::Mono, processingSizeInFrames));
}

AudioNodeInput::~AudioNodeInput()
{
}

void AudioNodeInput::connect(ContextGraphLock & g, std::shared_ptr<AudioNodeInput> junction, std::shared_ptr<AudioNodeOutput> toOutput)
{
    if (!junction || !toOutput || !junction->destinationNode()) {
        return;
    }

    // return if input is already connected to this output.
    if (junction->isConnected(toOutput)) {
        return;
    }

    toOutput->addInput(g, junction);
    junction->junctionConnectOutput(toOutput);
}

void AudioNodeInput::disconnect(ContextGraphLock & g, std::shared_ptr<AudioNodeInput> junction, std::shared_ptr<AudioNodeOutput> toOutput)
{
    ASSERT(g.context());
    if (!junction || !junction->destinationNode() || !toOutput) {
        return;
    }

    if (junction->isConnected(toOutput)) {
        junction->junctionDisconnectOutput(toOutput);
        toOutput->removeInput(g, junction);
    }
}

void AudioNodeInput::disconnectAll(ContextGraphLock & g, std::shared_ptr<AudioNodeInput> fromInput)
{
    ASSERT(g.context());
    if (!fromInput || !fromInput->destinationNode()) {
        return;
    }

    // junctionDisconnectOutput erases from m_connectedOutputs, so walk a copy.
    const std::vector<std::weak_ptr<AudioNodeOutput>> connected = fromInput->m_connectedOutputs;
    for (auto i : connected) {
        auto o = i.lock();
        if (o) {
            fromInput->junctionDisconnectOutput(o);
            o->removeInput(g, fromInput);
        }
    }
}

void AudioNodeInput::updateInternalBus(ContextRenderLock & r)
{
    int numberOfInputChannels = numberOfChannels(r);

    if (numberOfInputChannels == m_internalSummingBus->numberOfChannels())
        return;

    m_internalSummingBus = std::unique_ptr<AudioBus>(new AudioBus(numberOfInputChannels, AudioNode::ProcessingSizeInFrames));
}

int AudioNodeInput::numberOfChannels(ContextRenderLock & r) const
{
    ChannelCountMode mode = destinationNode()->channelCountMode();

    if (mode == ChannelCountMode::Explicit)
    {
        return destinationNode()->channelCount();
    }

    // Find the number of channels of the connection with the largest number of channels.
    int maxChannels = 1;  // one channel is the minimum allowed

    int c = numberOfRenderingConnections(r);
    for (int i = 0; i < c; ++i)
    {
        auto output = renderingOutput(r, i);
        if (output)
        {
            int c = output->bus(r)->numberOfChannels();
            if (c > maxChannels)
                maxChannels = c;
        }
    }

    if (mode == ChannelCountMode::ClampedMax)
    {
        maxChannels = min(maxChannels, destinationNode()->channelCount());
    }

    return maxChannels;
}

AudioBus * AudioNodeInput::bus(ContextRenderLock & r)
{
    // A single connection that already has the channel count this input computes
    // needs no mixing, and is passed straight through (which also allows in-place
    // processing). Everything else goes through the summing bus, where it is up-
    // or down-mixed according to the node's channelCount, channelCountMode and
    // channelInterpretation.
    if (numberOfRenderingConnections(r) == 1)
    {
        std::shared_ptr<AudioNodeOutput> output = renderingOutput(r, 0);
        if (output && output->bus(r)->numberOfChannels() == numberOfChannels(r))
        {
            return output->bus(r);
        }
    }

    return m_internalSummingBus.get();
}

AudioBus * AudioNodeInput::pull(ContextRenderLock & r, AudioBus * inPlaceBus, int bufferSize)
{
    updateRenderingState(r);

    const int num_connections = numberOfRenderingConnections(r);

    // Render the connected outputs first. A node may change its output's channel
    // count while it processes, so the channel count of this input can only be
    // computed once its sources have run.
    int liveConnections = 0;
    AudioBus * singleBus = nullptr;
    for (int i = 0; i < num_connections; ++i)
    {
        auto output = renderingOutput(r, i);
        if (output)
        {
            singleBus = output->pull(r, num_connections == 1 ? inPlaceBus : nullptr, bufferSize);
            ++liveConnections;
        }
    }

    const int channels = numberOfChannels(r);
    m_destinationNode->checkNumberOfChannelsForInput(r, this);

    if (liveConnections == 1 && singleBus && singleBus->numberOfChannels() == channels)
    {
        // nothing to mix
        return singleBus;
    }

    if (m_internalSummingBus->numberOfChannels() != channels)
        m_internalSummingBus = std::unique_ptr<AudioBus>(new AudioBus(channels, AudioNode::ProcessingSizeInFrames));

    // An unconnected input is silent.
    m_internalSummingBus->zero();

    if (!liveConnections)
        return m_internalSummingBus.get();

    const ChannelInterpretation interpretation = m_destinationNode->channelInterpretation();

    for (int i = 0; i < num_connections; ++i)
    {
        auto output = renderingOutput(r, i);
        if (output)
        {
            // Already rendered above; mix it in with unity gain.
            AudioBus * connectionBus = liveConnections == 1 ? singleBus : output->bus(r);
            m_internalSummingBus->sumFrom(*connectionBus, interpretation);
        }
    }

    return m_internalSummingBus.get();
}

}  // namespace lab
