// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2026, The LabSound Authors. All rights reserved.

#include "LabSound/resonance/ResonanceAudioNode.h"

#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"

namespace lab
{

static_assert(ResonanceScene::BlockSize == AudioNode::ProcessingSizeInFrames, "the scene renders whole quanta");

AudioNodeDescriptor * ResonanceAudioNode::desc()
{
    static AudioNodeDescriptor d {nullptr, nullptr, 2};
    return &d;
}

// The context must have its destination: without it there is no sample rate, and
// the scene throws.
ResonanceAudioNode::ResonanceAudioNode(AudioContext & ac, int maxSources, Quality quality, Profile profile)
    : AudioNode(ac, *desc())
    , m_scene(ac.sampleRate(), maxSources, quality, profile)
    , m_samples(static_cast<size_t>(maxSources))
{
    // Each source is a mono input: wider connections are mixed down.
    _self->m_channelCount = 1;
    _self->m_channelCountMode = ChannelCountMode::Explicit;
    _self->m_channelCountFixed = true;
    _self->m_channelCountModeFixed = true;
    _self->m_channelInterpretation = ChannelInterpretation::Speakers;
    for (int i = 0; i < maxSources; ++i)
        addInput(std::unique_ptr<AudioNodeInput>(new AudioNodeInput(this)));

    initialize();
}

ResonanceAudioNode::~ResonanceAudioNode()
{
    uninitialize();
}

int ResonanceAudioNode::createSource()
{
    return m_scene.createSource();
}

void ResonanceAudioNode::destroySource(int source)
{
    m_scene.destroySource(source);
}

void ResonanceAudioNode::setListenerPosition(const FloatPoint3D & position)
{
    m_scene.setListenerPosition(position);
}

void ResonanceAudioNode::setListenerOrientation(const FloatPoint3D & forward, const FloatPoint3D & up)
{
    m_scene.setListenerOrientation(forward, up);
}

void ResonanceAudioNode::setRoom(const Room & room)
{
    m_scene.setRoom(room);
}

void ResonanceAudioNode::setSourcePosition(int source, const FloatPoint3D & position)
{
    m_scene.setSourcePosition(source, position);
}

void ResonanceAudioNode::setSourceOrientation(int source, const FloatPoint3D & forward, const FloatPoint3D & up)
{
    m_scene.setSourceOrientation(source, forward, up);
}

void ResonanceAudioNode::setSourceGain(int source, float gain)
{
    m_scene.setSourceGain(source, gain);
}

void ResonanceAudioNode::setSourceDistanceModel(int source, Rolloff rolloff, float minDistance, float maxDistance)
{
    m_scene.setSourceDistanceModel(source, rolloff, minDistance, maxDistance);
}

void ResonanceAudioNode::setSourceDirectivity(int source, float alpha, float sharpness)
{
    m_scene.setSourceDirectivity(source, alpha, sharpness);
}

void ResonanceAudioNode::setSourceWidth(int source, float degrees)
{
    m_scene.setSourceWidth(source, degrees);
}

void ResonanceAudioNode::setSourceOcclusion(int source, float intensity)
{
    m_scene.setSourceOcclusion(source, intensity);
}

void ResonanceAudioNode::setSourceNearFieldGain(int source, float gain)
{
    m_scene.setSourceNearFieldGain(source, gain);
}

void ResonanceAudioNode::setSourceRoomGain(int source, float gain)
{
    m_scene.setSourceRoomGain(source, gain);
}

double ResonanceAudioNode::tailTime(ContextRenderLock &) const
{
    return m_scene.tailTime();
}

void ResonanceAudioNode::process(ContextRenderLock & r, int bufferSize)
{
    AudioBus * out = output(0)->bus(r);

    // The scene only renders whole quanta.
    if (!isInitialized() || bufferSize != ResonanceScene::BlockSize || out->numberOfChannels() != 2)
    {
        out->zero();
        return;
    }

    for (size_t i = 0; i < m_samples.size(); ++i)
    {
        auto & in = _self->m_inputs[i];
        AudioBus * bus = in->isConnected() ? in->bus(r) : nullptr;
        m_samples[i] = bus && bus->numberOfChannels() > 0 ? bus->channel(0)->data() : nullptr;
    }

    if (m_scene.render(m_samples.data(), out->channel(0)->mutableData(), out->channel(1)->mutableData()))
        out->clearSilentFlag();
    else
        out->zero();
}

}  // namespace lab
