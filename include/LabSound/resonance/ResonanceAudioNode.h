// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2026, The LabSound Authors. All rights reserved.

#ifndef lab_resonance_audio_node_h
#define lab_resonance_audio_node_h

#include "LabSound/core/AudioNode.h"
#include "LabSound/resonance/ResonanceScene.h"

#include <memory>
#include <vector>

namespace lab
{

class AudioContext;

// Renders mono sources around a listener to binaural stereo with Resonance
// Audio: HRTFs, distance, directivity, occlusion, and the early reflections and
// reverb of a box-shaped room.
//
// Each input of the node is a source. createSource() returns the index of a free
// input; connect a node to that input and place it with the setters:
//
//     auto scene = std::make_shared<ResonanceAudioNode>(ac);
//     int bee = scene->createSource();
//     ac.connect(scene, oscillator, bee, 0);
//     ac.connect(ac.destinationNode(), scene);
//     scene->setSourcePosition(bee, {-2, 0, -1});
//
// Distances are in metres. The axes are those of Web Audio: x to the right, y up
// and -z forward.
//
// The setters can be called from any thread, and take effect together at the
// next render quantum that finds none of them running. Rendering takes no
// blocking lock and does not allocate. An invalid source index throws
// std::out_of_range; arguments that are not finite throw std::invalid_argument.
class ResonanceAudioNode : public AudioNode
{
public:
    using Quality = ResonanceScene::Quality;
    using Profile = ResonanceScene::Profile;
    using Rolloff = ResonanceScene::Rolloff;
    using Material = ResonanceScene::Material;
    using Room = ResonanceScene::Room;

    // All sources are allocated here, up to maxSources of them. The context must
    // have its destination, for the sample rate.
    explicit ResonanceAudioNode(AudioContext & ac, int maxSources = 32, Quality quality = Quality::High,
                                Profile profile = Profile::Ambient);
    virtual ~ResonanceAudioNode();

    static const char * static_name() { return "ResonanceAudio"; }
    virtual const char * name() const override { return static_name(); }
    static AudioNodeDescriptor * desc();

    // Returns the input of a source with default settings, or -1 if all are in use.
    int createSource();
    // Makes the input available again. Disconnect what is connected to it.
    void destroySource(int source);

    void setListenerPosition(const FloatPoint3D & position);
    // The vectors need not be normalized or at a right angle. If they are
    // parallel or zero the orientation does not change.
    void setListenerOrientation(const FloatPoint3D & forward, const FloatPoint3D & up);

    void setRoom(const Room & room);

    void setSourcePosition(int source, const FloatPoint3D & position);
    // Only heard with a directivity.
    void setSourceOrientation(int source, const FloatPoint3D & forward, const FloatPoint3D & up);
    void setSourceGain(int source, float gain);
    // Default: Logarithmic, 1, 1000
    void setSourceDistanceModel(int source, Rolloff rolloff, float minDistance, float maxDistance);
    // alpha: 0 omnidirectional, 0.5 cardioid, 1 figure of eight. sharpness: from 1.
    void setSourceDirectivity(int source, float alpha, float sharpness);
    // Angle that the source spans, in degrees, 0 to 360
    void setSourceWidth(int source, float degrees);
    // 0: nothing in the way. Each unit is about one solid object.
    void setSourceOcclusion(int source, float intensity);
    // Boost of sources closer than 1 m, 0 to 9
    void setSourceNearFieldGain(int source, float gain);
    // How much of the source reaches the room's reflections and reverb
    void setSourceRoomGain(int source, float gain);

    // AudioNode
    virtual void process(ContextRenderLock &, int bufferSize) override;
    // Does nothing: a reverb in progress dies away by itself.
    virtual void reset(ContextRenderLock &) override {}
    virtual bool propagatesSilence(ContextRenderLock &) const override { return false; }
    virtual double tailTime(ContextRenderLock &) const override;
    virtual double latencyTime(ContextRenderLock &) const override { return 0; }

private:
    ResonanceScene m_scene;
    std::vector<const float *> m_samples;  // of each input, null if not connected
};

}  // namespace lab

#endif  // lab_resonance_audio_node_h
