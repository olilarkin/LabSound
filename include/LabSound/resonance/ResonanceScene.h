// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2026, The LabSound Authors. All rights reserved.

#ifndef lab_resonance_scene_h
#define lab_resonance_scene_h

#include "LabSound/core/FloatPoint3D.h"

#include <memory>

namespace lab
{

// The renderer of ResonanceAudioNode, without the node: sources around a
// listener, and a room. It needs nothing else of LabSound, for programs that
// render in another audio graph, such as an AudioWorklet of a web page.
//
// Distances are in metres. The axes are those of Web Audio: x to the right, y up
// and -z forward.
//
// The setters can be called from any thread, and take effect together at the
// next render() that finds none of them running. render() takes no blocking lock
// and does not allocate. An invalid source index throws std::out_of_range;
// arguments that are not finite throw std::invalid_argument.
class ResonanceScene
{
public:
    // Frames that render() takes and gives
    static constexpr int BlockSize = 128;

    // Ambisonic order of the binaural rendering: first, second, third.
    enum class Quality { Low, Medium, High };

    // Filters of the binaural rendering. Ambient and Reverberant have a room of
    // their own, on top of the one of setRoom(), and take several times the CPU.
    enum class Profile
    {
        Sadie,        // HRTFs of the SADIE database, Resonance Audio's own
        Direct,       // HRTFs of the Open Binaural Renderer
        Ambient,      // its responses of a room with moderate reflections
        Reverberant,  // and of a more reverberant one
    };

    enum class Rolloff { Logarithmic, Linear, None };

    enum class Material
    {
        Transparent,
        AcousticCeilingTiles,
        BrickBare,
        BrickPainted,
        ConcreteBlockCoarse,
        ConcreteBlockPainted,
        CurtainHeavy,
        FiberGlassInsulation,
        GlassThin,
        GlassThick,
        Grass,
        LinoleumOnConcrete,
        Marble,
        Metal,
        ParquetOnConcrete,
        PlasterRough,
        PlasterSmooth,
        PlywoodPanel,
        PolishedConcreteOrTile,
        Sheetrock,
        WaterOrIceSurface,
        WoodCeiling,
        WoodPanel,
        Uniform,
    };

    struct Room
    {
        FloatPoint3D position {0, 0, 0};    // of its centre
        FloatPoint3D dimensions {0, 0, 0};  // width, height, depth; 0 in any for no room
        Material left = Material::Transparent;
        Material right = Material::Transparent;
        Material down = Material::Transparent;
        Material up = Material::Transparent;
        Material front = Material::Transparent;
        Material back = Material::Transparent;
        float reflectionGain = 1.f;
        float reverbGain = 1.f;
        float reverbTime = 1.f;        // scales the decay time of the materials
        float reverbBrightness = 0.f;  // above 0, high frequencies decay more slowly
    };

    // All sources are allocated here, up to maxSources of them.
    //
    // Resonance Audio can be built without the filters of the profiles Ambient
    // and Reverberant. Set them first in that case, with its function
    // SetBinauralProfileFilters().
    ResonanceScene(double sampleRate, int maxSources = 32, Quality quality = Quality::High,
                   Profile profile = Profile::Ambient);
    ~ResonanceScene();
    ResonanceScene(const ResonanceScene &) = delete;
    ResonanceScene & operator=(const ResonanceScene &) = delete;

    int maxSources() const;

    // Returns the index of a source with default settings, or -1 if all are in use.
    int createSource();
    // Makes the index available again. Render no input for it.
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

    // Seconds for which the output can go on after the input ends
    double tailTime() const;

    // Renders BlockSize frames. inputs has maxSources() pointers to mono samples;
    // null for a source with no input. Returns false, and leaves the output
    // alone, if there is nothing to hear. For one thread at a time.
    bool render(const float * const * inputs, float * left, float * right);

private:
    struct Engine;
    std::unique_ptr<Engine> m_engine;
};

}  // namespace lab

#endif  // lab_resonance_scene_h
