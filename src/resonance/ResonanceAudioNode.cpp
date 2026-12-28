// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2026, The LabSound Authors. All rights reserved.

#include "LabSound/resonance/ResonanceAudioNode.h"

#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"

#include "api/resonance_audio_api.h"
#include "platforms/common/room_effects_utils.h"
#include "platforms/common/room_properties.h"

#include <algorithm>
#include <atomic>
#include <cmath>
#include <initializer_list>
#include <iterator>
#include <mutex>
#include <stdexcept>
#include <vector>

namespace lab
{

namespace
{
    struct Quaternion
    {
        float x = 0, y = 0, z = 0, w = 1;
    };

    void checkFinite(std::initializer_list<float> values)
    {
        for (float v : values)
            if (!std::isfinite(v))
                throw std::invalid_argument("ResonanceAudioNode: the value is not finite");
    }

    void checkFinite(const FloatPoint3D & p) { checkFinite({p.x, p.y, p.z}); }

    // The rotation that takes -z to forward, and y as close to up as it can.
    bool orientation(const FloatPoint3D & forward, const FloatPoint3D & up, Quaternion & q)
    {
        const double fl = std::sqrt(double(forward.x) * forward.x + double(forward.y) * forward.y + double(forward.z) * forward.z);
        const double ul = std::sqrt(double(up.x) * up.x + double(up.y) * up.y + double(up.z) * up.z);
        if (!(fl > 0) || !(ul > 0))
            return false;

        const double f[3] = {forward.x / fl, forward.y / fl, forward.z / fl};
        const double v[3] = {up.x / ul, up.y / ul, up.z / ul};
        double r[3] = {f[1] * v[2] - f[2] * v[1], f[2] * v[0] - f[0] * v[2], f[0] * v[1] - f[1] * v[0]};
        const double rl = std::sqrt(r[0] * r[0] + r[1] * r[1] + r[2] * r[2]);
        if (rl < 1e-6)
            return false;
        for (double & c : r)
            c /= rl;
        const double u[3] = {r[1] * f[2] - r[2] * f[1], r[2] * f[0] - r[0] * f[2], r[0] * f[1] - r[1] * f[0]};

        // The columns of the matrix are right, up and backward.
        const double m[3][3] = {{r[0], u[0], -f[0]}, {r[1], u[1], -f[1]}, {r[2], u[2], -f[2]}};
        const double squares[4] = {1 + m[0][0] - m[1][1] - m[2][2], 1 - m[0][0] + m[1][1] - m[2][2],
                                   1 - m[0][0] - m[1][1] + m[2][2], 1 + m[0][0] + m[1][1] + m[2][2]};
        const int largest = static_cast<int>(std::max_element(squares, squares + 4) - squares);
        const double s = 0.5 / std::sqrt(squares[largest]);
        double c[4];
        c[largest] = squares[largest] * s;
        if (largest == 3)
        {
            c[0] = (m[2][1] - m[1][2]) * s;
            c[1] = (m[0][2] - m[2][0]) * s;
            c[2] = (m[1][0] - m[0][1]) * s;
        }
        else
        {
            const int i = largest, j = (i + 1) % 3, k = (i + 2) % 3;
            c[j] = (m[j][i] + m[i][j]) * s;
            c[k] = (m[k][i] + m[i][k]) * s;
            c[3] = (m[k][j] - m[j][k]) * s;
        }
        q = {float(c[0]), float(c[1]), float(c[2]), float(c[3])};
        return true;
    }
}  // namespace

struct ResonanceAudioNode::Engine
{
    // What changed since the last quantum
    enum : unsigned
    {
        Position = 1 << 0,
        Orientation = 1 << 1,
        Gain = 1 << 2,
        Distance = 1 << 3,
        Directivity = 1 << 4,
        Width = 1 << 5,
        Occlusion = 1 << 6,
        NearField = 1 << 7,
        RoomGain = 1 << 8,
        All = (1 << 9) - 1,
    };

    struct Source
    {
        FloatPoint3D position {0, 0, 0};
        Quaternion orientation;
        float gain = 1;
        Rolloff rolloff = Rolloff::Logarithmic;
        float minDistance = 1, maxDistance = 1000;
        float alpha = 0, sharpness = 1;
        float width = 0;
        float occlusion = 0;
        float nearField = 0;
        float roomGain = 1;
        unsigned changed = All;
        bool used = false;
    };

    std::unique_ptr<vraudio::ResonanceAudioApi> api;
    std::vector<vraudio::ResonanceAudioApi::SourceId> ids;
    double filterLength = 0;  // seconds
    std::atomic<double> tail {0};  // of the room

    // Guards what follows. The render thread only tries to lock it.
    std::mutex mutex;
    std::vector<Source> sources;
    FloatPoint3D listenerPosition {0, 0, 0};
    Quaternion listenerOrientation;
    bool listenerChanged = true;
    bool roomEnabled = false;
    vraudio::ReflectionProperties reflections;
    vraudio::ReverbProperties reverb;
    bool roomChanged = true;

    // With the mutex held
    Source & at(int source)
    {
        if (source < 0 || source >= static_cast<int>(sources.size()) || !sources[source].used)
            throw std::out_of_range("ResonanceAudioNode: no such source");
        return sources[source];
    }

    // With the mutex held. Queues the changes in the engine, which applies them
    // when it renders.
    void apply()
    {
        for (size_t i = 0; i < sources.size(); ++i)
        {
            Source & s = sources[i];
            if (!s.changed)
                continue;
            const auto id = ids[i];
            if (s.changed & Position)
                api->SetSourcePosition(id, s.position.x, s.position.y, s.position.z);
            if (s.changed & Orientation)
                api->SetSourceRotation(id, s.orientation.x, s.orientation.y, s.orientation.z, s.orientation.w);
            if (s.changed & Gain)
                api->SetSourceVolume(id, s.gain);
            if (s.changed & Distance)
            {
                const auto model = s.rolloff == Rolloff::Logarithmic ? vraudio::kLogarithmic
                    : s.rolloff == Rolloff::Linear                   ? vraudio::kLinear
                                                                     : vraudio::kNone;
                api->SetSourceDistanceModel(id, model, s.minDistance, s.maxDistance);
                // Without a model the engine keeps the last attenuation.
                if (s.rolloff == Rolloff::None)
                    api->SetSourceDistanceAttenuation(id, 1.f);
            }
            if (s.changed & Directivity)
                api->SetSoundObjectDirectivity(id, s.alpha, s.sharpness);
            if (s.changed & Width)
                api->SetSoundObjectSpread(id, s.width);
            if (s.changed & Occlusion)
                api->SetSoundObjectOcclusionIntensity(id, s.occlusion);
            if (s.changed & NearField)
                api->SetSoundObjectNearFieldEffectGain(id, s.nearField);
            if (s.changed & RoomGain)
                api->SetSourceRoomEffectsGain(id, s.roomGain);
            s.changed = 0;
        }
        if (listenerChanged)
        {
            api->SetHeadPosition(listenerPosition.x, listenerPosition.y, listenerPosition.z);
            api->SetHeadRotation(listenerOrientation.x, listenerOrientation.y, listenerOrientation.z, listenerOrientation.w);
            listenerChanged = false;
        }
        if (roomChanged)
        {
            api->EnableRoomEffects(roomEnabled);
            api->SetReflectionProperties(reflections);
            api->SetReverbProperties(reverb);
            roomChanged = false;
        }
    }
};

AudioNodeDescriptor * ResonanceAudioNode::desc()
{
    static AudioNodeDescriptor d {nullptr, nullptr, 2};
    return &d;
}

static vraudio::BinauralProfile binauralProfile(ResonanceAudioNode::Profile profile)
{
    switch (profile)
    {
        case ResonanceAudioNode::Profile::Sadie: return vraudio::kSadie;
        case ResonanceAudioNode::Profile::Direct: return vraudio::kObrDirect;
        case ResonanceAudioNode::Profile::Ambient: return vraudio::kObrAmbient;
        case ResonanceAudioNode::Profile::Reverberant: return vraudio::kObrReverberant;
    }
    throw std::invalid_argument("ResonanceAudioNode: no such profile");
}

ResonanceAudioNode::ResonanceAudioNode(AudioContext & ac, int maxSources, Quality quality, Profile profile)
    : AudioNode(ac, *desc())
    , m_engine(new Engine)
{
    if (maxSources < 1 || maxSources > 256)
        throw std::out_of_range("ResonanceAudioNode: maxSources must be in [1, 256]");
    if (!(ac.sampleRate() > 0))
        throw std::invalid_argument("ResonanceAudioNode: the context has no sample rate; set its destination first");

    Engine & e = *m_engine;
    const auto filters = binauralProfile(profile);
    e.api.reset(vraudio::CreateResonanceAudioApiWithProfile(2, ProcessingSizeInFrames,
        static_cast<int>(std::lround(ac.sampleRate())), filters));
    e.filterLength = vraudio::GetBinauralProfileLengthSeconds(filters);
    if (!e.api)
        throw std::runtime_error("ResonanceAudioNode: cannot create the renderer");

    const auto mode = quality == Quality::Low ? vraudio::kBinauralLowQuality
        : quality == Quality::Medium          ? vraudio::kBinauralMediumQuality
                                              : vraudio::kBinauralHighQuality;

    // Each source is a mono input: wider connections are mixed down.
    _self->m_channelCount = 1;
    _self->m_channelCountMode = ChannelCountMode::Explicit;
    _self->m_channelCountFixed = true;
    _self->m_channelCountModeFixed = true;
    _self->m_channelInterpretation = ChannelInterpretation::Speakers;

    e.sources.resize(maxSources);
    for (int i = 0; i < maxSources; ++i)
    {
        addInput(std::unique_ptr<AudioNodeInput>(new AudioNodeInput(this)));
        e.ids.push_back(e.api->CreateSoundObjectSource(mode));
    }

    // The engine builds its sources when it next renders. Do that here, not on
    // the audio thread, with and without a room so that both have run once.
    std::vector<float> silence(ProcessingSizeInFrames), left(silence), right(silence);
    const float * in = silence.data();
    float * out[] = {left.data(), right.data()};
    e.apply();
    for (bool room : {true, false})
    {
        e.api->EnableRoomEffects(room);
        for (int quantum = 0; quantum < 2; ++quantum)
        {
            for (auto id : e.ids)
                e.api->SetPlanarBuffer(id, &in, 1, ProcessingSizeInFrames);
            e.api->FillPlanarOutputBuffer(2, ProcessingSizeInFrames, out);
        }
    }

    initialize();
}

ResonanceAudioNode::~ResonanceAudioNode()
{
    uninitialize();
}

int ResonanceAudioNode::createSource()
{
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    auto & sources = m_engine->sources;
    for (size_t i = 0; i < sources.size(); ++i)
    {
        if (sources[i].used)
            continue;
        sources[i] = Engine::Source();
        sources[i].used = true;
        return static_cast<int>(i);
    }
    return -1;
}

void ResonanceAudioNode::destroySource(int source)
{
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    m_engine->at(source).used = false;
}

void ResonanceAudioNode::setListenerPosition(const FloatPoint3D & position)
{
    checkFinite(position);
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    m_engine->listenerPosition = position;
    m_engine->listenerChanged = true;
}

void ResonanceAudioNode::setListenerOrientation(const FloatPoint3D & forward, const FloatPoint3D & up)
{
    checkFinite(forward);
    checkFinite(up);
    Quaternion q;
    if (!orientation(forward, up, q))
        return;
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    m_engine->listenerOrientation = q;
    m_engine->listenerChanged = true;
}

void ResonanceAudioNode::setRoom(const Room & room)
{
    checkFinite(room.position);
    checkFinite(room.dimensions);
    checkFinite({room.reflectionGain, room.reverbGain, room.reverbTime, room.reverbBrightness});

    const bool enabled = room.dimensions.x > 0 && room.dimensions.y > 0 && room.dimensions.z > 0;
    vraudio::ReflectionProperties reflections;
    vraudio::ReverbProperties reverb;
    double tail = 0;
    if (enabled)
    {
        vraudio::RoomProperties p;
        const FloatPoint3D & c = room.position;
        const FloatPoint3D & d = room.dimensions;
        p.position[0] = c.x;
        p.position[1] = c.y;
        p.position[2] = c.z;
        p.dimensions[0] = d.x;
        p.dimensions[1] = d.y;
        p.dimensions[2] = d.z;
        const Material walls[] = {room.left, room.right, room.down, room.up, room.front, room.back};
        for (int i = 0; i < 6; ++i)
        {
            if (walls[i] < Material::Transparent || walls[i] > Material::Uniform)
                throw std::invalid_argument("ResonanceAudioNode: no such material");
            p.material_names[i] = static_cast<vraudio::MaterialName>(walls[i]);
        }
        p.reflection_scalar = std::max(0.f, room.reflectionGain);
        p.reverb_gain = std::max(0.f, room.reverbGain);
        p.reverb_time = std::max(0.f, room.reverbTime);
        p.reverb_brightness = room.reverbBrightness;
        reflections = vraudio::ComputeReflectionProperties(p);
        reverb = vraudio::ComputeReverbProperties(p);
        tail = *std::max_element(std::begin(reverb.rt60_values), std::end(reverb.rt60_values));
    }

    std::lock_guard<std::mutex> lock(m_engine->mutex);
    m_engine->roomEnabled = enabled;
    m_engine->reflections = reflections;
    m_engine->reverb = reverb;
    m_engine->roomChanged = true;
    m_engine->tail = tail;
}

void ResonanceAudioNode::setSourcePosition(int source, const FloatPoint3D & position)
{
    checkFinite(position);
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    auto & s = m_engine->at(source);
    s.position = position;
    s.changed |= Engine::Position;
}

void ResonanceAudioNode::setSourceOrientation(int source, const FloatPoint3D & forward, const FloatPoint3D & up)
{
    checkFinite(forward);
    checkFinite(up);
    Quaternion q;
    const bool valid = orientation(forward, up, q);
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    auto & s = m_engine->at(source);
    if (!valid)
        return;
    s.orientation = q;
    s.changed |= Engine::Orientation;
}

void ResonanceAudioNode::setSourceGain(int source, float gain)
{
    checkFinite({gain});
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    auto & s = m_engine->at(source);
    s.gain = std::max(0.f, gain);
    s.changed |= Engine::Gain;
}

void ResonanceAudioNode::setSourceDistanceModel(int source, Rolloff rolloff, float minDistance, float maxDistance)
{
    checkFinite({minDistance, maxDistance});
    if (minDistance < 0 || maxDistance <= minDistance)
        throw std::invalid_argument("ResonanceAudioNode: expected 0 <= minDistance < maxDistance");
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    auto & s = m_engine->at(source);
    s.rolloff = rolloff;
    s.minDistance = minDistance;
    s.maxDistance = maxDistance;
    s.changed |= Engine::Distance;
}

void ResonanceAudioNode::setSourceDirectivity(int source, float alpha, float sharpness)
{
    checkFinite({alpha, sharpness});
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    auto & s = m_engine->at(source);
    s.alpha = std::min(1.f, std::max(0.f, alpha));
    s.sharpness = std::max(1.f, sharpness);
    s.changed |= Engine::Directivity;
}

void ResonanceAudioNode::setSourceWidth(int source, float degrees)
{
    checkFinite({degrees});
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    auto & s = m_engine->at(source);
    s.width = std::min(360.f, std::max(0.f, degrees));
    s.changed |= Engine::Width;
}

void ResonanceAudioNode::setSourceOcclusion(int source, float intensity)
{
    checkFinite({intensity});
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    auto & s = m_engine->at(source);
    s.occlusion = std::max(0.f, intensity);
    s.changed |= Engine::Occlusion;
}

void ResonanceAudioNode::setSourceNearFieldGain(int source, float gain)
{
    checkFinite({gain});
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    auto & s = m_engine->at(source);
    s.nearField = std::min(9.f, std::max(0.f, gain));
    s.changed |= Engine::NearField;
}

void ResonanceAudioNode::setSourceRoomGain(int source, float gain)
{
    checkFinite({gain});
    std::lock_guard<std::mutex> lock(m_engine->mutex);
    auto & s = m_engine->at(source);
    s.roomGain = std::max(0.f, gain);
    s.changed |= Engine::RoomGain;
}

double ResonanceAudioNode::tailTime(ContextRenderLock &) const
{
    return m_engine->tail + m_engine->filterLength;
}

void ResonanceAudioNode::process(ContextRenderLock & r, int bufferSize)
{
    AudioBus * out = output(0)->bus(r);
    Engine & e = *m_engine;

    // The engine only renders whole quanta.
    if (!isInitialized() || bufferSize != ProcessingSizeInFrames || out->numberOfChannels() != 2)
    {
        out->zero();
        return;
    }

    if (e.mutex.try_lock())
    {
        std::lock_guard<std::mutex> lock(e.mutex, std::adopt_lock);
        e.apply();
    }

    for (size_t i = 0; i < e.ids.size(); ++i)
    {
        auto & in = _self->m_inputs[i];
        if (!in->isConnected())
            continue;
        AudioBus * bus = in->bus(r);
        if (!bus || bus->numberOfChannels() < 1)
            continue;
        const float * samples = bus->channel(0)->data();
        e.api->SetPlanarBuffer(e.ids[i], &samples, 1, ProcessingSizeInFrames);
    }

    float * channels[] = {out->channel(0)->mutableData(), out->channel(1)->mutableData()};
    if (e.api->FillPlanarOutputBuffer(2, ProcessingSizeInFrames, channels))
        out->clearSilentFlag();
    else
        out->zero();
}

}  // namespace lab
