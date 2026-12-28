// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2026, The LabSound Authors. All rights reserved.

#include "LabSound/LabSound.h"
#include "LabSound/resonance/ResonanceAudioNode.h"

#include <atomic>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <functional>
#include <new>
#include <thread>
#include <vector>

using namespace lab;

static thread_local bool s_counting = false;
static std::atomic<int> s_allocations {0};

static void * allocate(size_t size)
{
    if (s_counting)
        ++s_allocations;
    if (void * p = std::malloc(size ? size : 1))
        return p;
    throw std::bad_alloc();
}
void * operator new(size_t size) { return allocate(size); }
void * operator new[](size_t size) { return allocate(size); }
void operator delete(void * p) noexcept { if (s_counting && p) ++s_allocations; std::free(p); }
void operator delete[](void * p) noexcept { if (s_counting && p) ++s_allocations; std::free(p); }
void operator delete(void * p, size_t) noexcept { if (s_counting && p) ++s_allocations; std::free(p); }
void operator delete[](void * p, size_t) noexcept { if (s_counting && p) ++s_allocations; std::free(p); }

static int s_failures = 0;
#define CHECK(condition) \
    do { if (!(condition)) { ++s_failures; std::printf("%s:%d: failed: %s\n", __FILE__, __LINE__, #condition); } } while (0)

template <typename E>
static bool throws(const std::function<void()> & f)
{
    try { f(); } catch (const E &) { return true; }
    return false;
}

constexpr int Quantum = AudioNode::ProcessingSizeInFrames;

struct CountingNode : ResonanceAudioNode
{
    using ResonanceAudioNode::ResonanceAudioNode;
    void process(ContextRenderLock & r, int frames) override
    {
        s_counting = true;
        ResonanceAudioNode::process(r, frames);
        s_counting = false;
    }
};

struct Level
{
    double left = 0, right = 0;
    double balance() const { return 10 * std::log10((left + 1e-20) / (right + 1e-20)); }  // dB, left over right
    double total() const { return 10 * std::log10(left + right + 1e-20); }
};

struct Scene
{
    AudioContext ac {true};
    std::shared_ptr<AudioDestinationNode> destination;
    std::shared_ptr<CountingNode> node;
    AudioBus bus {2, Quantum};

    explicit Scene(float rate = 48000, int maxSources = 4)
    {
        AudioStreamConfig out {};
        out.desired_channels = 2;
        out.desired_samplerate = rate;
        destination = std::make_shared<AudioDestinationNode>(ac, std::make_shared<AudioDevice_Null>(AudioStreamConfig {}, out));
        ac.setDestinationNode(destination);
        bus.setSampleRate(rate);
        node = std::make_shared<CountingNode>(ac, maxSources);
        ac.connect(destination, node);
    }

    std::shared_ptr<AudioNode> noise()
    {
        auto source = std::make_shared<FunctionNode>(ac, 1);
        source->setFunction([seed = 1u](ContextRenderLock &, FunctionNode *, int, float * out, int frames) mutable {
            for (int i = 0; i < frames; ++i)
            {
                seed = seed * 1664525u + 1013904223u;
                out[i] = (seed / 4294967296.f - 0.5f) * 0.5f;
            }
        });
        source->start(0);
        return source;
    }

    Level render(int quanta, int skip = 100)
    {
        Level level;
        for (int q = -skip; q < quanta; ++q)
        {
            destination->offlineRender(&bus, Quantum);
            if (q < 0)
                continue;
            for (int i = 0; i < Quantum; ++i)
            {
                level.left += std::pow(bus.channel(0)->data()[i], 2);
                level.right += std::pow(bus.channel(1)->data()[i], 2);
            }
        }
        level.left /= quanta * Quantum;
        level.right /= quanta * Quantum;
        return level;
    }
};

static ResonanceAudioNode::Room woodenRoom()
{
    ResonanceAudioNode::Room room;
    room.dimensions = {8, 3, 6};
    room.left = room.right = room.up = room.down = room.front = room.back = ResonanceAudioNode::Material::PlywoodPanel;
    return room;
}

static void testDirections(float rate)
{
    Scene s(rate);
    auto & n = *s.node;
    const int source = n.createSource();
    s.ac.connect(s.node, s.noise(), source, 0);

    n.setSourcePosition(source, {-2, 0, 0});
    const Level left = s.render(300);
    n.setSourcePosition(source, {2, 0, 0});
    const Level right = s.render(300);
    n.setSourcePosition(source, {0, 0, -2});
    const Level front = s.render(300);
    std::printf("%g Hz: left %.1f dB, right %.1f dB, front %.1f dB\n", rate, left.balance(), right.balance(), front.balance());
    CHECK(left.balance() > 6);
    CHECK(right.balance() < -6);
    CHECK(std::abs(front.balance()) < 1);

    // Facing +x, a source at -z is on the left and one at +x in front.
    n.setListenerOrientation({3, 0, 0}, {0, 2, 0});
    CHECK(s.render(300).balance() > 6);
    n.setSourcePosition(source, {2, 0, 0});
    CHECK(std::abs(s.render(300).balance()) < 1);
    // Ignored: parallel
    n.setListenerOrientation({0, 1, 0}, {0, 1, 0});
    CHECK(std::abs(s.render(300).balance()) < 1);
    // Upside down, facing -z: +x is on the left. A half turn about z.
    n.setListenerOrientation({0, 0, -1}, {0, -1, 0});
    CHECK(s.render(300).balance() > 6);
    // Facing backwards, a half turn about y
    n.setListenerOrientation({0, 0, 1}, {0, 1, 0});
    CHECK(s.render(300).balance() > 6);
    // The listener moves past the source.
    n.setListenerOrientation({0, 0, -1}, {0, 1, 0});
    n.setListenerPosition({4, 0, 0});
    CHECK(s.render(300).balance() > 6);
}

static void testSourceSettings()
{
    Scene s;
    auto & n = *s.node;
    const int source = n.createSource();
    s.ac.connect(s.node, s.noise(), source, 0);
    n.setSourcePosition(source, {0, 0, -2});
    const double near = s.render(300).total();

    n.setSourcePosition(source, {0, 0, -8});
    CHECK(s.render(300).total() < near - 9);
    n.setSourceDistanceModel(source, ResonanceAudioNode::Rolloff::None, 1, 100);
    const double unattenuated = s.render(300).total();
    CHECK(unattenuated > near + 3);

    n.setSourceGain(source, 0.5f);
    CHECK(std::abs(s.render(300).total() - unattenuated + 6.02) < 0.2);
    n.setSourceGain(source, 1);

    n.setSourceOcclusion(source, 3);
    CHECK(s.render(300).total() < unattenuated - 6);
    n.setSourceOcclusion(source, 0);

    // A cardioid that faces away, then the listener
    n.setSourceDirectivity(source, 0.5f, 1);
    CHECK(s.render(300).total() < unattenuated - 20);
    n.setSourceOrientation(source, {0, 0, 1}, {0, 1, 0});
    CHECK(std::abs(s.render(300).total() - unattenuated) < 0.5);

    // The settings do not outlive the source.
    n.destroySource(source);
    CHECK(n.createSource() == source);
    n.setSourcePosition(source, {0, 0, -2});
    CHECK(std::abs(s.render(300).total() - near) < 0.2);
}

static void testRoom()
{
    Scene s;
    auto & n = *s.node;
    const int source = n.createSource();
    auto noise = s.noise();
    n.setRoom(woodenRoom());
    n.setSourcePosition(source, {-2, 0, -1});
    s.ac.connect(s.node, noise, source, 0);
    const double playing = s.render(400).total();

    // The reverb goes on after the source is disconnected. RT60 is about 1 s.
    s.ac.disconnect(s.node, noise, source, 0);
    const double early = s.render(38, 38).total();
    const double late = s.render(38, 150).total();
    std::printf("room: %.1f dB playing, %.1f dB after 0.1 s, %.1f dB after 0.6 s\n", playing, early, late);
    CHECK(early < playing - 6 && early > playing - 40);
    CHECK(late < early - 15 && late > early - 45);

    // Without a room there is no tail.
    n.setRoom({});
    s.ac.connect(s.node, noise, source, 0);
    s.render(300);
    s.ac.disconnect(s.node, noise, source, 0);
    CHECK(s.render(20, 20).total() < -150);
}

static void testInputs()
{
    Scene s(48000, 3);
    auto & n = *s.node;
    CHECK(n.numberOfInputs() == 3);
    const int a = n.createSource(), b = n.createSource(), c = n.createSource();
    CHECK(a == 0 && b == 1 && c == 2);
    CHECK(n.createSource() == -1);
    n.destroySource(b);
    CHECK(throws<std::out_of_range>([&] { n.setSourceGain(b, 1); }));
    CHECK(throws<std::out_of_range>([&] { n.setSourceGain(-1, 1); }));
    CHECK(throws<std::out_of_range>([&] { n.setSourceGain(3, 1); }));
    CHECK(throws<std::invalid_argument>([&] { n.setSourcePosition(a, {NAN, 0, 0}); }));
    CHECK(throws<std::invalid_argument>([&] { n.setSourceDistanceModel(a, ResonanceAudioNode::Rolloff::Linear, 2, 1); }));
    CHECK(throws<std::out_of_range>([&] { ResonanceAudioNode(s.ac, 0); }));
    CHECK(n.createSource() == b);

    // Two sources at once, one on each side
    n.setSourcePosition(a, {-2, 0, 0});
    n.setSourcePosition(c, {2, 0, 0});
    s.ac.connect(s.node, s.noise(), a, 0);
    const Level one = s.render(300);
    s.ac.connect(s.node, s.noise(), c, 0);
    const Level both = s.render(300);
    CHECK(one.balance() > 6);
    CHECK(std::abs(both.balance()) < 1);

    // Silence with nothing connected
    Scene empty;
    CHECK(empty.render(50).total() < -150);
}

static void testRealtime()
{
    // Setters on another thread, and no allocation in process().
    Scene s(48000, 16);
    auto & n = *s.node;
    for (int i = 0; i < 16; ++i)
        s.ac.connect(s.node, s.noise(), n.createSource(), 0);
    n.setRoom(woodenRoom());
    s.render(50, 0);
    s_allocations = 0;

    std::atomic<bool> done {false};
    std::thread ui([&] {
        for (int t = 0; !done; ++t)
        {
            for (int i = 0; i < 16; ++i)
            {
                n.setSourcePosition(i, {2 * std::cos(t * 0.01f + i), 0, 2 * std::sin(t * 0.01f + i)});
                n.setSourceWidth(i, float(t % 90));
                n.setSourceOcclusion(i, float(t % 3));
            }
            n.setListenerPosition({std::sin(t * 0.01f), 0, 0});
            auto room = woodenRoom();
            room.dimensions.x = 5.f + t % 5;
            if (t % 20 == 0)
                n.setRoom(room);
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    });
    bool finite = true;
    double peak = 0;
    for (int q = 0; q < 4000; ++q)
    {
        s.destination->offlineRender(&s.bus, Quantum);
        for (int i = 0; i < Quantum; ++i)
        {
            const float v = s.bus.channel(0)->data()[i];
            finite = finite && std::isfinite(v);
            peak = std::max(peak, double(std::abs(v)));
        }
    }
    done = true;
    ui.join();
    std::printf("16 moving sources: peak %.2f, %d allocations in process()\n", peak, s_allocations.load());
    CHECK(finite);
    CHECK(peak > 0.05 && peak < 16);
    CHECK(s_allocations == 0);
}

int main()
{
    log_set_level(LOGLEVEL_WARN);
    testDirections(48000);
    testDirections(44100);
    testSourceSettings();
    testRoom();
    testInputs();
    testRealtime();
    std::printf(s_failures ? "%d checks failed\n" : "All checks passed\n", s_failures);
    return s_failures ? 1 : 0;
}
