
// License: BSD 2 Clause
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

/// @TODO allow for reversed playback

#include <cfloat>
#include "LabSound/core/SampledAudioNode.h"

#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/core/AudioSetting.h"
#include "LabSound/extended/AudioContextLock.h"
#include "LabSound/extended/Registry.h"
#include "LabSound/extended/VectorMath.h"

#include "internal/Assertions.h"

#include "concurrentqueue/concurrentqueue.h"

#include <array>
#include <cmath>
#include <cstdint>
#include <stdexcept>
#include <atomic>
using namespace lab;

namespace lab {

    /*
    * outputs silence when no source bus is playing
    * overall playing state governed by audioscheduledsourcenode
    * onended is dispatched both when the node is stopped, and when the end of a buffer is reached
    * start/stop(when)
     */

    // One playing (or pending) instance of a buffer.
    struct SampledAudioNode::Scheduled
    {
        double when = 0;               // start time on the context's timeline, seconds
        double offsetSeconds = 0;      // where in the buffer to start
        double durationSeconds = -1;   // length of the grain; negative: to the end of the buffer
        int loopCount = 0;             // -1 means forever, 0 means play once, 1 means repeat once.
                                       // -2 is a sentinel value meaning clear the schedule, -3 one meaning set the bus
        std::shared_ptr<AudioBus> sourceBus;  // the buffer this voice plays; it keeps it for as long as it plays

        // rendering state (audio thread)
        bool bound = false;            // grain_start, grain_end and position have been set from sourceBus
        bool finished = false;
        int32_t grain_start = 0;       // in source frames
        int32_t grain_end = 0;
        double position = 0;           // read position in source frames; fractional when resampling
        double nextFrame = 0;          // the context frame (fractional for a start between two frames) that
                                       // `position` belongs to: where the voice is on the context's clock
        bool looping = false;          // for the quantum being rendered: wrap at the loop region
        double loop_start = 0;         // the loop region, in source frames
        double loop_end = 0;
        double remaining = -1;         // source frames still to play; negative: no limit
    };

    struct SampledAudioNode::Internals
    {
        explicit Internals(AudioContext& ac_)
        : greatest_cursor(-1)
        , ac(ac_.audioContextInterface())
        {
        }
        ~Internals() = default;
        moodycamel::ConcurrentQueue<Scheduled> incoming;
        std::vector<Scheduled> scheduled;
        int32_t greatest_cursor = -1;
        std::weak_ptr<AudioContext::AudioContextInterface> ac;
        bool bus_setting_updated = false;

        // set by the audio thread while voices exist, so that a restart after
        // stop() can tell that there are stale ones to discard
        std::atomic<bool> stopped_with_voices{false};

        // the loop attributes of the specification, in seconds
        std::atomic<bool> loop{false};
        std::atomic<double> loopStart{0};
        std::atomic<double> loopEnd{0};
    };

    static AudioParamDescriptor s_saParams[] = {
        {"playbackRate", "RATE",  1.0, -FLT_MAX, FLT_MAX},
        {"detune",       "DTUNE", 0.0, -FLT_MAX, FLT_MAX},
        {"dopplerRate",  "DPLR",  1.0, 0.0, 1200.}, nullptr};
    static AudioSettingDescriptor s_saSettings[] = {
        {"sourceBus", "SBUS", SettingType::Bus}, nullptr};
    
    AudioNodeDescriptor * SampledAudioNode::desc()
    {
        static AudioNodeDescriptor d = {s_saParams, s_saSettings, 2};
        return &d;
    }

    SampledAudioNode::SampledAudioNode(AudioContext& ac)
    : AudioScheduledSourceNode(ac, *desc())
    , _internals(new Internals(ac))
    {
        m_sourceBus = setting("sourceBus");
        m_playbackRate = param("playbackRate");
        m_detune = param("detune");
        m_dopplerRate = param("dopplerRate");

        // the rate parameters of a buffer source are k-rate, and that cannot be changed
        m_playbackRate->fixAutomationRate(AutomationRate::K_RATE);
        m_detune->fixAutomationRate(AutomationRate::K_RATE);
        m_dopplerRate->fixAutomationRate(AutomationRate::K_RATE);

        m_sourceBus->setValueChanged([this]() {
            this->_internals->bus_setting_updated = true;
        });

        initialize();
    }

    SampledAudioNode::~SampledAudioNode()
    {
        clearSchedules();
        delete _internals;

        if (isInitialized()) 
            uninitialize();
    }

    void SampledAudioNode::clearSchedules()
    {
        Scheduled s;
        while (_internals->incoming.try_dequeue(s)) {}
        Scheduled clear;
        clear.loopCount = -2;
        _internals->incoming.enqueue(clear);
    }

    void SampledAudioNode::setBus(std::shared_ptr<AudioBus> sourceBus)
    {
        // loop count of -3 means set the bus.
        Scheduled set;
        set.loopCount = -3;
        set.sourceBus = sourceBus;
        _internals->incoming.enqueue(set);
        initialize();

        // set the pending pointer, so that a synchronous call to getBus will reflect
        // the value last scheduled. This eliminates a confusing sitatuion where getBus
        // will not be useful until the scheduling queue is serviced
        m_pendingSourceBus = sourceBus;
    }
    
    void SampledAudioNode::setBus(ContextRenderLock&, std::shared_ptr<AudioBus> sourceBus) {
        setBus(sourceBus);
    }

    bool SampledAudioNode::loop() const { return _internals->loop; }
    void SampledAudioNode::setLoop(bool loop) { _internals->loop = loop; }
    double SampledAudioNode::loopStart() const { return _internals->loopStart; }
    void SampledAudioNode::setLoopStart(double seconds) { _internals->loopStart = seconds; }
    double SampledAudioNode::loopEnd() const { return _internals->loopEnd; }
    void SampledAudioNode::setLoopEnd(double seconds) { _internals->loopEnd = seconds; }

    // All the start() and schedule() overloads end up here.
    void SampledAudioNode::enqueueVoice(double when, bool whenIsRelative, double grainOffset, double grainDuration, int loopCount)
    {
        // RangeError in the specification. (A negative duration is how the
        // overloads without one say "to the end of the buffer"; they pass -1.)
        if (!(when >= 0))
            throw std::out_of_range("SampledAudioNode: the start time must not be negative");
        if (!(grainOffset >= 0))
            throw std::out_of_range("SampledAudioNode: the offset must not be negative");

        {
            auto ac = _internals->ac.lock();
            const double now = ac ? ac->currentTime() : 0.0;
            if (whenIsRelative)
                when += now;       // relative to the moment of the call
            else if (when < now)
                when = now;        // a time that has gone by means now
        }

        // this node may be started any number of times; each start adds a voice
        _sourceStarted = true;

        if (!isPlayingOrScheduled())
        {
            // The node was stopped (or has never run). Whatever was still queued or
            // playing when it stopped must not come back with this start.
            if (_internals->stopped_with_voices.exchange(false))
            {
                Scheduled clear;
                clear.loopCount = -2;
                _internals->incoming.enqueue(clear);
            }
            _self->_scheduler.start(0.);
        }

        // The voice plays the buffer that is current now, even if another one is
        // set while it plays. If there is none yet, it takes the first one set.
        std::shared_ptr<AudioBus> bus = m_pendingSourceBus;
        if (!bus && _internals->bus_setting_updated)
            bus = m_sourceBus->valueBus();

        Scheduled s;
        s.when = when;
        s.offsetSeconds = grainOffset;
        s.durationSeconds = grainDuration;
        s.loopCount = loopCount;
        s.sourceBus = bus;
        _internals->incoming.enqueue(s);

        initialize();
    }

    void SampledAudioNode::start(double when)
    {
        enqueueVoice(when, false, 0, -1, 0);
    }

    void SampledAudioNode::start(double when, int loopCount)
    {
        enqueueVoice(when, false, 0, -1, loopCount);
    }

    void SampledAudioNode::start(double when, double grainOffset, int loopCount)
    {
        enqueueVoice(when, false, grainOffset, -1, loopCount);
    }

    void SampledAudioNode::start(double when, double grainOffset, double grainDuration, int loopCount)
    {
        if (!(grainDuration >= 0))
            throw std::out_of_range("SampledAudioNode: the duration must not be negative");
        enqueueVoice(when, false, grainOffset, grainDuration, loopCount);
    }

    void SampledAudioNode::schedule(double when)
    {
        enqueueVoice(when, true, 0, -1, 0);
    }

    void SampledAudioNode::schedule(double when, int loopCount)
    {
        enqueueVoice(when, true, 0, -1, loopCount);
    }

    void SampledAudioNode::schedule(double when, double grainOffset, int loopCount)
    {
        enqueueVoice(when, true, grainOffset, -1, loopCount);
    }

    void SampledAudioNode::schedule(double when, double grainOffset, double grainDuration, int loopCount)
    {
        if (!(grainDuration >= 0))
            throw std::out_of_range("SampledAudioNode: the duration must not be negative");
        enqueueVoice(when, true, grainOffset, grainDuration, loopCount);
    }

    // Move a voice's read position by `delta` source frames (negative when playing
    // backwards), looping or finishing as it leaves the buffer.
    void SampledAudioNode::advanceVoice(Scheduled & s, double delta)
    {
        if (s.finished || delta == 0)
            return;

        if (s.remaining >= 0)
        {
            s.remaining -= std::fabs(delta);
            if (s.remaining <= 0)
            {
                s.remaining = 0;
                s.finished = true;
                return;
            }
        }

        s.position += delta;

        const double length = s.loop_end - s.loop_start;
        const bool forward = delta > 0;

        if (s.looping && length > 0)
        {
            // Past the end of the loop region going forwards, or before its start
            // going backwards: go round, keeping the fraction so that the wrap is
            // seamless. (Arithmetic, not a loop: the step may be many buffers long
            // when the voice has not been rendered for a while.)
            const double excess = forward ? s.position - s.loop_end : s.loop_start - s.position;
            const bool outside = forward ? excess >= 0 : excess > 0;
            if (outside)
            {
                const double turns = std::floor(excess / length) + 1;
                if (s.loopCount > 0)
                {
                    if (turns > s.loopCount)
                    {
                        s.finished = true;  // its last repeat ended on the way
                        return;
                    }
                    s.loopCount -= static_cast<int>(turns);
                    s.looping = s.loopCount != 0;
                }
                s.position += forward ? -turns * length : turns * length;
            }
            return;
        }

        if (s.position >= s.grain_end || s.position < s.grain_start)
            s.finished = true;
    }

    // Mix frames [begin, end) of the quantum from one voice into dstBus, reading the
    // source at `rate` source frames per output frame, with linear interpolation.
    // rate may be fractional, zero (the voice holds its position) or negative (it
    // plays backwards).
    void SampledAudioNode::renderVoice(Scheduled & s, AudioBus * dstBus, int begin, int end, double rate)
    {
        const AudioBus & src = *s.sourceBus;
        const int srcChannelCount = src.numberOfChannels();
        const int dstChannelCount = dstBus->numberOfChannels();

        // Nothing to play. (This is also what keeps an empty grain with an
        // infinite loop count from spinning for ever.)
        if (s.grain_end - s.grain_start <= 0 || !srcChannelCount || !dstChannelCount)
        {
            s.finished = true;
            return;
        }

        if (!std::isfinite(rate))
            rate = 0;

        // Which source channel feeds each destination channel: mono goes to left
        // and right, anything else channel for channel.
        int pairs = 0;
        std::array<const float *, 32> sources;
        std::array<float *, 32> destinations;
        if (srcChannelCount == 1)
        {
            const int n = std::min(dstChannelCount, 2);
            for (int c = 0; c < n; ++c)
            {
                sources[pairs] = src.channel(0)->data();
                destinations[pairs++] = dstBus->channel(c)->mutableData();
            }
        }
        else
        {
            const int n = std::min(std::min(srcChannelCount, dstChannelCount), 32);
            for (int c = 0; c < n; ++c)
            {
                sources[pairs] = src.channel(c)->data();
                destinations[pairs++] = dstBus->channel(c)->mutableData();
            }
        }

        int i = begin;
        while (i < end && !s.finished)
        {
            const double floorPosition = std::floor(s.position);
            int64_t index = static_cast<int64_t>(floorPosition);
            if (index < s.grain_start) index = s.grain_start;
            if (index > s.grain_end - 1) index = s.grain_end - 1;
            const float fraction = static_cast<float>(s.position - floorPosition);

            // where reading forwards from here stops: the end of the loop region
            // if the voice is going to wrap there, the end of the grain otherwise
            const bool wraps = s.looping && s.loop_end > s.loop_start && index < s.loop_end;
            const int64_t bound = wraps ? std::min<int64_t>(static_cast<int64_t>(std::ceil(s.loop_end)), s.grain_end) : s.grain_end;

            int produced = 1;

            if (rate == 1.0 && fraction == 0.f)
            {
                // unity rate on a whole frame: copy a run of frames
                int64_t run = std::min<int64_t>(end - i, bound - index);
                if (s.remaining >= 0)
                    run = std::min<int64_t>(run, static_cast<int64_t>(std::ceil(s.remaining)));
                produced = static_cast<int>(std::max<int64_t>(1, run));
                for (int c = 0; c < pairs; ++c)
                {
                    VectorMath::vadd(sources[c] + index, 1, destinations[c] + i, 1, destinations[c] + i, 1, produced);
                }
            }
            else
            {
                // The frame to interpolate towards: past the end that is the start
                // of the loop region if the voice is going to wrap, and otherwise
                // the last frame again.
                int64_t next = index + 1;
                if (next >= bound)
                    next = wraps ? static_cast<int64_t>(s.loop_start) : index;

                for (int c = 0; c < pairs; ++c)
                {
                    const float a = sources[c][index];
                    const float b = sources[c][next];
                    destinations[c][i] += a + fraction * (b - a);
                }
            }

            i += produced;
            advanceVoice(s, rate * produced);
        }

        dstBus->clearSilentFlag();
    }

    void SampledAudioNode::process(ContextRenderLock& r, int framesToProcess)
    {
        auto ac = r.context();
        if (!ac)
            return;
        bool diagnosing_silence = ac->diagnosing().get() == this;

        if (_internals->bus_setting_updated) {
            _internals->bus_setting_updated = false;
            setBus(r, m_sourceBus->valueBus());
        }
        _internals->greatest_cursor = -1;

        AudioBus* dstBus = output(0)->bus(r);
        std::shared_ptr<AudioBus> srcBus = m_retainedSourceBus;

        // move requested starts to the internal schedule
        {
            Scheduled s;
            while (_internals->incoming.try_dequeue(s))
            {
                if (s.loopCount == -3)
                {
                    m_retainedSourceBus = s.sourceBus;
                    m_sourceBus->setBus(s.sourceBus.get());
                    srcBus = s.sourceBus;
                    _internals->bus_setting_updated = false; // setting bus causes this -3 state to occur so clear it immediately
                    if (diagnosing_silence)
                        ac->diagnosed_silence("SampledAudioNode::bus has been set");
                }
                else if (s.loopCount == -2)
                {
                    _internals->scheduled.clear();
                    if (diagnosing_silence)
                        ac->diagnosed_silence("SampledAudioNode::clearing schedule");
                }
                else
                {
                    _internals->scheduled.push_back(s);
                    if (diagnosing_silence)
                        ac->diagnosed_silence("SampledAudioNode::push_back schedule");
                }
            }
        }

        // zero out the buffer for summing, or for silence
        dstBus->zero();

        // silence the outputs if there's nothing to play.
        if (_internals->scheduled.empty()) {
            // A source that is not playing outputs a single channel of silence. Left
            // at the channel count of the last buffer it would keep a "max" input
            // downstream up-mixed for a buffer that is no longer there.
            if (dstBus->numberOfChannels() != 1)
            {
                output(0)->setNumberOfChannels(r, 1);
                output(0)->bus(r)->zero();
            }
            if (diagnosing_silence)
                ac->diagnosed_silence("SampledAudioNode::process no schedule_count");
            return;
        }

        const double sampleRate = r.context()->sampleRate();
        const int64_t quantumStartFrame = static_cast<int64_t>(r.context()->currentSampleFrame());

        // Give each new voice its grain. A voice that was started before any buffer
        // was set takes the current one, and waits if there is none yet.
        int channelCount = 0;
        for (Scheduled & s : _internals->scheduled)
        {
            if (!s.bound)
            {
                const bool waitedForBuffer = !s.sourceBus;
                if (!s.sourceBus)
                    s.sourceBus = srcBus;
                if (!s.sourceBus)
                    continue;

                // a buffer without a sample rate is taken to be at the context's rate
                const double busRate = s.sourceBus->sampleRate() > 0 ? s.sourceBus->sampleRate() : sampleRate;
                const double length = s.sourceBus->length();

                // an offset or a duration that runs past the end is clamped to it
                double start = std::max(0.0, std::min(length, s.offsetSeconds * busRate));

                if (s.loopCount == 0)
                {
                    // A voice without a loop count behaves as an AudioBufferSourceNode
                    // does: it plays the buffer from the offset, looping if and where
                    // the node's loop attributes say, and its duration is how much of
                    // the buffer it plays in all, loops included.
                    s.grain_start = 0;
                    s.grain_end = s.sourceBus->length();
                    s.remaining = s.durationSeconds >= 0 ? s.durationSeconds * busRate : -1;
                    s.position = start;
                    if (s.remaining == 0 || (s.position >= s.grain_end && !_internals->loop))
                        s.finished = true;  // nothing to play
                }
                else
                {
                    // A voice with a loop count repeats a grain: [offset, offset +
                    // duration) if a duration was given. Without one the offset is
                    // only where playback begins, and the repeats cover the buffer.
                    double grainEnd = length;
                    if (s.durationSeconds >= 0)
                        grainEnd = std::min(length, std::floor(start) + s.durationSeconds * busRate);

                    s.grain_start = s.durationSeconds >= 0 ? static_cast<int32_t>(std::floor(start)) : 0;
                    s.grain_end = static_cast<int32_t>(std::ceil(grainEnd));
                    if (s.grain_end > s.sourceBus->length())
                        s.grain_end = s.sourceBus->length();
                    s.position = start;
                }

                // The voice's place on the context's clock: its start time, which
                // may lie between two frames, or now if it had to wait for a buffer.
                s.nextFrame = s.when * sampleRate;
                if (waitedForBuffer && s.nextFrame < quantumStartFrame)
                    s.nextFrame = static_cast<double>(quantumStartFrame);
                s.bound = true;
            }

            channelCount = std::max(channelCount, static_cast<int>(s.sourceBus->numberOfChannels()));
        }

        // the output has as many channels as the widest buffer being played
        if (channelCount > 0 && dstBus->numberOfChannels() != channelCount)
        {
            output(0)->setNumberOfChannels(r, channelCount);
            dstBus = output(0)->bus(r);
            dstBus->zero();
        }

        // The frames of this quantum in which the node itself is playing; this
        // is what makes stop() take effect on the exact frame.
        const int renderBegin = _self->_scheduler._renderOffset;
        const int renderEnd = std::min(framesToProcess, _self->_scheduler._renderOffset + _self->_scheduler._renderLength);

        const double pitchRate = totalPitchRate(r);

        for (Scheduled & s : _internals->scheduled)
        {
            if (!s.bound || s.finished)
                continue;

            // The first frame the voice can be rendered at: the first one at or
            // after the point it has reached on the context's clock, inside the
            // part of the quantum the node is playing in.
            const int64_t dueFrame = static_cast<int64_t>(std::ceil(s.nextFrame - 1e-6));
            if (dueFrame >= quantumStartFrame + renderEnd)
                continue;  // not yet

            const int begin = std::max(renderBegin, static_cast<int>(std::max<int64_t>(0, dueFrame - quantumStartFrame)));
            if (begin >= renderEnd)
                continue;

            const double busRate = s.sourceBus->sampleRate() > 0 ? s.sourceBus->sampleRate() : sampleRate;
            const double rate = pitchRate * busRate / sampleRate;

            // the loop region for this quantum
            s.looping = s.loopCount != 0;
            s.loop_start = s.grain_start;
            s.loop_end = s.grain_end;
            if (s.loopCount == 0 && _internals->loop)
            {
                // The node's loop attributes, which may change while it plays.
                // loopStart and loopEnd select part of the buffer only if they
                // are a valid range; otherwise the loop is the whole buffer.
                s.looping = true;
                const double loopStart = _internals->loopStart * busRate;
                const double loopEnd = std::min(_internals->loopEnd * busRate, static_cast<double>(s.grain_end));
                if (loopStart >= 0 && loopEnd > 0 && loopStart < loopEnd)
                {
                    s.loop_start = loopStart;
                    s.loop_end = loopEnd;
                }
            }

            // The clock has moved on since the voice was last rendered, or since
            // its start time: by the fraction of a frame of a start between two
            // frames, or by the time the node spent disconnected or stopped at the
            // start of this quantum. A source keeps playing whether or not anyone
            // is listening, so the voice moves on by as much.
            const double gap = static_cast<double>(quantumStartFrame + begin) - s.nextFrame;
            if (gap > 1e-6)
                advanceVoice(s, gap * rate);

            if (!s.finished)
                renderVoice(s, dstBus, begin, renderEnd, rate);
            s.nextFrame = static_cast<double>(quantumStartFrame + renderEnd);

            const int32_t cursor = static_cast<int32_t>(s.position);
            if (cursor > _internals->greatest_cursor)
                _internals->greatest_cursor = cursor;
        }

        _internals->stopped_with_voices = !_internals->scheduled.empty();

        // retire the voices that have finished
        bool retired = false;
        for (size_t i = 0; i < _internals->scheduled.size();)
        {
            if (_internals->scheduled[i].finished)
            {
                _internals->scheduled[i] = _internals->scheduled.back();
                _internals->scheduled.pop_back();
                retired = true;
            }
            else
                ++i;
        }

        // When the last voice has played out and nothing more is queued, the node
        // has ended: it becomes finished and onended fires, once. (It used to fire
        // for every voice while the node stayed in the playing state for ever, and
        // then once more if stop() was called.) A later start() or schedule()
        // starts the node again.
        if (retired && _internals->scheduled.empty() && _internals->incoming.size_approx() == 0)
        {
            _internals->stopped_with_voices = false;
            _self->_scheduler.finish(r);
        }
    }

    int32_t SampledAudioNode::getCursor() const
    {
        return _internals->greatest_cursor;
    }


    // The playback rate requested through the parameters, before the ratio of the
    // buffer's sample rate to the context's is applied. It is computed once per
    // quantum (k-rate), and is used as it is: it may be zero or negative.
    double SampledAudioNode::totalPitchRate(ContextRenderLock& r)
    {
        double totalRate = static_cast<double>(playbackRate()->finalValue(r)) * static_cast<double>(m_dopplerRate->finalValue(r));
        totalRate *= pow(2.0, static_cast<double>(detune()->finalValue(r)) / 1200.0);

        if (!std::isfinite(totalRate))
            totalRate = 0;

        return totalRate;
    }

} // namespace lab
