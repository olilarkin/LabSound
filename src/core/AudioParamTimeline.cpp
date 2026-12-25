// License: BSD 2 Clause
// Copyright (C) 2011, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "LabSound/core/AudioParamTimeline.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioNode.h"
#include "LabSound/core/Macros.h"

#include "LabSound/extended/AudioContextLock.h"

#include "internal/Assertions.h"
#include "internal/AudioUtilities.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>

using namespace std;

namespace lab
{

// The automation methods take times in seconds on the context's timeline; a
// negative time is an error (RangeError in the Web Audio specification).
static void requireNonNegativeTime(double time, const char * what)
{
    if (time < 0)
        throw std::out_of_range(what);
}

void AudioParamTimeline::setValueAtTime(float value, double time)
{
    requireNonNegativeTime(time, "setValueAtTime: time must not be negative");
    insertEvent(ParamEvent(ParamEvent::SetValue, value, time, 0, 0, {}));
}

void AudioParamTimeline::linearRampToValueAtTime(float value, double time)
{
    requireNonNegativeTime(time, "linearRampToValueAtTime: time must not be negative");
    insertEvent(ParamEvent(ParamEvent::LinearRampToValue, value, time, 0, 0, {}));
}

void AudioParamTimeline::exponentialRampToValueAtTime(float value, double time)
{
    requireNonNegativeTime(time, "exponentialRampToValueAtTime: time must not be negative");
    // An exponential ramp can never reach zero.
    if (value == 0)
        throw std::out_of_range("exponentialRampToValueAtTime: value must not be zero");
    insertEvent(ParamEvent(ParamEvent::ExponentialRampToValue, value, time, 0, 0, {}));
}

void AudioParamTimeline::setTargetAtTime(float target, double time, double timeConstant)
{
    requireNonNegativeTime(time, "setTargetAtTime: time must not be negative");
    // A negative time constant makes the exponential approach diverge to infinity.
    if (timeConstant < 0)
        throw std::out_of_range("setTargetAtTime: timeConstant must not be negative");
    insertEvent(ParamEvent(ParamEvent::SetTarget, target, time, timeConstant, 0, {}));
}

void AudioParamTimeline::setValueCurveAtTime(std::vector<float> & curve, double time, double duration)
{
    requireNonNegativeTime(time, "setValueCurveAtTime: time must not be negative");
    if (curve.size() < 2)
        throw std::invalid_argument("setValueCurveAtTime: the curve needs at least 2 values");
    if (!(duration > 0))
        throw std::out_of_range("setValueCurveAtTime: duration must be strictly positive");
    insertEvent(ParamEvent(ParamEvent::SetValueCurve, 0, time, 0, duration, curve));
}

void AudioParamTimeline::setValueAtNextRender(float value)
{
    std::lock_guard<std::mutex> lock(m_eventsMutex);
    if (m_events.empty())
        return;  // nothing scheduled: the parameter's own value is all there is

    m_pendingValue = value;
    m_hasPendingValue = true;

    // make room here so that the renderer's insert does not allocate
    m_events.reserve(m_events.size() + 1);
}

static bool isValidNumber(double x)
{
    return !std::isnan(x) && !std::isinf(x);
}

void AudioParamTimeline::insertEvent(const ParamEvent & event)
{
    // Sanity check the event. Be super careful we're not getting infected with NaN or Inf.
    bool isValid = event.type() < ParamEvent::LastType
                   && isValidNumber(event.value())
                   && isValidNumber(event.time())
                   && isValidNumber(event.timeConstant())
                   && isValidNumber(event.duration())
                   && event.duration() >= 0;

    ASSERT(isValid);

    if (!isValid)
        return;

    std::lock_guard<std::mutex> lock(m_eventsMutex);

    unsigned i = 0;
    double insertTime = event.time();

    for (i = 0; i < m_events.size(); ++i)
    {

        if (event.type() == ParamEvent::SetValueCurve)
        {
            // If this event is a SetValueCurve, make sure it doesn't overlap any existing
            // event. It's ok if the SetValueCurve starts at the same time as the end of some other
            // duration.
            double endTime = event.time() + event.duration();
            if (m_events[i].time() > event.time() && m_events[i].time() < endTime)
            {
                throw std::runtime_error("ParamEvent::SetValueCurve overlaps existing");
            }

            // Nor may it start inside (or at the start of) an existing SetValueCurve.
            if (m_events[i].type() == ParamEvent::SetValueCurve)
            {
                double existingEnd = m_events[i].time() + m_events[i].duration();
                if (event.time() >= m_events[i].time() && event.time() < existingEnd)
                {
                    throw std::runtime_error("ParamEvent::SetValueCurve overlaps existing");
                }
            }
        }
        else
        {
            // Otherwise, make sure this event doesn't overlap any existing SetValueCurve event.
            if (m_events[i].type() == ParamEvent::SetValueCurve)
            {
                double endTime = m_events[i].time() + m_events[i].duration();
                // a curve cut short by cancelAndHoldAtTime ends at the hold
                if (i + 1 < m_events.size() && m_events[i + 1].type() == ParamEvent::Hold)
                    endTime = std::min(endTime, m_events[i + 1].time());
                if (event.time() >= m_events[i].time() && event.time() < endTime)
                {
                    throw std::runtime_error("ParamEvent::SetValueCurve overlaps existing");
                }
            }
        }

        // An event added at a time where there already are events goes after
        // them: events at equal times apply in the order they were scheduled.
        if (m_events[i].time() > insertTime)
        {
            break;
        }
    }

    m_events.insert(m_events.begin() + i, event);
    m_eventCount = static_cast<int>(m_events.size());
}

void AudioParamTimeline::cancelScheduledValues(double startTime)
{
    requireNonNegativeTime(startTime, "cancelScheduledValues: time must not be negative");

    // A cancel time that has gone by is clamped to the current time: events in
    // the past stay, so the value they left the parameter at stays too.
    startTime = std::max(startTime, m_renderedTime.load(std::memory_order_relaxed));

    std::lock_guard<std::mutex> lock(m_eventsMutex);

    // Remove all events at or after startTime. A setValueCurve is removed as a
    // whole when startTime falls anywhere inside its [T0, T0 + Td] interval.
    for (unsigned i = 0; i < m_events.size(); ++i)
    {
        const bool curveInProgress = m_events[i].type() == ParamEvent::SetValueCurve
                                     && startTime <= m_events[i].time() + m_events[i].duration();

        if (m_events[i].time() >= startTime || curveInProgress)
        {
            m_events.erase(m_events.begin() + i, m_events.end());
            break;
        }
    }
    m_eventCount = static_cast<int>(m_events.size());
}

void AudioParamTimeline::cancelAndHoldAtTime(double cancelTime)
{
    requireNonNegativeTime(cancelTime, "cancelAndHoldAtTime: time must not be negative");
    std::lock_guard<std::mutex> lock(m_eventsMutex);

    // E1 is the last event at or before cancelTime, E2 the first one after it.
    size_t e2 = 0;
    while (e2 < m_events.size() && m_events[e2].time() <= cancelTime)
        ++e2;

    const bool rampUnderWay = e2 < m_events.size()
                              && (m_events[e2].type() == ParamEvent::LinearRampToValue
                                  || m_events[e2].type() == ParamEvent::ExponentialRampToValue);

    if (rampUnderWay)
    {
        // Keep the ramp, but only up to cancelTime: the renderer then turns it
        // into a value event holding what the original ramp had reached.
        m_events[e2].setHoldTime(cancelTime);
        m_events.erase(m_events.begin() + e2 + 1, m_events.end());
    }
    else
    {
        m_events.erase(m_events.begin() + e2, m_events.end());

        // A SetTarget, or a curve that is still playing, is frozen at cancelTime.
        if (e2 > 0)
        {
            ParamEvent & e1 = m_events[e2 - 1];
            const bool running = e1.type() == ParamEvent::SetTarget
                                 || (e1.type() == ParamEvent::SetValueCurve && cancelTime < e1.time() + e1.duration());
            if (running && e1.time() < cancelTime)
                m_events.push_back(ParamEvent(ParamEvent::Hold, 0, cancelTime, 0, 0, {}));
        }
    }

    m_eventCount = static_cast<int>(m_events.size());
}

float AudioParamTimeline::valueForContextTime(
    ContextRenderLock & r,
    float defaultValue, bool & hasValue)
{
    auto context = r.context();
    if (!context)
        return defaultValue;

    m_renderedTime.store(context->currentTime(), std::memory_order_relaxed);

    std::unique_lock<std::mutex> lock(m_eventsMutex, std::try_to_lock);
    if (!lock.owns_lock() || !m_events.size())
    {
        hasValue = false;
        return defaultValue;
    }

    // Before the first event the timeline has nothing to say, unless that event is
    // a ramp, which is already under way.
    const bool leadingRamp = m_events[0].type() == ParamEvent::LinearRampToValue
                             || m_events[0].type() == ParamEvent::ExponentialRampToValue;
    if (!leadingRamp && context->currentTime() < m_events[0].time())
    {
        hasValue = false;
        return defaultValue;
    }

    // Ask for just a single value.
    double sampleRate = context->sampleRate();
    double startTime = context->currentTime();
    double endTime = startTime + 1.1 / sampleRate;  // time just beyond one sample-frame
    double controlRate = sampleRate / AudioNode::ProcessingSizeInFrames;  // one parameter change per render quantum
    // The lock is already held here; std::mutex is not recursive, so go straight
    // to the unlocked implementation rather than through valuesForTimeRange().
    float value = defaultValue;
    value = valuesForTimeRangeImpl(startTime, endTime, defaultValue, &value, 1, sampleRate, controlRate);

    hasValue = true;
    return value;
}

float AudioParamTimeline::valuesForTimeRange(
    double startTime,
    double endTime,
    float defaultValue,
    float * values,
    size_t numberOfValues,
    double sampleRate,
    double controlRate)
{
    m_renderedTime.store(startTime, std::memory_order_relaxed);

    if (!values)
        return defaultValue;

    // Hold the current value for this quantum if the control thread is editing the events.
    std::unique_lock<std::mutex> lock(m_eventsMutex, std::try_to_lock);
    if (!lock.owns_lock())
    {
        for (size_t i = 0; i < numberOfValues; ++i)
            values[i] = defaultValue;
        return defaultValue;
    }

    return valuesForTimeRangeImpl(startTime, endTime, defaultValue, values, numberOfValues, sampleRate, controlRate);
}

// The value of a SetValueCurve event at time t: linear interpolation between
// adjacent curve points, holding the end points outside [T0, T0 + Td].
static float valueCurveAt(std::vector<float> & curve, double curveStart, double duration, double t)
{
    const size_t n = curve.size();
    if (!n)
        return 0;
    if (n == 1 || duration <= 0 || t >= curveStart + duration)
        return curve[n - 1];
    if (t <= curveStart)
        return curve[0];

    const double position = static_cast<double>(n - 1) * (t - curveStart) / duration;
    const size_t k = static_cast<size_t>(position);
    if (k >= n - 1)
        return curve[n - 1];

    const float f = static_cast<float>(position - static_cast<double>(k));
    return (1 - f) * curve[k] + f * curve[k + 1];
}

// The automation value at time t.
// governingIndex is the last event whose time is <= t, or -1 if t is before the
// first event. previousValue is the value of the preceding frame.
float AudioParamTimeline::valueAtTime(int governingIndex, double t, float previousValue)
{
    const int n = static_cast<int>(m_events.size());
    ParamEvent * event = governingIndex >= 0 ? &m_events[governingIndex] : nullptr;
    ParamEvent * next = governingIndex + 1 < n ? &m_events[governingIndex + 1] : nullptr;

    const bool rampAhead = next && (next->type() == ParamEvent::LinearRampToValue
                                    || next->type() == ParamEvent::ExponentialRampToValue);

    if (rampAhead)
    {
        // A ramp runs from (T0, V0), given by what precedes it, to its own (T1, V1).
        double t0 = 0;
        float v0 = 0;

        if (!event)
        {
            // Nothing precedes the ramp. It then behaves as if setValueAtTime(value,
            // currentTime) had been called with the current value when the ramp was
            // scheduled: ramp from the value the parameter has when the renderer
            // first meets the event.
            if (!next->hasStart())
                next->setStart(t, previousValue);
            t0 = next->startTime();
            v0 = next->startValue();
        }
        else switch (event->type())
        {
            case ParamEvent::SetValueCurve:
            {
                // The curve plays out first; the ramp then starts from the end of the
                // curve, as if setValueAtTime(V[N-1], T0 + Td) had been called.
                const double curveStart = event->hasStart() ? event->startTime() : event->time();
                const double curveEnd = curveStart + event->duration();
                if (t < curveEnd)
                    return valueCurveAt(event->curve(), curveStart, event->duration(), t);
                t0 = curveEnd;
                v0 = event->curve().empty() ? previousValue : event->curve().back();
                break;
            }

            case ParamEvent::SetTarget:
            {
                // The ramp starts where the SetTarget automation is when the ramp takes
                // over, so that the curve is continuous. That point is captured when
                // the SetTarget event is entered (see valuesForTimeRangeImpl); if the
                // ramp was scheduled after that, it starts from here and now.
                if (!next->hasStart())
                    next->setStart(t, previousValue);
                t0 = next->startTime();
                v0 = next->startValue();
                break;
            }

            default:
                t0 = event->time();
                v0 = event->value();
                break;
        }

        const double t1 = next->time();
        const float v1 = next->value();
        if (!(t1 > t0))
            return v0;

        const bool held = t >= next->holdTime();
        const double x = ((held ? next->holdTime() : t) - t0) / (t1 - t0);

        if (held)
        {
            // cancelAndHoldAtTime: the ramp stops here and its value is kept
            float v = static_cast<float>(v0 + (v1 - v0) * x);
            if (next->type() == ParamEvent::ExponentialRampToValue)
                v = (v0 == 0 || (v0 < 0) != (v1 < 0) || v1 == 0) ? v0 : static_cast<float>(static_cast<double>(v0) * pow(static_cast<double>(v1) / static_cast<double>(v0), x));
            next->becomeSetValue(next->holdTime(), v);
            return v;
        }

        if (next->type() == ParamEvent::LinearRampToValue)
            return static_cast<float>(v0 + (v1 - v0) * x);

        // v(t) = V0 * (V1 / V0) ^ ((t - T0) / (T1 - T0)). If V0 and V1 have opposite
        // signs, or V0 is zero, v(t) = V0 for T0 <= t < T1.
        if (v0 == 0 || (v0 < 0) != (v1 < 0) || v1 == 0)
            return v0;

        return static_cast<float>(static_cast<double>(v0) * pow(static_cast<double>(v1) / static_cast<double>(v0), x));
    }

    if (!event)
        return previousValue;  // before the first event

    switch (event->type())
    {
        case ParamEvent::SetTarget:
        {
            // v(t) = V1 + (V0 - V1) * e^(-(t - T0) / tau); a zero time constant jumps
            // straight to the target.
            const float target = event->value();
            const double timeConstant = event->timeConstant();
            if (!(timeConstant > 0))
                return target;
            const float start = event->hasStart() ? event->startValue() : previousValue;
            return static_cast<float>(target + (start - target) * exp(-(t - event->time()) / timeConstant));
        }

        case ParamEvent::SetValueCurve:
            return valueCurveAt(event->curve(), event->hasStart() ? event->startTime() : event->time(), event->duration(), t);

        case ParamEvent::Hold:
            return event->hasStart() ? event->startValue() : previousValue;

        default:
            // SetValue, or a ramp that has reached its end value.
            return event->value();
    }
}

float AudioParamTimeline::valuesForTimeRangeImpl(
    double startTime,
    double endTime,
    float defaultValue,
    float * values,
    size_t numberOfValues,
    double sampleRate,
    double controlRate)
{
    // The caller holds m_eventsMutex.
    if (!values)
        return defaultValue;

    if (m_hasPendingValue)
    {
        // The value was set directly since the last render: that is a
        // setValueAtTime(value, now), which later events build on.
        m_hasPendingValue = false;
        if (!m_events.empty())
        {
            size_t at = 0;
            while (at < m_events.size() && m_events[at].time() <= startTime)
                ++at;
            m_events.insert(m_events.begin() + at, ParamEvent(ParamEvent::SetValue, m_pendingValue, startTime, 0, 0, {}));
            m_eventCount = static_cast<int>(m_events.size());
        }
    }

    float value = defaultValue;

    if (m_events.empty() || !(sampleRate > 0))
    {
        for (size_t i = 0; i < numberOfValues; ++i)
            values[i] = value;
        return value;
    }

    // Every frame is evaluated at its own time, from the closed-form automation
    // curves and the exact event times; nothing is rounded to a frame boundary or
    // integrated step by step. An event takes effect on the first frame whose time
    // is >= the event time. The small tolerance only absorbs rounding in the frame
    // times themselves.
    const double frameDuration = 1.0 / sampleRate;
    const double tolerance = frameDuration * 1e-4;
    const int n = static_cast<int>(m_events.size());
    int governing = -1;

    for (size_t i = 0; i < numberOfValues; ++i)
    {
        const double t = startTime + static_cast<double>(i) * frameDuration;

        while (governing + 1 < n && m_events[governing + 1].time() <= t + tolerance)
        {
            ++governing;
            ParamEvent & entered = m_events[governing];

            if (entered.type() == ParamEvent::Hold && !entered.hasStart())
            {
                // Freeze the automation that was running at exactly the hold time.
                // (The event is copied: evaluating may not touch the vector, but be safe.)
                const double holdAt = entered.time();
                const float heldValue = valueAtTime(governing - 1, holdAt, value);
                m_events[governing].setStart(holdAt, heldValue);
                continue;
            }

            if (entered.type() == ParamEvent::SetValueCurve && !entered.hasStart())
            {
                // A curve scheduled to start in the past starts now instead: its start
                // time is clamped to the current time, so the whole curve is played
                // rather than joined part-way through.
                const bool startsInThePast = entered.time() < startTime - tolerance;
                entered.setStart(startsInThePast ? startTime : entered.time(), value);
            }

            if (entered.type() == ParamEvent::SetTarget && !entered.hasStart())
            {
                // The exponential approach starts from the value just before the event.
                entered.setStart(entered.time(), value);

                // A ramp already scheduled after it starts from that same point.
                if (governing + 1 < n)
                {
                    ParamEvent & following = m_events[governing + 1];
                    if ((following.type() == ParamEvent::LinearRampToValue
                         || following.type() == ParamEvent::ExponentialRampToValue)
                        && !following.hasStart())
                        following.setStart(entered.time(), value);
                }
            }
        }

        value = valueAtTime(governing, t, value);
        values[i] = value;
    }

    // Events before the governing one can no longer affect the output. Drop them,
    // so that the list does not grow, and is not re-scanned, for the lifetime of
    // the parameter. (Erasing from the front does not allocate.)
    if (governing > 0)
    {
        m_events.erase(m_events.begin(), m_events.begin() + governing);
        m_eventCount = static_cast<int>(m_events.size());
    }

    return value;
}

}  // namespace lab
