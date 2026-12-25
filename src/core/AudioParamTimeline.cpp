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
}

void AudioParamTimeline::cancelScheduledValues(double startTime)
{
    requireNonNegativeTime(startTime, "cancelScheduledValues: time must not be negative");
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
}

float AudioParamTimeline::valueForContextTime(
    ContextRenderLock & r,
    float defaultValue, bool & hasValue)
{
    auto context = r.context();
    if (!context)
        return defaultValue;

    std::unique_lock<std::mutex> lock(m_eventsMutex, std::try_to_lock);
    if (!lock.owns_lock() || !m_events.size() || context->currentTime() < m_events[0].time())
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

float AudioParamTimeline::valuesForTimeRangeImpl(
    double startTime,
    double endTime,
    float defaultValue,
    float * values,
    size_t numberOfValues,
    double sampleRate,
    double controlRate)
{
    if (!values)
        return defaultValue;

    // The caller holds m_eventsMutex.
    // Return default value if there are no events matching the desired time range.
    if (!m_events.size() || endTime <= m_events[0].time())
    {
        for (unsigned i = 0; i < numberOfValues; ++i)
            values[i] = defaultValue;
        return defaultValue;
    }

    // Maintain a running time and index for writing the values buffer.
    double currentTime = startTime;
    unsigned writeIndex = 0;

    // If first event is after startTime then fill initial part of values buffer with defaultValue
    // until we reach the first event time.
    double firstEventTime = m_events[0].time();
    if (firstEventTime > startTime)
    {
        double fillToTime = std::min(endTime, firstEventTime);
        size_t fillToFrame = AudioUtilities::timeToSampleFrame(fillToTime - startTime, sampleRate);
        fillToFrame = std::min(fillToFrame, numberOfValues);
        for (; writeIndex < fillToFrame; ++writeIndex)
            values[writeIndex] = defaultValue;

        currentTime = fillToTime;
    }

    float value = defaultValue;

    // Go through each event and render the value buffer where the times overlap,
    // stopping when we've rendered all the requested values.
    // FIXME: could try to optimize by avoiding having to iterate starting from the very first event
    // and keeping track of a "current" event index.
    int n = static_cast<int>(m_events.size());
    for (int i = 0; i < n && writeIndex < numberOfValues; ++i)
    {
        ParamEvent & event = m_events[i];
        ParamEvent * nextEvent = i < n - 1 ? &(m_events[i + 1]) : 0;

        // Wait until we get a more recent event.
        if (nextEvent && nextEvent->time() < currentTime)
            continue;

        float value1 = event.value();
        double time1 = event.time();
        float value2 = nextEvent ? nextEvent->value() : value1;
        double time2 = nextEvent ? nextEvent->time() : endTime + 1;

        double deltaTime = time2 - time1;
        float k = static_cast<float>(deltaTime > 0 ? 1 / deltaTime : 0);
        double sampleFrameTimeIncr = 1 / sampleRate;

        double fillToTime = std::min(endTime, time2);
        size_t fillToFrame = AudioUtilities::timeToSampleFrame(fillToTime - startTime, sampleRate);
        fillToFrame = std::min(fillToFrame, numberOfValues);

        ParamEvent::Type nextEventType = nextEvent ? static_cast<ParamEvent::Type>(nextEvent->type()) : ParamEvent::LastType /* unknown */;

        // First handle linear and exponential ramps which require looking ahead to the next event.
        if (nextEventType == ParamEvent::LinearRampToValue)
        {
            for (; writeIndex < fillToFrame; ++writeIndex)
            {
                float x = static_cast<float>(currentTime - time1) * k;
                value = (1 - x) * value1 + x * value2;
                values[writeIndex] = value;
                currentTime += sampleFrameTimeIncr;
            }
        }
        else if (nextEventType == ParamEvent::ExponentialRampToValue)
        {
            if (value1 <= 0 || value2 <= 0)
            {
                // Handle negative values error case by propagating previous value.
                for (; writeIndex < fillToFrame; ++writeIndex)
                    values[writeIndex] = value;
            }
            else
            {
                float numSampleFrames = static_cast<float>(deltaTime * sampleRate);
                // The value goes exponentially from value1 to value2 in a duration of deltaTime seconds (corresponding to numSampleFrames).
                // Compute the per-sample multiplier.
                float multiplier = powf(value2 / value1, 1 / numSampleFrames);

                // Set the starting value of the exponential ramp. This is the same as multiplier ^
                // AudioUtilities::timeToSampleFrame(currentTime - time1, sampleRate), but is more
                // accurate, especially if multiplier is close to 1.
                value = value1 * powf(value2 / value1, AudioUtilities::timeToSampleFrame(currentTime - time1, sampleRate) / numSampleFrames);

                for (; writeIndex < fillToFrame; ++writeIndex)
                {
                    values[writeIndex] = value;
                    value *= multiplier;
                    currentTime += sampleFrameTimeIncr;
                }
            }
        }
        else
        {
            // Handle event types not requiring looking ahead to the next event.
            switch (event.type())
            {
                case ParamEvent::SetValue:
                case ParamEvent::LinearRampToValue:
                case ParamEvent::ExponentialRampToValue:
                {
                    currentTime = fillToTime;

                    // Simply stay at a constant value.
                    value = event.value();
                    for (; writeIndex < fillToFrame; ++writeIndex)
                        values[writeIndex] = value;

                    break;
                }

                case ParamEvent::SetTarget:
                {
                    currentTime = fillToTime;

                    // Exponential approach to target value with given time constant.
                    float target = event.value();
                    double timeConstant = event.timeConstant();
                    float discreteTimeConstant = static_cast<float>(AudioUtilities::discreteTimeConstantForSampleRate(timeConstant, controlRate));

                    for (; writeIndex < fillToFrame; ++writeIndex)
                    {
                        values[writeIndex] = value;
                        value += (target - value) * discreteTimeConstant;
                    }

                    break;
                }

                case ParamEvent::SetValueCurve:
                {
                    std::vector<float> & curve = event.curve();
                    float * curveData = curve.size() > 0 ? curve.data() : 0;
                    size_t numberOfCurvePoints = curve.size() > 0 ? curve.size() : 0;

                    // Curve events have duration, so don't just use next event time.
                    double duration = event.duration();

                    // How much to step the curve index for each frame.  This is basically the term
                    // (N - 1)/Td in the specification.
                    float curvePointsPerFrame = static_cast<float>((numberOfCurvePoints - 1) / duration / sampleRate);

                    if (curve.size() == 0 || !curveData || !numberOfCurvePoints || duration <= 0 || sampleRate <= 0)
                    {
                        // Error condition - simply propagate previous value.
                        currentTime = fillToTime;
                        for (; writeIndex < fillToFrame; ++writeIndex)
                            values[writeIndex] = value;
                        break;
                    }

                    // Save old values and recalculate information based on the curve's duration
                    // instead of the next event time.
                    size_t nextEventFillToFrame = fillToFrame;
                    double nextEventFillToTime = fillToTime;
                    fillToTime = std::min(endTime, time1 + duration);

                    // |fillToTime| can be greater than |startTime| when the end of the
                    // setValueCurve automation has been reached, but the next automation has not
                    // yet started. In this case, |fillToTime| is clipped to |time1|+|duration|
                    // above, but |startTime| will keep increasing (because the current time is
                    // increasing).
                    fillToFrame = AudioUtilities::timeToSampleFrame(std::max(0.0, fillToTime - startTime), sampleRate);

                    fillToFrame = std::min(fillToFrame, numberOfValues);

                    // Index into the curve data using a floating-point value.
                    // We're scaling the number of curve points by the duration (see curvePointsPerFrame).
                    float curveVirtualIndex = 0;
                    if (time1 < currentTime)
                    {
                        // Index somewhere in the middle of the curve data.
                        // Don't use timeToSampleFrame() since we want the exact floating-point frame.
                        float frameOffset = static_cast<float>((currentTime - time1) * sampleRate);
                        curveVirtualIndex = curvePointsPerFrame * frameOffset;
                    }

                    // Render the stretched curve data, linearly interpolating between
                    // adjacent curve points: k = floor((N - 1) / Td * (t - T0)), and v(t)
                    // lies between V[k] and V[k + 1].
                    const float lastCurveIndex = static_cast<float>(numberOfCurvePoints - 1);
                    for (; writeIndex < fillToFrame; ++writeIndex)
                    {
                        const float position = curveVirtualIndex;
                        curveVirtualIndex += curvePointsPerFrame;

                        if (position >= lastCurveIndex)
                            value = curveData[numberOfCurvePoints - 1];
                        else
                        {
                            const size_t k = static_cast<size_t>(position);
                            const float f = position - static_cast<float>(k);
                            value = (1 - f) * curveData[k] + f * curveData[k + 1];
                        }

                        values[writeIndex] = value;
                    }

                    // Once the curve's duration has elapsed the value stays at the final curve value.
                    if (fillToFrame < nextEventFillToFrame || endTime >= time1 + duration)
                        value = curveData[numberOfCurvePoints - 1];

                    // If there's any time left after the duration of this event and the start
                    // of the next, then just propagate the last value.
                    for (; writeIndex < nextEventFillToFrame; ++writeIndex)
                        values[writeIndex] = value;

                    // Re-adjust current time
                    currentTime = nextEventFillToTime;

                    break;
                }
            }
        }
    }

    // If there's any time left after processing the last event then just propagate the last value
    // to the end of the values buffer.
    for (; writeIndex < numberOfValues; ++writeIndex)
        values[writeIndex] = value;

    return value;
}

}  // namespace lab
