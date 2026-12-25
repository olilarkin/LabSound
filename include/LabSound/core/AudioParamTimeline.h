// License: BSD 3 Clause
// Copyright (C) 2011, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#ifndef AudioParamTimeline_h
#define AudioParamTimeline_h

#include <limits>
#include <atomic>
#include "LabSound/core/AudioContext.h"
#include <mutex>
#include <vector>

namespace lab
{

class AudioParamTimeline
{

public:
    AudioParamTimeline() {}

    void setValueAtTime(float value, double time);
    void linearRampToValueAtTime(float value, double time);
    void exponentialRampToValueAtTime(float value, double time);
    void setTargetAtTime(float target, double time, double timeConstant);
    void setValueCurveAtTime(std::vector<float> & curve, double time, double duration);
    void cancelScheduledValues(double startTime);
    void cancelAndHoldAtTime(double cancelTime);

    // Setting the parameter's value directly is equivalent to
    // setValueAtTime(value, currentTime). When events are scheduled the renderer
    // inserts that event at the start of the next quantum it renders.
    void setValueAtNextRender(float value);

    // hasValue is set to true if a valid timeline value is returned.
    // otherwise defaultValue is returned.
    float valueForContextTime(ContextRenderLock &, float defaultValue, bool & hasValue);

    // Given the time range, calculates parameter values into the values buffer
    // and returns the last parameter value calculated for "values" or the defaultValue if none were calculated.
    // controlRate is the rate (number per second) at which parameter values will be calculated.
    // It should equal sampleRate for sample-accurate parameter changes, and otherwise will usually match
    // the render quantum size such that the parameter value changes once per render quantum.
    float valuesForTimeRange(double startTime, double endTime, float defaultValue,
                             float * values, size_t numberOfValues, double sampleRate, double controlRate);

    // Read by the render thread without taking the events mutex.
    bool hasValues() const { return m_eventCount.load(std::memory_order_relaxed) > 0; }

private:

    // @tofix - move to implementation file to hide from public API

    class ParamEvent
    {

    public:
        enum Type
        {
            SetValue,
            LinearRampToValue,
            ExponentialRampToValue,
            SetTarget,
            SetValueCurve,
            Hold,  // holds whatever value the automation has reached at its time (cancelAndHoldAtTime)
            LastType
        };

        ParamEvent(Type type, float value, double time, double timeConstant, double duration, std::vector<float> curve)
            : m_type(type)
            , m_value(value)
            , m_time(time)
            , m_timeConstant(timeConstant)
            , m_duration(duration)
            , m_curve(curve)
        {
        }

        ParamEvent(const ParamEvent & rhs)
            : m_type(rhs.m_type)
            , m_value(rhs.m_value)
            , m_time(rhs.m_time)
            , m_timeConstant(rhs.m_timeConstant)
            , m_duration(rhs.m_duration)
            , m_curve(rhs.m_curve)
            , m_hasStart(rhs.m_hasStart)
            , m_startTime(rhs.m_startTime)
            , m_startValue(rhs.m_startValue)
            , m_holdTime(rhs.m_holdTime)
        {
        }

        const ParamEvent & operator=(const ParamEvent & rhs)
        {
            m_holdTime = rhs.m_holdTime;
            m_hasStart = rhs.m_hasStart;
            m_startTime = rhs.m_startTime;
            m_startValue = rhs.m_startValue;
            m_type = rhs.m_type;
            m_value = rhs.m_value;
            m_time = rhs.m_time;
            m_timeConstant = rhs.m_timeConstant;
            m_duration = rhs.m_duration;
            m_curve = rhs.m_curve;
            return *this;
        }

        unsigned type() const { return m_type; }
        float value() const { return m_value; }
        double time() const { return m_time; }
        double timeConstant() const { return m_timeConstant; }
        double duration() const { return m_duration; }
        std::vector<float> & curve() { return m_curve; }

        // Where the event's automation starts from, captured by the renderer the
        // first time it reaches the event: the value a SetTarget approaches its
        // target from, or the (time, value) a ramp starts at when that cannot be
        // read off the preceding event.
        bool hasStart() const { return m_hasStart; }
        double startTime() const { return m_startTime; }
        float startValue() const { return m_startValue; }
        // A ramp cancelled by cancelAndHoldAtTime runs until holdTime and then
        // becomes a plain value event there.
        double holdTime() const { return m_holdTime; }
        void setHoldTime(double t) { m_holdTime = t; }
        void becomeSetValue(double time, float value)
        {
            m_type = SetValue;
            m_time = time;
            m_value = value;
            m_holdTime = std::numeric_limits<double>::infinity();
        }

        void setStart(double time, float value)
        {
            m_hasStart = true;
            m_startTime = time;
            m_startValue = value;
        }

    private:
        unsigned m_type;
        float m_value;
        // Times are kept in double: a float has ~0.25 ms resolution at one hour,
        // i.e. many sample-frames.
        double m_time;
        double m_timeConstant;
        double m_duration;
        std::vector<float> m_curve;
        bool m_hasStart = false;
        double m_startTime = 0;
        float m_startValue = 0;
        double m_holdTime = std::numeric_limits<double>::infinity();
    };

    void insertEvent(const ParamEvent &);
    float valueAtTime(int governingIndex, double time, float previousValue);
    float valuesForTimeRangeImpl(double startTime, double endTime, float defaultValue,
                                 float * values, size_t numberOfValues, double sampleRate, double controlRate);

    // One mutex per timeline: with a single shared mutex, editing any parameter
    // made the render thread's try_lock fail for every parameter in the process.
    std::mutex m_eventsMutex;

    std::vector<ParamEvent> m_events;
    std::atomic<int> m_eventCount{0};
    std::atomic<double> m_renderedTime{0};  // the context time the timeline was last evaluated for

    bool m_hasPendingValue = false;
    float m_pendingValue = 0;
};

}  // namespace lab

#endif  // AudioParamTimeline_h
