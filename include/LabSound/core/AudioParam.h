// License: BSD 3 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#ifndef AudioParam_h
#define AudioParam_h

#include <stdexcept>
#include <atomic>
#include "LabSound/extended/AudioContextLock.h"
#include "LabSound/core/AudioParamDescriptor.h"
#include "LabSound/core/AudioParamTimeline.h"
#include "LabSound/core/AudioSummingJunction.h"

#include <string>
#include <sys/types.h>

namespace lab
{

class AudioNodeOutput;


// How often a parameter's computed value is taken: for every sample frame, or once
// per render quantum (the value at its first frame, held for the whole quantum).
enum class AutomationRate
{
    A_RATE,
    K_RATE
};

class AudioParam : public AudioSummingJunction
{
public:
    static const double DefaultSmoothingConstant;
    static const double SnapThreshold;
    
    AudioParam(AudioParamDescriptor const * const desc) noexcept;
    virtual ~AudioParam();

    // Intrinsic value.
    float value() const;
    void setValue(float);

    // Final value for k-rate parameters, otherwise use calculateSampleAccurateValues() for a-rate.
    float finalValue(ContextRenderLock &);

    std::string name() const { return _desc->name; }
    std::string shortName() const { return _desc->shortName; }

    double minValue() const { return _desc->minValue; }
    double maxValue() const { return _desc->maxValue; }
    double defaultValue() const { return _desc->defaultValue; }

    // The rate applies to calculateSampleAccurateValues(). Setting it throws
    // std::invalid_argument (InvalidStateError in the specification) on a
    // parameter whose rate is fixed, unless it is set to the rate it has.
    AutomationRate automationRate() const { return m_automationRate; }
    void setAutomationRate(AutomationRate rate);

    // for the node that owns the parameter: give it a rate that cannot be changed
    void fixAutomationRate(AutomationRate rate) { m_automationRate = rate; m_automationRateIsFixed = true; }

    // A parameter whose value its node computes (the compressor's automatic
    // makeupGain) is read-only: while it is, setValue(), the automation methods
    // and connecting a node to it throw std::logic_error (InvalidStateError in
    // the specification). The owning node writes it with setValueFromOwner().
    void setReadOnly(bool readOnly) { m_readOnly = readOnly; }
    bool isReadOnly() const { return m_readOnly; }
    void setValueFromOwner(float value) { m_value = value; }
    void cancelScheduledValuesFromOwner() { m_timeline.cancelScheduledValues(0); }
    void checkWritable() const
    {
        if (m_readOnly)
            throw std::logic_error("This AudioParam is read-only");
    }

    // Value smoothing:

    // When a new value is set with setValue(), in our internal use of the parameter we don't immediately jump to it.
    // Instead we smoothly approach this value to avoid glitching.
    float smoothedValue();

    // Smoothly exponentially approaches to (de-zippers) the desired value.
    // Returns true if smoothed value has already snapped exactly to value.
    bool smooth(ContextRenderLock &);

    void resetSmoothedValue() { m_smoothedValue = m_value.load(); }
    void setSmoothingConstant(double k) { m_smoothingConstant = k; }

    // Parameter automation. 
    // Time is a double representing the time (in seconds) after the AudioContext was first created that the change in value will happen
    // Returns a reference for chaining calls.
    AudioParam & setValueAtTime(float value, double time) { checkWritable(); m_timeline.setValueAtTime(value, time); return *this; }
    AudioParam & linearRampToValueAtTime(float value, double time) { checkWritable(); m_timeline.linearRampToValueAtTime(value, time); return *this; }
    AudioParam & exponentialRampToValueAtTime(float value, double time) { checkWritable(); m_timeline.exponentialRampToValueAtTime(value, time); return *this; }
    AudioParam & setTargetAtTime(float target, double time, double timeConstant) { checkWritable(); m_timeline.setTargetAtTime(target, time, timeConstant); return *this; }
    AudioParam & setValueCurveAtTime(std::vector<float> curve, double time, double duration) { checkWritable(); m_timeline.setValueCurveAtTime(curve, time, duration); return *this; }
    AudioParam & cancelScheduledValues(double startTime) { checkWritable(); m_timeline.cancelScheduledValues(startTime); return *this; }
    AudioParam & cancelAndHoldAtTime(double cancelTime) { checkWritable(); m_timeline.cancelAndHoldAtTime(cancelTime); return *this; }

    bool hasSampleAccurateValues() { return m_timeline.hasValues() || numberOfConnections(); }

    // Calculates numberOfValues parameter values starting at the context's current time.
    // Must be called in the context's render thread.
    void calculateSampleAccurateValues(ContextRenderLock &, float * values, int numberOfValues);

    AudioBus const* const bus() const;

    // Connect an audio-rate signal to control this parameter.
    static void connect(ContextGraphLock & g, std::shared_ptr<AudioParam>, std::shared_ptr<AudioNodeOutput>);
    static void disconnect(ContextGraphLock & g, std::shared_ptr<AudioParam>, std::shared_ptr<AudioNodeOutput>);
    static void disconnectAll(ContextGraphLock & g, std::shared_ptr<AudioParam>);

private:
    // sampleAccurate corresponds to a-rate (audio rate) vs. k-rate in the Web Audio specification.
    void calculateFinalValues(ContextRenderLock & r, float * values, int numberOfValues, bool sampleAccurate);
    void calculateTimelineValues(ContextRenderLock & r, float * values, int numberOfValues);

    std::atomic<double> m_value;  // written by the render thread and by setValue(), read by both

    // Smoothing (de-zippering)
    double m_smoothedValue;
    double m_smoothingConstant;

    AudioParamTimeline m_timeline;

    std::atomic<AutomationRate> m_automationRate{AutomationRate::A_RATE};
    bool m_automationRateIsFixed = false;
    std::atomic<bool> m_readOnly{false};

    std::unique_ptr<AudioBus> m_internalSummingBus;
    AudioParamDescriptor const*const _desc;
};

}  // namespace lab

#endif  // AudioParam_h
