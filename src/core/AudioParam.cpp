// License: BSD 2 Clause
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include <stdexcept>
#include "LabSound/core/AudioParam.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioNode.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/core/Macros.h"

#include "LabSound/extended/AudioContextLock.h"

#include "internal/Assertions.h"
#include "internal/AudioUtilities.h"

#include <algorithm>
#include <cmath>

using namespace lab;

AudioBus const* const AudioParam::bus() const
{
    return m_internalSummingBus.get();
}


const double AudioParam::DefaultSmoothingConstant = 0.05;
const double AudioParam::SnapThreshold = 0.001;

AudioParam::AudioParam(AudioParamDescriptor const * const desc) noexcept
    : _desc(desc)
    , m_value(desc->defaultValue)
    , m_smoothedValue(desc->defaultValue)
    , m_smoothingConstant(DefaultSmoothingConstant)
{
}

AudioParam::~AudioParam() {}

float AudioParam::value() const
{
    return static_cast<float>(m_value);
}

void AudioParam::setValue(float value)
{
    checkWritable();
    if (!std::isnan(value) && !std::isinf(value))
    {
        m_value = value;

        // With automation scheduled, the timeline would overwrite m_value on the
        // next render; let it know the value was set, so the set takes effect.
        // (Checked first so that a plain set never takes the timeline's lock.)
        if (m_timeline.hasValues())
            m_timeline.setValueAtNextRender(value);
    }
}

float AudioParam::smoothedValue()
{
    return static_cast<float>(m_smoothedValue);
}

bool AudioParam::smooth(ContextRenderLock & r)
{
    // The Web Audio specification has no parameter smoothing ("de-zippering"):
    // a value that is set takes effect at once. The smoothed value is therefore
    // simply the current value; setValueAtTime()/setTargetAtTime() are the way to
    // ask for a gradual change.
    bool useTimelineValue = false;
    if (r.context())
        m_value = m_timeline.valueForContextTime(r, static_cast<float>(m_value), useTimelineValue);

    double v = m_value;
    if (std::isnan(v))
        v = _desc->defaultValue;
    v = std::max(_desc->minValue, std::min(_desc->maxValue, v));

    const bool unchanged = m_smoothedValue == v;
    m_smoothedValue = v;
    return unchanged;
}

float AudioParam::finalValue(ContextRenderLock & r)
{
    float value;
    calculateFinalValues(r, &value, 1, false);
    return value;
}

void AudioParam::calculateSampleAccurateValues(ContextRenderLock & r, float * values, int numberOfValues)
{
    bool isSafe = r.context() && values && numberOfValues;
    if (!isSafe)
        return;

    calculateFinalValues(r, values, numberOfValues, true);

    // k-rate: the value at the first frame of the quantum, for all of it
    if (m_automationRate == AutomationRate::K_RATE)
    {
        const float first = values[0];
        for (int i = 1; i < numberOfValues; ++i)
            values[i] = first;
    }
}

void AudioParam::setAutomationRate(AutomationRate rate)
{
    if (m_automationRateIsFixed && rate != m_automationRate)
        throw std::invalid_argument("The automation rate of this AudioParam cannot be changed");

    m_automationRate = rate;
}

void AudioParam::calculateFinalValues(ContextRenderLock & r, float * values, int numberOfValues, bool sampleAccurate)
{
    bool isSafe = r.context() && values && numberOfValues;
    if (!isSafe)
        return;

    // The calculated result will be the "intrinsic" value summed with all audio-rate connections.

    if (sampleAccurate)
    {
        // Calculate sample-accurate (a-rate) intrinsic values.
        calculateTimelineValues(r, values, numberOfValues);
    }
    else
    {
        // Calculate control-rate (k-rate) intrinsic value.
        bool hasValue;
        float timelineValue = m_timeline.valueForContextTime(r, static_cast<float>(m_value), hasValue);

        if (hasValue)
            m_value = timelineValue;

        values[0] = static_cast<float>(m_value);
    }

    // if there are rendering connections, be sure they are ready
    updateRenderingState(r);

    // The computed value is the intrinsic value plus the connected inputs,
    // with NaN replaced by the default value and the result clamped to the
    // nominal range.
    const float defaultValue = static_cast<float>(_desc->defaultValue);
    const float minValue = static_cast<float>(_desc->minValue);
    const float maxValue = static_cast<float>(_desc->maxValue);
    const int valueCount = sampleAccurate ? numberOfValues : 1;
    auto sanitize = [&]()
    {
        for (int i = 0; i < valueCount; ++i)
        {
            const float v = values[i];
            values[i] = std::isnan(v) ? defaultValue : std::max(minValue, std::min(maxValue, v));
        }
    };

    int connectionCount = numberOfRenderingConnections(r);
    if (!connectionCount)
    {
        sanitize();
        return;
    }

    // Now sum all of the audio-rate connections together (unity-gain summing junction).
    // Note that parameter connections would normally be mono, so mix down to mono if necessary.

    // LabSound: For some reason a bus was temporarily created here and the results discarded.
    // Bug still exists in WebKit top of tree.
    if (m_internalSummingBus && m_internalSummingBus->length() < numberOfValues)
        m_internalSummingBus.reset();

    if (!m_internalSummingBus)
        m_internalSummingBus.reset(new AudioBus(1, numberOfValues));

    // point the summing bus at the values array
    m_internalSummingBus->setChannelMemory(0, values, numberOfValues);

    for (int i = 0; i < connectionCount; ++i)
    {
        auto output = renderingOutput(r, i);

        ASSERT(output);

        // Render audio from this output.
        AudioBus * connectionBus = output->pull(r, nullptr, AudioNode::ProcessingSizeInFrames);

        // Sum, with unity-gain.
        /// @TODO it was surprising in practice that the inputs are summed, as opposed to simply overriding.
        /// Summing might be useful, but pure override should be an option as well.
        /// The case in point was to construct a vibrato around A440 by making an oscillator provide
        /// a signal with frequency 4, bias 440, amplitude 10, and supply that as an override to the frequency of
        /// a second oscillator. Since it's summed, the solution that works is that the first oscillator should
        /// have a bias of zero. It seems like sum or override should be a setting of some sort...
        m_internalSummingBus->sumFrom(*connectionBus);
    }

    sanitize();
}

void AudioParam::calculateTimelineValues(ContextRenderLock & r, 
    float * values, int numberOfValues)
{
    // Calculate values for this render quantum.
    // Normally numberOfValues will equal AudioNode::ProcessingSizeInFrames 
    // (the render quantum size).
    double sampleRate = r.context()->sampleRate();
    double startTime = r.context()->currentTime();
    double endTime = startTime + numberOfValues / sampleRate;

    // Note we're running control rate at the sample-rate.
    // Pass in the current value as default value.
    m_timeline.valuesForTimeRange(startTime, endTime, static_cast<float>(m_value), values, numberOfValues, sampleRate, sampleRate);

    // The value attribute reads the parameter's value at the start of the quantum
    // being rendered ([[current value]] in the specification), not the one the
    // automation will have reached by its end.
    if (numberOfValues > 0)
        m_value = values[0];
}

void AudioParam::connect(ContextGraphLock & g, std::shared_ptr<AudioParam> param, std::shared_ptr<AudioNodeOutput> output)
{
    if (!output)
        return;

    if (param->isConnected(output))
        return;

    param->junctionConnectOutput(output);
    output->addParam(g, param);
}

void AudioParam::disconnect(ContextGraphLock & g, std::shared_ptr<AudioParam> param, std::shared_ptr<AudioNodeOutput> output)
{
    if (!param || !output)
        return;

    if (param->isConnected(output))
    {
        param->junctionDisconnectOutput(output);
    }
    output->removeParam(g, param);
}

void AudioParam::disconnectAll(ContextGraphLock & g, std::shared_ptr<AudioParam> param)
{
    for (auto i : param->m_connectedOutputs)
    {
        auto j = i.lock();
        if (j)
            j->removeParam(g, param);
    }
    param->junctionDisconnectAllOutputs();
}
