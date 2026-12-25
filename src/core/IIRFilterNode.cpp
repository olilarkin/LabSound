// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2015, The LabSound Authors. All rights reserved.

#include "LabSound/core/IIRFilterNode.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/extended/AudioContextLock.h"

#include <cmath>
#include <complex>
#include <limits>
#include <stdexcept>

namespace lab
{

namespace
{
    const size_t kMaxCoefficients = 20;
    const int kHistoryLength = 32;  // a power of two not less than kMaxCoefficients
    const int kHistoryMask = kHistoryLength - 1;
}

AudioNodeDescriptor * IIRFilterNode::desc()
{
    static AudioNodeDescriptor d {nullptr, nullptr, 1};
    return &d;
}

IIRFilterNode::IIRFilterNode(AudioContext & ac, const std::vector<double> & feedforward, const std::vector<double> & feedback)
    : AudioNode(ac, *desc())
{
    if (feedforward.empty() || feedforward.size() > kMaxCoefficients)
        throw std::out_of_range("IIRFilterNode: the number of feedforward coefficients must be between 1 and 20");
    if (feedback.empty() || feedback.size() > kMaxCoefficients)
        throw std::out_of_range("IIRFilterNode: the number of feedback coefficients must be between 1 and 20");

    if (feedback[0] == 0)
        throw std::invalid_argument("IIRFilterNode: the first feedback coefficient must not be zero");

    bool allZero = true;
    for (double b : feedforward)
    {
        if (!std::isfinite(b))
            throw std::invalid_argument("IIRFilterNode: the coefficients must be finite");
        allZero = allZero && b == 0;
    }
    for (double a : feedback)
        if (!std::isfinite(a))
            throw std::invalid_argument("IIRFilterNode: the coefficients must be finite");
    if (allZero)
        throw std::invalid_argument("IIRFilterNode: at least one feedforward coefficient must be non-zero");

    // normalise so that the leading feedback coefficient is 1
    const double a0 = feedback[0];
    for (double b : feedforward)
        m_feedforward.push_back(b / a0);
    for (double a : feedback)
        m_feedback.push_back(a / a0);

    // How long the impulse response takes to decay by 60 dB, found by running the
    // filter: that is how long the output stays audible after the input stops.
    // An unstable or barely damped filter is cut off at ten seconds.
    {
        const double sampleRate = ac.sampleRate() > 0 ? ac.sampleRate() : 48000.0;
        const int limit = static_cast<int>(10.0 * sampleRate);
        ChannelState state;
        state.x.assign(kHistoryLength, 0.0);
        state.y.assign(kHistoryLength, 0.0);
        double peak = 0;
        int lastAudible = 0;
        for (int n = 0; n < limit; ++n)
        {
            const double input = n == 0 ? 1.0 : 0.0;
            state.x[state.index] = input;
            double output = 0;
            for (size_t k = 0; k < m_feedforward.size(); ++k)
                output += m_feedforward[k] * state.x[(state.index - static_cast<int>(k)) & kHistoryMask];
            for (size_t k = 1; k < m_feedback.size(); ++k)
                output -= m_feedback[k] * state.y[(state.index - static_cast<int>(k)) & kHistoryMask];
            if (!std::isfinite(output))
            {
                lastAudible = limit;
                break;
            }
            state.y[state.index] = output;
            state.index = (state.index + 1) & kHistoryMask;

            const double magnitude = std::fabs(output);
            if (magnitude > peak)
                peak = magnitude;
            if (magnitude > peak * 1e-3)
                lastAudible = n;

            // stop once nothing audible has come out for a while
            if (n - lastAudible > 4096)
                break;
        }
        m_tailTime = (lastAudible + 1) / sampleRate;
    }

    addInput(std::unique_ptr<AudioNodeInput>(new AudioNodeInput(this)));
    initialize();
}

IIRFilterNode::~IIRFilterNode()
{
    uninitialize();
}

double IIRFilterNode::tailTime(ContextRenderLock &) const
{
    return m_tailTime;
}

void IIRFilterNode::reset(ContextRenderLock &)
{
    m_channels.clear();
}

void IIRFilterNode::process(ContextRenderLock & r, int bufferSize)
{
    AudioBus * destinationBus = output(0)->bus(r);
    if (!isInitialized())
    {
        destinationBus->zero();
        return;
    }

    // An unconnected input is silence, which the filter still has to be run on:
    // what went in earlier is still coming out.
    AudioBus * sourceBus = input(0)->isConnected() ? input(0)->bus(r) : nullptr;

    const int channelCount = sourceBus ? sourceBus->numberOfChannels() : std::max(1, static_cast<int>(m_channels.size()));
    if (destinationBus->numberOfChannels() != channelCount)
    {
        output(0)->setNumberOfChannels(r, channelCount);
        destinationBus = output(0)->bus(r);
    }

    while (static_cast<int>(m_channels.size()) < channelCount)
    {
        m_channels.emplace_back();
        m_channels.back().x.assign(kHistoryLength, 0.0);
        m_channels.back().y.assign(kHistoryLength, 0.0);
    }

    const size_t feedforwardCount = m_feedforward.size();
    const size_t feedbackCount = m_feedback.size();
    const double * b = m_feedforward.data();
    const double * a = m_feedback.data();

    for (int c = 0; c < channelCount; ++c)
    {
        ChannelState & state = m_channels[c];
        const float * source = sourceBus ? sourceBus->channel(c)->data() : nullptr;
        float * destination = destinationBus->channel(c)->mutableData();
        double * x = state.x.data();
        double * y = state.y.data();
        int index = state.index;

        for (int i = 0; i < bufferSize; ++i)
        {
            x[index] = source ? source[i] : 0.0;

            double output = 0;
            for (size_t k = 0; k < feedforwardCount; ++k)
                output += b[k] * x[(index - static_cast<int>(k)) & kHistoryMask];
            for (size_t k = 1; k < feedbackCount; ++k)
                output -= a[k] * y[(index - static_cast<int>(k)) & kHistoryMask];

            y[index] = output;
            index = (index + 1) & kHistoryMask;
            destination[i] = static_cast<float>(output);
        }

        state.index = index;
    }

    destinationBus->clearSilentFlag();
}

void IIRFilterNode::getFrequencyResponse(ContextRenderLock & r, const std::vector<float> & frequencyHz, std::vector<float> & magResponse, std::vector<float> & phaseResponse)
{
    if (frequencyHz.size() != magResponse.size() || frequencyHz.size() != phaseResponse.size())
        throw std::invalid_argument("IIRFilterNode::getFrequencyResponse: the three arrays must have the same length");

    const double sampleRate = r.context() ? r.context()->sampleRate() : 0;
    const double nyquist = sampleRate / 2;
    const double pi = 3.14159265358979323846;

    for (size_t i = 0; i < frequencyHz.size(); ++i)
    {
        const double frequency = frequencyHz[i];
        if (!(frequency >= 0 && frequency <= nyquist) || nyquist <= 0)
        {
            magResponse[i] = std::numeric_limits<float>::quiet_NaN();
            phaseResponse[i] = std::numeric_limits<float>::quiet_NaN();
            continue;
        }

        // H(z) = sum(b[k] z^-k) / sum(a[k] z^-k) at z = e^(j omega)
        const double omega = -pi * frequency / nyquist;
        const std::complex<double> zInverse(std::cos(omega), std::sin(omega));

        std::complex<double> numerator = 0, denominator = 0, power = 1;
        const size_t count = std::max(m_feedforward.size(), m_feedback.size());
        for (size_t k = 0; k < count; ++k)
        {
            if (k < m_feedforward.size()) numerator += m_feedforward[k] * power;
            if (k < m_feedback.size()) denominator += m_feedback[k] * power;
            power *= zInverse;
        }

        const std::complex<double> response = numerator / denominator;
        magResponse[i] = static_cast<float>(std::abs(response));
        phaseResponse[i] = static_cast<float>(std::atan2(response.imag(), response.real()));
    }
}

}  // namespace lab
