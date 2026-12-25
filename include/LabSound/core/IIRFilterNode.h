// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2015, The LabSound Authors. All rights reserved.

#ifndef IIRFilterNode_h
#define IIRFilterNode_h

#include "LabSound/core/AudioNode.h"

#include <vector>

namespace lab
{

// A general IIR filter with fixed coefficients:
//
//   a[0] y(n) = b[0] x(n) + b[1] x(n-1) + ... - a[1] y(n-1) - a[2] y(n-2) - ...
//
// where b is the feedforward and a the feedback coefficient list. Each list has
// between 1 and 20 coefficients. The coefficients cannot be changed or automated;
// use BiquadFilterNode for a filter whose parameters move.
class IIRFilterNode : public AudioNode
{
public:
    // Throws std::out_of_range (NotSupportedError in the specification) if either
    // list is empty or longer than 20, and std::invalid_argument
    // (InvalidStateError) if feedback[0] is zero or every feedforward coefficient
    // is zero.
    IIRFilterNode(AudioContext & ac, const std::vector<double> & feedforward, const std::vector<double> & feedback);
    virtual ~IIRFilterNode();

    static const char * static_name() { return "IIRFilter"; }
    virtual const char * name() const override { return static_name(); }
    static AudioNodeDescriptor * desc();

    // The magnitude and the phase (in radians) of the filter's response at each of
    // the given frequencies. A frequency outside [0, sampleRate / 2] gives NaN.
    // The three vectors must have the same length, or std::invalid_argument
    // (InvalidAccessError) is thrown.
    void getFrequencyResponse(ContextRenderLock &, const std::vector<float> & frequencyHz, std::vector<float> & magResponse, std::vector<float> & phaseResponse);

    virtual void process(ContextRenderLock &, int bufferSize) override;
    virtual void reset(ContextRenderLock &) override;

protected:
    // The response of an IIR filter never ends, so the node goes on processing
    // after its input has gone silent.
    virtual bool propagatesSilence(ContextRenderLock & r) const override { return false; }
    virtual double tailTime(ContextRenderLock & r) const override;
    virtual bool goesInactiveWithoutInput() const override { return true; }
    virtual double latencyTime(ContextRenderLock & r) const override { return 0; }

private:
    struct ChannelState
    {
        std::vector<double> x;  // the most recent inputs, a ring
        std::vector<double> y;  // the most recent outputs
        int index = 0;
    };

    std::vector<double> m_feedforward;  // normalised by feedback[0]
    std::vector<double> m_feedback;     // normalised; m_feedback[0] is 1
    std::vector<ChannelState> m_channels;
    double m_tailTime = 0;
};

}  // namespace lab

#endif  // IIRFilterNode_h
