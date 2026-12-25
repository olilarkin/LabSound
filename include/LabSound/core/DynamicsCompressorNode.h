// License: BSD 2 Clause
// Copyright (C) 2011, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#ifndef DynamicsCompressorNode_h
#define DynamicsCompressorNode_h

#include <atomic>
#include "LabSound/core/AudioNode.h"
#include "LabSound/core/AudioParam.h"

namespace lab
{

class DynamicsCompressor;

// Fun trick:
//
// source ---> gain(100) ---> dynamics_compressor ---> output
//
// sounds like an old radio
//

class DynamicsCompressorNode : public AudioNode
{

public:
    DynamicsCompressorNode(AudioContext& ac);
    virtual ~DynamicsCompressorNode();

    static const char* static_name() { return "DynamicsCompressor"; }
    virtual const char* name() const override { return static_name(); }
    static AudioNodeDescriptor * desc();

    // AudioNode
    virtual void process(ContextRenderLock &, int bufferSize) override;
    virtual void reset(ContextRenderLock &) override;
    virtual void initialize() override;
    virtual void uninitialize() override;

    // Static compression curve parameters.
    std::shared_ptr<AudioParam> threshold() { return m_threshold; }
    std::shared_ptr<AudioParam> knee() { return m_knee; }
    std::shared_ptr<AudioParam> ratio() { return m_ratio; }
    std::shared_ptr<AudioParam> attack() { return m_attack; }
    std::shared_ptr<AudioParam> release() { return m_release; }

    // Amount by which the compressor is currently compressing the signal in decibels.
    // The gain reduction currently applied by the compressor, in dB.
    float reductionValue() const { return m_reductionValue.load(std::memory_order_relaxed); }

    // The same value, published through a parameter for user interfaces. It is
    // an output of the node: setting or automating it has no effect.
    std::shared_ptr<AudioParam> reduction() { return m_reduction; }

    // The makeup gain applied after compression, in dB. By default it is
    // automatic ("automatic" in the specification): computed from threshold,
    // knee and ratio, shown by this parameter, which is then read-only (setting
    // or automating it, or connecting a node to it, throws std::logic_error).
    // setMakeupGain() switches to a gain of your own, after which the parameter
    // can be set and automated (k-rate); setAutomaticMakeupGain() switches back.
    std::shared_ptr<AudioParam> makeupGain() { return m_makeupGain; }
    void setMakeupGain(float decibels);
    void setAutomaticMakeupGain();
    bool automaticMakeupGain() const { return m_automaticMakeupGain; }

private:
    virtual double tailTime(ContextRenderLock & r) const override;
    virtual bool goesInactiveWithoutInput() const override { return true; }
    virtual double latencyTime(ContextRenderLock & r) const override;

    std::unique_ptr<DynamicsCompressor> m_dynamicsCompressor;
    std::shared_ptr<AudioParam> m_threshold;
    std::shared_ptr<AudioParam> m_knee;
    std::shared_ptr<AudioParam> m_ratio;
    std::shared_ptr<AudioParam> m_reduction;
    std::shared_ptr<AudioParam> m_makeupGain;
    std::atomic<bool> m_automaticMakeupGain{true};
    std::atomic<float> m_reductionValue{0.f};
    std::shared_ptr<AudioParam> m_attack;
    std::shared_ptr<AudioParam> m_release;
};

}  // namespace lab

#endif  // DynamicsCompressorNode_h
