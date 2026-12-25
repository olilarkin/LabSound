// License: BSD 2 Clause
// Copyright (C) 2011, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "LabSound/core/DynamicsCompressorNode.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"

#include "LabSound/extended/AudioContextLock.h"
#include "LabSound/extended/Registry.h"

#include "internal/Assertions.h"
#include "internal/DynamicsCompressor.h"

using namespace std;

namespace lab
{

static AudioParamDescriptor s_dcParams[] = {
    {"threshold", "THRS", -24,  -100,  0},
    {"knee",      "KNEE",  30,     0, 40},
    {"ratio",     "RATE",  12,     1,  20},
    {"reduction", "REDC",   0, -1000,  0},
    {"attack",    "ATCK",   0.003, 0,  1},
    {"release",   "RELS",   0.250, 0,  1},
    {"makeupGain", "MKUP",  0, -3.4028235e38, 771},
    nullptr};

AudioNodeDescriptor * DynamicsCompressorNode::desc()
{
    static AudioNodeDescriptor d {s_dcParams, nullptr, 2};
    return &d;
}

DynamicsCompressorNode::DynamicsCompressorNode(AudioContext& ac)
: AudioNode(ac, *desc())
{
    addInput(std::unique_ptr<AudioNodeInput>(new AudioNodeInput(this)));

    // channelCount 2, clamped-max, as in the spec: the compressor works on mono
    // or stereo, and wider input is down-mixed.
    _self->m_channelCount = 2;
    _self->m_channelCountMode = ChannelCountMode::ClampedMax;
    _self->m_channelCountLimit = 2;
    _self->m_maxModeNotAllowed = true;
    _self->m_channelInterpretation = ChannelInterpretation::Speakers;

    m_threshold = param("threshold");
    m_knee = param("knee");
    m_ratio = param("ratio");
    m_reduction = param("reduction");
    m_attack = param("attack");
    m_release = param("release");
    m_makeupGain = param("makeupGain");

    // The makeup gain is automatic unless setMakeupGain() gives one: the node
    // computes it from threshold, knee and ratio, and the parameter only shows it.
    m_makeupGain->fixAutomationRate(AutomationRate::K_RATE);
    m_makeupGain->setReadOnly(true);

    // the compressor's parameters are k-rate, and that cannot be changed
    for (auto & p : {m_threshold, m_knee, m_ratio, m_attack, m_release})
        p->fixAutomationRate(AutomationRate::K_RATE);

    initialize();
}

DynamicsCompressorNode::~DynamicsCompressorNode()
{
    uninitialize();
}

void DynamicsCompressorNode::process(ContextRenderLock &r, int bufferSize)
{
    // k-rate parameters: one computed value per quantum, including automation
    // and connected inputs.
    float threshold = m_threshold->finalValue(r);
    float knee = m_knee->finalValue(r);
    float ratio = m_ratio->finalValue(r);
    float attack = m_attack->finalValue(r);
    float release = m_release->finalValue(r);

    m_dynamicsCompressor->setParameterValue(DynamicsCompressor::ParamThreshold, threshold);
    m_dynamicsCompressor->setParameterValue(DynamicsCompressor::ParamKnee, knee);
    m_dynamicsCompressor->setParameterValue(DynamicsCompressor::ParamRatio, ratio);
    m_dynamicsCompressor->setParameterValue(DynamicsCompressor::ParamAttack, attack);
    m_dynamicsCompressor->setParameterValue(DynamicsCompressor::ParamRelease, release);

    const bool automaticMakeupGain = m_automaticMakeupGain.load();
    m_dynamicsCompressor->setMakeupGain(automaticMakeupGain, automaticMakeupGain ? 0.f : m_makeupGain->finalValue(r));

    // The input's bus has been pulled and mixed for this quantum: it is what the
    // compressor works on. (This used to compare its channel count with the
    // input's nominal one and rebuild the bus on a difference, which replaced the
    // audio just pulled with silence.)
    const int numberOfActiveBusChannels = input(0)->bus(r)->numberOfChannels();

    int numberOfDestChannels = output(0)->numberOfChannels();
    if (numberOfDestChannels != numberOfActiveBusChannels)
    {
        output(0)->setNumberOfChannels(r, numberOfActiveBusChannels);
        output(0)->updateRenderingState(r);
        numberOfDestChannels = output(0)->numberOfChannels();
    }

    AudioBus* outputBus = output(0)->bus(r);
    ASSERT(outputBus && outputBus->numberOfChannels() == numberOfDestChannels);

    m_dynamicsCompressor->process(r, input(0)->bus(r), outputBus, bufferSize, _self->_scheduler._renderOffset, _self->_scheduler._renderLength);

    // reduction is a read-only value in the specification: the gain reduction
    // currently applied, in dB (0 or negative).
    float reduction = m_dynamicsCompressor->parameterValue(DynamicsCompressor::ParamReduction);
    m_reductionValue.store(reduction, std::memory_order_relaxed);
    m_reduction->setValue(reduction);

    // an automatic makeup gain is published through its parameter
    if (automaticMakeupGain && m_automaticMakeupGain.load())
        m_makeupGain->setValueFromOwner(m_dynamicsCompressor->makeupGainDb());
}

void DynamicsCompressorNode::setAutomaticMakeupGain()
{
    m_makeupGain->cancelScheduledValuesFromOwner();
    m_makeupGain->setReadOnly(true);
    m_automaticMakeupGain = true;
}

void DynamicsCompressorNode::setMakeupGain(float decibels)
{
    m_automaticMakeupGain = false;
    m_makeupGain->setReadOnly(false);
    m_makeupGain->setValue(decibels);
}

void DynamicsCompressorNode::reset(ContextRenderLock &)
{
    m_dynamicsCompressor->reset();
}

void DynamicsCompressorNode::initialize()
{
    if (isInitialized())
        return;

    m_dynamicsCompressor.reset(new DynamicsCompressor(2));

    AudioNode::initialize();
}

void DynamicsCompressorNode::uninitialize()
{
    if (!isInitialized())
        return;

    AudioNode::uninitialize();

    m_dynamicsCompressor.reset();
}

double DynamicsCompressorNode::tailTime(ContextRenderLock & r) const
{
    return m_dynamicsCompressor->tailTime(r);
}

double DynamicsCompressorNode::latencyTime(ContextRenderLock & r) const
{
    return m_dynamicsCompressor->latencyTime(r);
}

}  // end namespace lab
