// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#ifndef OscillatorNode_h
#define OscillatorNode_h

#include "LabSound/core/AudioParam.h"
#include "LabSound/core/AudioScheduledSourceNode.h"
#include "LabSound/core/Macros.h"
#include "LabSound/core/PeriodicWave.h"

namespace lab
{

class AudioBus;
class AudioContext;
class AudioSetting;

// params: frequency, detune, amplitude, and bias
// settings: type
//

// @TODO add duty param for the square wave to complete the oscillator, default value is 0.5

class OscillatorNode : public AudioScheduledSourceNode
{
    double phase = 0.0;
    double m_nextFrame = 0;  // the context frame that `phase` belongs to
    bool m_phaseInitialized = false;  // the phase for a start between two frames has been set
    virtual double tailTime(ContextRenderLock & r) const override { return 0; }
    virtual double latencyTime(ContextRenderLock & r) const override { return 0; }
    virtual bool propagatesSilence(ContextRenderLock & r) const override;
    std::shared_ptr<AudioSetting> m_type;

public:
    OscillatorNode(AudioContext& ac);
    virtual ~OscillatorNode();

    static const char* static_name() { return "Oscillator"; }
    virtual const char* name() const override { return static_name(); }
    static AudioNodeDescriptor * desc();

    virtual void process(ContextRenderLock &, int bufferSize) override;
    // back to the start of the cycle
    virtual void reset(ContextRenderLock &) override
    {
        phase = 0;
        m_phaseInitialized = false;
    }

    OscillatorType type() const;

    // Throws std::invalid_argument for OscillatorType::CUSTOM: a custom waveform
    // is selected by setPeriodicWave().
    void setType(OscillatorType type);

    // Use a custom waveform; the type becomes OscillatorType::CUSTOM.
    void setPeriodicWave(std::shared_ptr<PeriodicWave> wave);

    std::shared_ptr<AudioParam> amplitude() { return m_amplitude; }
    std::shared_ptr<AudioParam> frequency() { return m_frequency; }
    std::shared_ptr<AudioParam> detune() { return m_detune; }
    std::shared_ptr<AudioParam> bias() { return m_bias; }

    std::shared_ptr<AudioParam> m_amplitude; // default 1.0
    std::shared_ptr<AudioParam> m_frequency; // hz
    std::shared_ptr<AudioParam> m_bias;      // default 0.0
    std::shared_ptr<AudioParam> m_detune;    // Detune value in Cents.

    void process_oscillator(ContextRenderLock & r, int bufferSize, int offset, int count);

    // wavetable rendering (audio thread)
    void renderWaveTable(PeriodicWave & wave, float sampleRate, float sign,
                         const float * phaseIncrements, const float * amplitudes, const float * bias,
                         float * dest, int begin, int end);

    std::shared_ptr<PeriodicWave> m_customWave;   // set by setPeriodicWave (atomic access)
    std::shared_ptr<PeriodicWave> m_renderWave;   // owned by the audio thread
    OscillatorType m_renderWaveType = OscillatorType::OSCILLATOR_NONE;
    float m_renderWaveSampleRate = 0;
    float m_contextSampleRate = 0;

    AudioFloatArray m_phaseIncrements;
    AudioFloatArray m_biasValues;
    AudioFloatArray m_detuneValues;
    AudioFloatArray m_amplitudeValues;
};

}  // namespace lab

#endif  // OscillatorNode_h
