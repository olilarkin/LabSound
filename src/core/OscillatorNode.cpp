// License: BSD 2 Clause
// Copyright (C) 2012, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "LabSound/core/OscillatorNode.h"

#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/core/AudioSetting.h"
#include "LabSound/core/Macros.h"
#include "LabSound/core/PeriodicWave.h"

#include "LabSound/extended/AudioContextLock.h"
#include "LabSound/extended/Registry.h"

#include "internal/Assertions.h"
#include "internal/AudioUtilities.h"
#include "LabSound/extended/VectorMath.h"

#include <algorithm>
#include <memory>
#include <atomic>
#include <stdexcept>
#include <limits>
#include <mutex>
#include <map>
#include <cmath>
//#include <emmintrin.h>

using namespace lab;

// https://www.musicdsp.org/en/latest/Synthesis/13-sine-calculation.html
// phase should be between between -LAB_PI and +LAB_PI
inline float burk_fast_sine(const double phase) 
{
    // Factorial coefficients.
    const float IF3 = 1.f / (2 * 3);
    const float IF5 = IF3 / (4 * 5);
    const float IF7 = IF5 / (6 * 7);
    const float IF9 = IF7 / (8 * 9);
    const float IF11 = IF9 / (10 * 11);

    // Wrap phase back into region where results are more accurate. 
    double x = (phase > +LAB_HALF_PI) ? +(LAB_PI - phase)
           : ((phase < -LAB_HALF_PI) ? -(LAB_PI + phase) : phase);

    double x2 = (x * x);

    // Taylor expansion out to x**11/11! factored into multiply-adds 
    return static_cast<float>(
            x * (x2 * (x2 * (x2 * (x2 * ((x2 * (-IF11)) + IF9) - IF7) + IF5) - IF3) + 1)
        );
}

// Keep the phase in [0, 2 pi). A single conditional subtraction is not enough:
// the increment is negative for a negative frequency (which the spec allows)
// and can exceed 2 pi when frequency modulation is deep.
static inline double wrapPhase(double phase)
{
    const double twoPi = 2.0 * static_cast<double>(LAB_PI);
    if (phase >= twoPi || phase < 0)
    {
        phase -= twoPi * std::floor(phase / twoPi);
        if (!(phase >= 0 && phase < twoPi))
            phase = 0;  // also recovers from a NaN or infinite increment
    }
    return phase;
}

// The band-limited tables of the basic waveforms depend only on the sample rate,
// and are expensive to build (one inverse FFT per pitch range), so they are
// shared between all oscillators.
static std::shared_ptr<PeriodicWave> prepareWaveTable(OscillatorType type, float sampleRate)
{
    if (!(sampleRate > 0))
        return {};

    // FALLING_SAWTOOTH is the sawtooth table read with the sign flipped
    if (type == OscillatorType::FALLING_SAWTOOTH)
        type = OscillatorType::SAWTOOTH;

    if (type != OscillatorType::SQUARE && type != OscillatorType::SAWTOOTH && type != OscillatorType::TRIANGLE)
        return {};

    static std::mutex cacheMutex;
    static std::map<std::pair<int, int>, std::shared_ptr<PeriodicWave>> cache;

    const std::pair<int, int> key(static_cast<int>(type), static_cast<int>(sampleRate));
    std::lock_guard<std::mutex> lock(cacheMutex);
    auto it = cache.find(key);
    if (it != cache.end())
        return it->second;

    auto wave = std::make_shared<PeriodicWave>(sampleRate, type);
    cache[key] = wave;
    return wave;
}

static char const * const s_types[] = {
    "None", "Sine", "FastSine", "Square", "Sawtooth", "Falling Sawtooth",
    "Triangle", "Custom", nullptr};

static AudioParamDescriptor s_opDesc[] = {
    {"frequency", "FREQ", 440.0,  -100000.0, 100000.0},
    {"detune",    "DTUN",   0.0,  -153600.0, 153600.0},
    {"amplitude", "AMPL",   1.0,        0.0, 100000.0},
    {"bias",      "BIAS",   0.0, -1000000.0, 1000000.0},
    nullptr};

static AudioSettingDescriptor s_osDesc[] = {
        {"type", "TYPE", SettingType::Enum, s_types}, nullptr};

AudioNodeDescriptor * OscillatorNode::desc()
{
    static AudioNodeDescriptor d {s_opDesc, s_osDesc, 1};
    return &d;
}

OscillatorNode::OscillatorNode(AudioContext & ac)
: AudioScheduledSourceNode(ac, *desc())
, m_phaseIncrements(AudioNode::ProcessingSizeInFrames)
, m_detuneValues(AudioNode::ProcessingSizeInFrames)
{
    m_frequency = param("frequency");
    m_detune = param("detune");
    m_amplitude = param("amplitude");
    m_bias = param("bias");

    m_contextSampleRate = ac.sampleRate();

    m_type = setting("type");
    m_type->setValueChanged([this]() { prepareWaveTable(OscillatorType(m_type->valueUint32()), m_contextSampleRate); });

    setType(OscillatorType::SINE);
    initialize();
}

OscillatorNode::~OscillatorNode()
{
    uninitialize();
}

OscillatorType OscillatorNode::type() const
{
    return OscillatorType(m_type->valueUint32());
}

void OscillatorNode::setType(OscillatorType type)
{
    // InvalidStateError in the specification: "custom" cannot be set directly.
    if (type == OscillatorType::CUSTOM)
        throw std::invalid_argument("OscillatorNode: use setPeriodicWave() to select a custom waveform");

    m_type->setUint32(static_cast<uint32_t>(type));
}

void OscillatorNode::setPeriodicWave(std::shared_ptr<PeriodicWave> wave)
{
    if (!wave)
        throw std::invalid_argument("OscillatorNode::setPeriodicWave: null wave");

    std::atomic_store(&m_customWave, wave);
    m_type->setUint32(static_cast<uint32_t>(OscillatorType::CUSTOM));
}

// Band-limited rendering. The tables hold one period, built from the waveform's
// Fourier series with the partials that would alias removed; which pair of tables
// to read depends on the fundamental frequency.
void OscillatorNode::renderWaveTable(PeriodicWave & wave, float sampleRate, float sign,
                                     const float * phaseIncrements, const float * amplitudes, const float * bias,
                                     float * dest, int begin, int end)
{
    const double twoPi = 2.0 * static_cast<double>(LAB_PI);
    const unsigned tableSize = wave.periodicWaveSize();
    const unsigned mask = tableSize - 1;  // the size is a power of two
    const double indexScale = static_cast<double>(tableSize) / twoPi;
    const double incrementToHz = static_cast<double>(sampleRate) / twoPi;

    float * lower = nullptr;
    float * higher = nullptr;
    float tableFactor = 0;
    float lastIncrement = std::numeric_limits<float>::quiet_NaN();

    for (int i = begin; i < end; ++i)
    {
        const float increment = phaseIncrements[i];
        if (increment != lastIncrement || !lower)
        {
            wave.waveDataForFundamentalFrequency(static_cast<float>(increment * incrementToHz), lower, higher, tableFactor);
            lastIncrement = increment;
        }

        const double position = phase * indexScale;
        const unsigned index = static_cast<unsigned>(position);
        const float fraction = static_cast<float>(position - static_cast<double>(index));
        const unsigned i0 = index & mask;
        const unsigned i1 = (index + 1) & mask;

        const float sampleHigher = higher[i0] + fraction * (higher[i1] - higher[i0]);
        const float sampleLower = lower[i0] + fraction * (lower[i1] - lower[i0]);
        const float sample = (1 - tableFactor) * sampleHigher + tableFactor * sampleLower;

        dest[i] = bias[i] + sign * amplitudes[i] * sample;

        phase = wrapPhase(phase + increment);
    }
}

void OscillatorNode::process_oscillator(ContextRenderLock & r, int bufferSize, int offset, int count)
{
    AudioBus * outputBus = output(0)->bus(r);
    if (!r.context() || !isInitialized() || !outputBus->numberOfChannels())
    {
        outputBus->zero();
        return;
    }
    
    const float sample_rate = r.context()->sampleRate();
    
    int quantumFrameOffset = offset;
    int nonSilentFramesToProcess = count;
    
    if (!nonSilentFramesToProcess)
    {
        outputBus->zero();
        return;
    }
    
    nonSilentFramesToProcess += quantumFrameOffset;
    
    if (bufferSize > m_phaseIncrements.size())
        m_phaseIncrements.allocate(bufferSize);
    if (bufferSize > m_detuneValues.size())
        m_detuneValues.allocate(bufferSize);
    if (bufferSize > m_amplitudeValues.size())
        m_amplitudeValues.allocate(bufferSize);
    if (bufferSize > m_biasValues.size())
        m_biasValues.allocate(bufferSize);
    
    // calculate phase increments
    float* phaseIncrements = m_phaseIncrements.data();
    
    if (m_frequency->hasSampleAccurateValues())
    {
        // Get the sample-accurate frequency values in preparation for conversion to phase increments.
        // They will be converted to phase increments below.
        m_frequency->calculateSampleAccurateValues(r, phaseIncrements, nonSilentFramesToProcess);
    }
    else
    {
        // Handle ordinary parameter smoothing/de-zippering if there are no scheduled changes.
        m_frequency->smooth(r);
        float frequency = m_frequency->smoothedValue();
        for (int i = quantumFrameOffset; i < nonSilentFramesToProcess; ++i)
        {
            phaseIncrements[i] = frequency;
        }
    }
    
    // The nominal range of frequency is [-Nyquist, Nyquist] for the context's
    // sample rate, which the parameter's fixed descriptor cannot express.
    {
        const float nyquist = 0.5f * sample_rate;
        for (int i = quantumFrameOffset; i < nonSilentFramesToProcess; ++i)
            phaseIncrements[i] = std::max(-nyquist, std::min(nyquist, phaseIncrements[i]));
    }

    if (m_detune->hasSampleAccurateValues())
    {
        // Get the sample-accurate detune values.
        float* detuneValues = m_detuneValues.data();
        // nonSilentFramesToProcess already includes the frame offset, and the timeline
        // values start at the quantum start, so fill from the base of the buffer.
        m_detune->calculateSampleAccurateValues(r, detuneValues, nonSilentFramesToProcess);
        
        // Convert from cents to rate scalar and perform detuning
        float k = 1.f / 1200.f;
        VectorMath::vsmul(detuneValues, 1, &k, detuneValues, 1, nonSilentFramesToProcess);
        for (int i = quantumFrameOffset; i < nonSilentFramesToProcess; ++i)
        {
            phaseIncrements[i] *= powf(2, detuneValues[i]);  // FIXME: converting to expf() will be faster.
        }
    }
    else
    {
        // Handle ordinary parameter smoothing/de-zippering if there are no scheduled changes.
        m_detune->smooth(r);
        float detune = m_detune->smoothedValue();
        if (fabsf(detune) > 0.01f)
        {
            float detuneScale = powf(2, detune / 1200);
            for (int i = quantumFrameOffset; i < nonSilentFramesToProcess; ++i)
                phaseIncrements[i] *= detuneScale;
        }
    }
    
    // convert frequencies to phase increments
    for (int i = quantumFrameOffset; i < nonSilentFramesToProcess; ++i)
    {
        phaseIncrements[i] = static_cast<float>(2.f * static_cast<float>(LAB_PI)* phaseIncrements[i] / sample_rate);
    }
    
    // The oscillator's cycle runs on the context's clock from its start time. When
    // the first frame rendered here is later than the point the phase has reached
    // (a start time between two sample frames, or quanta in which the node was not
    // processed), move the phase on by the difference.
    {
        const double firstFrame = static_cast<double>(r.context()->currentSampleFrame()) + quantumFrameOffset;
        if (!m_phaseInitialized)
        {
            m_phaseInitialized = true;
            const double startTime = _self->_scheduler._startTime;
            m_nextFrame = startTime >= 0 ? startTime * sample_rate : firstFrame;
            // a start time that had already gone by when the node first rendered
            // means "now": there is no earlier cycle to be part-way through
            if (m_nextFrame < firstFrame - 1)
                m_nextFrame = firstFrame;
        }
        const double gap = firstFrame - m_nextFrame;
        if (gap > 1e-6)
            phase = wrapPhase(phase + gap * phaseIncrements[quantumFrameOffset]);
        m_nextFrame = static_cast<double>(r.context()->currentSampleFrame()) + nonSilentFramesToProcess;
    }

    // fetch the amplitudes
    float* amplitudes = m_amplitudeValues.data();
    if (m_amplitude->hasSampleAccurateValues())
    {
        m_amplitude->calculateSampleAccurateValues(r, amplitudes, nonSilentFramesToProcess);
    }
    else
    {
        m_amplitude->smooth(r);
        float amp = m_amplitude->smoothedValue();
        for (int i = quantumFrameOffset; i < nonSilentFramesToProcess; ++i)
            amplitudes[i] = amp;
    }
    
    // fetch the bias values
    float* bias = m_biasValues.data();
    if (m_bias->hasSampleAccurateValues())
    {
        m_bias->calculateSampleAccurateValues(r, bias, nonSilentFramesToProcess);
    }
    else
    {
        m_bias->smooth(r);
        float b = m_bias->smoothedValue();
        for (int i = quantumFrameOffset; i < nonSilentFramesToProcess; ++i)
        {
            bias[i] = b;
        }
    }
    
    // calculate and write the wave
    float* destP = outputBus->channel(0)->mutableData();
    const float pi = static_cast<float>(LAB_PI);
    
    OscillatorType type = static_cast<OscillatorType>(m_type->valueUint32());
    switch (type)
    {
        case OscillatorType::SINE:
            for (int i = quantumFrameOffset; i < nonSilentFramesToProcess; ++i)
            {
                destP[i] = static_cast<float>(bias[i] + amplitudes[i] * static_cast<float>(sin(phase)));
                phase += phaseIncrements[i];
                phase = wrapPhase(phase);
            }
            break;
            
        case OscillatorType::FAST_SINE:
            for (int i = quantumFrameOffset; i < nonSilentFramesToProcess; ++i)
            {
                // burk_fast_sine wants a phase in [-pi, pi]; ours is in [0, 2 pi)
                destP[i] = static_cast<float>(bias[i] + amplitudes[i] * burk_fast_sine(phase > pi ? phase - 2.0 * pi : phase));
                phase += phaseIncrements[i];
                phase = wrapPhase(phase);
            }
            break;
            
        case OscillatorType::SQUARE:
        case OscillatorType::SAWTOOTH:
        case OscillatorType::FALLING_SAWTOOTH:
        case OscillatorType::TRIANGLE:
        case OscillatorType::CUSTOM:
        {
            // These waveforms have partials up to infinity, so they are rendered from
            // band-limited tables rather than from their ideal shape, which aliases.
            if (type == OscillatorType::CUSTOM)
            {
                m_renderWave = std::atomic_load(&m_customWave);
                m_renderWaveType = type;
            }
            else if (!m_renderWave || m_renderWaveType != type || m_renderWaveSampleRate != sample_rate)
            {
                // Normally already built, by setType(), on the calling thread.
                m_renderWave = prepareWaveTable(type, sample_rate);
                m_renderWaveType = type;
                m_renderWaveSampleRate = sample_rate;
            }

            if (!m_renderWave)
            {
                outputBus->zero();
                return;
            }

            renderWaveTable(*m_renderWave, sample_rate, type == OscillatorType::FALLING_SAWTOOTH ? -1.f : 1.f,
                            phaseIncrements, amplitudes, bias, destP, quantumFrameOffset, nonSilentFramesToProcess);
            break;
        }

        default:
            // OSCILLATOR_NONE
            outputBus->zero();
            return;

    }
    
    outputBus->clearSilentFlag();
}

void OscillatorNode::process(ContextRenderLock & r, int bufferSize)
{
    process_oscillator(r, bufferSize, _self->_scheduler._renderOffset, _self->_scheduler._renderLength);
}

bool OscillatorNode::propagatesSilence(ContextRenderLock & r) const
{
    return !isPlayingOrScheduled() || hasFinished();
}
