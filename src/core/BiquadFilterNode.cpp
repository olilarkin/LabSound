// License: BSD 2 Clause
// Copyright (C) 2011, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include <cfloat>
#include "LabSound/core/BiquadFilterNode.h"
#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/core/AudioSetting.h"
#include "LabSound/extended/AudioContextLock.h"
#include "LabSound/extended/Registry.h"

#include "internal/Biquad.h"
#include <algorithm>

#include <limits>
#include <stdexcept>
#include <vector>
#include <cmath>
namespace lab
{

static char const * const s_filter_types[FilterType::_FilterTypeCount + 1] = {
    "None",
    "Low Pass", "High Pass", "Band Pass", "Low Shelf", "High Shelf", "Peaking", "Notch", "All Pass",
    nullptr};

static AudioParamDescriptor s_bqParams[] = {
    {"frequency", "FREQ", 350.0, 0.0, 100000.0},
    {"Q", "Q   ", 1.0, -FLT_MAX, FLT_MAX},
    {"gain", "GAIN", 0.0, -FLT_MAX, 1541.0},
    {"detune", "DTUN", 0.0, -153600.0, 153600.0},
    nullptr};

static AudioSettingDescriptor s_bqSettings[] = {
    {"type", "TYPE", SettingType::Enum, s_filter_types},
    nullptr};

AudioNodeDescriptor* BiquadFilterNode::desc() {
    static AudioNodeDescriptor d {s_bqParams, s_bqSettings, 1};
    return &d;
}

class BiquadFilterNode::BiquadFilterNodeInternal : public AudioProcessor
{
    friend class BiquadFilterNode;

public:

    BiquadFilterNodeInternal(BiquadFilterNode* self)
        : AudioProcessor()
    {
        m_frequency = self->param("frequency");
        m_q = self->param("Q");
        m_gain = self->param("gain");
        m_detune = self->param("detune");
        m_type = self->setting("type");
        m_type->setEnumeration(static_cast<uint32_t>(FilterType::LOWPASS));
        m_type->setValueChanged([this]() {
            uint32_t type = m_type->valueUint32();
            if (type > static_cast<uint32_t>(FilterType::ALLPASS)) throw std::out_of_range("Filter type exceeds index of known types");
            m_hasJustReset = true;  // reset filter coeffs
        });
    }

    virtual ~BiquadFilterNodeInternal() 
    {
    }

    virtual void initialize() override {}
    virtual void uninitialize() override {}

    virtual void process(ContextRenderLock & r,  const lab::AudioBus * sourceBus, lab::AudioBus * destinationBus, int framesToProcess) override
    {
        int numberOfChannels = std::min(sourceBus->numberOfChannels(), destinationBus->numberOfChannels());
        for (int i = m_filters.size(); i < numberOfChannels; ++i)
        {
            m_filters.emplace_back(std::make_unique<Biquad>());
        }

        checkForDirtyCoefficients(r);

        if (m_hasSampleAccurateValues && framesToProcess <= AudioNode::ProcessingSizeInFrames)
        {
            // The parameters are a-rate: with automation, or a signal connected to
            // one of them, the coefficients are worked out for every sample frame.
            // (A parameter set to k-rate yields one value for the whole quantum.)
            float frequency[AudioNode::ProcessingSizeInFrames];
            float q[AudioNode::ProcessingSizeInFrames];
            float gain[AudioNode::ProcessingSizeInFrames];
            float detune[AudioNode::ProcessingSizeInFrames];
            sampleAccurateValues(r, m_frequency, frequency, framesToProcess);
            sampleAccurateValues(r, m_q, q, framesToProcess);
            sampleAccurateValues(r, m_gain, gain, framesToProcess);
            sampleAccurateValues(r, m_detune, detune, framesToProcess);

            const double nyquist = r.context()->sampleRate() * 0.5;
            bool first = true;
            for (int i = 0; i < framesToProcess; ++i)
            {
                // only redo the trigonometry when something has moved
                if (first || frequency[i] != frequency[i - 1] || q[i] != q[i - 1] || gain[i] != gain[i - 1] || detune[i] != detune[i - 1])
                {
                    double normalizedFrequency = frequency[i] / nyquist;
                    if (detune[i])
                        normalizedFrequency *= std::pow(2.0, detune[i] / 1200.0);
                    setFilterParams(normalizedFrequency, q[i], gain[i]);
                    first = false;
                }

                for (int ch = 0; ch < numberOfChannels; ++ch)
                    m_filters[ch]->process(sourceBus->channel(ch)->data() + i, destinationBus->channel(ch)->mutableData() + i, 1);
            }
            return;
        }

        updateCoefficientsIfNecessary(r, true, false);

        for (int ch = 0; ch < numberOfChannels; ++ch)
        {
            m_filters[ch]->process(sourceBus->channel(ch)->data(), destinationBus->channel(ch)->mutableData(), framesToProcess);
        }
    }

    static void sampleAccurateValues(ContextRenderLock & r, std::shared_ptr<AudioParam> & param, float * values, int count)
    {
        if (param->hasSampleAccurateValues())
            param->calculateSampleAccurateValues(r, values, count);
        else
            std::fill(values, values + count, param->value());
    }

    // Configure all biquad filters with the filter parameters for the current type of filter.
    void setFilterParams(double normalizedFrequency, double q_val, double gain)
    {
        // clang-format off
        for (auto& filter : m_filters)
        {
            switch (m_type->valueUint32())
            {
                case FilterType::LOWPASS:   filter->setLowpassParams(normalizedFrequency, q_val);       break;
                case FilterType::HIGHPASS:  filter->setHighpassParams(normalizedFrequency, q_val);      break;
                case FilterType::BANDPASS:  filter->setBandpassParams(normalizedFrequency, q_val);      break;
                case FilterType::LOWSHELF:  filter->setLowShelfParams(normalizedFrequency, gain);       break;
                case FilterType::HIGHSHELF: filter->setHighShelfParams(normalizedFrequency, gain);      break;
                case FilterType::PEAKING:   filter->setPeakingParams(normalizedFrequency, q_val, gain); break;
                case FilterType::NOTCH:     filter->setNotchParams(normalizedFrequency, q_val);         break;
                case FilterType::ALLPASS:   filter->setAllpassParams(normalizedFrequency, q_val);        break;
                default: break;
            }
        }
        // clang-format on
    }

    virtual void reset() override {}
    // From the filter's poles, which is what decides how long it rings: a fixed
    // 250 ms was far too short for a resonant filter and too long for most.
    // (At most 30 seconds.)
    virtual double tailTime(ContextRenderLock & r) const override
    {
        const double sampleRate = r.context() ? r.context()->sampleRate() : 44100.0;
        if (m_filters.empty() || !(sampleRate > 0))
            return 0;
        return m_filters[0]->tailFrames(30.0 * sampleRate) / sampleRate;
    }
    virtual double latencyTime(ContextRenderLock & r) const override { return 0; }

    // To prevent audio glitches when parameters are changed,
    // dezippering is used to slowly change the parameters.
    // |useSmoothing| implies that we want to update using the
    // smoothed values. Otherwise the final target values are
    // used. If |forceUpdate| is true, we update the coefficients even
    // if they are not dirty. (Used when computing the frequency
    // response.)
    void checkForDirtyCoefficients(ContextRenderLock & r)
    {
        // Deal with smoothing / de-zippering. Start out assuming filter parameters are not changing.
        // The BiquadDSPKernel objects rely on this value to see if they need to re-compute their internal filter coefficients.
        m_filterCoefficientsDirty = false;
        m_hasSampleAccurateValues = false;

        if (m_frequency->hasSampleAccurateValues() || m_q->hasSampleAccurateValues() || m_gain->hasSampleAccurateValues() || m_detune->hasSampleAccurateValues())
        {
            m_filterCoefficientsDirty = true;
            m_hasSampleAccurateValues = true;
        }
        else
        {
            // Snap to exact values first time after reset, then smooth for subsequent changes.
            if (m_hasJustReset)
            {
                m_frequency->resetSmoothedValue();
                m_q->resetSmoothedValue();
                m_gain->resetSmoothedValue();
                m_detune->resetSmoothedValue();
                m_filterCoefficientsDirty = true;
                m_hasJustReset = false;
            }
            else
            {
                // Smooth all of the filter parameters. If they haven't yet converged to their target value then mark coefficients as dirty.
                bool isStable1 = m_frequency->smooth(r);
                bool isStable2 = m_q->smooth(r);
                bool isStable3 = m_gain->smooth(r);
                bool isStable4 = m_detune->smooth(r);
                if (!(isStable1 && isStable2 && isStable3 && isStable4)) m_filterCoefficientsDirty = true;
            }
        }
    }

    void updateCoefficientsIfNecessary(ContextRenderLock & r, bool useSmoothing, bool forceUpdate)
    {
        /* bool isStable1 = */ m_frequency->smooth(r);
        /* bool isStable2 = */ m_q->smooth(r);
        /* bool isStable3 = */ m_gain->smooth(r);
        /* bool isStable4 = */ m_detune->smooth(r);
        
        if (forceUpdate || m_filterCoefficientsDirty)
        {
            double freq;
            double q_val;
            double gain;
            double detune;

            if (m_hasSampleAccurateValues)
            {
                /// @fixme these values should be per sample, not per quantum
                freq = m_frequency->finalValue(r);
                q_val = m_q->finalValue(r);
                gain = m_gain->finalValue(r);
                detune = m_detune->finalValue(r);
            }
            else if (useSmoothing)
            {
                /// @fixme these values should be per sample, not per quantum
                freq = m_frequency->smoothedValue();
                q_val = m_q->smoothedValue();
                gain = m_gain->smoothedValue();
                detune = m_detune->smoothedValue();
            }
            else
            {
                freq = m_frequency->value();
                q_val = m_q->value();
                gain = m_gain->value();
                detune = m_detune->value();
            }

            // Convert from Hertz to normalized frequency 0 -> 1.
            double nyquist = r.context()->sampleRate() * 0.5f;
            double normalizedFrequency = freq / nyquist;

            // Offset frequency by detune
            if (detune)
            {
                normalizedFrequency *= std::pow(2.0, detune / 1200.0);
            }

            setFilterParams(normalizedFrequency, q_val, gain);
        }
    }

    void getFrequencyResponse(ContextRenderLock & r, const std::vector<float> & frequencyHz, std::vector<float> & magResponse, std::vector<float> & phaseResponse)
    {
        // InvalidAccessError in the specification
        if (frequencyHz.size() != magResponse.size() || frequencyHz.size() != phaseResponse.size())
            throw std::invalid_argument("BiquadFilterNode::getFrequencyResponse: the three arrays must have the same length");

        const size_t n = frequencyHz.size();
        if (!n)
            return;

        const float nan = std::numeric_limits<float>::quiet_NaN();
        const double sampleRate = r.context() ? r.context()->sampleRate() : 0;
        if (!(sampleRate > 0))
        {
            std::fill(magResponse.begin(), magResponse.end(), nan);
            std::fill(phaseResponse.begin(), phaseResponse.end(), nan);
            return;
        }

        // A filter with the current parameter values, separate from the ones that
        // are rendering.
        const double nyquist = sampleRate * 0.5;
        double normalizedFrequency = m_frequency->value() / nyquist;
        const double detune = m_detune->value();
        if (detune)
            normalizedFrequency *= std::pow(2.0, detune / 1200.0);
        const double q_val = m_q->value();
        const double gain = m_gain->value();

        Biquad filter;
        // clang-format off
        switch (m_type->valueUint32())
        {
            case FilterType::LOWPASS:   filter.setLowpassParams(normalizedFrequency, q_val);       break;
            case FilterType::HIGHPASS:  filter.setHighpassParams(normalizedFrequency, q_val);      break;
            case FilterType::BANDPASS:  filter.setBandpassParams(normalizedFrequency, q_val);      break;
            case FilterType::LOWSHELF:  filter.setLowShelfParams(normalizedFrequency, gain);       break;
            case FilterType::HIGHSHELF: filter.setHighShelfParams(normalizedFrequency, gain);      break;
            case FilterType::PEAKING:   filter.setPeakingParams(normalizedFrequency, q_val, gain); break;
            case FilterType::NOTCH:     filter.setNotchParams(normalizedFrequency, q_val);         break;
            case FilterType::ALLPASS:   filter.setAllpassParams(normalizedFrequency, q_val);       break;
            default: break;
        }
        // clang-format on

        std::vector<float> normalized(n);
        for (size_t k = 0; k < n; ++k)
            normalized[k] = static_cast<float>(frequencyHz[k] / nyquist);

        filter.getFrequencyResponse(n, normalized.data(), magResponse.data(), phaseResponse.data());

        // Frequencies outside [0, Nyquist] have no response.
        for (size_t k = 0; k < n; ++k)
        {
            if (!(frequencyHz[k] >= 0 && frequencyHz[k] <= nyquist))
            {
                magResponse[k] = nan;
                phaseResponse[k] = nan;
            }
        }
    }

    // so DSP kernels know when to re-compute coefficients
    bool m_filterCoefficientsDirty {true};

    // Set to true if any of the filter parameters are sample-accurate.
    bool m_hasSampleAccurateValues {false};

    bool m_hasJustReset {true};

    std::shared_ptr<AudioSetting> m_type;
    std::shared_ptr<AudioParam> m_frequency;
    std::shared_ptr<AudioParam> m_q;
    std::shared_ptr<AudioParam> m_gain;
    std::shared_ptr<AudioParam> m_detune;

    std::vector<std::unique_ptr<Biquad>> m_filters;
};
 
BiquadFilterNode::BiquadFilterNode(AudioContext & ac)
    : AudioBasicProcessorNode(ac, *desc())
{
    biquad_impl = new BiquadFilterNodeInternal(this);
    m_processor.reset(biquad_impl);
    initialize();
}

BiquadFilterNode::~BiquadFilterNode()
{
    if (isInitialized()) uninitialize();
}

void BiquadFilterNode::setType(FilterType type)
{
    biquad_impl->m_type->setUint32(uint32_t(type));
}

void BiquadFilterNode::getFrequencyResponse(ContextRenderLock & r, const std::vector<float> & frequencyHz, std::vector<float> & magResponse, std::vector<float> & phaseResponse)
{
    biquad_impl->getFrequencyResponse(r, frequencyHz, magResponse, phaseResponse);
}

FilterType BiquadFilterNode::type() const
{
    return (FilterType) biquad_impl->m_type->valueUint32();
}

std::shared_ptr<AudioParam> BiquadFilterNode::frequency()
{
    return biquad_impl->m_frequency;
}

std::shared_ptr<AudioParam> BiquadFilterNode::q()
{
    return biquad_impl->m_q;
}

std::shared_ptr<AudioParam> BiquadFilterNode::gain()
{
    return biquad_impl->m_gain;
}

std::shared_ptr<AudioParam> BiquadFilterNode::detune()
{
    return biquad_impl->m_detune;
}

}  // namespace lab
