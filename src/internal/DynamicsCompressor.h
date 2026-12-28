// License: BSD 3 Clause
// Copyright (C) 2011, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#ifndef DynamicsCompressor_h
#define DynamicsCompressor_h

#include "LabSound/core/AudioArray.h"

#include "internal/DynamicsCompressorKernel.h"

#include <memory>

namespace lab
{

class AudioBus;

// DynamicsCompressor implements a flexible audio dynamics compression effect such as
// is commonly used in musical production and game audio. It lowers the volume
// of the loudest parts of the signal and raises the volume of the softest parts,
// making the sound richer, fuller, and more controlled.

class DynamicsCompressor
{

public:
    void setMakeupGain(bool automatic, float db) { m_compressor.setMakeupGain(automatic, db); }
    float makeupGainDb() const { return m_compressor.makeupGainDb(); }

    enum
    {
        ParamThreshold,
        ParamKnee,
        ParamRatio,
        ParamAttack,
        ParamRelease,
        ParamPreDelay,
        ParamReleaseZone1,
        ParamReleaseZone2,
        ParamReleaseZone3,
        ParamReleaseZone4,
        ParamPostGain,
        ParamEffectBlend,
        ParamReduction,
        ParamLast
    };

    DynamicsCompressor(unsigned numberOfChannels);

    void process(ContextRenderLock &, const AudioBus * sourceBus, AudioBus * destinationBus, int bufferSize, int offset, int count);
    void reset();
    void setNumberOfChannels(unsigned);

    void setParameterValue(unsigned parameterID, float value);
    float parameterValue(unsigned parameterID);

    double tailTime(ContextRenderLock & r) const;
    double latencyTime(ContextRenderLock & r) const;

protected:
    unsigned m_numberOfChannels;

    // m_parameters holds the tweakable compressor parameters.
    float m_parameters[ParamLast];
    void initializeParameters();

    std::unique_ptr<const float * []> m_sourceChannels;
    std::unique_ptr<float * []> m_destinationChannels;

    // The core compressor.
    DynamicsCompressorKernel m_compressor;
};

}  // namespace lab

#endif  // DynamicsCompressor_h
