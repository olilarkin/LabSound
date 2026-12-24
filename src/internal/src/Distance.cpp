// License: BSD 3 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "internal/Distance.h"
#include "internal/Assertions.h"

#include <algorithm>
#include <math.h>

using namespace std;

namespace lab
{

DistanceEffect::DistanceEffect()
{
}

double DistanceEffect::gain(double distance)
{
    if (m_model == ModelLinear)
    {
        // The linear model works on d'ref = min(ref, max) and d'max = max(ref, max),
        // with the distance clamped to [d'ref, d'max].
        const double dRef = min(m_refDistance, m_maxDistance);
        const double dMax = max(m_refDistance, m_maxDistance);
        distance = min(distance, dMax);
        if (m_isClamped)
            distance = max(distance, dRef);
        return linearGain(distance);
    }

    // don't go beyond maximum distance
    distance = min(distance, m_maxDistance);

    // if clamped, don't get closer than reference distance
    if (m_isClamped)
        distance = max(distance, m_refDistance);

    switch (m_model)
    {
        default:
        case ModelLinear:
            return linearGain(distance);
        case ModelInverse:
            return inverseGain(distance);
        case ModelExponential:
            return exponentialGain(distance);
    }
    ASSERT_NOT_REACHED();
    return 0.0;
}

double DistanceEffect::linearGain(double distance)
{
    // We want a gain that decreases linearly from d'ref to d'max.
    // The gain is 1 at d'ref.
    // When the reference and maximum distances coincide the spec defines the
    // gain as 1 - rolloffFactor rather than 0/0.
    // The nominal range of rolloffFactor for the linear model is [0, 1].
    const double rolloff = max(0.0, min(1.0, m_rolloffFactor));

    const double dRef = min(m_refDistance, m_maxDistance);
    const double dMax = max(m_refDistance, m_maxDistance);

    if (dMax == dRef)
        return 1.0 - rolloff;

    return (1.0 - rolloff * (distance - dRef) / (dMax - dRef));
}

double DistanceEffect::inverseGain(double distance)
{
    // A zero reference distance gives zero gain, independent of distance and rolloff.
    if (m_refDistance == 0.0)
        return 0.0;

    return m_refDistance / (m_refDistance + m_rolloffFactor * (distance - m_refDistance));
}

double DistanceEffect::exponentialGain(double distance)
{
    // A zero reference distance gives zero gain, independent of distance and rolloff.
    if (m_refDistance == 0.0)
        return 0.0;

    return pow(distance / m_refDistance, -m_rolloffFactor);
}

}  // namespace lab

