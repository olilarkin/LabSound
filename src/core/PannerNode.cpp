// License: BSD 2 Clause
// Copyright (C) 2010, Google Inc. All rights reserved.
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include <cfloat>
#include "LabSound/core/PannerNode.h"

#include "LabSound/core/AudioBus.h"
#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/core/AudioSetting.h"
#include "LabSound/core/Macros.h"
#include "LabSound/core/SampledAudioNode.h"
#include "LabSound/extended/AudioContextLock.h"
#include "LabSound/extended/Registry.h"

#include "internal/Assertions.h"
#include "internal/Cone.h"
#include "internal/Distance.h"
#include "internal/EqualPowerPanner.h"
#include "internal/HRTFDatabase.h"
#include "internal/HRTFPanner.h"
#include "internal/Panner.h"

#include <algorithm>
#include <stdexcept>
using namespace std;

namespace lab
{

template <typename T>
static void fixNANs(T & x)
{
    if (std::isnan(T(x)) || std::isinf(x))
        x = T(0);
}


static char const * const s_distance_models[lab::DistanceEffect::ModelType::_Count + 1] = {
    "Linear", "Inverse", "Exponential", nullptr};
static char const * const s_panning_models[lab::PanningModel::_PanningModeCount + 1] = {
    "None", "EqualPower", "HRTF", nullptr};

static AudioParamDescriptor s_pDesc[] = {
    {"orientationX", "OR X", 1.f,    -FLT_MAX,    FLT_MAX},
    {"orientationY", "OR Y", 0.f,    -FLT_MAX,    FLT_MAX},
    {"orientationZ", "OR Z", 0.f,    -FLT_MAX,    FLT_MAX},
    {"velocityX",    "VELX", 0.f, -1000.f, 1000.f},
    {"velocityY",    "VELY", 0.f, -1000.f, 1000.f},
    {"velocityZ",    "VELZ", 0.f, -1000.f, 1000.f},
    {"positionX",    "POSX", 0.f,    -FLT_MAX,  FLT_MAX},
    {"positionY",    "POSY", 0.f,    -FLT_MAX,  FLT_MAX},
    {"positionZ",    "POSZ", 0.f,    -FLT_MAX,  FLT_MAX},
    {"distanceGain", "DGAN", 1.0,     0.0,    1.0},
    {"coneGain",     "CGAN", 1.0,     0.0,    1.0},
    nullptr};

static AudioSettingDescriptor s_sDesc[] = {
    {"distanceModel",  "DSTM", SettingType::Enum, s_distance_models},
    {"refDistance",    "REFD", SettingType::Float},
    {"maxDistance",    "MAXD", SettingType::Float},
    {"rolloffFactor",  "ROLL", SettingType::Float},
    {"coneInnerAngle", "CONI", SettingType::Float},
    {"coneOuterAngle", "CONO", SettingType::Float},
    {"panningMode",    "PANM", SettingType::Enum, s_panning_models},
    nullptr};

AudioNodeDescriptor * PannerNode::desc()
{
    static AudioNodeDescriptor d {s_pDesc, s_sDesc, 2};
    return &d;
}

PannerNode::PannerNode(AudioContext & ac)
: AudioNode(ac, *desc())
, m_sampleRate(ac.sampleRate())
{
    /// @TODO in the future a panner could be multi-channel beyond stereo
    addInput(unique_ptr<AudioNodeInput>(new AudioNodeInput(this)));
    
    m_orientationX = param("orientationX");
    m_orientationY = param("orientationY");
    m_orientationZ = param("orientationZ");
    m_velocityX = param("velocityX");
    m_velocityY = param("velocityY");
    m_velocityZ = param("velocityZ");
    m_positionX = param("positionX");
    m_positionY = param("positionY");
    m_positionZ = param("positionZ");
    m_distanceGain = param("distanceGain");
    m_coneGain = param("coneGain");
    m_distanceModel = setting("distanceModel");
    m_refDistance = setting("refDistance");
    m_maxDistance = setting("maxDistance");
    m_rolloffFactor = setting("rolloffFactor");
    m_coneInnerAngle = setting("coneInnerAngle");
    m_coneOuterAngle = setting("coneOuterAngle");
    m_panningModel = setting("panningMode");

    m_distanceEffect.reset(new DistanceEffect());
    m_coneEffect.reset(new ConeEffect());

    // The settings must start out holding the values the effects actually use.
    // AudioSetting ignores a set to the value it already holds, so a setting left
    // at zero would silently swallow e.g. setRolloffFactor(0) or
    // setDistanceModel(LINEAR_DISTANCE) on a new node.
    m_distanceModel->setUint32(static_cast<uint32_t>(m_distanceEffect->model()), false);
    m_refDistance->setFloat(static_cast<float>(m_distanceEffect->refDistance()), false);
    m_maxDistance->setFloat(static_cast<float>(m_distanceEffect->maxDistance()), false);
    m_rolloffFactor->setFloat(static_cast<float>(m_distanceEffect->rolloffFactor()), false);
    m_coneInnerAngle->setFloat(static_cast<float>(m_coneEffect->innerAngle()), false);
    m_coneOuterAngle->setFloat(static_cast<float>(m_coneEffect->outerAngle()), false);

    m_distanceModel->setValueChanged(
        [this]() {
            DistanceEffect::ModelType model(static_cast<DistanceEffect::ModelType>(m_distanceModel->valueUint32()));
            switch (model)
            {
                case DistanceEffect::ModelLinear:
                case DistanceEffect::ModelInverse:
                case DistanceEffect::ModelExponential:
                    m_distanceEffect->setModel(model, true);
                    break;

                default:
                    throw std::invalid_argument("invalid distance model");
                    break;
            }
        });

    m_refDistance->setValueChanged(
        [this]() {
            m_distanceEffect->setRefDistance(m_refDistance->valueFloat());
        });

    m_maxDistance->setValueChanged(
        [this]() {
            m_distanceEffect->setMaxDistance(m_maxDistance->valueFloat());
        });

    m_rolloffFactor->setValueChanged(
        [this]() {
            m_distanceEffect->setRolloffFactor(m_rolloffFactor->valueFloat());
        });

    m_coneInnerAngle->setValueChanged(
        [this]() {
            m_coneEffect->setInnerAngle(m_coneInnerAngle->valueFloat());
        });

    m_coneOuterAngle->setValueChanged(
        [this]() {
            m_coneEffect->setOuterAngle(m_coneOuterAngle->valueFloat());
        });

    m_panningModel->setUint32(static_cast<uint32_t>(EQUALPOWER));
    m_panningModel->setValueChanged(
        [this]() {
            setPanningModel(static_cast<PanningModel>(m_panningModel->valueUint32()));
        });

    // Node-specific default mixing rules.
    _self->m_channelCount = 2;
    _self->m_channelCountMode = ChannelCountMode::ClampedMax;
    _self->m_channelCountLimit = 2;
    _self->m_maxModeNotAllowed = true;
    _self->m_channelInterpretation = ChannelInterpretation::Speakers;

    initialize();
}

PannerNode::~PannerNode()
{
    uninitialize();
}

void PannerNode::initialize()
{
    if (isInitialized()) return;

    m_equalPowerPanner.reset(new EqualPowerPanner(m_sampleRate));
    if (static_cast<PanningModel>(m_panningModel->valueUint32()) == PanningModel::HRTF)
        ensureHrtfPanner(true);

    AudioNode::initialize();
}

// Make sure the HRTF panner exists. The render thread does not wait for the lock:
// it tries again in the next quantum.
bool PannerNode::ensureHrtfPanner(bool wait)
{
    if (m_hrtfPannerReady.load())
        return true;

    std::unique_lock<std::mutex> lock(m_pannerMutex, std::defer_lock);
    if (wait)
        lock.lock();
    else if (!lock.try_lock())
        return false;

    if (!m_hrtfPanner)
        m_hrtfPanner.reset(new HRTFPanner(m_sampleRate));
    m_hrtfPannerReady = m_hrtfPanner.get();
    return true;
}

void PannerNode::uninitialize()
{
    if (!isInitialized())
        return;

    {
        std::lock_guard<std::mutex> lock(m_pannerMutex);
        m_panner = nullptr;
        m_hrtfPannerReady = nullptr;
        m_hrtfPanner.reset();
        m_equalPowerPanner.reset();
    }

    AudioNode::uninitialize();
}

void PannerNode::setOrientation(const FloatPoint3D & fwd)
{
    m_orientationX->setValue(fwd.x);
    m_orientationY->setValue(fwd.y);
    m_orientationZ->setValue(fwd.z);
}

void PannerNode::setPosition(const FloatPoint3D & position)
{
    m_positionX->setValue(position.x);
    m_positionY->setValue(position.y);
    m_positionZ->setValue(position.z);
}

void PannerNode::setVelocity(const FloatPoint3D & velocity)
{
    m_velocityX->setValue(velocity.x);
    m_velocityY->setValue(velocity.y);
    m_velocityZ->setValue(velocity.z);
}

void PannerNode::process(ContextRenderLock & r, int bufferSize)
{
    AudioBus * destination = output(0)->bus(r);

    if (!isInitialized() || !input(0)->isConnected())
    {
        destination->zero();
        return;
    }

    AudioBus * source = input(0)->bus(r);

    if (!source)
    {
        destination->zero();
        return;
    }

    PanningModel curr = static_cast<PanningModel>(m_panningModel->valueUint32());
    auto db = r.context()->hrtfDatabaseLoader();
    if (curr == PanningModel::HRTF) {
        if (!db) {
            destination->zero();
            return;
        }
        if (!db->isLoaded()) {
            if (r.context()->isOfflineContext()) {
                // HRTFDatabase should be loaded before proceeding for offline audio context
                if (db)
                    db->waitForLoaderThreadCompletion();
            }
            else {
                destination->zero();
                return;
            }
        }

        // (normally made by setPanningModel; here only if the model was changed
        // through its setting)
        ensureHrtfPanner(false);
    }

    // The panner for the current model. Coming to it from the other one, it
    // starts afresh.
    {
        Panner * panner = curr == PanningModel::HRTF ? m_hrtfPannerReady.load() : m_equalPowerPanner.get();
        if (panner != m_panner)
        {
            if (panner)
                panner->reset();
            m_panner = panner;
        }
    }

    if (!m_panner)
    {
        destination->zero();
        return;
    }


    // The positions and orientations of the panner and of the listener are a-rate
    // parameters. When any of them is automated or driven by a signal, the
    // equal-power model is evaluated for every sample frame. (The HRTF model
    // cross-fades between measured responses and is evaluated once per quantum.)
    if (curr == PanningModel::EQUALPOWER && bufferSize <= AudioNode::ProcessingSizeInFrames
        && destination->numberOfChannels() == 2
        && (source->numberOfChannels() == 1 || source->numberOfChannels() == 2)
        && processSampleAccurate(r, source, destination, bufferSize))
    {
        return;
    }

    // Apply the panning effect.
    double azimuth;
    double elevation;
    getAzimuthElevation(r, &azimuth, &elevation);
    
    m_panner->pan(r, azimuth, elevation,
                  *source, *destination,
                  _self->_scheduler._renderOffset, _self->_scheduler._renderLength);

    // With automated positions or orientations the distance and cone gains are
    // computed for every sample frame, for the HRTF model too. (Its direction is
    // per quantum by nature: it picks a measured response for the quantum and
    // cross-fades to it from the previous one.)
    if (bufferSize > 0 && bufferSize <= AudioNode::ProcessingSizeInFrames)
    {
        float gainValues[AudioNode::ProcessingSizeInFrames];
        if (sampleAccurateGains(r, gainValues, bufferSize))
        {
            destination->copyWithSampleAccurateGainValuesFrom(*destination, gainValues, bufferSize);
            m_lastGain = gainValues[bufferSize - 1];
            return;
        }
    }

    // Get the distance and cone gain.
    float totalGain = distanceConeGain(r);

    // Snap to desired gain at the beginning.
    if (m_lastGain == -1.f)
        m_lastGain = totalGain;

    // Apply the gain in place. It is computed once per quantum; move linearly from
    // the previous quantum's gain across this quantum and arrive exactly at its
    // end, rather than chasing it with an exponential de-zipper.
    if (bufferSize > 0 && bufferSize <= AudioNode::ProcessingSizeInFrames)
    {
        float gainValues[AudioNode::ProcessingSizeInFrames];
        const float step = (totalGain - m_lastGain) / static_cast<float>(bufferSize);
        float g = m_lastGain;
        for (int i = 0; i < bufferSize; ++i)
        {
            g += step;
            gainValues[i] = g;
        }
        gainValues[bufferSize - 1] = totalGain;
        destination->copyWithSampleAccurateGainValuesFrom(*destination, gainValues, bufferSize);
        m_lastGain = totalGain;
    }
    else
    {
        m_lastGain = totalGain;
        destination->copyWithGainFrom(*destination, &m_lastGain, totalGain);
    }
}

void PannerNode::reset(ContextRenderLock &)
{
    m_lastGain = -1.0;  // force to snap to initial gain
    if (m_panner)
        m_panner->reset();
}

PanningModel PannerNode::panningModel() const
{
    return static_cast<PanningModel>(m_panningModel->valueUint32());
}

void PannerNode::setPanningModel(PanningModel model)
{
    if (model != PanningModel::EQUALPOWER && model != PanningModel::HRTF)
        throw std::invalid_argument("Unknown panning model specified");

    ASSERT(m_sampleRate);

    // Only say which model to use: process() switches to its panner at the start
    // of a quantum. (This used to replace the panner object here, while the render
    // thread might be using it.) The HRTF panner is made here, off the render
    // thread, the first time it is asked for.
    if (model == PanningModel::HRTF)
        ensureHrtfPanner(true);
    m_panningModel->setUint32(static_cast<uint32_t>(model));
}

void PannerNode::setDistanceModel(DistanceModel model)
{
    m_distanceModel->setUint32(static_cast<uint32_t>(model));
}
PannerNode::DistanceModel PannerNode::distanceModel()
{
    return static_cast<PannerNode::DistanceModel>(m_distanceModel->valueUint32());
}

// The azimuth and elevation, in degrees, of a source as the listener hears it.
static void azimuthElevation(FloatPoint3D listenerPosition, FloatPoint3D sourceListener,
                             FloatPoint3D listenerForward, FloatPoint3D listenerUp,
                             double * outAzimuth, double * outElevation)
{
    double azimuth = 0.0;

    sourceListener = sourceListener - listenerPosition;

    // The test has to come before normalising: normalising a zero vector yields
    // NaNs, which is_zero() does not recognise.
    if (is_zero(sourceListener))
    {
        // degenerate case if source and listener are at the same point
        if (outAzimuth)
            *outAzimuth = 0.0;
        if (outElevation)
            *outElevation = 0.0;
        return;
    }

    sourceListener = normalize(sourceListener);

    // Align axes
    FloatPoint3D listenerFront = normalize(listenerForward);

    FloatPoint3D listenerRight = cross(listenerFront, listenerUp);

    // listenerFront is NaN when the forward vector is zero, hence the negated test.
    if (!(magnitude(listenerRight) > 0.f))
    {
        // degenerate case: forward and up are linearly dependent (or zero), so
        // "right" cannot be determined
        if (outAzimuth)
            *outAzimuth = 0.0;
        if (outElevation)
            *outElevation = 0.0;
        return;
    }

    listenerRight = normalize(listenerRight);
    FloatPoint3D up = cross(listenerRight, listenerFront);

    float upProjection = dot(sourceListener, up);

    FloatPoint3D projectedSource = normalize(sourceListener - upProjection * up);

    azimuth = 180.0 * acos(dot(projectedSource, listenerRight)) / static_cast<double>(LAB_PI);
    fixNANs(azimuth);  // avoid illegal values

    // Source in front or behind the listener
    double frontBack = dot(projectedSource, listenerFront);
    if (frontBack < 0.0)
        azimuth = 360.0 - azimuth;

    // Make azimuth relative to "front" and not "right" listener vector
    if ((azimuth >= 0.0) && (azimuth <= 270.0))
        azimuth = 90.0 - azimuth;
    else
        azimuth = 450.0 - azimuth;

    // Elevation
    double elevation = 90.0 - 180.0 * acos(dot(sourceListener, up)) / static_cast<double>(LAB_PI);
    fixNANs(elevation);  // avoid illegal values

    if (elevation > 90.0)
        elevation = 180.0 - elevation;
    else if (elevation < -90.0)
        elevation = -180.0 - elevation;

    if (outAzimuth)
        *outAzimuth = azimuth;
    if (outElevation)
        *outElevation = elevation;
}

void PannerNode::getAzimuthElevation(ContextRenderLock & r, double * outAzimuth, double * outElevation)
{
    auto listener = r.context()->listener();

    // one value per quantum; process() uses the per-sample path instead when any
    // of these is automated or driven by a signal
    FloatPoint3D listenerPosition = {
        listener->positionX()->finalValue(r),
        listener->positionY()->finalValue(r),
        listener->positionZ()->finalValue(r)};

    FloatPoint3D sourcePosition = {
        positionX()->finalValue(r),
        positionY()->finalValue(r),
        positionZ()->finalValue(r)};

    FloatPoint3D listenerForward = {
        listener->forwardX()->finalValue(r),
        listener->forwardY()->finalValue(r),
        listener->forwardZ()->finalValue(r)};

    FloatPoint3D listenerUp = {
        listener->upX()->finalValue(r),
        listener->upY()->finalValue(r),
        listener->upZ()->finalValue(r)};

    azimuthElevation(listenerPosition, sourcePosition, listenerForward, listenerUp, outAzimuth, outElevation);
}

float PannerNode::dopplerRate(ContextRenderLock & r)
{
    double dopplerShift = 1.0;

    auto listener = r.context()->listener();

    // FIXME: optimize for case when neither source nor listener has changed...
    /// @fixme these values should be per sample, not per quantum
    double dopplerFactor = listener->dopplerFactor()->finalValue(r);

    if (dopplerFactor > 0.0)
    {
        /// @fixme should be a setting
        double speedOfSound = listener->speedOfSound()->finalValue(r);

        /// @fixme these values should be per sample, not per quantum
        const FloatPoint3D sourceVelocity = {
            velocityX()->finalValue(r),
            velocityY()->finalValue(r),
            velocityZ()->finalValue(r)};
        /// @fixme these values should be per sample, not per quantum
        const FloatPoint3D listenerVelocity = {
            listener->velocityX()->finalValue(r),
            listener->velocityY()->finalValue(r),
            listener->velocityZ()->finalValue(r)};

        // Don't bother if both source and listener have no velocity
        bool sourceHasVelocity = !is_zero(sourceVelocity);
        bool listenerHasVelocity = !is_zero(listenerVelocity);

        if (sourceHasVelocity || listenerHasVelocity)
        {
            // Calculate the source to listener vector
            /// @fixme these values should be per sample, not per quantum
            FloatPoint3D listenerPosition = {
                listener->positionX()->finalValue(r),
                listener->positionY()->finalValue(r),
                listener->positionZ()->finalValue(r)};

            /// @fixme these values should be per sample, not per quantum
            FloatPoint3D sourceToListener = {
                positionX()->finalValue(r),
                positionY()->finalValue(r),
                positionZ()->finalValue(r)};

            sourceToListener = sourceToListener - listenerPosition;

            double sourceListenerMagnitude = magnitude(sourceToListener);

            double listenerProjection = dot(sourceToListener, listenerVelocity) / sourceListenerMagnitude;
            double sourceProjection = dot(sourceToListener, sourceVelocity) / sourceListenerMagnitude;

            listenerProjection = -listenerProjection;
            sourceProjection = -sourceProjection;

            double scaledSpeedOfSound = speedOfSound / dopplerFactor;
            listenerProjection = min(listenerProjection, scaledSpeedOfSound);
            sourceProjection = min(sourceProjection, scaledSpeedOfSound);

            dopplerShift = ((speedOfSound - dopplerFactor * listenerProjection) / (speedOfSound - dopplerFactor * sourceProjection));
            fixNANs(dopplerShift);  // avoid illegal values

            // Limit the pitch shifting to 4 octaves up and 3 octaves down.
            if (dopplerShift > 16.0)
                dopplerShift = 16.0;
            else if (dopplerShift < 0.125)
                dopplerShift = 0.125;
        }
    }

    return static_cast<float>(dopplerShift);
}

// The product of the distance and cone gains for every frame of the quantum.
// Returns false, having done nothing, if none of the positions and orientations
// they depend on varies within the quantum.
bool PannerNode::sampleAccurateGains(ContextRenderLock & r, float * gains, int bufferSize)
{
    auto listener = r.context()->listener();

    std::shared_ptr<AudioParam> params[9] = {
        positionX(), positionY(), positionZ(),
        orientationX(), orientationY(), orientationZ(),
        listener->positionX(), listener->positionY(), listener->positionZ()};

    bool any = false;
    for (auto & p : params)
        any = any || (p && p->hasSampleAccurateValues());
    if (!any)
        return false;

    float values[9][AudioNode::ProcessingSizeInFrames];
    for (int p = 0; p < 9; ++p)
    {
        if (params[p]->hasSampleAccurateValues())
            params[p]->calculateSampleAccurateValues(r, values[p], bufferSize);
        else
            std::fill(values[p], values[p] + bufferSize, params[p]->finalValue(r));
    }

    double distanceGain = 1, coneGain = 1;
    for (int i = 0; i < bufferSize; ++i)
    {
        bool moved = i == 0;
        for (int p = 0; p < 9 && !moved; ++p)
            moved = values[p][i] != values[p][i - 1];

        if (moved)
        {
            const FloatPoint3D position = {values[0][i], values[1][i], values[2][i]};
            const FloatPoint3D orientation = {values[3][i], values[4][i], values[5][i]};
            const FloatPoint3D listenerPosition = {values[6][i], values[7][i], values[8][i]};
            distanceGain = m_distanceEffect->gain(magnitude(position - listenerPosition));
            coneGain = m_coneEffect->gain(position, orientation, listenerPosition);
        }
        gains[i] = static_cast<float>(distanceGain * coneGain);
    }

    m_distanceGain->setValue(static_cast<float>(distanceGain));
    m_coneGain->setValue(static_cast<float>(coneGain));
    return true;
}

// Equal-power panning with every position and orientation evaluated per sample
// frame. Returns false, having done nothing, if none of them varies within the
// quantum.
bool PannerNode::processSampleAccurate(ContextRenderLock & r, AudioBus * source, AudioBus * destination, int bufferSize)
{
    auto listener = r.context()->listener();

    std::shared_ptr<AudioParam> params[15] = {
        positionX(), positionY(), positionZ(),
        orientationX(), orientationY(), orientationZ(),
        listener->positionX(), listener->positionY(), listener->positionZ(),
        listener->forwardX(), listener->forwardY(), listener->forwardZ(),
        listener->upX(), listener->upY(), listener->upZ()};

    bool any = false;
    for (auto & p : params)
        any = any || (p && p->hasSampleAccurateValues());
    if (!any)
        return false;

    float values[15][AudioNode::ProcessingSizeInFrames];
    for (int p = 0; p < 15; ++p)
    {
        if (params[p]->hasSampleAccurateValues())
            params[p]->calculateSampleAccurateValues(r, values[p], bufferSize);
        else
            std::fill(values[p], values[p] + bufferSize, params[p]->finalValue(r));
    }

    const int offset = _self->_scheduler._renderOffset;
    const int end = std::min(bufferSize, offset + _self->_scheduler._renderLength);
    const bool mono = source->numberOfChannels() == 1;

    const float * sourceL = source->channelByType(Channel::Left)->data();
    const float * sourceR = mono ? sourceL : source->channelByType(Channel::Right)->data();
    float * destinationL = destination->channelByType(Channel::Left)->mutableData();
    float * destinationR = destination->channelByType(Channel::Right)->mutableData();
    if (!sourceL || !sourceR || !destinationL || !destinationR)
        return false;

    double gainL = 0, gainR = 0, totalGain = 1, distanceGain = 1, coneGain = 1;
    bool leftHalf = true;  // the azimuth, folded to the front, is to the left

    for (int i = offset; i < end; ++i)
    {
        // the geometry is only worked out again when something has moved
        bool moved = i == offset;
        for (int p = 0; p < 15 && !moved; ++p)
            moved = values[p][i] != values[p][i - 1];

        if (moved)
        {
            const FloatPoint3D position = {values[0][i], values[1][i], values[2][i]};
            const FloatPoint3D orientation = {values[3][i], values[4][i], values[5][i]};
            const FloatPoint3D listenerPosition = {values[6][i], values[7][i], values[8][i]};
            const FloatPoint3D listenerForward = {values[9][i], values[10][i], values[11][i]};
            const FloatPoint3D listenerUp = {values[12][i], values[13][i], values[14][i]};

            double azimuth = 0, elevation = 0;
            azimuthElevation(listenerPosition, position, listenerForward, listenerUp, &azimuth, &elevation);

            // as in EqualPowerPanner: clamp, then alias the azimuths behind the
            // listener to the front
            azimuth = std::max(-180.0, std::min(180.0, azimuth));
            if (azimuth < -90)
                azimuth = -180 - azimuth;
            else if (azimuth > 90)
                azimuth = 180 - azimuth;

            leftHalf = azimuth <= 0;
            double panPosition;
            if (mono)
                panPosition = (azimuth + 90) / 180;
            else
                panPosition = leftHalf ? (azimuth + 90) / 90 : azimuth / 90;

            gainL = cos(0.5 * static_cast<double>(LAB_PI) * panPosition);
            gainR = sin(0.5 * static_cast<double>(LAB_PI) * panPosition);

            distanceGain = m_distanceEffect->gain(magnitude(position - listenerPosition));
            coneGain = m_coneEffect->gain(position, orientation, listenerPosition);
            totalGain = distanceGain * coneGain;
        }

        const float inputL = sourceL[i];
        const float inputR = sourceR[i];
        if (mono)
        {
            destinationL[i] = static_cast<float>(inputL * gainL * totalGain);
            destinationR[i] = static_cast<float>(inputL * gainR * totalGain);
        }
        else if (leftHalf)
        {
            destinationL[i] = static_cast<float>((inputL + inputR * gainL) * totalGain);
            destinationR[i] = static_cast<float>(inputR * gainR * totalGain);
        }
        else
        {
            destinationL[i] = static_cast<float>(inputL * gainL * totalGain);
            destinationR[i] = static_cast<float>((inputR + inputL * gainR) * totalGain);
        }
    }

    destination->clearSilentFlag();

    // leave the per-quantum path, should it take over, where this one ended
    m_lastGain = static_cast<float>(totalGain);
    m_distanceGain->setValue(static_cast<float>(distanceGain));
    m_coneGain->setValue(static_cast<float>(coneGain));
    if (m_panner)
        m_panner->reset();

    return true;
}

float PannerNode::distanceConeGain(ContextRenderLock & r)
{
    auto listener = r.context()->listener();

    /// @fixme these values should be per sample, not per quantum
    FloatPoint3D listenerPosition = {
        listener->positionX()->finalValue(r),
        listener->positionY()->finalValue(r),
        listener->positionZ()->finalValue(r)};

    /// @fixme these values should be per sample, not per quantum
    FloatPoint3D position = {
        positionX()->finalValue(r),
        positionY()->finalValue(r),
        positionZ()->finalValue(r)};

    double listenerDistance = magnitude(position - listenerPosition);  // "distanceTo"

    double distanceGain = m_distanceEffect->gain(listenerDistance);

    m_distanceGain->setValue(static_cast<float>(distanceGain));

    // FIXME: could optimize by caching coneGain

    /// @fixme these values should be per sample, not per quantum
    FloatPoint3D orientation = {
        orientationX()->finalValue(r),
        orientationY()->finalValue(r),
        orientationZ()->finalValue(r)};

    double coneGain = m_coneEffect->gain(position, orientation, listenerPosition);

    m_coneGain->setValue(static_cast<float>(coneGain));

    return float(distanceGain * coneGain);
}

void PannerNode::notifyAudioSourcesConnectedToNode(ContextRenderLock & r, AudioNode * node)
{
    ASSERT(node);
    if (!node)
        return;

    // Go through all inputs to this node.
    for (int i = 0; i < node->numberOfInputs(); ++i)
    {
        auto input = node->input(i);

        // For each input, go through all of its connections, looking for SampledAudioNodes.
        for (int j = 0; j < input->numberOfRenderingConnections(r); ++j)
        {
            auto connectedOutput = input->renderingOutput(r, j);
            AudioNode * connectedNode = connectedOutput->sourceNode();
            notifyAudioSourcesConnectedToNode(r, connectedNode);  // recurse
        }
    }
}

float PannerNode::refDistance()
{
    return static_cast<float>(m_distanceEffect->refDistance());
}
void PannerNode::setRefDistance(float refDistance)
{
    // RangeError in the specification
    if (!(refDistance >= 0))
        throw std::out_of_range("PannerNode: refDistance must not be negative");
    m_refDistance->setFloat(refDistance);
}

float PannerNode::maxDistance()
{
    return static_cast<float>(m_distanceEffect->maxDistance());
}
void PannerNode::setMaxDistance(float maxDistance)
{
    // RangeError in the specification
    if (!(maxDistance > 0))
        throw std::out_of_range("PannerNode: maxDistance must be positive");
    m_maxDistance->setFloat(maxDistance);
}

float PannerNode::rolloffFactor()
{
    return static_cast<float>(m_distanceEffect->rolloffFactor());
}
void PannerNode::setRolloffFactor(float rolloffFactor)
{
    // RangeError in the specification
    if (!(rolloffFactor >= 0))
        throw std::out_of_range("PannerNode: rolloffFactor must not be negative");
    m_rolloffFactor->setFloat(rolloffFactor);
}

float PannerNode::coneInnerAngle() const
{
    return static_cast<float>(m_coneEffect->innerAngle());
}
void PannerNode::setConeInnerAngle(float angle)
{
    m_coneInnerAngle->setFloat(angle);
}

float PannerNode::coneOuterAngle() const
{
    return static_cast<float>(m_coneEffect->outerAngle());
}
void PannerNode::setConeOuterAngle(float angle)
{
    m_coneOuterAngle->setFloat(angle);
}

float PannerNode::coneOuterGain() const
{
    return static_cast<float>(m_coneEffect->outerGain());
}
void PannerNode::setConeOuterGain(float angle)
{
    // InvalidStateError in the specification
    if (!(angle >= 0 && angle <= 1))
        throw std::invalid_argument("PannerNode: coneOuterGain must be between 0 and 1");
    m_coneEffect->setOuterGain(angle);
}

double PannerNode::tailTime(ContextRenderLock & r) const
{
    return m_panner ? m_panner->tailTime(r) : 0;
}
double PannerNode::latencyTime(ContextRenderLock & r) const
{
    return m_panner ? m_panner->latencyTime(r) : 0;
}

}  // namespace lab
