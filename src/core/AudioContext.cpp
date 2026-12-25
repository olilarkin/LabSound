// License: BSD 2 Clause
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#include "LabSound/core/AudioContext.h"
#include "LabSound/core/AnalyserNode.h"
#include "LabSound/core/AudioDevice.h"
#include "LabSound/core/AudioHardwareInputNode.h"
#include "LabSound/core/AudioListener.h"
#include "LabSound/core/AudioNodeInput.h"
#include "LabSound/core/AudioNodeOutput.h"
#include "LabSound/core/OscillatorNode.h"
#include "internal/HRTFDatabase.h"

#include "LabSound/extended/AudioContextLock.h"

//// for debugging only
#include "LabSound/extended/ADSRNode.h"
//// for debugging only


#include "internal/Assertions.h"

#include "concurrentqueue/concurrentqueue.h"
#include "libnyquist/Encoders.h"

#include <cstring>
#include <assert.h>
#include <queue>
#include <stdio.h>

#include <unordered_map>
#include <mutex>
#include <vector>
namespace lab {

enum class ConnectionOperationKind : int
{
    Disconnect = 0,
    Connect
};

struct PendingNodeConnection
{
    ConnectionOperationKind type;
    std::shared_ptr<AudioNode> destination;
    std::shared_ptr<AudioNode> source;
    int destIndex = 0;
    int srcIndex = 0;
    bool wholeNode = false;  // disconnect every input and output of `destination`
    bool singleOutput = false;  // disconnect everything fed by output srcIndex of `source`

    PendingNodeConnection() = default;
    PendingNodeConnection(ConnectionOperationKind t, std::shared_ptr<AudioNode> d, std::shared_ptr<AudioNode> s_, int di, int si)
    : type(t), destination(d), source(s_), destIndex(di), srcIndex(si) {}
    ~PendingNodeConnection() = default;
};

struct PendingParamConnection
{
    ConnectionOperationKind type;
    std::shared_ptr<AudioParam> destination;
    std::shared_ptr<AudioNode> source;
    int destIndex = 0;

    PendingParamConnection() = default;
    ~PendingParamConnection() = default;
};

struct AudioContext::Internals
{
    Internals(bool a)
        : autoDispatchEvents(a)
    {
    }
    ~Internals() = default;

    // The connections that have been requested, which keep the nodes at both ends
    // alive: a node that is part of the graph must go on working when the caller
    // drops its own reference to it. (The inputs and outputs themselves refer to
    // each other, and to their nodes, without owning them.)
    struct LiveConnection
    {
        std::shared_ptr<AudioNode> destination;  // null for a connection to a parameter
        std::shared_ptr<AudioParam> param;
        std::shared_ptr<AudioNode> source;
        int destIndex = 0;
        int srcIndex = 0;
    };
    std::mutex liveMutex;
    std::vector<LiveConnection> liveConnections;

    // every scheduled source that has ever been connected, for processUnconnectedSources
    std::vector<std::weak_ptr<AudioNode>> startedSources;
    std::unordered_map<AudioNode *, double> inputlessSince;  // used by collectUnreachableNodes
    int quantaUntilCollection = 0;

    void retain(std::shared_ptr<AudioNode> destination, std::shared_ptr<AudioParam> param, std::shared_ptr<AudioNode> source, int destIndex, int srcIndex)
    {
        std::lock_guard<std::mutex> lock(liveMutex);
        for (auto & c : liveConnections)
            if (c.destination == destination && c.param == param && c.source == source && c.destIndex == destIndex && c.srcIndex == srcIndex)
                return;
        liveConnections.push_back({destination, param, source, destIndex, srcIndex});

        // nodes that must be processed even when the graph does not reach them:
        // scheduled sources, and analysers that are being fed
        std::shared_ptr<AudioNode> unreached[2];
        if (source->isScheduledNode())
            unreached[0] = source;
        if (destination && dynamic_cast<AnalyserNode *>(destination.get()))
            unreached[1] = destination;
        for (auto & node : unreached)
        {
            if (!node)
                continue;
            bool known = false;
            for (auto & w : startedSources)
                if (w.lock() == node)
                    known = true;
            if (!known)
                startedSources.push_back(node);
        }
    }

    // Forget the connections that `matches` selects. The nodes they held are
    // returned so that the caller decides where the last reference is dropped.
    template <typename Predicate>
    std::vector<std::shared_ptr<AudioNode>> release(Predicate matches)
    {
        std::vector<std::shared_ptr<AudioNode>> released;
        std::lock_guard<std::mutex> lock(liveMutex);
        for (auto i = liveConnections.begin(); i != liveConnections.end();)
        {
            if (matches(*i))
            {
                if (i->destination) released.push_back(i->destination);
                released.push_back(i->source);
                i = liveConnections.erase(i);
            }
            else
                ++i;
        }
        return released;
    }

    bool autoDispatchEvents;
    moodycamel::ConcurrentQueue<std::function<void()>> enqueuedEvents;
    moodycamel::ConcurrentQueue<PendingNodeConnection> pendingNodeConnections;
    moodycamel::ConcurrentQueue<PendingParamConnection> pendingParamConnections;

    std::shared_ptr<HRTFDatabaseLoader> hrtfDatabaseLoader;

    
    std::vector<float> debugBuffer;
    const int debugBufferCapacity = 1024 * 1024;
    int debugBufferIndex = 0;

    void appendDebugBuffer(AudioBus* bus, int channel, int count)
    {
        if (!bus || bus->numberOfChannels() < channel || !count)
            return;

        if (!debugBuffer.size())
        {
            debugBuffer.resize(debugBufferCapacity);
            memset(debugBuffer.data(), 0, debugBufferCapacity);
        }

        if (debugBufferIndex + count > debugBufferCapacity)
            debugBufferIndex = 0;

        memcpy(debugBuffer.data() + debugBufferIndex, bus->channel(channel)->data(), sizeof(float) * count);
        debugBufferIndex += count;
    }

    void flushDebugBuffer(char const* const wavFilePath)
    {
        if (!debugBufferIndex || !wavFilePath)
            return;

        nqr::AudioData fileData;
        fileData.samples.resize(debugBufferIndex + 32);
        fileData.channelCount = 1;
        float* dst = fileData.samples.data();
        memcpy(dst, debugBuffer.data(), sizeof(float) * debugBufferIndex);
        fileData.sampleRate = static_cast<int>(44100);
        fileData.sourceFormat = nqr::PCM_FLT;
        nqr::EncoderParams params = { 1, nqr::PCM_FLT, nqr::DITHER_NONE };
        int err = nqr::encode_wav_to_disk(params, &fileData, wavFilePath);
        debugBufferIndex = 0;
    }
};

void AudioContext::appendDebugBuffer(AudioBus* bus, int channel, int count)
{
    m_internal->appendDebugBuffer(bus, channel, count);
}

void AudioContext::flushDebugBuffer(char const* const wavFilePath)
{
    m_internal->flushDebugBuffer(wavFilePath);
}


AudioContext::AudioContext(bool isOffline)
    : m_isOfflineContext(isOffline)
{
    static std::atomic<int> id {1};
    m_internal.reset(new AudioContext::Internals(true));
    m_listener.reset(new AudioListener());
    m_audioContextInterface = std::make_shared<AudioContextInterface>(this, id);
    ++id;

    if (isOffline)
        updateThreadShouldRun = 1;
}

AudioContext::AudioContext(bool isOffline, bool autoDispatchEvents)
    : m_isOfflineContext(isOffline)
{
    static std::atomic<int> id {1};
    m_internal.reset(new AudioContext::Internals(autoDispatchEvents));
    m_listener.reset(new AudioListener());
    m_audioContextInterface = std::make_shared<AudioContextInterface>(this, id);
    ++id;

    if (isOffline)
        updateThreadShouldRun = 1;
}

bool AudioContext::isAutodispatchingEvents() const
{
    return m_internal->autoDispatchEvents;
}


AudioContext::~AudioContext()
{
    LOG_TRACE("Begin AudioContext::~AudioContext()");

    updateThreadShouldRun = 0;
    cv.notify_all();

    if (graphUpdateThread.joinable())
        graphUpdateThread.join();

    m_listener.reset();

    uninitialize();

    // nothing renders any more: let go of the graph
    {
        std::vector<Internals::LiveConnection> connections;
        {
            std::lock_guard<std::mutex> lock(m_internal->liveMutex);
            connections.swap(m_internal->liveConnections);
        }
    }

#if USE_ACCELERATE_FFT
    FFTFrame::cleanup();
#endif

    m_audioContextInterface.reset();

    ASSERT(!_contextIsInitialized);
    ASSERT(!m_automaticPullNodes.size());
    ASSERT(!m_renderingAutomaticPullNodes.size());

    LOG_INFO("Finish AudioContext::~AudioContext()");
}

bool AudioContext::loadHrtfDatabase(const std::string & searchPath)
{
    // already loaded for this context
    auto current = m_internal->hrtfDatabaseLoader;
    if (current && current->database() && current->database()->files_found_and_loaded())
        return true;

    // The loader belongs to this context. (It used to be a process-wide singleton
    // that the first context owned: the next context was handed a dangling
    // pointer once that one had gone, and a database at the wrong sample rate
    // while it was still there.) Panner nodes read the context's loader on the
    // render thread, so it is only replaced when there was none or it had failed.
    auto db = std::make_shared<HRTFDatabaseLoader>(sampleRate(), searchPath);
    db->loadAsynchronously();
    db->waitForLoaderThreadCompletion();

    bool loaded = db->database() && db->database()->files_found_and_loaded();
    loaded = loaded && db->database()->numberOfElevations() > 0 && db->database()->numberOfAzimuths() > 0;

    m_internal->hrtfDatabaseLoader = db;
    return loaded;
}

std::shared_ptr<HRTFDatabaseLoader> AudioContext::hrtfDatabaseLoader() const {
    return m_internal->hrtfDatabaseLoader;
}

void AudioContext::lazyInitialize()
{
    if (_contextIsInitialized)
        return;

    // Don't allow the context to initialize a second time after it's already been explicitly uninitialized.
    ASSERT(!m_isAudioThreadFinished);
    if (m_isAudioThreadFinished)
        return;

    if (auto d = _destinationNode.get())
    {
        if (!isOfflineContext())
        {
            // start the device
            d->device()->start();

            // start the audio thread and all audio rendering.
            // The destination node's provideInput() method will now be called repeatedly to render audio.
            // Each time provideInput() is called, a portion of the audio stream is rendered.

            graphUpdateThread = std::thread(&AudioContext::update, this);
        }

        _contextIsInitialized = 1;
        cv.notify_all();
    }
    else
    {
        LOG_ERROR("m_device not specified");
        ASSERT(_destinationNode);
    }
}

void AudioContext::uninitialize()
{
    LOG_TRACE("AudioContext::uninitialize()");

    if (!_contextIsInitialized)
        return;

    // for the case where an Offline AudioDestinationNode needs to update the graph
    // before shutting done
    updateAutomaticPullNodes();

    // This stops the audio thread and all audio rendering.
    if (_destinationNode && _destinationNode->device())
        _destinationNode->device()->stop();

    // Don't allow the context to initialize a second time after it's already been explicitly uninitialized.
    m_isAudioThreadFinished = true;

    updateAutomaticPullNodes();  // added for the case where an NullDeviceNode needs to update the graph

    _contextIsInitialized = 0;
}

bool AudioContext::isInitialized() const
{
    return _contextIsInitialized != 0;
}

void AudioContext::handlePreRenderTasks(ContextRenderLock & r)
{
    // these may be null during application exit.
    if (!r.context() || !m_audioContextInterface)
        return;

    // At the beginning of every render quantum, update the graph.

    m_audioContextInterface->_currentTime = currentTime();

    // check for pending connections
    if (m_internal->pendingParamConnections.size_approx() > 0 ||
        m_internal->pendingNodeConnections.size_approx() > 0)
    {
        // take a graph lock until the queues are cleared
        ContextGraphLock gLock(this, "AudioContext::handlePreRenderTasks()");

        // resolve parameter connections
        PendingParamConnection param_connection;
        while (m_internal->pendingParamConnections.try_dequeue(param_connection))
        {
            if (param_connection.type == ConnectionOperationKind::Connect)
            {
                AudioParam::connect(gLock,
                                    param_connection.destination,
                                    param_connection.source->output(param_connection.destIndex));

                // if unscheduled, the source should start to play as soon as possible
                if (!param_connection.source->isScheduledNode())
                    param_connection.source->_self->_scheduler.start(0);
            }
            else
                AudioParam::disconnect(gLock,
                                       param_connection.destination,
                                       param_connection.source->output(param_connection.destIndex));
        }

        // resolve node connections
        PendingNodeConnection node_connection;
        while (m_internal->pendingNodeConnections.try_dequeue(node_connection))
        {
            switch (node_connection.type)
            {
                case ConnectionOperationKind::Connect:
                {
                    AudioNodeInput::connect(gLock,
                                            node_connection.destination->input(node_connection.destIndex),
                                            node_connection.source->output(node_connection.srcIndex));

                    if (!node_connection.source->isScheduledNode())
                        node_connection.source->_self->_scheduler.start(0);
                }
                break;

                case ConnectionOperationKind::Disconnect:
                {
                    // Removing a connection does not stop the node: it may feed other
                    // nodes, and it keeps its playback state (and must not fire onended).
                    // It takes effect in this quantum, in the order the calls were
                    // made, so that a disconnect followed by a connect ends connected.

                    if (node_connection.singleOutput)
                    {
                        // disconnectOutput(node, index): everything that output feeds
                        auto output = node_connection.source->output(node_connection.srcIndex);
                        if (output)
                            AudioNodeOutput::disconnectAll(gLock, output);
                    }
                    else if (node_connection.wholeNode)
                    {
                        // disconnect(node): everything into and out of the node
                        for (int in = 0; in < node_connection.destination->numberOfInputs(); ++in)
                        {
                            auto input = node_connection.destination->input(in);
                            if (input)
                                AudioNodeInput::disconnectAll(gLock, input);
                        }
                        for (int out = 0; out < node_connection.destination->numberOfOutputs(); ++out)
                        {
                            auto output = node_connection.destination->output(out);
                            if (output)
                                AudioNodeOutput::disconnectAll(gLock, output);
                        }
                    }
                    else if (node_connection.source && node_connection.destination)
                    {
                        //if (!node_connection.destination->disconnectionReady() || !node_connection.source->disconnectionReady())
                        //    requeued_connections.push_back(node_connection);
                        //else
                            AudioNodeInput::disconnect(gLock, node_connection.destination->input(node_connection.destIndex), node_connection.source->output(node_connection.srcIndex));
                    }
                    else if (node_connection.destination)
                    {
                        //if (!node_connection.destination->disconnectionReady())
                        //    requeued_connections.push_back(node_connection);
                        //else
                            for (int in = 0; in < node_connection.destination->numberOfInputs(); ++in)
                            {
                                auto input= node_connection.destination->input(in);
                                if (input)
                                    AudioNodeInput::disconnectAll(gLock, input);
                            }
                    }
                    else if (node_connection.source)
                    {
                        //if (!node_connection.destination->disconnectionReady())
                        //    requeued_connections.push_back(node_connection);
                        //else
                            for (int out = 0; out < node_connection.source->numberOfOutputs(); ++out)
                            {
                                auto output = node_connection.source->output(out);
                                if (output)
                                    AudioNodeOutput::disconnectAll(gLock, output);
                            }
                    }
                }
                break;
            }
        }
    }

    if (--m_internal->quantaUntilCollection <= 0)
    {
        m_internal->quantaUntilCollection = 128;
        collectUnreachableNodes(r);
    }

    AudioSummingJunction::handleDirtyAudioSummingJunctions(r);
    updateAutomaticPullNodes();
}

// The graph keeps its nodes alive, so something has to let go of the ones that can
// no longer be heard or reached, or every one-shot sound would stay for ever. A
// node that nothing outside the graph refers to is disconnected and released when
//  - it is a scheduled source that is not playing and not scheduled to (nobody can
//    start it again), or
//  - it takes input, nothing is connected to its inputs any more, and its tail has
//    had time to play out.
// Chains are released from the source end, one link per pass.
void AudioContext::collectUnreachableNodes(ContextRenderLock & r)
{
    std::vector<std::shared_ptr<AudioNode>> doomed;
    {
        std::unique_lock<std::mutex> lock(m_internal->liveMutex, std::try_to_lock);
        if (!lock.owns_lock() || m_internal->liveConnections.empty())
            return;

        struct Use { std::shared_ptr<AudioNode> node; long references = 0; int incoming = 0; };
        std::unordered_map<AudioNode *, Use> uses;
        for (auto & c : m_internal->liveConnections)
        {
            if (c.destination)
            {
                Use & u = uses[c.destination.get()];
                u.node = c.destination;
                ++u.references;
                ++u.incoming;
            }
            Use & u = uses[c.source.get()];
            u.node = c.source;
            ++u.references;
        }

        const double now = currentTime();
        for (auto & entry : uses)
        {
            Use & u = entry.second;
            AudioNode * node = entry.first;

            // referenced from outside the graph (`u.node` is one more reference)
            if (u.node.use_count() > u.references + 1)
            {
                m_internal->inputlessSince.erase(node);
                continue;
            }

            bool playing = false;
            if (node->isScheduledNode())
            {
                const SchedulingState state = node->_self->_scheduler._playbackState;
                playing = state >= SchedulingState::SCHEDULED && state <= SchedulingState::STOPPING;
            }

            bool release = false;
            if (playing)
                m_internal->inputlessSince.erase(node);
            else if (node->isScheduledNode() && node->numberOfInputs() == 0)
                release = true;
            else if (node->numberOfInputs() > 0 && u.incoming == 0)
            {
                auto since = m_internal->inputlessSince.find(node);
                if (since == m_internal->inputlessSince.end())
                    m_internal->inputlessSince[node] = now;
                else
                    release = now > since->second + node->tailTime(r) + node->latencyTime(r);
            }
            else
                m_internal->inputlessSince.erase(node);

            if (release)
                doomed.push_back(u.node);
        }

        if (doomed.empty())
            return;

        for (auto & node : doomed)
        {
            m_internal->inputlessSince.erase(node.get());
            auto & live = m_internal->liveConnections;
            for (auto i = live.begin(); i != live.end();)
            {
                if (i->destination == node || i->source == node)
                    i = live.erase(i);
                else
                    ++i;
            }
        }
    }

    {
        ++m_graphVersion;
        ContextGraphLock gLock(this, "AudioContext::collectUnreachableNodes()");
        for (auto & node : doomed)
        {
            for (int in = 0; in < node->numberOfInputs(); ++in)
                if (auto input = node->input(in))
                    AudioNodeInput::disconnectAll(gLock, input);
            for (int out = 0; out < node->numberOfOutputs(); ++out)
                if (auto output = node->output(out))
                    AudioNodeOutput::disconnectAll(gLock, output);
        }
    }

    // `doomed` goes out of scope here, with no lock held: that is where the nodes
    // are destroyed.
}

void AudioContext::handlePostRenderTasks(ContextRenderLock & r)
{
    ASSERT(r.context());
    AudioSummingJunction::handleDirtyAudioSummingJunctions(r);
    updateAutomaticPullNodes();
}

void AudioContext::synchronizeConnections(int timeOut_ms)
{
    cv.notify_all();
    if (!_destinationNode || !_destinationNode->device())
        return;

    // don't synch a suspended context as that will simply max out the timeout
    if (!_destinationNode->device()->isRunning())
        return;

    while (m_internal->pendingNodeConnections.size_approx() > 0 && timeOut_ms > 0)
    {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
        timeOut_ms -= 5;
    }
}


void AudioContext::connect(std::shared_ptr<AudioNode> destination, std::shared_ptr<AudioNode> source, int destIdx, int srcIdx)
{
    if (!destination)
        throw std::runtime_error("Cannot connect to null destination");
    if (!source)
        throw std::runtime_error("Cannot connect from null source");
    if (srcIdx < 0 || srcIdx >= source->numberOfOutputs())
        throw std::out_of_range("Output index out of range");
    if (destIdx < 0 || destIdx >= destination->numberOfInputs())
        throw std::out_of_range("Input index out of range");
    // InvalidAccessError in the specification
    if (source->_self->_context != this || destination->_self->_context != this)
        throw std::invalid_argument("Cannot connect nodes that belong to another AudioContext");
    m_internal->retain(destination, nullptr, source, destIdx, srcIdx);
    ++m_graphVersion;
    if (m_isOfflineContext)
    {
        // Offline contexts have no realtime render thread while control code runs; the async pending
        // queue only lands on the first rendered quantum, so a connect->disconnect sequence before
        // startRendering() renders with stale topology (WPT audionode-disconnect). Apply graph edits
        // synchronously (the same two steps as handlePreRenderTasks' Connect case).
        ContextGraphLock gLock(this, "AudioContext::connect(offline)");
        AudioNodeInput::connect(gLock, destination->input(destIdx), source->output(srcIdx));
        if (!source->isScheduledNode())
            source->_self->_scheduler.start(0);
        return;
    }
    m_internal->pendingNodeConnections.enqueue({ConnectionOperationKind::Connect, destination, source, destIdx, srcIdx});
}

void AudioContext::disconnect(std::shared_ptr<AudioNode> destination, std::shared_ptr<AudioNode> source, int destIdx, int srcIdx)
{
    if (!destination && !source)
        return;
    // The indices only select a connection when both ends are given.
    if (source && destination && (srcIdx < 0 || srcIdx >= source->numberOfOutputs()))
        throw std::out_of_range("Output index out of range");
    if (source && destination && (destIdx < 0 || destIdx >= destination->numberOfInputs()))
        throw std::out_of_range("Input index out of range");

    ++m_graphVersion;

    // The pending operation, or this function's arguments, keep the nodes alive
    // until the connection has really been removed.
    typedef Internals::LiveConnection Live;
    if (destination && source)
        m_internal->release([&](const Live & c) { return c.destination == destination && c.source == source && c.destIndex == destIdx && c.srcIndex == srcIdx; });
    else if (destination)
        m_internal->release([&](const Live & c) { return c.destination == destination; });
    else
        m_internal->release([&](const Live & c) { return c.source == source; });

    if (m_isOfflineContext)
    {
        // See connect().
        ContextGraphLock gLock(this, "AudioContext::disconnect(offline)");
        if (destination && source)
            AudioNodeInput::disconnect(gLock, destination->input(destIdx), source->output(srcIdx));
        else if (destination)
            for (int in = 0; in < destination->numberOfInputs(); ++in)
            {
                auto input = destination->input(in);
                if (input) AudioNodeInput::disconnectAll(gLock, input);
            }
        else if (source)
            for (int out = 0; out < source->numberOfOutputs(); ++out)
            {
                auto output = source->output(out);
                if (output) AudioNodeOutput::disconnectAll(gLock, output);
            }
        return;
    }
    m_internal->pendingNodeConnections.enqueue({ConnectionOperationKind::Disconnect, destination, source, destIdx, srcIdx});
}

void AudioContext::disconnect(std::shared_ptr<AudioNode> node, int index)
{
    if (!node)
        return;
    ++m_graphVersion;
    m_internal->release([&](const Internals::LiveConnection & c) { return c.destination == node || c.source == node; });
    if (m_isOfflineContext)
    {
        // Fully detach (inputs + outputs) synchronously.
        ContextGraphLock gLock(this, "AudioContext::disconnect(offline)");
        for (int in = 0; in < node->numberOfInputs(); ++in)
        {
            auto input = node->input(in);
            if (input) AudioNodeInput::disconnectAll(gLock, input);
        }
        for (int out = 0; out < node->numberOfOutputs(); ++out)
        {
            auto output = node->output(out);
            if (output) AudioNodeOutput::disconnectAll(gLock, output);
        }
        return;
    }
    PendingNodeConnection whole;
    whole.type = ConnectionOperationKind::Disconnect;
    whole.destination = node;
    whole.wholeNode = true;
    m_internal->pendingNodeConnections.enqueue(whole);
}

// disconnect(output) in the specification: remove every connection, to nodes and
// to parameters, that leaves one output of a node. Its other outputs and its
// inputs stay connected.
void AudioContext::disconnectOutput(std::shared_ptr<AudioNode> node, int outputIndex)
{
    if (!node)
        return;
    if (outputIndex < 0 || outputIndex >= node->numberOfOutputs())
        throw std::out_of_range("Output index out of range");

    ++m_graphVersion;
    m_internal->release([&](const Internals::LiveConnection & c) { return c.source == node && c.srcIndex == outputIndex; });

    if (m_isOfflineContext)
    {
        ContextGraphLock gLock(this, "AudioContext::disconnectOutput(offline)");
        auto output = node->output(outputIndex);
        if (output)
            AudioNodeOutput::disconnectAll(gLock, output);
        return;
    }

    PendingNodeConnection single;
    single.type = ConnectionOperationKind::Disconnect;
    single.source = node;
    single.srcIndex = outputIndex;
    single.singleOutput = true;
    m_internal->pendingNodeConnections.enqueue(single);
}

bool AudioContext::isConnected(std::shared_ptr<AudioNode> destination, std::shared_ptr<AudioNode> source)
{
    if (!destination || !source)
        return false;

    // source is connected to destination when one of its outputs feeds one of
    // destination's inputs.
    for (int i = 0; i < destination->numberOfInputs(); ++i)
    {
        auto in = destination->input(i);
        if (!in)
            continue;
        for (int o = 0; o < source->numberOfOutputs(); ++o)
        {
            auto out = source->output(o);
            if (out && in->isConnected(out))
                return true;
        }
    }

    return false;
}


void AudioContext::connectParam(std::shared_ptr<AudioParam> param, std::shared_ptr<AudioNode> driver, int index)
{
    if (!param)
        throw std::invalid_argument("No parameter specified");
    if (!driver)
        throw std::invalid_argument("No driving node supplied");
    if (index < 0 || index >= driver->numberOfOutputs())
        throw std::out_of_range("Output index out of range on the driver");
    if (driver->_self->_context != this)
        throw std::invalid_argument("Cannot connect a node that belongs to another AudioContext");
    param->checkWritable();  // InvalidStateError for a read-only parameter
    m_internal->retain(nullptr, param, driver, 0, index);
    ++m_graphVersion;
    if (m_isOfflineContext)
    {
        // See connect().
        ContextGraphLock gLock(this, "AudioContext::connectParam(offline)");
        AudioParam::connect(gLock, param, driver->output(index));
        if (!driver->isScheduledNode())
            driver->_self->_scheduler.start(0);
        return;
    }
    m_internal->pendingParamConnections.enqueue({ConnectionOperationKind::Connect, param, driver, index});
}


// connect a named parameter on a node to receive the indexed output of a node
void AudioContext::connectParam(std::shared_ptr<AudioNode> destinationNode, char const*const parameterName,
                                std::shared_ptr<AudioNode> driver, int index)
{
    if (!destinationNode)
        throw std::invalid_argument("No destination node specified");
    if (!parameterName)
        throw std::invalid_argument("No parameter specified");

    std::shared_ptr<AudioParam> param = destinationNode->param(parameterName);
    if (!param)
        throw std::invalid_argument("Parameter not found on node");

    // Share the by-param overload so that offline contexts apply the edit
    // synchronously here too, in order with every other graph edit.
    connectParam(param, driver, index);
}


void AudioContext::disconnectParam(std::shared_ptr<AudioParam> param, std::shared_ptr<AudioNode> driver, int index)
{
    if (!param)
        throw std::invalid_argument("No parameter specified");
    if (!driver)
        throw std::invalid_argument("No driving node supplied");

    if (index < 0 || index >= driver->numberOfOutputs())
        throw std::out_of_range("Output index out of range on the driver");

    ++m_graphVersion;
    m_internal->release([&](const Internals::LiveConnection & c) { return c.param == param && c.source == driver && c.srcIndex == index; });

    if (m_isOfflineContext)
    {
        // See connect().
        ContextGraphLock gLock(this, "AudioContext::disconnectParam(offline)");
        AudioParam::disconnect(gLock, param, driver->output(index));
        return;
    }
    m_internal->pendingParamConnections.enqueue({ConnectionOperationKind::Disconnect, param, driver, index});
}

void AudioContext::update()
{
    if (m_isOfflineContext)
    {
        // An offline context has no thread of its own: offlineRender() calls this
        // once per quantum, and once more when it has finished.
        if (m_internal->autoDispatchEvents)
            dispatchEvents();
        return;
    }

    if (!m_isOfflineContext) { LOG_TRACE("Begin UpdateGraphThread"); }

    const float frameLengthInMilliseconds = (sampleRate() / (float) AudioNode::ProcessingSizeInFrames) / 1000.f;  // = ~0.345ms @ 44.1k/128
    const float graphTickDurationMs = frameLengthInMilliseconds * 16;  // = ~5.5ms
    const uint32_t graphTickDurationUs = static_cast<uint32_t>(graphTickDurationMs * 1000.f);  // = ~5550us

    ASSERT(frameLengthInMilliseconds);
    ASSERT(graphTickDurationMs);
    ASSERT(graphTickDurationUs);

    // The thread runs until the context is destroyed (updateThreadShouldRun is then
    // set to zero). It must not depend on the audio clock advancing: the clock
    // stands still while the device starts up and while the context is suspended,
    // and events queued then still have to be delivered afterwards.
    while (updateThreadShouldRun != 0)
    {
        if (updateThreadShouldRun > 0)
            --updateThreadShouldRun;

        if (!m_isOfflineContext)
        {
            // Sleep until an event is queued, or for five milliseconds. The lock is
            // released before any callback runs, so that a callback may call back
            // into the context.
            std::unique_lock<std::mutex> lk(m_updateMutex);
            cv.wait_until(lk, std::chrono::steady_clock::now() + std::chrono::microseconds(5000));
        }

        if (m_internal->autoDispatchEvents)
            dispatchEvents();
    }

    // deliver what was queued while shutting down
    if (!m_isOfflineContext && m_internal->autoDispatchEvents)
        dispatchEvents();

    if (!m_isOfflineContext)
    {
        LOG_TRACE("End UpdateGraphThread");
    }
}

void AudioContext::addAutomaticPullNode(std::shared_ptr<AudioNode> node)
{
    std::lock_guard<std::mutex> lock(m_updateMutex);
    if (m_automaticPullNodes.find(node) == m_automaticPullNodes.end())
    {
        m_automaticPullNodes.insert(node);
        m_automaticPullNodesNeedUpdating = true;
        if (!node->isScheduledNode())
        {
            node->_self->_scheduler.start(0);
        }
    }
}

void AudioContext::removeAutomaticPullNode(std::shared_ptr<AudioNode> node)
{
    std::lock_guard<std::mutex> lock(m_updateMutex);
    auto it = m_automaticPullNodes.find(node);
    if (it != m_automaticPullNodes.end())
    {
        m_automaticPullNodes.erase(it);
        m_automaticPullNodesNeedUpdating = true;
    }
}

void AudioContext::updateAutomaticPullNodes()
{
    /// @TODO this seems like work for the update thread.
    /// m_automaticPullNodesNeedUpdating can go away in favor of
    /// add and remove doing a cv.notify.
    /// m_automaticPullNodes should be an add/remove vector
    /// m_renderingAutomaticPullNodes should be the actual live vector
    if (m_automaticPullNodesNeedUpdating)
    {
        std::lock_guard<std::mutex> lock(m_updateMutex);

        // Copy from m_automaticPullNodes to m_renderingAutomaticPullNodes.
        m_renderingAutomaticPullNodes.resize(m_automaticPullNodes.size());

        unsigned j = 0;
        for (auto i = m_automaticPullNodes.begin(); i != m_automaticPullNodes.end(); ++i, ++j)
        {
            m_renderingAutomaticPullNodes[j] = *i;
        }

        m_automaticPullNodesNeedUpdating = false;
    }
}

void AudioContext::processAutomaticPullNodes(ContextRenderLock & r, int framesToProcess)
{
    for (unsigned i = 0; i < m_renderingAutomaticPullNodes.size(); ++i)
    {
        m_renderingAutomaticPullNodes[i]->processIfNecessary(r, framesToProcess);
    }
}

void AudioContext::deferPostRender(AudioNode * node)
{
    if (!node)
        return;

    if (m_postRenderNodes.capacity() < 64)
        m_postRenderNodes.reserve(64);

    m_postRenderNodes.push_back(node);
}

void AudioContext::processPostRenderNodes(ContextRenderLock & r, int framesToProcess)
{
    // The list can grow while it is walked: pulling the input of one delay may
    // process another one for the first time in this quantum.
    for (size_t i = 0; i < m_postRenderNodes.size(); ++i)
    {
        m_postRenderNodes[i]->postRender(r, framesToProcess);
    }
    m_postRenderNodes.clear();
}

// A scheduled source plays from its start time whether or not it is connected: its
// playhead and its phase move on, its stop time arrives, it ends and onended fires.
// Nothing pulls a source that is connected to nothing, so the ones that are playing
// and were not reached in this quantum are processed here, and their output dropped.
void AudioContext::processUnconnectedSources(ContextRenderLock & r, int framesToProcess)
{
    std::vector<std::shared_ptr<AudioNode>> sources;
    {
        std::unique_lock<std::mutex> lock(m_internal->liveMutex, std::try_to_lock);
        if (!lock.owns_lock())
            return;  // a connection is being made; the sources catch up next quantum

        auto & started = m_internal->startedSources;
        for (size_t i = 0; i < started.size();)
        {
            if (auto node = started[i].lock())
            {
                // An AnalyserNode analyses its input whether or not its output is
                // connected to anything.
                const SchedulingState state = node->_self->_scheduler._playbackState;
                if (!node->isScheduledNode())
                    sources.push_back(node);
                else if (state >= SchedulingState::SCHEDULED && state <= SchedulingState::STOPPING)
                    sources.push_back(node);
                ++i;
            }
            else
            {
                started[i] = started.back();
                started.pop_back();
            }
        }
    }

    // processIfNecessary() does nothing for a node that the graph already reached
    for (auto & node : sources)
        node->processIfNecessary(r, framesToProcess);

    // `sources` is released here, with no lock held
}

// `node` was asked to process while it is still processing: the nodes from it to
// the top of the processing stack form a cycle.
//
// A cycle is only allowed if it contains a DelayNode. If it does, the delay is told
// so: from the next quantum it produces its output before pulling its input (with
// its delay clamped to at least one quantum, as the specification requires), which
// is what breaks the cycle, and this is not reached again. If it does not, every
// node in the cycle outputs silence.
void AudioContext::cycleDetected(ContextRenderLock & r, AudioNode * node)
{
    size_t first = m_processingNodes.size();
    for (size_t i = 0; i < m_processingNodes.size(); ++i)
        if (m_processingNodes[i] == node)
        {
            first = i;
            break;
        }
    if (first == m_processingNodes.size())
        return;

    bool hasDelay = false;
    for (size_t i = first; i < m_processingNodes.size(); ++i)
        if (m_processingNodes[i]->breaksCycles())
        {
            m_processingNodes[i]->enteredCycle(r);
            hasDelay = true;
        }

    if (hasDelay)
        return;

    const uint64_t frame = currentSampleFrame();
    for (size_t i = first; i < m_processingNodes.size(); ++i)
        m_processingNodes[i]->_self->m_mutedAtFrame = frame;

    // what the node hands out now is its previous quantum, which must be silent too
    node->silenceOutputs(r);
}

void AudioContext::enqueueEvent(std::function<void()> & fn)
{
    m_internal->enqueuedEvents.enqueue(fn);
    cv.notify_all();  // processing thread must dispatch events
}

void AudioContext::dispatchEvents()
{
    std::function<void()> event_fn;
    while (m_internal->enqueuedEvents.try_dequeue(event_fn))
    {
        if (event_fn) event_fn();
    }
}

void AudioContext::setDestinationNode(std::shared_ptr<AudioDestinationNode> device)
{
    _destinationNode = device;
    lazyInitialize();
}

std::shared_ptr<AudioDestinationNode> AudioContext::destinationNode()
{
    return _destinationNode;
}

bool AudioContext::isOfflineContext() const
{
    return m_isOfflineContext;
}

std::shared_ptr<AudioListener> AudioContext::listener()
{
    return m_listener;
}

double AudioContext::currentTime() const
{
    auto dn = _destinationNode;
    if (dn)
        return dn->getSamplingInfo().current_time;
    return _closedTime;
}

uint64_t AudioContext::currentSampleFrame() const
{
    auto dn = _destinationNode;
    if (!dn)
        return _closedSampleFrame;
    return dn->getSamplingInfo().current_sample_frame;
}

double AudioContext::predictedCurrentTime() const
{
    auto dn = _destinationNode;
    if (!dn)
        return currentTime();
    auto info = dn->getSamplingInfo();
    uint64_t t = info.current_sample_frame;
    double val = t / info.sampling_rate;
    auto t2 = std::chrono::high_resolution_clock::now();
    int index = static_cast<int>((t / AudioNode::ProcessingSizeInFrames) & 1);  // the parity of the quantum, as the devices record it

    if (!info.epoch[index].time_since_epoch().count())
        return val;

    // The time stamp is that of the quantum starting at `val`: measured if it is
    // being rendered, estimated if it is still to come (in which case the
    // difference may be slightly negative).
    std::chrono::duration<double> elapsed = std::chrono::high_resolution_clock::now() - info.epoch[index];
    return val + elapsed.count();
}

float AudioContext::sampleRate() const
{
    // sampleRate is called during AudioNode construction to initialize the
    // scheduler, but DeviceNodes are not scheduled.
    // during construction of DeviceNodes, the device_callback will not yet be
    // ready, so bail out.
    if (!_destinationNode)
        return _closedSampleRate;

    return _destinationNode->getSamplingInfo().sampling_rate;
}

// startRendering() of an OfflineAudioContext: render `framesToProcess` frames of
// the graph into `destination`, a quantum at a time, dispatching events as it
// goes, then call offlineRenderCompleteCallback. It returns when rendering is
// complete. (This used to take no arguments and start the context's device,
// which for an offline context renders nothing.)
void AudioContext::startOfflineRendering(AudioBus * destination, int framesToProcess)
{
    if (!m_isOfflineContext)
        throw std::runtime_error("context was not constructed for offline rendering");
    if (!destination)
        throw std::invalid_argument("startOfflineRendering: no bus to render into");
    if (framesToProcess < 0)
        throw std::out_of_range("startOfflineRendering: the length must not be negative");
    if (!_destinationNode)
        throw std::logic_error("startOfflineRendering: the context has no destination node");

    _contextIsInitialized = 1;

    // offlineRender() renders every quantum into the start of the bus it is
    // given (it is meant to be used with a RecorderNode), so render quantum by
    // quantum into a scratch bus and lay the quanta end to end in `destination`.
    const int quantum = AudioNode::ProcessingSizeInFrames;
    const int channels = std::max(1, _destinationNode->channelCount());
    AudioBus scratch(channels, quantum);
    scratch.setSampleRate(sampleRate());

    const int length = std::min(framesToProcess, destination->length());
    destination->zero();

    // completion is announced once, at the end, not after every quantum
    std::function<void()> complete;
    std::swap(complete, offlineRenderCompleteCallback);

    for (int frame = 0; frame < length; frame += quantum)
    {
        _destinationNode->offlineRender(&scratch, quantum);
        const int count = std::min(quantum, length - frame);
        for (int c = 0; c < destination->numberOfChannels() && c < channels; ++c)
            memcpy(destination->channel(c)->mutableData() + frame, scratch.channel(c)->data(), sizeof(float) * count);
    }
    destination->clearSilentFlag();

    std::swap(complete, offlineRenderCompleteCallback);
    if (offlineRenderCompleteCallback)
        offlineRenderCompleteCallback();
}

void AudioContext::suspend()
{
    if (!_destinationNode || !_destinationNode->device())
        return;

    _destinationNode->device()->stop();
}

// if the context was suspended, resume the progression of time and processing in the audio context
void AudioContext::resume()
{
    if (!_destinationNode || !_destinationNode->device())
        return;

    _destinationNode->device()->start();
}

void AudioContext::close()
{
    suspend();

    // Closing freezes the clock; it does not reset it.
    if (_destinationNode)
    {
        auto info = _destinationNode->getSamplingInfo();
        _closedTime = info.current_time;
        _closedSampleFrame = info.current_sample_frame;
        _closedSampleRate = info.sampling_rate;

        // The device holds a reference to the destination node, which owns the
        // device. Break that cycle (the stream has been stopped), or neither is
        // ever destroyed and the system's audio device stays open.
        if (auto device = _destinationNode->device())
            device->setDestinationNode(nullptr);
    }

    // A closed context renders nothing: let go of the graph, which holds the
    // destination node among others.
    {
        std::vector<Internals::LiveConnection> connections;
        {
            std::lock_guard<std::mutex> lock(m_internal->liveMutex);
            connections.swap(m_internal->liveConnections);
        }
    }

    _destinationNode.reset();

    // A closed context has no more events to deliver either: stop its update
    // thread now instead of leaving it to the destructor. (Unless close() was
    // called from a callback on that very thread, which cannot join itself.)
    updateThreadShouldRun = 0;
    cv.notify_all();
    if (graphUpdateThread.joinable() && graphUpdateThread.get_id() != std::this_thread::get_id())
        graphUpdateThread.join();

    uninitialize();
}

void AudioContext::debugTraverse(AudioNode * root)
{
    ASSERT(root);
    // bail if shutting down.
    auto ac = audioContextInterface().lock();
    if (!ac)
        return;

    auto ctx = this;

    ContextRenderLock renderLock(this, "lab::pull_graph");
    if (!renderLock.context())
        return;  // return if couldn't acquire lock

    if (!ctx->isInitialized())
    {
        return;
    }

    // make sure any pending connections are made.
    synchronizeConnections();

    // Let the context take care of any business at the start of each render quantum.
    ctx->handlePreRenderTasks(renderLock);

    /* pass two, implement hardware input
    // Prepare the local audio input provider for this render quantum.
    if (optional_hardware_input && src)
    {
        optional_hardware_input->set(src);
    }
     */

    // process the graph by pulling the inputs, which will recurse the
    // entire processing graph.

    enum WorkType
    {
        processNode,
        silenceOutputs,
        unsilenceOutputs,
        setOutputChannels,
        sumInputs,
        setZeroes,
        manageEnvelope,
    };

    struct Work
    {
        AudioNode * node = nullptr;
        WorkType type;
    };

    std::vector<Work> work;

    std::vector<AudioNode *> node_stack;
    static int color = 1;
    root->_self->color = color;
    ++color;

    // start the traversal at the root node
    node_stack.push_back(root);

    static std::map<int, std::vector<AudioBus *>> summing_busses;
    std::vector<AudioBus *> in_use;
    std::vector<std::pair<AudioNode *, const char*>> by_whom;

    AudioNode * current_node = nullptr;
    while (!node_stack.empty())
    {
        current_node = node_stack.back();

        auto sz = node_stack.size();
        for (auto & p : current_node->_self->_params)
        {
            // if there are rendering connections, be sure they are ready
            p->updateRenderingState(renderLock);

            int connectionCount = p->numberOfRenderingConnections(renderLock);
            if (!connectionCount)
                continue;

            for (int i = 0; i < connectionCount; ++i)
            {
                std::shared_ptr<AudioNodeOutput> output = p->renderingOutput(renderLock, i);
                if (!output)
                    continue;
                
                AudioNode* node = output->sourceNode();
                if (!node || node->_self->color >= color)
                    continue;

                by_whom.push_back({current_node, "param input"});
                node_stack.push_back(node);
            }
        }

        // if there were parameters with inputs, queue up their work next
        if (node_stack.size() > sz)
            continue;

        // Process all of the AudioNodes connected to our inputs.
        sz = node_stack.size();
        int inputCount = current_node->numberOfInputs();
        for (int i = 0; i < inputCount; ++i)
        {
            auto in = current_node->input(i);
            if (!in)
                continue;

            int connectionCount = in->numberOfConnections();
            for (int j = 0; j < connectionCount; ++j) {
                if (auto destNode = in->connection(renderLock, j)) {
                    if (destNode->sourceNode()->_self->color < color)
                    {
                        node_stack.push_back(destNode->sourceNode());
                    }
                }
            }
        }

        // if there were inputs on the node current node, queue up their work next
        if (node_stack.size() > sz)
            continue;

        // move current_node to the work stack and retire it from the node stack
        current_node->_self->color = color;
        work.push_back({current_node, processNode});
        node_stack.pop_back();
    }


    for (auto& w : work) {
        // actually do the things in graph order
        if (w.type == processNode) {
            if (auto adsr = dynamic_cast<ADSRNode*>(w.node)) {
                printf("%s %s %s Inputs silent: %s\n",
                       w.node->name(),
                       schedulingStateName(w.node->_self->_scheduler.playbackState()),
                       adsr->finished(renderLock)? "Finished": "Playing",
                       w.node->inputsAreSilent(renderLock) ? "yes" : "no");
            }
            else {
                printf("%s %s Inputs silent: %s\n",
                       w.node->name(),
                       schedulingStateName(w.node->_self->_scheduler.playbackState()),
                       w.node->inputsAreSilent(renderLock) ? "yes" : "no");
            }
        }
    }
}

void AudioContext::diagnose(std::shared_ptr<AudioNode> n)
{
    _diagnose = n;
}

void AudioContext::diagnosed_silence(const char* msg)
{
    if (_diagnose) {
        printf("*** ls::diagnosed silence: %s:%s\n", _diagnose->name(), msg);
    }
}


void ConnectionChain::operator>>(AudioContext& ctx) {
    if (targetParam) {
        ctx.connectParam(targetParam, nodes.back(), 0);
    } 
    else {
        for (size_t i = 0; i < nodes.size() - 1; ++i) {
            ctx.connect(nodes[i], nodes[i + 1]);
        }
    }
}

// Connects the last node in the chain to the destination node of ctx
void ContextConnector::operator>>(std::shared_ptr<AudioNode> lastNode) const {
    ctx.connect(ctx.destinationNode(), lastNode);
}

} // end namespace lab
