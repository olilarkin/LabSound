// SPDX-License-Identifier: BSD-2-Clause
// Copyright (C) 2015+, The LabSound Authors. All rights reserved.

#ifndef ConvolverNode_h
#define ConvolverNode_h

#include "LabSound/core/AudioScheduledSourceNode.h"
#include <atomic>
#include "LabSound/core/AudioSetting.h"

#include <memory>
#include <mutex>

namespace lab
{

class AudioBus;
class AudioSetting;
class Reverb;

// private data for reverb computations
struct sp_data;
struct sp_conv;
struct sp_ftbl;

class ConvolverNode final : public AudioScheduledSourceNode
{
public:
    ConvolverNode(AudioContext& ac);
    virtual ~ConvolverNode();

    static const char* static_name() { return "Convolver"; }
    virtual const char* name() const override { return static_name(); }
    static AudioNodeDescriptor * desc();

    bool normalize() const;
    void setNormalize(bool new_n);

    // set impulse will schedule the convolver to begin processing immediately
    // The supplied bus is copied for use as an impulse response.
    void setImpulse(std::shared_ptr<AudioBus> bus);
    std::shared_ptr<AudioBus> getImpulse() const;
    virtual void process(ContextRenderLock & r, int bufferSize) override;
    virtual void reset(ContextRenderLock &) override;

protected:
    virtual double tailTime(ContextRenderLock & r) const override { return _tailSeconds; }  // the length of the impulse response
    virtual bool goesInactiveWithoutInput() const override { return true; }
    virtual double latencyTime(ContextRenderLock & r) const override { return 0; }
    virtual bool propagatesSilence(ContextRenderLock & r) const override;
    double now() const { return _now; }

    void _activateNewImpulse();

    double _now = 0.0;
    float _scale = 1.f;  // normalization value
    sp_data * _sp = nullptr;

    // Normalize the impulse response or not. Must default to true.
    std::shared_ptr<AudioSetting> _normalize;
    std::shared_ptr<AudioSetting> _impulseResponseClip;

    // One convolution stream: one input signal convolved with one channel of the
    // impulse response. The first HeadLength samples of the response are applied
    // directly, so that the output has no latency; the rest goes through the
    // partitioned FFT convolver, whose inherent delay of one partition
    // (HeadLength samples) is exactly where that part of the response belongs.
    struct ReverbKernel
    {
        enum { HeadLength = 128 };

        ReverbKernel() = default;
        ReverbKernel(ReverbKernel && rh) noexcept;
        ~ReverbKernel();

        float process(sp_data * sp, float in);

        sp_conv * conv = nullptr;
        sp_ftbl * ft = nullptr;
        std::vector<float> head;      // the first samples of the response
        std::vector<float> history;   // the most recent input samples, a ring
        int historyIndex = 0;
        std::shared_ptr<AudioBus> impulse;  // keeps the (scaled) response alive
    };
    // 1-channel response: two kernels, one per input channel.
    // 2-channel response: left and right. 4-channel response (true stereo): LL, LR, RL, RR.
    std::vector<ReverbKernel> _kernels;
    int _impulseChannels = 0;          // of _kernels (audio thread)
    int _pendingImpulseChannels = 0;   // of _pending_kernels
    std::vector<ReverbKernel> _pending_kernels; // new kernels when an impulse has been computed
    bool _swap_ready;
    float _contextSampleRate = 0;
    std::atomic<double> _tailSeconds{0};
    std::mutex _kernel_mutex;
};

}  // namespace lab

#endif  // ConvolverNode_h
