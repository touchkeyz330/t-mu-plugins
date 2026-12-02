// tm3_conv.h - TM3's convolution reverb: plays back the impulse responses in Content/IR.
//
// Uniform-partitioned FFT convolution (block 1024, FFT 2048). To keep the MPC's audio
// thread smooth, the heavy work is spread out:
//   * the multiply-adds for one output block are done a little in every process() call,
//     in step with how many input samples have arrived;
//   * a new impulse response (IR choice or Rev Time changed) is prepared a couple of
//     partitions per call into a spare set, then swapped in at a block boundary.
// The price is a fixed 2048-sample (46 ms) pre-delay on the reverb, which suits a hall.
// Nothing here allocates after prepare().

#pragma once
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <vector>

namespace tm3 {

struct Cpx { float re, im; };

// In-place radix-2 complex FFT of a fixed size (power of two).
class FFT
{
public:
    void init(int n)
    {
        n_ = n;
        int bits = 0; while ((1 << bits) < n) ++bits;
        rev_.assign((size_t)n, 0);
        for (int i = 0; i < n; ++i)
        {
            int r = 0;
            for (int b = 0; b < bits; ++b) if (i & (1 << b)) r |= 1 << (bits - 1 - b);
            rev_[(size_t)i] = r;
        }
        tw_.resize((size_t)n / 2);
        for (int i = 0; i < n / 2; ++i)
        {
            const double a = -2.0 * 3.14159265358979323846 * i / n;
            tw_[(size_t)i] = { (float)std::cos(a), (float)std::sin(a) };
        }
    }
    int size() const { return n_; }

    // inverse = true computes the unscaled inverse transform.
    void run(Cpx* x, bool inverse) const
    {
        const int n = n_;
        for (int i = 0; i < n; ++i)
        {
            const int r = rev_[(size_t)i];
            if (r > i) { Cpx t = x[i]; x[i] = x[r]; x[r] = t; }
        }
        for (int len = 2; len <= n; len <<= 1)
        {
            const int half = len >> 1, step = n / len;
            for (int i = 0; i < n; i += len)
            {
                for (int j = 0; j < half; ++j)
                {
                    Cpx w = tw_[(size_t)(j * step)];
                    if (inverse) w.im = -w.im;
                    Cpx& a = x[i + j];
                    Cpx& b = x[i + j + half];
                    const float tr = b.re * w.re - b.im * w.im;
                    const float ti = b.re * w.im + b.im * w.re;
                    b.re = a.re - tr; b.im = a.im - ti;
                    a.re += tr;       a.im += ti;
                }
            }
        }
    }

private:
    int n_ = 0;
    std::vector<int> rev_;
    std::vector<Cpx> tw_;
};

// One impulse response kept in memory as 16-bit samples (stereo or mono).
struct ImpulseResponse
{
    std::vector<int16_t> data;   // interleaved
    int channels = 0;
    int frames = 0;
    float norm = 1.0f;           // loudness matching between IRs
};

class ConvolutionReverb
{
public:
    static constexpr int kBlock = 1024;
    static constexpr int kFFT = 2 * kBlock;
    static constexpr int kBins = kBlock + 1;
    static constexpr int kMaxParts = 216;   // 5 s at 44.1 kHz

    void prepare()
    {
        fft_.init(kFFT);
        for (auto& h : H_) { h.L.assign((size_t)kMaxParts * kBins, Cpx{0, 0}); h.R = h.L; h.parts = 0; }
        fdl_.assign((size_t)kMaxParts * kBins, Cpx{0, 0});
        accL_.assign(kBins, Cpx{0, 0}); accR_ = accL_;
        work_.assign(kFFT, Cpx{0, 0});
        inBuf_.assign(kFFT, 0.0f);
        outL_.assign(kBlock, 0.0f); outR_ = outL_;
        active_ = 0; building_ = false; wantIR_ = nullptr; builtIR_ = nullptr;
        builtTime_ = -1.0f; wantTime_ = 1.0f;
        clear();
    }

    void clear()
    {
        std::fill(fdl_.begin(), fdl_.end(), Cpx{0, 0});
        std::fill(accL_.begin(), accL_.end(), Cpx{0, 0});
        std::fill(accR_.begin(), accR_.end(), Cpx{0, 0});
        std::fill(inBuf_.begin(), inBuf_.end(), 0.0f);
        std::fill(outL_.begin(), outL_.end(), 0.0f);
        std::fill(outR_.begin(), outR_.end(), 0.0f);
        fill_ = 0; head_ = 0; partsDone_ = 0;
    }

    // Ask for an IR and length (0.1..1 of up to 5 s). Cheap; the work happens in process().
    void request(const ImpulseResponse* ir, float timeFraction)
    {
        wantIR_ = ir;
        wantTime_ = timeFraction;
    }

    // Mono in, stereo wet out (added to outL/outR).
    void process(const float* in, float* outL, float* outR, int n)
    {
        stepBuild();
        int i = 0;
        while (i < n)
        {
            const Set& h = H_[active_];
            const int take = std::min(n - i, kBlock - fill_);
            for (int k = 0; k < take; ++k)
            {
                inBuf_[(size_t)(kBlock + fill_ + k)] = in[i + k];
                outL[i + k] += outL_[(size_t)(fill_ + k)];
                outR[i + k] += outR_[(size_t)(fill_ + k)];
            }
            fill_ += take; i += take;
            // keep the multiply-adds in step with the input
            const int target = h.parts == 0 ? 0 : (int)(((int64_t)h.parts * fill_ + kBlock - 1) / kBlock);
            accumulate(h, target);
            if (fill_ == kBlock) blockBoundary();
        }
    }

private:
    struct Set { std::vector<Cpx> L, R; int parts = 0; };

    void accumulate(const Set& h, int target)
    {
        if (target > h.parts) target = h.parts;
        for (int p = partsDone_; p < target; ++p)
        {
            const int slot = (head_ - p + kMaxParts) % kMaxParts;
            const Cpx* x = &fdl_[(size_t)slot * kBins];
            const Cpx* hl = &h.L[(size_t)p * kBins];
            const Cpx* hr = &h.R[(size_t)p * kBins];
            Cpx* al = accL_.data();
            Cpx* ar = accR_.data();
            for (int k = 0; k < kBins; ++k)
            {
                const float xr = x[k].re, xi = x[k].im;
                al[k].re += xr * hl[k].re - xi * hl[k].im;
                al[k].im += xr * hl[k].im + xi * hl[k].re;
                ar[k].re += xr * hr[k].re - xi * hr[k].im;
                ar[k].im += xr * hr[k].im + xi * hr[k].re;
            }
        }
        if (target > partsDone_) partsDone_ = target;
    }

    void blockBoundary()
    {
        Set& h = H_[active_];
        accumulate(h, h.parts);
        // Output: pack L + iR, inverse FFT, keep the last block (overlap-save).
        Cpx* w = work_.data();
        const float scale = 1.0f / (float)kFFT;
        for (int k = 0; k < kBins; ++k)
            w[k] = { accL_[(size_t)k].re - accR_[(size_t)k].im, accL_[(size_t)k].im + accR_[(size_t)k].re };
        for (int k = kBins; k < kFFT; ++k)
        {
            const Cpx l = accL_[(size_t)(kFFT - k)], r = accR_[(size_t)(kFFT - k)];
            // conj(L) + i*conj(R)
            w[k] = { l.re + r.im, -l.im + r.re };
        }
        fft_.run(w, true);
        for (int k = 0; k < kBlock; ++k)
        {
            outL_[(size_t)k] = w[kBlock + k].re * scale;
            outR_[(size_t)k] = w[kBlock + k].im * scale;
        }
        // A finished new IR goes live here, between blocks.
        if (readyToSwap_) { active_ ^= 1; readyToSwap_ = false; building_ = false; }
        // Input: FFT of the last two blocks, stored in the frequency-domain delay line.
        head_ = (head_ + 1) % kMaxParts;
        for (int k = 0; k < kFFT; ++k) w[k] = { inBuf_[(size_t)k], 0.0f };
        fft_.run(w, false);
        std::memcpy(&fdl_[(size_t)head_ * kBins], w, sizeof(Cpx) * kBins);
        std::memmove(inBuf_.data(), inBuf_.data() + kBlock, sizeof(float) * kBlock);
        std::fill(accL_.begin(), accL_.end(), Cpx{0, 0});
        std::fill(accR_.begin(), accR_.end(), Cpx{0, 0});
        fill_ = 0; partsDone_ = 0;
    }

    // Prepares the spare set two partitions at a time.
    void stepBuild()
    {
        if (readyToSwap_) return;
        if (!building_)
        {
            if (wantIR_ == builtIR_ && std::fabs(wantTime_ - builtTime_) < 0.005f) return;
            building_ = true; buildIR_ = wantIR_; buildTime_ = wantTime_; buildPart_ = 0;
            Set& s = H_[active_ ^ 1];
            const int maxFrames = kMaxParts * kBlock;
            buildLen_ = buildIR_ ? std::min(buildIR_->frames, maxFrames) : 0;
            buildLen_ = (int)((float)buildLen_ * std::max(0.05f, std::min(1.0f, buildTime_)));
            s.parts = (buildLen_ + kBlock - 1) / kBlock;
            if (s.parts > kMaxParts) s.parts = kMaxParts;
        }
        Set& s = H_[active_ ^ 1];
        const ImpulseResponse* ir = buildIR_;
        for (int count = 0; count < 2 && buildPart_ < s.parts; ++count, ++buildPart_)
        {
            Cpx* w = work_.data();
            const int start = buildPart_ * kBlock;
            const int fadeLen = std::max(1, buildLen_ / 3);
            for (int k = 0; k < kFFT; ++k)
            {
                float l = 0.0f, r = 0.0f;
                const int idx = start + k;
                if (k < kBlock && idx < buildLen_)
                {
                    const int ch = ir->channels;
                    l = ir->data[(size_t)idx * (size_t)ch] * (1.0f / 32768.0f);
                    r = ch > 1 ? ir->data[(size_t)idx * (size_t)ch + 1] * (1.0f / 32768.0f) : l;
                    // shorten smoothly: a raised-cosine fade over the last third
                    const int toEnd = buildLen_ - idx;
                    if (toEnd < fadeLen)
                    {
                        const float t = (float)toEnd / (float)fadeLen;
                        const float g = 0.5f - 0.5f * std::cos(3.14159265f * t);
                        l *= g; r *= g;
                    }
                    l *= ir->norm; r *= ir->norm;
                }
                w[k] = { l, r };
            }
            fft_.run(w, false);
            Cpx* hl = &s.L[(size_t)buildPart_ * kBins];
            Cpx* hr = &s.R[(size_t)buildPart_ * kBins];
            for (int k = 0; k < kBins; ++k)
            {
                const Cpx a = w[k], b = w[(kFFT - k) % kFFT];
                hl[k] = { 0.5f * (a.re + b.re), 0.5f * (a.im - b.im) };     // (Z[k] + conj Z[-k]) / 2
                hr[k] = { 0.5f * (a.im + b.im), -0.5f * (a.re - b.re) };    // (Z[k] - conj Z[-k]) / 2i
            }
        }
        if (buildPart_ >= s.parts)
        {
            builtIR_ = buildIR_; builtTime_ = buildTime_;
            readyToSwap_ = true;
        }
    }

    FFT fft_;
    Set H_[2];
    int active_ = 0;
    std::vector<Cpx> fdl_, accL_, accR_, work_;
    std::vector<float> inBuf_, outL_, outR_;
    int fill_ = 0, head_ = 0, partsDone_ = 0;

    const ImpulseResponse* wantIR_ = nullptr;
    const ImpulseResponse* builtIR_ = nullptr;
    const ImpulseResponse* buildIR_ = nullptr;
    float wantTime_ = 1.0f, builtTime_ = -1.0f, buildTime_ = 1.0f;
    bool building_ = false, readyToSwap_ = false;
    int buildPart_ = 0, buildLen_ = 0;
};

} // namespace tm3
