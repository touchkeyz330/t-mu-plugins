// ms_fx.h - Melt Station's FX rack: four slots, each one of seven stereo effects.
//
// SPDX-License-Identifier: MIT
//
//   REVERB      mix, size, tone            DELAY       mix, time (tempo), feedback
//   CHORUS      mix, rate, depth           PHASER      mix, rate, feedback
//   EQ          low, mid, high (+/-12 dB)  COMPRESSOR  threshold, ratio, makeup
//   DRIVE       amount, tone, mix
// Every buffer is allocated in prepare(); run() never allocates.

#pragma once
#include <algorithm>
#include <cmath>
#include <vector>

namespace msfx {

enum Type { EMPTY, REVERB, DELAY, CHORUS, PHASER, EQ, COMP, DRIVE, NUM_TYPES };
inline const char* typeName(int t)
{
    static const char* n[NUM_TYPES] = { "Empty", "Reverb", "Delay", "Chorus", "Phaser", "EQ", "Compressor", "Drive" };
    return t >= 0 && t < NUM_TYPES ? n[t] : "";
}
inline const char* knobName(int t, int k)
{
    static const char* n[NUM_TYPES][3] = {
        { "-", "-", "-" }, { "MIX", "SIZE", "TONE" }, { "MIX", "TIME", "FEEDBACK" }, { "MIX", "RATE", "DEPTH" },
        { "MIX", "RATE", "FEEDBACK" }, { "LOW", "MID", "HIGH" }, { "THRESHOLD", "RATIO", "MAKEUP" }, { "AMOUNT", "TONE", "MIX" } };
    return t >= 0 && t < NUM_TYPES && k >= 0 && k < 3 ? n[t][k] : "";
}
inline float knobDefault(int t, int k)
{
    static const float d[NUM_TYPES][3] = { { 0, 0, 0 }, { 30, 55, 60 }, { 30, 60, 40 }, { 40, 30, 50 }, { 50, 30, 40 },
                                           { 50, 50, 50 }, { 40, 40, 30 }, { 30, 50, 100 } };
    return t >= 0 && t < NUM_TYPES && k >= 0 && k < 3 ? d[t][k] : 0.0f;
}
const float kSyncBeats[6] = { 0.25f, 0.5f, 0.75f, 1.0f, 1.5f, 2.0f };
const char* const kSyncNames[6] = { "1/16", "1/8", "1/8.", "1/4", "1/4.", "1/2" };
inline int syncIndex(float v) { return std::min(5, std::max(0, (int)(v / 100.0f * 5.999f))); }

// how a knob's value reads on screen
inline std::string valueText(int t, int k, float v)
{
    char b[32];
    switch (t)
    {
        case DELAY: if (k == 1) return kSyncNames[syncIndex(v)]; break;
        case EQ: std::snprintf(b, sizeof b, "%+.1f dB", (v - 50.0f) / 50.0f * 12.0f); return b;
        case COMP:
            if (k == 0) { std::snprintf(b, sizeof b, "%.0f dB", -40.0f + v * 0.4f); return b; }
            if (k == 1) { std::snprintf(b, sizeof b, "%.1f:1", 1.0f + v / 100.0f * 19.0f); return b; }
            std::snprintf(b, sizeof b, "+%.1f dB", v / 100.0f * 18.0f); return b;
        case EMPTY: return "";
        default: break;
    }
    std::snprintf(b, sizeof b, "%d", (int)std::lround(v));
    return b;
}

struct Line
{
    std::vector<float> b; int mask = 0, w = 0;
    void init(int n) { int s = 1; while (s < n) s <<= 1; b.assign((size_t)s, 0.0f); mask = s - 1; w = 0; }
    void clear() { std::fill(b.begin(), b.end(), 0.0f); }
    inline void push(float x) { b[(size_t)w] = std::fabs(x) < 1e-18f ? 0.0f : x; w = (w + 1) & mask; }
    inline float tap(float d) const
    { const float rp = (float)w - d; int i = (int)std::floor(rp); const float f = rp - (float)i;
      const float a = b[(size_t)(i & mask)], c = b[(size_t)((i + 1) & mask)]; return a + (c - a) * f; }
};

struct Verb
{
    struct Comb { std::vector<float> b; int p = 0; float st = 0; };
    struct Allp { std::vector<float> b; int p = 0; };
    Comb cl[8], cr[8]; Allp al[4], ar[4];
    void prepare(double sr)
    {
        static const int c[8] = {1116, 1188, 1277, 1356, 1422, 1491, 1557, 1617}, a[4] = {556, 441, 341, 225};
        const double k = sr / 44100.0;
        for (int i = 0; i < 8; ++i) { cl[i].b.assign((size_t)(c[i] * k), 0.0f); cr[i].b.assign((size_t)((c[i] + 23) * k), 0.0f); }
        for (int i = 0; i < 4; ++i) { al[i].b.assign((size_t)(a[i] * k), 0.0f); ar[i].b.assign((size_t)((a[i] + 23) * k), 0.0f); }
    }
    void clear() { for (auto* s : { cl, cr }) for (int i = 0; i < 8; ++i) { std::fill(s[i].b.begin(), s[i].b.end(), 0.0f); s[i].st = 0; }
                   for (auto* s : { al, ar }) for (int i = 0; i < 4; ++i) std::fill(s[i].b.begin(), s[i].b.end(), 0.0f); }
    static inline float comb(Comb& c, float x, float fb, float d)
    { float o = c.b[(size_t)c.p]; c.st = o * (1 - d) + c.st * d; if (std::fabs(c.st) < 1e-18f) c.st = 0; c.b[(size_t)c.p] = x + c.st * fb; if (++c.p >= (int)c.b.size()) c.p = 0; return o; }
    static inline float allp(Allp& a, float x)
    { float v = a.b[(size_t)a.p]; float o = -x + v; const float st = x + v * 0.5f; a.b[(size_t)a.p] = std::fabs(st) < 1e-18f ? 0.0f : st; if (++a.p >= (int)a.b.size()) a.p = 0; return o; }
    inline void run(float inL, float inR, float size, float damp, float& l, float& r)
    {
        const float fb = 0.62f + 0.33f * size, xl = inL * 0.015f, xr = inR * 0.015f;
        l = r = 0;
        for (int i = 0; i < 8; ++i) { l += comb(cl[i], xl, fb, damp); r += comb(cr[i], xr, fb, damp); }
        for (int i = 0; i < 4; ++i) { l = allp(al[i], l); r = allp(ar[i], r); }
    }
};

struct Biquad
{
    float b0 = 1, b1 = 0, b2 = 0, a1 = 0, a2 = 0, z1[2] = { 0, 0 }, z2[2] = { 0, 0 };
    void shelf(bool high, float sr, float f, float db)
    {
        const float A = std::pow(10.0f, db / 40.0f), w = 6.2831853f * f / sr, cs = std::cos(w), sn = std::sin(w);
        const float al = sn / 2.0f * std::sqrt(2.0f), sq = 2.0f * std::sqrt(A) * al;
        float n0, n1, n2, d0, d1, d2;
        if (!high) { n0 = A * ((A + 1) - (A - 1) * cs + sq); n1 = 2 * A * ((A - 1) - (A + 1) * cs); n2 = A * ((A + 1) - (A - 1) * cs - sq);
                     d0 = (A + 1) + (A - 1) * cs + sq; d1 = -2 * ((A - 1) + (A + 1) * cs); d2 = (A + 1) + (A - 1) * cs - sq; }
        else { n0 = A * ((A + 1) + (A - 1) * cs + sq); n1 = -2 * A * ((A - 1) + (A + 1) * cs); n2 = A * ((A + 1) + (A - 1) * cs - sq);
               d0 = (A + 1) - (A - 1) * cs + sq; d1 = 2 * ((A - 1) - (A + 1) * cs); d2 = (A + 1) - (A - 1) * cs - sq; }
        b0 = n0 / d0; b1 = n1 / d0; b2 = n2 / d0; a1 = d1 / d0; a2 = d2 / d0;
    }
    void peak(float sr, float f, float q, float db)
    {
        const float A = std::pow(10.0f, db / 40.0f), w = 6.2831853f * f / sr, al = std::sin(w) / (2.0f * q), cs = std::cos(w);
        const float d0 = 1 + al / A;
        b0 = (1 + al * A) / d0; b1 = -2 * cs / d0; b2 = (1 - al * A) / d0; a1 = -2 * cs / d0; a2 = (1 - al / A) / d0;
    }
    inline float run(int ch, float x)
    { const float y = b0 * x + z1[ch]; z1[ch] = b1 * x - a1 * y + z2[ch]; z2[ch] = b2 * x - a2 * y;
      if (std::fabs(z1[ch]) < 1e-18f) z1[ch] = 0;
      if (std::fabs(z2[ch]) < 1e-18f) z2[ch] = 0;
      return y; }
    void clear() { z1[0] = z1[1] = z2[0] = z2[1] = 0; }
};

struct Slot
{
    int type = EMPTY, lastType = -1;
    float sr = 44100;
    Verb verb; Line dl[2], ch[2];
    float ph = 0, apState[2][4] = {}, phFb[2] = {}, env = 0, tone[2] = {};
    Biquad eq[3]; float eqKey[3] = { -99, -99, -99 };
    void prepare(double s)
    {
        sr = (float)s;
        verb.prepare(s);
        dl[0].init((int)(s * 4.2)); dl[1].init((int)(s * 4.2));
        ch[0].init((int)(s * 0.06)); ch[1].init((int)(s * 0.06));
        clear();
    }
    void clear()
    {
        verb.clear(); dl[0].clear(); dl[1].clear(); ch[0].clear(); ch[1].clear();
        for (auto& a : apState) for (float& v : a) v = 0;
        phFb[0] = phFb[1] = env = tone[0] = tone[1] = 0;
        for (auto& b : eq) b.clear();
    }
    // process a block in place; k = the slot's three knobs (0..100)
    void run(float* L, float* R, int n, const float* k, float bpm)
    {
        if (type != lastType) { clear(); lastType = type; for (float& e : eqKey) e = -99; }
        const float a = k[0] / 100.0f, b = k[1] / 100.0f, c = k[2] / 100.0f;
        switch (type)
        {
            case REVERB:
                for (int i = 0; i < n; ++i) { float l, r; verb.run(L[i], R[i], b, 0.05f + 0.6f * (1.0f - c), l, r); L[i] += l * a * 1.2f; R[i] += r * a * 1.2f; }
                break;
            case DELAY:
            {
                const float t = std::min(sr * 4.0f, kSyncBeats[syncIndex(k[1])] * 60.0f / std::max(20.0f, bpm) * sr);
                const float fb = c * 0.92f;
                for (int i = 0; i < n; ++i)
                {
                    const float dl0 = dl[0].tap(t), dr0 = dl[1].tap(t);
                    dl[0].push(L[i] * 0.7f + dr0 * fb); dl[1].push(R[i] * 0.7f + dl0 * fb);
                    L[i] += dl0 * a; R[i] += dr0 * a;
                }
                break;
            }
            case CHORUS:
            {
                const float rate = 0.08f + b * 3.0f, depth = (0.001f + c * 0.006f) * sr;
                for (int i = 0; i < n; ++i)
                {
                    ph += rate / sr; if (ph >= 1) ph -= 1;
                    ch[0].push(L[i]); ch[1].push(R[i]);
                    const float s1 = std::sin(6.2831853f * ph), s2 = std::sin(6.2831853f * (ph + 0.25f));
                    const float cl = ch[0].tap(0.012f * sr + depth * s1), cr = ch[1].tap(0.014f * sr + depth * s2);
                    L[i] = L[i] * (1 - 0.4f * a) + cl * a; R[i] = R[i] * (1 - 0.4f * a) + cr * a;
                }
                break;
            }
            case PHASER:
            {
                const float rate = 0.05f + b * 4.0f, fb = c * 0.85f;
                for (int i = 0; i < n; ++i)
                {
                    ph += rate / sr; if (ph >= 1) ph -= 1;
                    for (int s = 0; s < 2; ++s)
                    {
                        const float lfo = 0.5f + 0.5f * std::sin(6.2831853f * (ph + s * 0.25f));
                        const float f = 200.0f * std::pow(10.0f, lfo * 1.1f);
                        const float t = std::tan(3.14159265f * std::min(f, sr * 0.45f) / sr), coef = (t - 1) / (t + 1);
                        float x = (s ? R[i] : L[i]) + phFb[s] * fb;
                        for (int st = 0; st < 4; ++st) { const float y = coef * x + apState[s][st]; apState[s][st] = x - coef * y; x = y; }
                        phFb[s] = std::fabs(x) < 1e-18f ? 0.0f : x;
                        float& o = s ? R[i] : L[i];
                        o = o * (1 - 0.5f * a) + x * a * 0.5f;
                    }
                }
                break;
            }
            case EQ:
            {
                const float g[3] = { (a - 0.5f) * 24.0f, (b - 0.5f) * 24.0f, (c - 0.5f) * 24.0f };
                if (g[0] != eqKey[0]) { eq[0].shelf(false, sr, 120.0f, g[0]); eqKey[0] = g[0]; }
                if (g[1] != eqKey[1]) { eq[1].peak(sr, 1000.0f, 0.8f, g[1]); eqKey[1] = g[1]; }
                if (g[2] != eqKey[2]) { eq[2].shelf(true, sr, 6000.0f, g[2]); eqKey[2] = g[2]; }
                for (int i = 0; i < n; ++i)
                    for (int s = 0; s < 3; ++s) { L[i] = eq[s].run(0, L[i]); R[i] = eq[s].run(1, R[i]); }
                break;
            }
            case COMP:
            {
                const float thr = -40.0f + k[0] * 0.4f, ratio = 1.0f + b * 19.0f, makeup = std::pow(10.0f, c * 18.0f / 20.0f);
                const float at = std::exp(-1.0f / (0.004f * sr)), rl = std::exp(-1.0f / (0.12f * sr));
                for (int i = 0; i < n; ++i)
                {
                    const float x = std::max(std::fabs(L[i]), std::fabs(R[i]));
                    env = x > env ? at * env + (1 - at) * x : rl * env + (1 - rl) * x;
                    const float db = env > 1e-6f ? 20.0f * std::log10(env) : -120.0f;
                    const float over = db - thr;
                    const float gdb = over > 0 ? -over * (1.0f - 1.0f / ratio) : 0.0f;
                    const float gl = std::pow(10.0f, gdb / 20.0f) * makeup;
                    L[i] *= gl; R[i] *= gl;
                }
                break;
            }
            case DRIVE:
            {
                const float gain = 1.0f + a * 19.0f, lpk = 1.0f - std::exp(-6.2831853f * (800.0f + b * 16000.0f) / sr);
                const float norm = 1.0f / std::tanh(std::min(gain, 3.0f));
                for (int i = 0; i < n; ++i)
                    for (int s = 0; s < 2; ++s)
                    {
                        float& o = s ? R[i] : L[i];
                        float y = std::tanh(o * gain) * norm * 0.7f;
                        tone[s] += (y - tone[s]) * lpk; y = tone[s];
                        o = o * (1.0f - c) + y * c;
                    }
                break;
            }
            default: break;
        }
    }
};

} // namespace msfx
