// Melt Station (T-MU) - a polyphonic sample + synthesis workstation.
//
// SPDX-License-Identifier: MIT
//
// Signal flow, per voice:
//   SAMPLE LAYER   multisample instrument (built-in, or your own SFZ / WAV folder), tune, start
//   OSCILLATOR     one morphing wave: sine > triangle > saw > square > thin pulse, 3-voice unison
//                  detune, octave, a sub one octave down, noise
//   MORPH          blends the sample layer into the oscillator (0 = all sample, 100 = all osc)
//   FILTER         low / band / high pass or notch, cutoff, resonance, drive, envelope, key track
//   AMP            amp envelope, velocity
// Shared: LFO (to pitch, filter, morph, amp), glide, poly / mono / legato, bend.
// FX: drive, chorus, tempo ping-pong delay, reverb.
//
// MACROS (centre = the patch as designed):
//   TONE    darker <-> brighter: cutoff, resonance, a touch of drive
//   MORPH   more sample <-> more synth, and the oscillator's wave
//   MOTION  none <-> twice the patch's LFO movement, slower <-> faster
//   SPACE   dry <-> big: chorus, delay and reverb
//
// BROWSE page: category, a list of 8 patches, previous / next, PREVIEW (plays a note, a chord
// or a phrase - optionally every time you change patch), instrument previous / next.
//
// Parameter 0 is display only (the MPC nudges parameter 0 on every prepare).

#include "mpc_plugin.h"
#include "mpc_resources.h"
#include "dsp/svf.h"
#include "dsp/adsr.h"
#include "ms_instruments.h"
#include "ms_fx.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace {

using mpc::dsp::SVF;
using mpc::dsp::ADSR;

enum
{
    kInfo = 0, kVolume, kPatch, kM1, kM2, kM3, kM4,
    kInst, kSmpLevel, kSmpTune, kSmpStart,
    kOscWave, kOscLevel, kOscOct, kOscDetune, kSubLevel, kNoise, kMorph,
    kFType, kCut, kRes, kEnvAmt, kKeyTrk, kFDrive,
    kFA, kFD, kFS, kFR, kAA, kAD, kAS, kAR, kVelo,
    kL1Wave, kL1Rate, kL1Sync, kL1Pitch, kL1Cut, kL1Morph, kL1Amp,
    kGlide, kPlayMode, kBend,
    kDrive, kChoMix, kChoRate, kDlyMix, kDlyTime, kDlyFb, kRevMix, kRevSize,
    kCat, kPrev, kNext, kPreview, kAutoPrev, kPrevStyle, kInstPrev, kInstNext, kScroll,
    kRow1, kRow8 = kRow1 + 7, kRowBtn1, kRowBtn8 = kRowBtn1 + 7,
    kD1, kD2, kD3, kMeter, kNoteLight,
    // added later (always append): library search, favourites, paging, FX rack
    kKeyA, kKeyZ = kKeyA + 25, kKeySpace, kKeyBack, kKeyClear, kSearchDisp,
    kFavBtn, kFavOnly, kFavLight, kPageUp, kPageDown,
    kFxType, kFxOn = kFxType + 4, kFxK = kFxOn + 4, kFxName = kFxK + 12, kFxReset = kFxName + 12,
    kCatPage, kMore, kCat2,
    kNumParams
};
constexpr int kRows = 8;
constexpr int kVoices = 12;

const char* const kCats[] = { "All", "Keys", "Bass", "Lead", "Pad", "Pluck", "Bell", "Texture" };
constexpr int kNumCats = 8;
const float kDlyBeats[] = { 0.25f, 0.375f, 0.5f, 0.75f, 1.0f, 1.5f };

// ------------------------------------------------------------------ factory patches
struct PV { int p; float v; };
struct Patch { const char* name; int cat; const char* inst; std::vector<PV> vals; };
// cat: 1 keys 2 bass 3 lead 4 pad 5 pluck 6 bell 7 texture. inst "" = synth only (no sample layer)
const std::vector<Patch>& patches()
{
    static const std::vector<Patch> list = {
        { "Init", 0, "Glass EP", {} },
        // keys
        { "Glass EP", 1, "Glass EP", { {kMorph, 0}, {kCut, 82}, {kAR, 38}, {kChoMix, 28}, {kRevMix, 18} } },
        { "Felt Piano", 1, "Felt Keys", { {kMorph, 0}, {kCut, 70}, {kAR, 35}, {kRevMix, 22}, {kVelo, 70} } },
        { "Digital Glass", 1, "Glass EP", { {kVolume, 4}, {kMorph, 35}, {kOscWave, 20}, {kOscOct, 3}, {kCut, 88}, {kAD, 55}, {kAS, 20}, {kAR, 40}, {kChoMix, 40}, {kDlyMix, 18}, {kRevMix, 22} } },
        { "Dusty Keys", 1, "Felt Keys", { {kMorph, 0}, {kCut, 46}, {kRes, 15}, {kDrive, 30}, {kAR, 28}, {kRevMix, 12}, {kL1Wave, 4}, {kL1Rate, 30}, {kL1Pitch, 6} } },
        { "Tine Dream", 1, "Bell Tines", { {kVolume, 6}, {kMorph, 30}, {kOscWave, 0}, {kCut, 80}, {kAD, 70}, {kAS, 25}, {kAR, 55}, {kChoMix, 30}, {kRevMix, 30} } },
        // bass
        { "Sub Boom 808", 2, "Sub Boom", { {kVolume, -7}, {kMorph, 0}, {kPlayMode, 1}, {kGlide, 22}, {kCut, 70}, {kAD, 75}, {kAS, 0}, {kAR, 30}, {kDrive, 25} } },
        { "Morph Bass", 2, "", { {kOscWave, 55}, {kOscOct, 1}, {kSubLevel, 45}, {kPlayMode, 1}, {kCut, 32}, {kRes, 30}, {kEnvAmt, 55}, {kFD, 35}, {kFS, 15}, {kAR, 12}, {kDrive, 20} } },
        { "Rubber Bass", 2, "", { {kOscWave, 72}, {kOscOct, 1}, {kPlayMode, 2}, {kGlide, 15}, {kCut, 26}, {kRes, 62}, {kEnvAmt, 60}, {kFD, 30}, {kFS, 5}, {kAR, 10} } },
        { "Pluck Sub", 2, "Sub Boom", { {kMorph, 25}, {kOscWave, 50}, {kPlayMode, 1}, {kCut, 45}, {kEnvAmt, 40}, {kFD, 25}, {kFS, 0}, {kAD, 60}, {kAS, 0}, {kAR, 20} } },
        // lead
        { "Melt Lead", 3, "", { {kOscWave, 50}, {kOscDetune, 35}, {kPlayMode, 2}, {kGlide, 18}, {kCut, 62}, {kRes, 25}, {kEnvAmt, 25}, {kL1Pitch, 10}, {kL1Rate, 52}, {kDlyMix, 25}, {kRevMix, 15} } },
        { "Square Whistle", 3, "", { {kOscWave, 88}, {kPlayMode, 2}, {kGlide, 12}, {kCut, 75}, {kL1Pitch, 14}, {kL1Rate, 55}, {kAA, 10}, {kDlyMix, 22}, {kRevMix, 20} } },
        { "Glass Lead", 3, "Glass EP", { {kVolume, 1}, {kMorph, 60}, {kOscWave, 45}, {kPlayMode, 1}, {kCut, 70}, {kRes, 20}, {kAS, 80}, {kDlyMix, 22}, {kRevMix, 15} } },
        { "Soft Sine Lead", 3, "", { {kOscWave, 5}, {kPlayMode, 2}, {kGlide, 25}, {kCut, 90}, {kAA, 12}, {kL1Pitch, 12}, {kL1Rate, 50}, {kChoMix, 25}, {kRevMix, 25} } },
        // pad
        { "Velvet Strings", 4, "Silk Strings", { {kMorph, 0}, {kCut, 66}, {kAA, 40}, {kAR, 55}, {kChoMix, 30}, {kRevMix, 35} } },
        { "Air Choir", 4, "Air Choir", { {kMorph, 0}, {kCut, 75}, {kAA, 35}, {kAR, 55}, {kRevMix, 40}, {kRevSize, 70} } },
        { "Morph Pad", 4, "Silk Strings", { {kMorph, 45}, {kOscWave, 40}, {kOscDetune, 40}, {kCut, 55}, {kAA, 50}, {kAR, 60}, {kL1Wave, 4}, {kL1Rate, 22}, {kL1Morph, 45}, {kChoMix, 35}, {kRevMix, 40} } },
        { "Dark Matter", 4, "", { {kVolume, 4}, {kOscWave, 50}, {kOscDetune, 55}, {kSubLevel, 30}, {kCut, 30}, {kRes, 25}, {kAA, 60}, {kAR, 70}, {kL1Rate, 12}, {kL1Cut, 25}, {kRevMix, 45}, {kRevSize, 80} } },
        { "Choir Morph", 4, "Air Choir", { {kMorph, 35}, {kOscWave, 25}, {kCut, 68}, {kAA, 40}, {kAR, 60}, {kL1Wave, 4}, {kL1Rate, 18}, {kL1Morph, 60}, {kRevMix, 45} } },
        // pluck
        { "Kalimba", 5, "Kalimba", { {kMorph, 0}, {kCut, 85}, {kAR, 45}, {kRevMix, 25} } },
        { "Kalimba Echo", 5, "Kalimba", { {kMorph, 0}, {kCut, 80}, {kAR, 45}, {kDlyMix, 38}, {kDlyFb, 45}, {kRevMix, 25} } },
        { "Saw Pluck", 5, "", { {kVolume, 6}, {kOscWave, 50}, {kOscDetune, 20}, {kCut, 30}, {kRes, 30}, {kEnvAmt, 70}, {kFD, 28}, {kFS, 0}, {kAD, 45}, {kAS, 0}, {kAR, 30}, {kDlyMix, 20}, {kRevMix, 20} } },
        { "Triangle Pluck", 5, "", { {kVolume, 0}, {kOscWave, 25}, {kOscOct, 3}, {kCut, 60}, {kEnvAmt, 30}, {kFD, 30}, {kAD, 40}, {kAS, 0}, {kAR, 30}, {kRevMix, 25} } },
        // bell
        { "Bell Tines", 6, "Bell Tines", { {kMorph, 0}, {kCut, 90}, {kAR, 60}, {kRevMix, 30} } },
        { "Crystal Bell", 6, "Bell Tines", { {kVolume, 4}, {kMorph, 30}, {kOscWave, 0}, {kOscOct, 3}, {kCut, 92}, {kAD, 70}, {kAS, 0}, {kAR, 60}, {kChoMix, 25}, {kRevMix, 40} } },
        { "Music Box", 6, "Kalimba", { {kMorph, 20}, {kOscWave, 0}, {kOscOct, 3}, {kSmpTune, 12}, {kCut, 88}, {kAR, 50}, {kRevMix, 35} } },
        // texture
        { "Noise Wind", 7, "", { {kVolume, 2}, {kOscLevel, 0}, {kNoise, 80}, {kFType, 1}, {kCut, 55}, {kRes, 70}, {kAA, 55}, {kAR, 65}, {kL1Rate, 15}, {kL1Cut, 40}, {kRevMix, 50} } },
        { "Morph Sweep", 7, "", { {kOscWave, 50}, {kOscDetune, 45}, {kCut, 50}, {kRes, 35}, {kAA, 45}, {kAR, 60}, {kL1Wave, 0}, {kL1Rate, 25}, {kL1Cut, 35}, {kL1Morph, 70}, {kDlyMix, 25}, {kRevMix, 40} } },
        { "Night Drone", 7, "Air Choir", { {kVolume, 2}, {kMorph, 50}, {kOscWave, 15}, {kOscOct, 1}, {kSubLevel, 30}, {kCut, 40}, {kAA, 70}, {kAR, 75}, {kL1Rate, 8}, {kL1Cut, 20}, {kRevMix, 55}, {kRevSize, 85} } },
    };
    return list;
}
// the second row of categories ("MORE"): tags worked out from each patch's own settings
enum { T_SAMPLED, T_SYNTH, T_MONO, T_MOVING, T_SPACIOUS, T_DARK, T_BRIGHT, T_FAVS };
inline float patchVal(const Patch& p, int prm, float def) { for (const PV& v : p.vals) if (v.p == prm) return v.v; return def; }
inline bool hasTag(const Patch& p, int tag, bool fav)
{
    const bool sampled = p.inst[0] != 0 && patchVal(p, kMorph, 0.0f) < 70.0f;
    switch (tag)
    {
        case T_SAMPLED:  return sampled;
        case T_SYNTH:    return !sampled;
        case T_MONO:     return patchVal(p, kPlayMode, 0.0f) >= 1.0f;
        case T_MOVING:   return patchVal(p, kL1Pitch, 0) + patchVal(p, kL1Cut, 0) + patchVal(p, kL1Morph, 0) + patchVal(p, kL1Amp, 0) > 0.0f;
        case T_SPACIOUS: return patchVal(p, kRevMix, 0) + patchVal(p, kDlyMix, 0) >= 40.0f;
        case T_DARK:     return patchVal(p, kCut, 75.0f) <= 46.0f;
        case T_BRIGHT:   return patchVal(p, kCut, 75.0f) >= 80.0f;
        default:         return fav;
    }
}
std::vector<int> filterList(int cat, uint64_t favs, bool favOnly, const std::string& search, int page = 0, int tag = 0)
{
    std::vector<int> out;
    const auto& list = patches();
    std::string q; for (char ch : search) q += (char)std::tolower((unsigned char)ch);
    for (int i = 0; i < (int)list.size(); ++i)
    {
        if (page == 0 && cat != 0 && list[(size_t)i].cat != cat) continue;
        if (page == 1 && (i == 0 || !hasTag(list[(size_t)i], tag, (favs >> i & 1u) != 0))) continue;
        if (favOnly && !(favs >> i & 1u)) continue;
        if (!q.empty())
        {
            std::string n = list[(size_t)i].name; for (char& ch : n) ch = (char)std::tolower((unsigned char)ch);
            if (n.find(q) == std::string::npos) continue;
        }
        out.push_back(i);
    }
    return out;
}

// ------------------------------------------------------------------ building blocks
inline float polyBlep(float t, float dt)
{
    if (t < dt) { t /= dt; return t + t - t * t - 1.0f; }
    if (t > 1.0f - dt) { t = (t - 1.0f) / dt; return t * t + t + t + 1.0f; }
    return 0.0f;
}
struct Xor { uint32_t s = 0x9E3779B9u; inline float next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (float)(int32_t)s * (1.0f / 2147483648.0f); } };
struct Delay
{
    std::vector<float> b; int mask = 0, w = 0;
    void init(int n) { int s = 1; while (s < n) s <<= 1; b.assign((size_t)s, 0.0f); mask = s - 1; w = 0; }
    void clear() { std::fill(b.begin(), b.end(), 0.0f); }
    inline void push(float x) { b[(size_t)w] = std::fabs(x) < 1e-18f ? 0.0f : x; w = (w + 1) & mask; }
    inline float tap(float d) const
    { const float rp = (float)w - d; int i = (int)std::floor(rp); const float f = rp - (float)i;
      const float a = b[(size_t)(i & mask)], c = b[(size_t)((i + 1) & mask)]; return a + (c - a) * f; }
};
struct Reverb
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
    inline void run(float inL, float inR, float size, float& l, float& r)
    {
        const float fb = 0.62f + 0.3f * size, xl = inL * 0.015f, xr = inR * 0.015f;
        l = r = 0;
        for (int i = 0; i < 8; ++i) { l += comb(cl[i], xl, fb, 0.3f); r += comb(cr[i], xr, fb, 0.3f); }
        for (int i = 0; i < 4; ++i) { l = allp(al[i], l); r = allp(ar[i], r); }
    }
};

struct Voice
{
    bool active = false, gate = false, preview = false;
    int note = 60, region = -1;
    float vel = 0.8f, curNote = 60, targetNote = 60;
    double pos = 0;
    float ph[3] = { 0, 0.33f, 0.67f }, subPh = 0;
    uint32_t age = 0;
    ADSR fEnv, aEnv;
    SVF filt;
};

class MeltStation : public mpc::Plugin
{
public:
    MeltStation() : mpc::Plugin(makeInfo())
    {
        using mpc::floatParam; using mpc::intParam; using mpc::choiceParam;
        addParam(intParam("info", "Info", 0, 1000, 0));
        addParam(floatParam("volume", "Volume", -40.0f, 6.0f, -4.0f, "dB", 1));
        { std::vector<std::string> n; for (const auto& p : patches()) n.push_back(p.name); addParam(choiceParam("patch", "Patch", n, 1)); }
        addParam(floatParam("m1", "Tone", 0, 100, 50, "", 0));
        addParam(floatParam("m2", "Morph Macro", 0, 100, 50, "", 0));
        addParam(floatParam("m3", "Motion", 0, 100, 50, "", 0));
        addParam(floatParam("m4", "Space", 0, 100, 50, "", 0));
        addParam(intParam("inst", "Instrument", 0, 999, 0));
        addParam(floatParam("smplevel", "Sample Level", 0, 100, 85, "", 0));
        addParam(intParam("smptune", "Sample Tune", -24, 24, 0));
        addParam(floatParam("smpstart", "Sample Start", 0, 100, 0, "%", 0));
        addParam(floatParam("oscwave", "Osc Wave", 0, 100, 50, "", 0));
        addParam(floatParam("osclevel", "Osc Level", 0, 100, 75, "", 0));
        addParam(choiceParam("oscoct", "Osc Octave", { "32'", "16'", "8'", "4'" }, 2));
        addParam(floatParam("oscdetune", "Unison Detune", 0, 100, 0, "", 0));
        addParam(floatParam("sub", "Sub Level", 0, 100, 0, "", 0));
        addParam(floatParam("noise", "Noise", 0, 100, 0, "", 0));
        addParam(floatParam("morph", "Morph", 0, 100, 100, "", 0));
        addParam(choiceParam("ftype", "Filter Type", { "Low Pass", "Band Pass", "High Pass", "Notch" }, 0));
        addParam(floatParam("cut", "Cutoff", 0, 100, 75, "", 0));
        addParam(floatParam("res", "Resonance", 0, 100, 10, "", 0));
        addParam(floatParam("envamt", "Filter Env", -100, 100, 15, "", 0));
        addParam(floatParam("keytrk", "Key Track", 0, 100, 50, "%", 0));
        addParam(floatParam("fdrive", "Filter Drive", 0, 100, 0, "", 0));
        addParam(floatParam("fa", "F Attack", 0, 100, 1, "", 0));
        addParam(floatParam("fd", "F Decay", 0, 100, 45, "", 0));
        addParam(floatParam("fs", "F Sustain", 0, 100, 40, "", 0));
        addParam(floatParam("fr", "F Release", 0, 100, 35, "", 0));
        addParam(floatParam("aa", "A Attack", 0, 100, 1, "", 0));
        addParam(floatParam("ad", "A Decay", 0, 100, 50, "", 0));
        addParam(floatParam("as", "A Sustain", 0, 100, 85, "", 0));
        addParam(floatParam("ar", "A Release", 0, 100, 30, "", 0));
        addParam(floatParam("velo", "Velocity", 0, 100, 55, "%", 0));
        addParam(choiceParam("l1wave", "LFO Wave", { "Triangle", "Saw", "Square", "S&H", "Sine" }, 4));
        addParam(floatParam("l1rate", "LFO Rate", 0, 100, 45, "", 0));
        addParam(choiceParam("l1sync", "LFO Sync", { "Free", "Tempo" }, 0));
        addParam(floatParam("l1pitch", "LFO > Pitch", 0, 100, 0, "", 0));
        addParam(floatParam("l1cut", "LFO > Filter", 0, 100, 0, "", 0));
        addParam(floatParam("l1morph", "LFO > Morph", 0, 100, 0, "", 0));
        addParam(floatParam("l1amp", "LFO > Amp", 0, 100, 0, "", 0));
        addParam(floatParam("glide", "Glide", 0, 100, 0, "", 0));
        addParam(choiceParam("playmode", "Play Mode", { "Poly", "Mono", "Legato" }, 0));
        addParam(intParam("bend", "Bend Range", 0, 12, 2));
        addParam(floatParam("drive", "Drive", 0, 100, 0, "", 0));
        addParam(floatParam("chomix", "Chorus", 0, 100, 0, "", 0));
        addParam(floatParam("chorate", "Chorus Rate", 0, 100, 30, "", 0));
        addParam(floatParam("dlymix", "Delay", 0, 100, 0, "", 0));
        addParam(choiceParam("dlytime", "Delay Time", { "1/16", "1/16.", "1/8", "1/8.", "1/4", "1/4." }, 3));
        addParam(floatParam("dlyfb", "Delay Feedback", 0, 100, 35, "", 0));
        addParam(floatParam("revmix", "Reverb", 0, 100, 0, "", 0));
        addParam(floatParam("revsize", "Reverb Size", 0, 100, 55, "", 0));
        { std::vector<std::string> c(kCats, kCats + kNumCats); addParam(choiceParam("cat", "Category", c, 0)); }
        addParam(intParam("prev", "Previous", 0, 1, 0));
        addParam(intParam("next", "Next", 0, 1, 0));
        addParam(intParam("preview", "Preview", 0, 1, 0));
        addParam(choiceParam("autoprev", "Auto Preview", { "Off", "On" }, 1));
        addParam(choiceParam("prevstyle", "Preview Style", { "Note", "Chord", "Phrase" }, 1));
        addParam(intParam("instprev", "Instrument Prev", 0, 1, 0));
        addParam(intParam("instnext", "Instrument Next", 0, 1, 0));
        addParam(intParam("scroll", "Scroll", 0, 200, 0));
        for (int k = 0; k < kRows; ++k) { char id[16], nm[16]; std::snprintf(id, sizeof id, "row%d", k + 1); std::snprintf(nm, sizeof nm, "Row %d", k + 1); addParam(intParam(id, nm, 0, 1000, 0)); }
        for (int k = 0; k < kRows; ++k) { char id[16], nm[16]; std::snprintf(id, sizeof id, "rowbtn%d", k + 1); std::snprintf(nm, sizeof nm, "Pick Row %d", k + 1); addParam(intParam(id, nm, 0, 1, 0)); }
        addParam(intParam("d1", "Display 1", 0, 1000, 0));
        addParam(intParam("d2", "Display 2", 0, 1000, 0));
        addParam(intParam("d3", "Display 3", 0, 1000, 0));
        addParam(floatParam("meter", "Meter", 0, 1, 0, "", 2));
        addParam(intParam("notelight", "Note Light", 0, 1, 0));
        for (int k = 0; k < 26; ++k) { char id[16], nm[16]; std::snprintf(id, sizeof id, "key%c", 'a' + k); std::snprintf(nm, sizeof nm, "Key %c", 'A' + k); addParam(intParam(id, nm, 0, 1, 0)); }
        addParam(intParam("keyspace", "Key Space", 0, 1, 0));
        addParam(intParam("keyback", "Key Back", 0, 1, 0));
        addParam(intParam("keyclear", "Key Clear", 0, 1, 0));
        addParam(intParam("searchdisp", "Search", 0, 1000, 0));
        addParam(intParam("favbtn", "Favourite", 0, 1, 0));
        addParam(choiceParam("favonly", "Favorites Only", { "Off", "On" }, 0));
        addParam(intParam("favlight", "Favorite Light", 0, 1, 0));
        addParam(intParam("pageup", "Page Up", 0, 1, 0));
        addParam(intParam("pagedown", "Page Down", 0, 1, 0));
        {
            std::vector<std::string> t; for (int k = 0; k < msfx::NUM_TYPES; ++k) t.push_back(msfx::typeName(k));
            for (int k = 0; k < 4; ++k) { char id[16], nm[24]; std::snprintf(id, sizeof id, "fx%dtype", k + 1); std::snprintf(nm, sizeof nm, "FX %d Type", k + 1); addParam(choiceParam(id, nm, t, 0)); }
        }
        for (int k = 0; k < 4; ++k) { char id[16], nm[24]; std::snprintf(id, sizeof id, "fx%don", k + 1); std::snprintf(nm, sizeof nm, "FX %d On", k + 1); addParam(choiceParam(id, nm, { "Off", "On" }, 1)); }
        for (int k = 0; k < 12; ++k) { char id[16], nm[24]; std::snprintf(id, sizeof id, "fx%dk%d", k / 3 + 1, k % 3 + 1); std::snprintf(nm, sizeof nm, "FX %d Knob %d", k / 3 + 1, k % 3 + 1); addParam(floatParam(id, nm, 0, 100, 0, "", 0)); }
        for (int k = 0; k < 12; ++k) { char id[16], nm[24]; std::snprintf(id, sizeof id, "fx%dn%d", k / 3 + 1, k % 3 + 1); std::snprintf(nm, sizeof nm, "FX %d Name %d", k / 3 + 1, k % 3 + 1); addParam(intParam(id, nm, 0, 1000, 0)); }
        addParam(intParam("fxreset", "Reset All FX", 0, 1, 0));
        addParam(choiceParam("catpage", "Category Page", { "Main", "More" }, 0));
        addParam(intParam("more", "More Categories", 0, 1, 0));
        addParam(choiceParam("cat2", "Smart Filter", { "Sampled", "Synth", "Mono", "Moving", "Spacious", "Dark", "Bright", "Favorites" }, 0));
        for (auto& f : notify_) f.store(0);
        for (auto& b : btnState_) b = false;
        {
            std::lock_guard<std::mutex> g(listMu_);
            for (int b = 0; b < ms::B_COUNT; ++b) { ms::Entry e; e.name = ms::builtInName(b); e.builtIn = b; list_.push_back(e); }
        }
        setMsg("Ready");
    }
    ~MeltStation() override
    {
        running_.store(false);
        if (worker_.joinable()) worker_.join();
        delete pending_.exchange(nullptr);
        delete retired_.exchange(nullptr);
        delete cur_;
    }

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo i;
        i.name = "Melt Station"; i.vendor = "T-MU";
        i.uniqueId = MPC_FOURCC('T', 'm', 's', 't');
        i.version = 1000; i.isInstrument = true; i.numInputs = 0; i.numOutputs = 2;
        i.tailSamples = 44100 * 4;
        return i;
    }

    // ------------------------------------------------------------------ text on the screen
    bool formatValue(int index, float plain, std::string& out) override
    {
        char b[96];
        if (index >= kRow1 && index <= kRow8)
        {
            const auto f = filtered();
            const int i = getInt(kScroll) + (index - kRow1);
            if (i < 0 || i >= (int)f.size()) { out = (index == kRow1 && f.empty()) ? "   no patches match" : ""; return true; }
            const auto& p = patches()[(size_t)f[(size_t)i]];
            std::snprintf(b, sizeof b, "%s %2d  %s%s", f[(size_t)i] == getInt(kPatch) ? ">" : " ", f[(size_t)i], p.name, (fav_.load() >> f[(size_t)i] & 1u) ? "   *" : "");
            out = b; return true;
        }
        switch (index)
        {
            case kInfo: out = "MELT STATION"; return true;
            case kD1: out = patches()[(size_t)mpc::clamp(getInt(kPatch), 0, (int)patches().size() - 1)].name; return true;
            case kD2:
            {
                const auto& p = patches()[(size_t)mpc::clamp(getInt(kPatch), 0, (int)patches().size() - 1)];
                std::string cat = kCats[p.cat]; for (char& c : cat) c = (char)std::toupper((unsigned char)c);
                out = cat + "   |   " + instName(getInt(kInst));
                return true;
            }
            case kD3: { std::lock_guard<std::mutex> g(msgMu_); out = msg_; return true; }
            case kSearchDisp: { const std::string q = searchText(); out = q.empty() ? "type to search ..." : q + "_"; return true; }
            case kFavLight: case kFavBtn: case kPageUp: case kPageDown: case kFxReset: case kKeySpace: case kKeyBack: case kKeyClear: case kMore: out = ""; return true;
            case kInst: out = instName((int)std::lround(plain)); return true;
            case kVolume: std::snprintf(b, sizeof b, "%+.1f dB", plain); out = b; return true;
            case kSmpTune: std::snprintf(b, sizeof b, "%+d st", (int)std::lround(plain)); out = b; return true;
            case kCut: { const float f = cutHz(plain / 100.0f); if (f >= 1000) std::snprintf(b, sizeof b, "%.1f kHz", f / 1000.0f); else std::snprintf(b, sizeof b, "%d Hz", (int)f); out = b; return true; }
            case kEnvAmt: std::snprintf(b, sizeof b, "%+d", (int)std::lround(plain)); out = b; return true;
            case kFA: case kFD: case kFR: case kAA: case kAD: case kAR:
            { const float ms = egMs(plain / 100.0f); if (ms >= 1000) std::snprintf(b, sizeof b, "%.2f s", ms / 1000.0f); else std::snprintf(b, sizeof b, "%d ms", (int)ms); out = b; return true; }
            case kL1Rate: if (getInt(kL1Sync)) { out = syncName(plain); return true; } std::snprintf(b, sizeof b, "%.2f Hz", lfoHz(plain / 100.0f)); out = b; return true;
            case kGlide: { if (plain < 0.5f) { out = "OFF"; return true; } std::snprintf(b, sizeof b, "%d ms", (int)egMs(plain / 100.0f * 0.8f)); out = b; return true; }
            case kOscWave: out = waveName(plain / 100.0f); return true;
            case kMorph: { const int m = (int)std::lround(plain); if (m <= 0) out = "SAMPLE"; else if (m >= 100) out = "SYNTH"; else { std::snprintf(b, sizeof b, "%d / %d", 100 - m, m); out = b; } return true; }
            case kM1: case kM2: case kM3: case kM4:
            { const int v = (int)std::lround(plain) - 50; if (v == 0) out = "0"; else { std::snprintf(b, sizeof b, "%+d", v); out = b; } return true; }
            case kBend: std::snprintf(b, sizeof b, "%d st", (int)std::lround(plain)); out = b; return true;
            case kScroll: case kMeter: case kNoteLight: case kPrev: case kNext: case kPreview: case kInstPrev: case kInstNext: out = ""; return true;
            default:
                if (index >= kRowBtn1 && index <= kRowBtn8) { out = ""; return true; }
                if (index >= kKeyA && index <= kKeyZ) { out = ""; return true; }
                if (index >= kFxName && index < kFxName + 12) { out = msfx::knobName(mpc::clamp(getInt(kFxType + (index - kFxName) / 3), 0, msfx::NUM_TYPES - 1), (index - kFxName) % 3); return true; }
                if (index >= kFxK && index < kFxK + 12) { out = msfx::valueText(mpc::clamp(getInt(kFxType + (index - kFxK) / 3), 0, msfx::NUM_TYPES - 1), (index - kFxK) % 3, plain); return true; }
                return false;
        }
    }

    // a saved project: its parameters are already right, so a "patch change" must not re-apply the patch
    void saveExtraState(std::vector<uint8_t>& out) override
    {
        const std::string name = instName(getInt(kInst));
        out.assign({ 'M', 'S', 'T', '1' });
        out.insert(out.end(), name.begin(), name.end());
    }
    void loadExtraState(const uint8_t* data, size_t size) override
    {
        stateLoaded_.store(true);
        if (size >= 4 && std::memcmp(data, "MST1", 4) == 0)
        {
            std::lock_guard<std::mutex> g(listMu_);
            wantInstName_.assign((const char*)data + 4, size - 4);
        }
    }

    void prepare(double sr, int) override
    {
        sr_ = (float)sr;
        for (auto& v : voices_) { v.fEnv.setSampleRate(sr); v.aEnv.setSampleRate(sr); v.filt.setSampleRate(sr); v.active = false; }
        cho_[0].init((int)(sr * 0.05)); cho_[1].init((int)(sr * 0.05));
        dly_[0].init((int)(sr * 3.2)); dly_[1].init((int)(sr * 3.2));
        verb_.prepare(sr);
        for (auto& sl : rack_) sl.prepare(sr);
        lastPatch_ = getInt(kPatch);
        guard_ = 0.4f;
        for (int i = 0; i < kNumParams; ++i) if (isButton(i)) btnState_[i] = getInt(i) != 0;
        if (!running_.exchange(true)) worker_ = std::thread([this] { work(); });
    }

    void reset() override
    {
        for (auto& v : voices_) { v.active = false; v.aEnv.reset(); v.fEnv.reset(); v.filt.reset(); }
        cho_[0].clear(); cho_[1].clear(); dly_[0].clear(); dly_[1].clear(); verb_.clear();
        for (auto& sl : rack_) sl.clear();
        nHeld_ = 0; prevQ_.clear();
    }

    void process(mpc::ProcessContext& ctx) override
    {
        const int n = std::min(ctx.numFrames, 4096);
        float* outL = ctx.outputs[0];
        float* outR = ctx.numOutputs > 1 ? ctx.outputs[1] : ctx.outputs[0];
        const mpc::Transport& tr = ctx.transport;
        bpm_ = (tr.valid && tr.tempoValid && tr.bpm > 20) ? (float)tr.bpm : 120.0f;

        // a newly loaded instrument goes live here; the old one is handed back to the worker
        if (ms::Instrument* p = pending_.exchange(nullptr))
        {
            ms::Instrument* old = cur_;
            cur_ = p;
            for (auto& v : voices_) v.region = -1;
            if (old) { delete retired_.exchange(old); }
        }
        controls();

        // ---- block settings
        const float b1 = (get(kM1) - 50) / 50.0f, b2 = (get(kM2) - 50) / 50.0f, m3 = get(kM3) / 50.0f, m4 = get(kM4) / 100.0f;
        const float motion = m3, motionRate = std::pow(2.0f, (get(kM3) - 50) / 50.0f);
        const float cutoffMacro = b1 * 3.0f;
        const float resv = mpc::clamp(get(kRes) / 100.0f + b1 * 0.12f, 0.0f, 0.97f);
        const float fdrive = 1.0f + 6.0f * mpc::clamp(get(kFDrive) / 100.0f + std::max(0.0f, b1) * 0.25f, 0.0f, 1.0f);
        const float morphBase = mpc::clamp(get(kMorph) / 100.0f + b2 * 0.5f, 0.0f, 1.0f);
        const float waveBase = mpc::clamp(get(kOscWave) / 100.0f + b2 * 0.3f, 0.0f, 1.0f);
        const float smpLvl = get(kSmpLevel) / 100.0f, oscLvl = get(kOscLevel) / 100.0f, subLvl = get(kSubLevel) / 100.0f, noiseLvl = get(kNoise) / 100.0f;
        const float det = get(kOscDetune) / 100.0f;
        const float oct = (float)(mpc::clamp(getInt(kOscOct), 0, 3) - 2) * 12.0f;
        const float smpTune = (float)getInt(kSmpTune);
        const int ftype = getInt(kFType);
        const float cut = get(kCut) / 100.0f, envAmt = get(kEnvAmt) / 100.0f, keyTrk = get(kKeyTrk) / 100.0f;
        const float velAmt = get(kVelo) / 100.0f;
        const float l1p = get(kL1Pitch) / 100.0f * motion, l1c = get(kL1Cut) / 100.0f * motion, l1m = get(kL1Morph) / 100.0f * motion, l1a = get(kL1Amp) / 100.0f * motion;
        const float lfoRate = (getInt(kL1Sync) ? bpm_ / 60.0f / syncBeats(get(kL1Rate)) : lfoHz(get(kL1Rate) / 100.0f)) * motionRate;
        const float glideMs = get(kGlide) < 0.5f ? 0.0f : egMs(get(kGlide) / 100.0f * 0.8f);
        const float glideK = glideMs <= 0 ? 1.0f : 1.0f - std::exp(-16.0f / (glideMs * 0.001f * sr_));
        const float bendSemi = bend_ * (float)getInt(kBend);
        const float vol = std::pow(10.0f, get(kVolume) / 20.0f);
        const float drive = get(kDrive) / 100.0f;
        auto spaced = [&](float mix, float extra) { return m4 < 0.5f ? mix * m4 * 2.0f : std::min(1.0f, mix + (m4 - 0.5f) * 2.0f * extra); };
        const float choMix = spaced(get(kChoMix) / 100.0f, 0.25f), dlyMix = spaced(get(kDlyMix) / 100.0f, 0.3f), revMix = spaced(get(kRevMix) / 100.0f, 0.45f);
        const float choRate = 0.1f + get(kChoRate) / 100.0f * 2.0f;
        const float dlyFb = get(kDlyFb) / 100.0f * 0.9f, revSize = get(kRevSize) / 100.0f;
        const float dlyT = mpc::clamp(kDlyBeats[mpc::clamp(getInt(kDlyTime), 0, 5)] * 60.0f / bpm_ * sr_, 64.0f, sr_ * 3.0f);
        {
            const float fa = egMs(get(kFA) / 100.0f), fd = egMs(get(kFD) / 100.0f), fs = get(kFS) / 100.0f, fr = egMs(get(kFR) / 100.0f);
            const float aa = egMs(get(kAA) / 100.0f), ad = egMs(get(kAD) / 100.0f), as = get(kAS) / 100.0f, ar = egMs(get(kAR) / 100.0f);
            for (auto& v : voices_) { v.fEnv.set(fa, fd, fs, fr); v.aEnv.set(aa, ad, as, ar); v.filt.setDrive(fdrive); }
        }
        const ms::Instrument* inst = cur_;
        const int lfoWave = getInt(kL1Wave);

        float pk = 0;
        int mi = 0;
        for (int start = 0; start < n; start += 16)
        {
            const int end = std::min(n, start + 16);
            // events in this slice (MIDI and the preview player)
            while (mi < ctx.numMidiEvents && ctx.midi[mi].sampleOffset < end) midi(ctx.midi[mi++]);
            runPreview(end - start);
            // LFO (control rate)
            lfoPh_ += lfoRate * (float)(end - start) / sr_;
            if (lfoPh_ >= 1) { lfoPh_ -= std::floor(lfoPh_); sh_ = rng_.next(); }
            const float lfo = lfoValue(lfoWave);
            const float morph = mpc::clamp(morphBase + lfo * l1m * 0.5f, 0.0f, 1.0f);
            const float wave = waveBase;
            const float ampLfo = 1.0f - l1a * 0.5f * (1.0f + lfo);
            for (auto& v : voices_)
            {
                if (!v.active) continue;
                v.curNote += (v.targetNote - v.curNote) * glideK;
                const float vg = 1.0f - velAmt + velAmt * v.vel;
                const float pitch = v.curNote + bendSemi + lfo * l1p * 1.0f;
                const float hz = mpc::clamp(440.0f * std::pow(2.0f, (pitch + oct - 69.0f) / 12.0f), 4.0f, sr_ * 0.45f);
                const float dt = hz / sr_;
                const float detC[3] = { 1.0f, std::pow(2.0f, det * 0.25f / 12.0f), std::pow(2.0f, -det * 0.25f / 12.0f) };
                const float keyOct = (v.curNote - 60.0f) / 12.0f * keyTrk;
                // sample playback rate
                double step = 0; long len = 0, ls = -1, le = -1; const float* buf = nullptr; float rgain = 1;
                if (inst && v.region >= 0 && v.region < (int)inst->regions.size())
                {
                    const ms::Region& r = inst->regions[(size_t)v.region];
                    buf = inst->bufs[(size_t)r.buf].data(); len = (long)inst->bufs[(size_t)r.buf].size();
                    ls = r.loopStart; le = r.loopEnd; rgain = r.gain;
                    step = std::pow(2.0, (pitch + smpTune + r.tuneCents / 100.0f - r.root) / 12.0) * inst->rates[(size_t)r.buf] / sr_;
                }
                const float sGain = smpLvl * (1.0f - morph) * rgain, oGain = oscLvl * morph;
                const float fe0 = v.fEnv.process();
                for (int k = start + 1; k < end; ++k) v.fEnv.process();          // the envelope runs every sample
                const float fc = cutHz(cut) * std::pow(2.0f, cutoffMacro + envAmt * fe0 * 6.0f + keyOct + lfo * l1c * 2.0f);
                v.filt.set(mpc::clamp(fc, 20.0f, sr_ * 0.45f), resv);
                for (int i = start; i < end; ++i)
                {
                    float x = 0;
                    if (buf && sGain > 0.0001f)
                    {
                        const long ip = (long)v.pos;
                        if (ip + 2 < len)
                        {
                            const float f = (float)(v.pos - (double)ip);
                            const float a0 = ip > 0 ? buf[ip - 1] : buf[ip], a1 = buf[ip], a2 = buf[ip + 1], a3 = buf[ip + 2];
                            const float c1 = 0.5f * (a2 - a0), c2 = a0 - 2.5f * a1 + 2.0f * a2 - 0.5f * a3, c3 = 0.5f * (a3 - a0) + 1.5f * (a1 - a2);
                            x += (((c3 * f + c2) * f + c1) * f + a1) * sGain;
                            v.pos += step;
                            if (ls >= 0 && v.pos >= (double)le) v.pos -= (double)(le - ls);
                        }
                    }
                    if (oGain > 0.0001f)
                    {
                        const int nu = det > 0.001f ? 3 : 1;
                        float o = 0;
                        for (int u = 0; u < nu; ++u)
                        {
                            float& p = v.ph[u];
                            const float d = dt * detC[u];
                            o += morphWave(p, d, wave) * (u == 0 ? 1.0f : 0.7f);
                            p += d; if (p >= 1) p -= 1;
                        }
                        x += o * oGain * (nu > 1 ? 0.55f : 0.7f);
                    }
                    if (subLvl > 0.001f)
                    {
                        v.subPh += dt * 0.5f; if (v.subPh >= 1) v.subPh -= 1;
                        x += std::sin(6.2831853f * v.subPh) * subLvl * 0.6f;
                    }
                    if (noiseLvl > 0.001f) x += rng_.next() * noiseLvl * 0.4f;
                    float lp, bp, hp;
                    v.filt.processAll(x, lp, bp, hp);
                    const float y = ftype == 0 ? lp : ftype == 1 ? bp * 1.6f : ftype == 2 ? hp : lp + hp;
                    const float ae = v.aEnv.process();
                    const float s = y * ae * vg * ampLfo * 0.5f;
                    mixL_[i] += s; mixR_[i] += s;
                }
                if (!v.aEnv.isActive()) v.active = false;
            }
        }
        while (mi < ctx.numMidiEvents) midi(ctx.midi[mi++]);

        // ---- effects
        for (int i = 0; i < n; ++i)
        {
            float l = mixL_[i] + 1e-24f, r = mixR_[i] + 1e-24f;
            mixL_[i] = mixR_[i] = 0;
            if (drive > 0.001f) { l = std::tanh(l * (1 + drive * 6)) / (1 + drive * 1.5f); r = std::tanh(r * (1 + drive * 6)) / (1 + drive * 1.5f); }
            if (choMix > 0.001f)
            {
                choPh_ += choRate / sr_; if (choPh_ >= 1) choPh_ -= 1;
                cho_[0].push(l); cho_[1].push(r);
                const float s1 = std::sin(6.2831853f * choPh_), s2 = std::sin(6.2831853f * (choPh_ + 0.25f));
                const float cl = cho_[0].tap((0.012f + 0.004f * s1) * sr_), cr = cho_[1].tap((0.015f + 0.004f * s2) * sr_);
                l = l * (1 - 0.3f * choMix) + cl * choMix * 0.8f;
                r = r * (1 - 0.3f * choMix) + cr * choMix * 0.8f;
            }
            if (dlyMix > 0.001f)
            {
                const float dl = dly_[0].tap(dlyT), dr = dly_[1].tap(dlyT);
                dly_[0].push(l * 0.6f + dr * dlyFb); dly_[1].push(r * 0.6f + dl * dlyFb);
                l += dl * dlyMix; r += dr * dlyMix;
            }
            else { dly_[0].push(0); dly_[1].push(0); }
            if (revMix > 0.001f) { float rl, rr; verb_.run(l, r, revSize, rl, rr); l += rl * revMix * 0.8f; r += rr * revMix * 0.8f; }
            outL[i] = l; outR[i] = r;
        }
        // ---- FX rack: four slots in order
        for (int sl = 0; sl < 4; ++sl)
        {
            msfx::Slot& slot = rack_[sl];
            slot.type = mpc::clamp(getInt(kFxType + sl), 0, msfx::NUM_TYPES - 1);
            if (slot.type == msfx::EMPTY || getInt(kFxOn + sl) == 0) { if (slot.type != slot.lastType) slot.lastType = -1; continue; }
            const float k[3] = { get(kFxK + sl * 3), get(kFxK + sl * 3 + 1), get(kFxK + sl * 3 + 2) };
            slot.run(outL, outR == outL ? fxTmp_ : outR, n, k, bpm_);
        }
        for (int i = 0; i < n; ++i)
        {
            float l = softClip(outL[i] * vol), r = softClip(outR[i] * vol);
            if (!std::isfinite(l) || !std::isfinite(r)) { l = r = 0; panic(); for (auto& sl : rack_) sl.clear(); }
            outL[i] = l; outR[i] = r;
            pk = std::max(pk, std::max(std::fabs(l), std::fabs(r)));
        }
        publish((float)n / sr_, pk);
    }

private:
    // ------------------------------------------------------------------ helpers
    static float cutHz(float t) { return 20.0f * std::pow(900.0f, mpc::clamp(t, 0.0f, 1.0f)); }
    static float egMs(float t) { return 1.0f + 9999.0f * t * t * t; }
    static float lfoHz(float t) { return 0.05f * std::pow(400.0f, mpc::clamp(t, 0.0f, 1.0f)); }
    static float syncBeats(float v) { static const float b[] = { 4, 2, 1, 0.5f, 0.333333f, 0.25f, 0.166667f, 0.125f }; return b[mpc::clamp((int)(v / 100.0f * 7.99f), 0, 7)]; }
    static std::string syncName(float v) { static const char* nm[] = { "1 bar", "1/2", "1/4", "1/8", "1/8T", "1/16", "1/16T", "1/32" }; return nm[mpc::clamp((int)(v / 100.0f * 7.99f), 0, 7)]; }
    static std::string waveName(float t)
    {
        static const char* n[] = { "Sine", "Triangle", "Saw", "Square", "Pulse" };
        const float p = mpc::clamp(t, 0.0f, 1.0f) * 4.0f;
        const int a = std::min(3, (int)p); const float f = p - (float)a;
        if (f < 0.12f) return n[a];
        if (f > 0.88f) return n[a + 1];
        return std::string(n[a]) + ">" + n[a + 1];
    }
    static inline float softClip(float x) { const float a = std::fabs(x); if (a < 0.9f) return x; const float y = 0.9f + 0.1f * std::tanh((a - 0.9f) / 0.1f); return x < 0 ? -y : y; }
    // the morphing oscillator: sine > triangle > saw > square > 12% pulse
    static inline float shape(int k, float p, float dt)
    {
        switch (k)
        {
            case 0: return std::sin(6.2831853f * p);
            case 1: return 1.0f - 4.0f * std::fabs(p - 0.5f);
            case 2: return 2.0f * p - 1.0f - polyBlep(p, dt);
            default:
            {
                const float pw = k == 3 ? 0.5f : 0.12f;
                float y = p < pw ? 1.0f : -1.0f; y += polyBlep(p, dt); float t2 = p - pw; if (t2 < 0) t2 += 1; y -= polyBlep(t2, dt);
                return k == 3 ? y * 0.8f : y * 0.7f;
            }
        }
    }
    static inline float morphWave(float p, float dt, float w)
    {
        const float pos = w * 4.0f;
        const int a = std::min(3, (int)pos);
        const float f = pos - (float)a;
        const float x = shape(a, p, dt);
        if (f < 0.001f) return x;
        return x + (shape(a + 1, p, dt) - x) * f;
    }
    float lfoValue(int wave) const
    {
        switch (wave)
        {
            case 1: return 1.0f - 2.0f * lfoPh_;
            case 2: return lfoPh_ < 0.5f ? 1.0f : -1.0f;
            case 3: return sh_;
            case 4: return std::sin(6.2831853f * lfoPh_);
            default: return 1.0f - 4.0f * std::fabs(lfoPh_ - 0.5f);
        }
    }
    std::string instName(int i)
    {
        std::lock_guard<std::mutex> g(listMu_);
        if (i >= 0 && i < (int)list_.size()) return list_[(size_t)i].name;
        return list_.empty() ? "-" : "(not found)";
    }
    void setMsg(const std::string& m) { { std::lock_guard<std::mutex> g(msgMu_); msg_ = m; } bump(kD3); }
    bool isButton(int i) const
    {
        return i == kPrev || i == kNext || i == kPreview || i == kInstPrev || i == kInstNext || (i >= kRowBtn1 && i <= kRowBtn8)
            || (i >= kKeyA && i <= kKeyClear) || i == kFavBtn || i == kPageUp || i == kPageDown || i == kFxReset || i == kMore;
    }
    std::string searchText() const { const int n = std::min(24, searchLen_.load()); return std::string(search_, (size_t)std::max(0, n)); }
    std::vector<int> filtered()
    {
        return filterList(mpc::clamp(getInt(kCat), 0, kNumCats - 1), fav_.load(), getInt(kFavOnly) == 1, searchText(),
                          getInt(kCatPage) == 1 ? 1 : 0, mpc::clamp(getInt(kCat2), 0, 7));
    }

    // ------------------------------------------------------------------ MIDI and voices
    void midi(const mpc::MidiEvent& e)
    {
        const uint8_t st = e.data[0] & 0xF0, d1 = e.data[1], d2 = e.data[2];
        if (st == 0x90 && d2 > 0) noteOn(d1, d2 / 127.0f, false);
        else if (st == 0x80 || (st == 0x90 && d2 == 0)) noteOff(d1, false);
        else if (st == 0xE0) bend_ = (float)(((int)d2 << 7 | d1) - 8192) / 8192.0f;
        else if (st == 0xB0)
        {
            if (d1 == 1) { /* mod wheel: adds to MOTION */ }
            else if (d1 == 64) { sustain_ = d2 >= 64; if (!sustain_) for (auto& v : voices_) if (v.active && !v.gate && !v.preview && v.aEnv.isHeld()) { v.aEnv.noteOff(); v.fEnv.noteOff(); } }
            else if (d1 == 123 || d1 == 120) panic();
        }
    }
    void startVoice(Voice& v, int note, float vel, bool preview)
    {
        v.active = true; v.gate = true; v.preview = preview;
        v.note = note; v.vel = vel; v.targetNote = (float)note;
        if (get(kGlide) < 0.5f || getInt(kPlayMode) == 0) v.curNote = (float)note;
        v.age = ++ageClock_;
        v.region = cur_ ? cur_->find(mpc::clamp(note + getInt(kSmpTune) * 0, 0, 127), (int)(vel * 127)) : -1;
        v.pos = 0;
        if (cur_ && v.region >= 0)
        {
            const auto& r = cur_->regions[(size_t)v.region];
            const long len = (long)cur_->bufs[(size_t)r.buf].size();
            v.pos = (double)(get(kSmpStart) / 100.0f * 0.5f * (float)len);
        }
        v.fEnv.noteOn(); v.aEnv.noteOn();
        noteLight_ = true;
    }
    void noteOn(int note, float vel, bool preview)
    {
        const int mode = getInt(kPlayMode);
        if (mode != 0)
        {   // mono / legato: voice 0, last-note priority
            for (int k = 0; k < nHeld_; ++k) if (held_[k] == note) { std::memmove(&held_[k], &held_[k + 1], (size_t)(nHeld_ - k - 1) * sizeof(int)); --nHeld_; break; }
            if (nHeld_ < 16) held_[nHeld_++] = note;
            Voice& v = voices_[0];
            for (int k = 1; k < kVoices; ++k) if (voices_[k].active) { voices_[k].aEnv.noteOff(); voices_[k].gate = false; }
            if (mode == 2 && v.active && v.gate) { v.targetNote = (float)note; v.note = note; if (get(kGlide) < 0.5f) v.curNote = (float)note; return; }
            const bool wasActive = v.active;
            const float from = v.curNote;
            startVoice(v, note, vel, preview);
            if (wasActive && get(kGlide) >= 0.5f) v.curNote = from;
            return;
        }
        // poly: a free voice, else the oldest released, else the oldest
        Voice* pick = nullptr;
        for (auto& v : voices_) if (!v.active) { pick = &v; break; }
        if (!pick) for (auto& v : voices_) if (!v.gate && (!pick || v.age < pick->age)) pick = &v;
        if (!pick) for (auto& v : voices_) if (!pick || v.age < pick->age) pick = &v;
        startVoice(*pick, note, vel, preview);           // a stolen voice glides from its current level: no click
    }
    void noteOff(int note, bool preview)
    {
        if (getInt(kPlayMode) != 0 && !preview)
        {
            for (int k = 0; k < nHeld_; ++k) if (held_[k] == note) { std::memmove(&held_[k], &held_[k + 1], (size_t)(nHeld_ - k - 1) * sizeof(int)); --nHeld_; break; }
            Voice& v = voices_[0];
            if (nHeld_ > 0) { v.targetNote = (float)held_[nHeld_ - 1]; v.note = held_[nHeld_ - 1]; if (get(kGlide) < 0.5f) v.curNote = v.targetNote; return; }
            if (!sustain_) { v.gate = false; v.aEnv.noteOff(); v.fEnv.noteOff(); }
            else v.gate = false;
            noteLight_ = false;
            return;
        }
        for (auto& v : voices_)
            if (v.active && v.gate && v.note == note && v.preview == preview)
            {
                v.gate = false;
                if (!sustain_ || preview) { v.aEnv.noteOff(); v.fEnv.noteOff(); }
            }
        noteLight_ = false;
        for (auto& v : voices_) if (v.active && v.gate) noteLight_ = true;
    }
    void panic()
    {
        for (auto& v : voices_) { v.active = false; v.aEnv.reset(); v.fEnv.reset(); v.filt.reset(); }
        nHeld_ = 0; prevQ_.clear(); noteLight_ = false;
    }

    // ------------------------------------------------------------------ preview player
    struct PEv { int at; int note; bool on; };
    void startPreview()
    {
        for (const auto& e : prevQ_) if (!e.on) noteOff(e.note, true);
        prevQ_.clear();
        for (auto& v : voices_) if (v.active && v.preview) { v.gate = false; v.aEnv.noteOff(); v.fEnv.noteOff(); }
        prevClock_ = 0;
        const int s = (int)(sr_);
        const auto& p = patches()[(size_t)mpc::clamp(getInt(kPatch), 0, (int)patches().size() - 1)];
        const int base = p.cat == 2 ? 36 : p.cat == 3 ? 64 : p.cat == 6 ? 72 : 60;
        switch (getInt(kPrevStyle))
        {
            case 0: prevQ_ = { { 0, base, true }, { s, base, false } }; break;
            case 2:
            {
                const int ph[6] = { 0, 3, 7, 10, 12, 7 };
                for (int k = 0; k < 6; ++k) { prevQ_.push_back({ k * s / 5, base + ph[k], true }); prevQ_.push_back({ k * s / 5 + s / 6, base + ph[k], false }); }
                break;
            }
            default:
            {
                const int ch[4] = { 0, 4, 7, 11 };
                const int nn = p.cat == 2 || p.cat == 3 ? 1 : 4;
                for (int k = 0; k < nn; ++k) { prevQ_.push_back({ 0, base + ch[k], true }); prevQ_.push_back({ s * 3 / 2, base + ch[k], false }); }
            }
        }
        std::sort(prevQ_.begin(), prevQ_.end(), [](const PEv& a, const PEv& b) { return a.at < b.at || (a.at == b.at && !a.on && b.on); });
        setMsg(std::string("Preview: ") + (getInt(kPrevStyle) == 0 ? "note" : getInt(kPrevStyle) == 2 ? "phrase" : "chord"));
    }
    void runPreview(int frames)
    {
        if (prevQ_.empty()) return;
        prevClock_ += frames;
        size_t k = 0;
        while (k < prevQ_.size() && prevQ_[k].at <= prevClock_)
        {
            if (prevQ_[k].on) noteOn(prevQ_[k].note, 0.8f, true); else noteOff(prevQ_[k].note, true);
            ++k;
        }
        if (k) prevQ_.erase(prevQ_.begin(), prevQ_.begin() + (long)k);
    }

    // ------------------------------------------------------------------ buttons, patches, browsing
    bool pressed(int i)
    {
        const bool on = getInt(i) != 0;
        const bool edge = on && !btnState_[i];
        btnState_[i] = on;
        return edge;
    }
    void controls()
    {
        if (stateLoaded_.exchange(false))
        {
            lastPatch_ = getInt(kPatch); lastFavOnly_ = getInt(kFavOnly); lastCat_ = getInt(kCatPage) == 1 ? 100 + getInt(kCat2) : getInt(kCat);
            for (int sl = 0; sl < 4; ++sl) lastFxType_[sl] = getInt(kFxType + sl);
            for (int i = 0; i < kNumParams; ++i) if (isButton(i)) btnState_[i] = getInt(i) != 0;
            return;                             // the screen reads its text fresh: nothing to refresh
        }
        if (guard_ > 0) { guard_ -= 0.003f; lastPatch_ = getInt(kPatch); lastFavOnly_ = getInt(kFavOnly); lastCat_ = getInt(kCatPage) == 1 ? 100 + getInt(kCat2) : getInt(kCat); for (int sl = 0; sl < 4; ++sl) lastFxType_[sl] = getInt(kFxType + sl); for (int i = 0; i < kNumParams; ++i) if (isButton(i)) btnState_[i] = getInt(i) != 0; return; }
        const int cat = mpc::clamp(getInt(kCat), 0, kNumCats - 1);
        // search keyboard
        bool searchChanged = false;
        for (int k = 0; k < 26; ++k)
            if (pressed(kKeyA + k)) { const int n = searchLen_.load(); if (n < 24) { search_[n] = (char)('a' + k); searchLen_.store(n + 1); searchChanged = true; } }
        if (pressed(kKeySpace)) { const int n = searchLen_.load(); if (n > 0 && n < 24 && search_[n - 1] != ' ') { search_[n] = ' '; searchLen_.store(n + 1); searchChanged = true; } }
        if (pressed(kKeyBack)) { const int n = searchLen_.load(); if (n > 0) { searchLen_.store(n - 1); searchChanged = true; } }
        if (pressed(kKeyClear) && searchLen_.load() > 0) { searchLen_.store(0); searchChanged = true; }
        if (pressed(kFavBtn))
        {
            const int pi = getInt(kPatch);
            if (pi >= 0 && pi < 64) { fav_.fetch_xor(1ull << pi); favDirty_.store(true); setMsg(std::string(patches()[(size_t)pi].name) + ((fav_.load() >> pi & 1u) ? "  added to favorites" : "  removed from favorites")); searchChanged = true; }
        }
        if (getInt(kFavOnly) != lastFavOnly_) { lastFavOnly_ = getInt(kFavOnly); searchChanged = true; }
        if (searchChanged) { writeNorm(kScroll, 0.0f); bumpRows(); bump(kSearchDisp); }
        if (pressed(kMore)) writeNorm(kCatPage, getInt(kCatPage) == 1 ? 0.0f : 1.0f);
        const int catKey = getInt(kCatPage) == 1 ? 100 + getInt(kCat2) : cat;
        const auto f = filtered();
        if (catKey != lastCat_) { lastCat_ = catKey; writeNorm(kScroll, 0.0f); bumpRows(); }
        if (pressed(kPageUp)) writeNorm(kScroll, param(kScroll).toNormalised((float)std::max(0, getInt(kScroll) - kRows)));
        if (pressed(kPageDown)) writeNorm(kScroll, param(kScroll).toNormalised((float)std::min(std::max(0, (int)f.size() - kRows), getInt(kScroll) + kRows)));
        // FX rack: a new effect type starts from its own sensible knob settings
        if (pressed(kFxReset))
            for (int sl = 0; sl < 4; ++sl) { writeNorm(kFxType + sl, 0.0f); writeNorm(kFxOn + sl, 1.0f); }
        for (int sl = 0; sl < 4; ++sl)
        {
            const int t = mpc::clamp(getInt(kFxType + sl), 0, msfx::NUM_TYPES - 1);
            if (t != lastFxType_[sl])
            {
                if (lastFxType_[sl] >= 0)
                    for (int k = 0; k < 3; ++k) writeNorm(kFxK + sl * 3 + k, msfx::knobDefault(t, k) / 100.0f);
                lastFxType_[sl] = t;
                for (int k = 0; k < 3; ++k) { bump(kFxName + sl * 3 + k); notify_[kFxK + sl * 3 + k].store(1); }
            }
        }
        {
            const bool fl = (fav_.load() >> getInt(kPatch) & 1u) != 0;
            if (fl != lastFavLight_) { lastFavLight_ = fl; writeNorm(kFavLight, fl ? 1.0f : 0.0f); }
        }
        int pick = -1;
        auto at = [&](int cur) { for (int k = 0; k < (int)f.size(); ++k) if (f[(size_t)k] == cur) return k; return -1; };
        if (pressed(kPrev) && !f.empty()) { const int k = at(getInt(kPatch)); pick = f[(size_t)(k <= 0 ? (int)f.size() - 1 : k - 1)]; }
        if (pressed(kNext) && !f.empty()) { const int k = at(getInt(kPatch)); pick = f[(size_t)(k < 0 || k + 1 >= (int)f.size() ? 0 : k + 1)]; }
        for (int r = 0; r < kRows; ++r)
            if (pressed(kRowBtn1 + r))
            {
                const int i = getInt(kScroll) + r;
                if (i >= 0 && i < (int)f.size()) { if (f[(size_t)i] == getInt(kPatch)) startPreview(); else pick = f[(size_t)i]; }
            }
        if (pick >= 0) writeNorm(kPatch, param(kPatch).toNormalised((float)pick));
        if (pressed(kPreview)) startPreview();
        if (pressed(kInstPrev)) stepInst(-1);
        if (pressed(kInstNext)) stepInst(+1);
        // a patch change (from here, the knob, a Q-Link, or host automation)
        const int p = getInt(kPatch);
        if (p != lastPatch_)
        {
            lastPatch_ = p;
            applyPatch(p);
            // keep the chosen patch in view
            const int k = at(p);
            if (k >= 0)
            {
                int sc = getInt(kScroll);
                if (k < sc) sc = k; else if (k >= sc + kRows) sc = k - kRows + 1;
                writeNorm(kScroll, param(kScroll).toNormalised((float)sc));
            }
            bumpRows();
            if (getInt(kAutoPrev)) startPreview();
        }
        const int maxScroll = std::max(0, (int)f.size() - kRows);
        if (getInt(kScroll) > maxScroll) writeNorm(kScroll, param(kScroll).toNormalised((float)maxScroll));
        if (getInt(kScroll) != lastScroll_) { lastScroll_ = getInt(kScroll); bumpRows(); }
        if (getInt(kInst) != lastInst_) { lastInst_ = getInt(kInst); bump(kD2); }
    }
    void applyPatch(int p)
    {
        const auto& list = patches();
        if (p < 0 || p >= (int)list.size()) return;
        writeNorm(kVolume, param(kVolume).toNormalised(param(kVolume).def));
        for (int i = kInst + 1; i <= kRevSize; ++i) writeNorm(i, param(i).toNormalised(param(i).def));
        const Patch& pt = list[(size_t)p];
        if (pt.inst[0] == 0) { writeNorm(kSmpLevel, 0); writeNorm(kMorph, 1.0f); }
        else
        {
            writeNorm(kMorph, 0.0f);
            int idx = -1;
            { std::lock_guard<std::mutex> g(listMu_); for (int k = 0; k < (int)list_.size(); ++k) if (list_[(size_t)k].name == pt.inst) { idx = k; break; } }
            if (idx >= 0) writeNorm(kInst, param(kInst).toNormalised((float)idx));
        }
        for (const PV& v : pt.vals) writeNorm(v.p, param(v.p).toNormalised(v.v));
        for (int m = kM1; m <= kM4; ++m) writeNorm(m, 0.5f);
        bump(kD1); bump(kD2);
        setMsg(std::string(pt.name) + (pt.inst[0] ? std::string("  -  ") + pt.inst : std::string("  -  synth")));
    }
    void stepInst(int d)
    {
        int n;
        { std::lock_guard<std::mutex> g(listMu_); n = (int)list_.size(); }
        if (n <= 0) return;
        int i = getInt(kInst) + d;
        if (i < 0) i = n - 1;
        if (i >= n) i = 0;
        writeNorm(kInst, param(kInst).toNormalised((float)i));
        rescan_.store(true);
        if (getInt(kMorph) >= 100) writeNorm(kMorph, param(kMorph).toNormalised(0.0f));
        if (get(kSmpLevel) < 1) writeNorm(kSmpLevel, param(kSmpLevel).toNormalised(85.0f));
    }

    // ------------------------------------------------------------------ worker: find and load instruments
    std::vector<std::string> roots()
    {
        std::vector<std::string> r;
        r.push_back(mpc::contentPath("Instruments"));
#if defined(__linux__)
        std::FILE* f = std::fopen("/proc/mounts", "rb");
        if (f)
        {
            char line[1024];
            while (std::fgets(line, sizeof line, f))
            {
                char dev[256], mnt[512], fs[64], opts[256];
                if (std::sscanf(line, "%255s %511s %63s %255s", dev, mnt, fs, opts) != 4 || std::strncmp(dev, "/dev/", 5) != 0) continue;
                std::string m;
                for (const char* c = mnt; *c; ++c)
                    if (c[0] == '\\' && c[1] >= '0' && c[1] <= '7' && c[2] && c[3]) { m += (char)((c[1] - '0') * 64 + (c[2] - '0') * 8 + (c[3] - '0')); c += 3; }
                    else m += *c;
                if (m == "/" || m.rfind("/boot", 0) == 0 || m.rfind("/usr", 0) == 0 || m.rfind("/proc", 0) == 0 || m.rfind("/sys", 0) == 0) continue;
                for (const char* sub : { "T-MU Instruments", "Melt Station Instruments" }) r.push_back(m + "/" + sub);
            }
            std::fclose(f);
        }
#endif
        const std::string pf = mpc::pluginFolder();
        const size_t sl = pf.find_last_of("/\\");
        if (sl != std::string::npos)
            for (const char* sub : { "T-MU Instruments", "Melt Station Instruments" }) r.push_back(pf.substr(0, sl) + "/" + sub);
        std::sort(r.begin(), r.end());
        r.erase(std::unique(r.begin(), r.end()), r.end());
        return r;
    }
    void work()
    {
        int loaded = -1;
        std::string loadedName;
        auto lastScan = std::chrono::steady_clock::now() - std::chrono::seconds(100);
        started_ = std::chrono::steady_clock::now();
        loadFavourites();
        while (running_.load())
        {
            delete retired_.exchange(nullptr);
            const auto now = std::chrono::steady_clock::now();
            if (rescan_.exchange(false) || now - lastScan > std::chrono::seconds(8))
            {
                lastScan = now;
                auto found = ms::scanInstruments(roots());
                bool changed;
                { std::lock_guard<std::mutex> g(listMu_); changed = found.size() != list_.size(); if (changed) list_ = std::move(found); }
                if (changed) { bump(kD2); bump(kInst); }
                std::string want;
                { std::lock_guard<std::mutex> g(listMu_); want = wantInstName_; }
                if (!want.empty())
                {
                    int idx = -1;
                    { std::lock_guard<std::mutex> g(listMu_); for (int k = 0; k < (int)list_.size(); ++k) if (list_[(size_t)k].name == want) { idx = k; break; } }
                    if (idx >= 0 && idx != getInt(kInst)) writeNorm(kInst, param(kInst).toNormalised((float)idx));
                    if (idx >= 0 || std::chrono::steady_clock::now() - started_ > std::chrono::seconds(20)) { std::lock_guard<std::mutex> g(listMu_); wantInstName_.clear(); }
                }
            }
            const int want = getInt(kInst);
            ms::Entry e; bool have = false;
            { std::lock_guard<std::mutex> g(listMu_); if (want >= 0 && want < (int)list_.size()) { e = list_[(size_t)want]; have = true; } }
            if (have && (want != loaded || e.name != loadedName))
            {
                setMsg("Loading " + e.name + " ...");
                auto* inst = new ms::Instrument();
                std::string err;
                if (ms::loadEntry(e, *inst, err))
                {
                    delete pending_.exchange(inst);
                    setMsg(e.name + (e.builtIn >= 0 ? "  (built-in)" : "") + "  -  " + std::to_string(inst->regions.size()) + " samples");
                }
                else { delete inst; setMsg(e.name + ": " + err); }
                loaded = want; loadedName = e.name;
                bump(kD2);
            }
            if (favDirty_.exchange(false)) saveFavourites();
            for (int i = 0; i < kNumParams; ++i)
                if (notify_[i].load(std::memory_order_relaxed) && notify_[i].exchange(0)) notifyHostParameterChanged(i);
            std::this_thread::sleep_for(std::chrono::milliseconds(30));
        }
    }

    // favourites live in a small text file in the plugin's folder, one patch name per line,
    // so they follow you from project to project
    std::string favPath() const { const std::string pf = mpc::pluginFolder(); return (pf.empty() ? std::string(".") : pf) + "/favourites.txt"; }
    void loadFavourites()
    {
        std::vector<uint8_t> bytes;
        if (!ms::readFile(favPath(), bytes)) return;
        std::string text(bytes.begin(), bytes.end()), line;
        uint64_t f = 0;
        const auto& list = patches();
        auto take = [&](const std::string& l) { for (int i = 0; i < (int)list.size() && i < 64; ++i) if (l == list[(size_t)i].name) f |= 1ull << i; };
        for (char ch : text) { if (ch == '\n' || ch == '\r') { if (!line.empty()) take(line); line.clear(); } else line += ch; }
        if (!line.empty()) take(line);
        fav_.store(f);
        if (f) bumpRows();
    }
    void saveFavourites()
    {
        std::string text;
        const auto& list = patches();
        for (int i = 0; i < (int)list.size() && i < 64; ++i) if (fav_.load() >> i & 1u) { text += list[(size_t)i].name; text += "\n"; }
#if defined(_WIN32)
        std::FILE* f = _wfopen(std::filesystem::u8path(favPath()).wstring().c_str(), L"wb");
#else
        std::FILE* f = std::fopen(favPath().c_str(), "wb");
#endif
        if (!f) return;
        std::fwrite(text.data(), 1, text.size(), f);
        std::fclose(f);
    }

    // ------------------------------------------------------------------ parameter writes / displays
    void writeNorm(int i, float norm)
    {
        norm = mpc::clamp(norm, 0.0f, 1.0f);
        if (std::fabs(getNormalised(i) - norm) < 1e-6f) return;
        setNormalised(i, norm);
        notify_[i].store(1, std::memory_order_relaxed);
    }
    void bump(int i)
    {
        const int c = (counter_.fetch_add(1) + 1) % 1000;
        setNormalised(i, (float)c / 1000.0f);
        notify_[i].store(1, std::memory_order_relaxed);
    }
    void bumpRows() { for (int k = 0; k < kRows; ++k) bump(kRow1 + k); bump(kD1); }
    void publish(float dt, float pk)
    {
        peak_ = std::max(peak_, pk);
        timer_ += dt;
        if (timer_ < 1.0f / 20.0f) return;
        timer_ = 0;
        const float db = peak_ > 1e-5f ? 20.0f * std::log10(peak_) : -100.0f;
        meter_ = std::max(mpc::clamp((db + 48.0f) / 48.0f, 0.0f, 1.0f), meter_ - 0.08f);
        peak_ = 0;
        writeNorm(kMeter, std::round(meter_ * 32.0f) / 32.0f);
        bool any = false; for (auto& v : voices_) if (v.active && v.gate) any = true;
        writeNorm(kNoteLight, any ? 1.0f : 0.0f);
    }

    // ------------------------------------------------------------------ state
    float sr_ = 44100, bpm_ = 120, guard_ = 0.4f, timer_ = 0, peak_ = 0, meter_ = 0;
    float bend_ = 0, lfoPh_ = 0, sh_ = 0, choPh_ = 0;
    int lastPatch_ = -1, lastCat_ = 0, lastScroll_ = -1, lastInst_ = -1;
    bool sustain_ = false, noteLight_ = false;
    int held_[16] = {}, nHeld_ = 0;
    uint32_t ageClock_ = 0;
    Voice voices_[kVoices];
    float mixL_[4096] = {}, mixR_[4096] = {};
    std::vector<PEv> prevQ_;
    int prevClock_ = 0;
    bool btnState_[kNumParams];
    Delay cho_[2], dly_[2];
    Reverb verb_;
    Xor rng_;
    ms::Instrument* cur_ = nullptr;
    std::atomic<ms::Instrument*> pending_{nullptr}, retired_{nullptr};
    std::mutex listMu_, msgMu_;
    std::vector<ms::Entry> list_;
    std::string msg_;
    std::atomic<int> counter_{0};
    std::atomic<bool> running_{false}, rescan_{false}, stateLoaded_{false}, favDirty_{false};
    std::atomic<uint64_t> fav_{0};
    char search_[25] = {};
    std::atomic<int> searchLen_{0};
    int lastFavOnly_ = 0, lastFxType_[4] = { -1, -1, -1, -1 };
    bool lastFavLight_ = false;
    msfx::Slot rack_[4];
    float fxTmp_[4096] = {};
    std::string wantInstName_;
    std::chrono::steady_clock::time_point started_ = std::chrono::steady_clock::now();
    std::atomic<uint8_t> notify_[kNumParams];
    std::thread worker_;
};

} // namespace

MPC_PLUGIN_ENTRY(MeltStation)
