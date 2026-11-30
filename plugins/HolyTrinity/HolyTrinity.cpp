// Holy Trinity (T-MU) - a monophonic physical-modeling synthesizer.
//
// SPDX-License-Identifier: MIT
//
// Inspired by the published design of Korg's MOSS solo synths (Prophecy / Trinity SOLO board):
// one modeled oscillator with seven models, a second oscillator, sub and noise, a wave shaper,
// two filters, envelopes, LFOs, a ribbon and effects. All code here is original.
//
//   OSC 1 MODEL   STANDARD  saw <-> pulse, pulse width, wave folding, super (3 detuned saws)
//                 COMB      noise / saw excitation through a tuned resonator
//                 VPM       phase modulation with ratio, depth, feedback and a wave shaper
//                 MOD       ring, cross (FM) and hard-sync blends against an internal modulator
//                 BRASS     lip-reed waveguide: breath, lip tension, bell, growl
//                 REED      reed waveguide: breath, reed stiffness, bore tone, breath noise
//                 PLUCK     plucked string: pluck position, decay, damping, pick hardness
//   OSC 2         saw / pulse / triangle / sine, normal, sync (to osc 1) or ring (with osc 1)
//   MIXER         osc 1, osc 2, sub (square, 1 octave down), noise  -> SHAPER (clip / fold)
//   FILTERS       two multimode filters, series or parallel, filter EG, key track, velocity
//   AMP           amp EG; for BRASS / REED the amp EG is also the player's breath
//   MOD           LFO 1 (vibrato, filter, model P1), LFO 2 (tremolo), mod wheel, aftertouch,
//                 RIBBON (pitch / filter / P1 / vibrato), glide and legato
//   FX            drive, chorus, tempo delay, reverb
//
// Parameter 0 is display only (the MPC nudges parameter 0 on every prepare).

#include "mpc_plugin.h"
#include "dsp/svf.h"
#include "dsp/adsr.h"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace {

using mpc::dsp::SVF;
using mpc::dsp::ADSR;

enum
{
    kInfo = 0, kVolume, kPatch,
    kModel, kOctave, kP1, kP2, kP3, kP4,
    kO2Wave, kO2Mode, kO2Semi, kO2Fine,
    kMix1, kMix2, kMixSub, kMixNoise, kShaper, kShapeAmt,
    kF1Type, kCut1, kRes1, kEgAmt1, kKeyTrk, kF2Type, kCut2, kRes2, kRouting,
    kFA, kFD, kFS, kFR, kAA, kAD, kAS, kAR, kVelo,
    kL1Wave, kL1Rate, kL1Sync, kVibrato, kL1Cut, kL1P1, kL2Rate, kTremolo,
    kGlide, kLegato, kBend, kRibbon, kRibDest, kRibRange, kWheelDest, kAfter,
    kDrive, kChoMix, kChoRate, kDlyMix, kDlyTime, kDlyFb, kRevMix, kRevSize, kPan,
    kP1Name, kP2Name, kP3Name, kP4Name, kMeter, kNoteLight,
    kF1Drive, kDrift,                         // added later: always append new parameters at the end
    kNumParams
};
enum { M_STD, M_COMB, M_VPM, M_MOD, M_BRASS, M_REED, M_PLUCK };
const char* const kModelNames[7] = { "Standard", "Comb", "VPM", "Mod", "Brass", "Reed", "Pluck" };
const char* const kPNames[7][4] = {
    { "WAVE", "PULSE WIDTH", "FOLD", "SUPER" },
    { "INPUT", "FEEDBACK", "DAMPING", "SPREAD" },
    { "RATIO", "DEPTH", "FEEDBACK", "SHAPE" },
    { "RING", "CROSS", "SYNC", "RATIO" },
    { "BREATH", "LIP TENSION", "BELL", "GROWL" },
    { "BREATH", "REED", "BORE TONE", "NOISE" },
    { "POSITION", "DECAY", "DAMPING", "HARDNESS" },
};
const float kModelGain[7] = { 2.0f, 1.6f, 0.8f, 1.6f, 0.8f, 0.8f, 1.7f };   // per-model level balance (tuned by test)
const float kDlyBeats[] = { 0.25f, 0.375f, 0.5f, 0.75f, 1.0f, 1.5f };

// ------------------------------------------------------------------ factory patches
struct PatchVal { int p; float v; };
struct Patch { const char* name; std::vector<PatchVal> vals; };
const std::vector<Patch>& patches()
{
    static const std::vector<Patch> list = {
        { "Init", {} },
        { "Silk Lead", { {kVolume, -5}, {kModel, M_STD}, {kP1, 15}, {kP3, 20}, {kP4, 35}, {kCut1, 62}, {kRes1, 25}, {kEgAmt1, 30}, {kGlide, 18}, {kLegato, 1}, {kVibrato, 12}, {kDlyMix, 22}, {kRevMix, 18} } },
        { "Fat Mono Bass", { {kVolume, -6}, {kModel, M_STD}, {kOctave, 1}, {kP1, 40}, {kP4, 20}, {kMixSub, 70}, {kCut1, 30}, {kRes1, 35}, {kEgAmt1, 55}, {kFD, 30}, {kFS, 10}, {kAR, 8}, {kDrive, 25} } },
        { "Brass Section", { {kVolume, -5}, {kModel, M_BRASS}, {kP1, 75}, {kP2, 50}, {kP3, 60}, {kP4, 10}, {kCut1, 80}, {kAA, 12}, {kAR, 20}, {kVibrato, 10}, {kChoMix, 30}, {kRevMix, 25} } },
        { "Muted Trumpet", { {kModel, M_BRASS}, {kP1, 60}, {kP2, 62}, {kP3, 30}, {kCut1, 58}, {kRes1, 20}, {kVibrato, 14}, {kRevMix, 20} } },
        { "Night Sax", { {kModel, M_REED}, {kP1, 70}, {kP2, 45}, {kP3, 65}, {kP4, 25}, {kCut1, 75}, {kAA, 10}, {kVibrato, 18}, {kGlide, 10}, {kLegato, 1}, {kRevMix, 28} } },
        { "Clarinet", { {kModel, M_REED}, {kP1, 55}, {kP2, 60}, {kP3, 35}, {kP4, 10}, {kCut1, 70}, {kVibrato, 6}, {kRevMix, 18} } },
        { "Nylon Pluck", { {kVolume, -1}, {kModel, M_PLUCK}, {kP1, 30}, {kP2, 55}, {kP3, 45}, {kP4, 40}, {kCut1, 85}, {kAS, 100}, {kAR, 35}, {kRevMix, 22} } },
        { "Steel Harp", { {kVolume, -1}, {kModel, M_PLUCK}, {kP1, 15}, {kP2, 75}, {kP3, 20}, {kP4, 80}, {kCut1, 95}, {kAS, 100}, {kAR, 55}, {kChoMix, 30}, {kRevMix, 35} } },
        { "Trap Pluck Bass", { {kVolume, -5}, {kModel, M_PLUCK}, {kOctave, 1}, {kP1, 40}, {kP2, 40}, {kP3, 60}, {kP4, 55}, {kMixSub, 45}, {kCut1, 60}, {kAS, 100}, {kAR, 15}, {kDrive, 30} } },
        { "Comb Bell", { {kVolume, -5}, {kModel, M_COMB}, {kP1, 70}, {kP2, 92}, {kP3, 25}, {kP4, 30}, {kCut1, 80}, {kAD, 70}, {kAS, 0}, {kAR, 60}, {kRevMix, 40}, {kRevSize, 70} } },
        { "Air Flute", { {kVolume, 4}, {kModel, M_COMB}, {kP1, 0}, {kP2, 80}, {kP3, 55}, {kMixNoise, 15}, {kCut1, 70}, {kAA, 25}, {kVibrato, 12}, {kRevMix, 30} } },
        { "VPM Growl", { {kVolume, -6}, {kModel, M_VPM}, {kP1, 25}, {kP2, 55}, {kP3, 35}, {kP4, 40}, {kL1P1, 30}, {kL1Rate, 30}, {kCut1, 55}, {kRes1, 30}, {kDrive, 35} } },
        { "Glass Keys", { {kVolume, 0}, {kModel, M_VPM}, {kP1, 55}, {kP2, 35}, {kP3, 5}, {kP4, 10}, {kCut1, 90}, {kAD, 55}, {kAS, 30}, {kAR, 40}, {kChoMix, 35}, {kRevMix, 35} } },
        { "Ring Lead", { {kVolume, -2}, {kModel, M_MOD}, {kP1, 70}, {kP2, 20}, {kP3, 0}, {kP4, 55}, {kCut1, 70}, {kVibrato, 10}, {kDlyMix, 28}, {kRevMix, 20} } },
        { "Sync Scream", { {kVolume, -6}, {kModel, M_MOD}, {kP1, 0}, {kP2, 10}, {kP3, 85}, {kP4, 40}, {kRibDest, 2}, {kCut1, 65}, {kRes1, 30}, {kDrive, 40}, {kDlyMix, 20} } },
        { "Hollow Square", { {kVolume, 2}, {kModel, M_STD}, {kP1, 100}, {kP2, 30}, {kF1Type, 1}, {kCut1, 55}, {kRes1, 25}, {kVibrato, 8}, {kChoMix, 25} } },
        { "Slow Sweep", { {kVolume, -2}, {kModel, M_STD}, {kP1, 20}, {kP4, 60}, {kCut1, 25}, {kRes1, 55}, {kEgAmt1, 50}, {kFA, 60}, {kFD, 75}, {kFS, 40}, {kAA, 30}, {kAR, 55}, {kRevMix, 35} } },
    };
    return list;
}

// ------------------------------------------------------------------ small building blocks
inline float polyBlep(float t, float dt)
{
    if (t < dt) { t /= dt; return t + t - t * t - 1.0f; }
    if (t > 1.0f - dt) { t = (t - 1.0f) / dt; return t * t + t + t + 1.0f; }
    return 0.0f;
}
struct Xor { uint32_t s = 0x9E3779B9u; inline float next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (float)(int32_t)s * (1.0f / 2147483648.0f); } };

// fractional delay line (power-of-two buffer, linear / allpass read)
struct Delay
{
    std::vector<float> b; int mask = 0, w = 0;
    void init(int n) { int s = 1; while (s < n) s <<= 1; b.assign((size_t)s, 0.0f); mask = s - 1; w = 0; }
    void clear() { std::fill(b.begin(), b.end(), 0.0f); }
    inline void push(float x) { b[(size_t)w] = x; w = (w + 1) & mask; }
    inline float tap(float d) const       // d samples back (>= 1)
    {
        const float rp = (float)w - d;
        int i = (int)std::floor(rp); const float f = rp - (float)i;
        const float a = b[(size_t)(i & mask)], c = b[(size_t)((i + 1) & mask)];
        return a + (c - a) * f;
    }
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
    { float o = c.b[(size_t)c.p]; c.st = o * (1 - d) + c.st * d; c.b[(size_t)c.p] = x + c.st * fb; if (++c.p >= (int)c.b.size()) c.p = 0; return o; }
    static inline float allp(Allp& a, float x)
    { float v = a.b[(size_t)a.p]; float o = -x + v; a.b[(size_t)a.p] = x + v * 0.5f; if (++a.p >= (int)a.b.size()) a.p = 0; return o; }
    inline void run(float inL, float inR, float size, float& l, float& r)
    {
        const float fb = 0.7f + 0.28f * size, xl = inL * 0.015f, xr = inR * 0.015f;
        l = r = 0;
        for (int i = 0; i < 8; ++i) { l += comb(cl[i], xl, fb, 0.25f); r += comb(cr[i], xr, fb, 0.25f); }
        for (int i = 0; i < 4; ++i) { l = allp(al[i], l); r = allp(ar[i], r); }
    }
};

class HolyTrinity : public mpc::Plugin
{
public:
    HolyTrinity() : mpc::Plugin(makeInfo())
    {
        using mpc::floatParam; using mpc::intParam; using mpc::choiceParam; using mpc::boolParam;
        addParam(intParam("info", "Info", 0, 1000, 0));
        addParam(floatParam("volume", "Volume", -40.0f, 6.0f, -3.0f, "dB", 1));
        {
            std::vector<std::string> names;
            for (const auto& p : patches()) names.push_back(p.name);
            addParam(choiceParam("patch", "Patch", names, 0));
        }
        addParam(choiceParam("model", "Model", { "Standard", "Comb", "VPM", "Mod", "Brass", "Reed", "Pluck" }, 0));
        addParam(choiceParam("octave", "Octave", { "32'", "16'", "8'", "4'" }, 2));
        addParam(floatParam("p1", "P1", 0, 100, 30, "", 0));
        addParam(floatParam("p2", "P2", 0, 100, 50, "", 0));
        addParam(floatParam("p3", "P3", 0, 100, 0, "", 0));
        addParam(floatParam("p4", "P4", 0, 100, 0, "", 0));
        addParam(choiceParam("o2wave", "Osc2 Wave", { "Saw", "Pulse", "Triangle", "Sine" }, 0));
        addParam(choiceParam("o2mode", "Osc2 Mode", { "Off", "Normal", "Sync", "Ring" }, 0));
        addParam(intParam("o2semi", "Osc2 Semi", -24, 24, 7));
        addParam(floatParam("o2fine", "Osc2 Fine", -50, 50, 0, "ct", 0));
        addParam(floatParam("mix1", "Osc1 Level", 0, 100, 85, "", 0));
        addParam(floatParam("mix2", "Osc2 Level", 0, 100, 50, "", 0));
        addParam(floatParam("mixsub", "Sub Level", 0, 100, 0, "", 0));
        addParam(floatParam("mixnoise", "Noise Level", 0, 100, 0, "", 0));
        addParam(choiceParam("shaper", "Shaper", { "Off", "Clip", "Fold" }, 0));
        addParam(floatParam("shapeamt", "Shape", 0, 100, 30, "", 0));
        addParam(choiceParam("f1type", "Filter 1", { "Low Pass", "Band Pass", "High Pass", "Notch" }, 0));
        addParam(floatParam("cut1", "Cutoff 1", 0, 100, 70, "", 0));
        addParam(floatParam("res1", "Reso 1", 0, 100, 15, "", 0));
        addParam(floatParam("egamt1", "Filter EG", -100, 100, 20, "", 0));
        addParam(floatParam("keytrk", "Key Track", 0, 100, 50, "%", 0));
        addParam(choiceParam("f2type", "Filter 2", { "Off", "Low Pass", "Band Pass", "High Pass" }, 0));
        addParam(floatParam("cut2", "Cutoff 2", 0, 100, 60, "", 0));
        addParam(floatParam("res2", "Reso 2", 0, 100, 10, "", 0));
        addParam(choiceParam("routing", "Routing", { "Series", "Parallel" }, 0));
        addParam(floatParam("fa", "F Attack", 0, 100, 2, "", 0));
        addParam(floatParam("fd", "F Decay", 0, 100, 45, "", 0));
        addParam(floatParam("fs", "F Sustain", 0, 100, 40, "", 0));
        addParam(floatParam("fr", "F Release", 0, 100, 30, "", 0));
        addParam(floatParam("aa", "A Attack", 0, 100, 1, "", 0));
        addParam(floatParam("ad", "A Decay", 0, 100, 40, "", 0));
        addParam(floatParam("as", "A Sustain", 0, 100, 90, "", 0));
        addParam(floatParam("ar", "A Release", 0, 100, 25, "", 0));
        addParam(floatParam("velo", "Velocity", 0, 100, 50, "%", 0));
        addParam(choiceParam("l1wave", "LFO Wave", { "Triangle", "Saw", "Square", "S&H" }, 0));
        addParam(floatParam("l1rate", "LFO Rate", 0, 100, 45, "", 0));
        addParam(choiceParam("l1sync", "LFO Sync", { "Free", "Tempo" }, 0));
        addParam(floatParam("vibrato", "Vibrato", 0, 100, 0, "", 0));
        addParam(floatParam("l1cut", "LFO>Filter", 0, 100, 0, "", 0));
        addParam(floatParam("l1p1", "LFO>P1", 0, 100, 0, "", 0));
        addParam(floatParam("l2rate", "LFO2 Rate", 0, 100, 55, "", 0));
        addParam(floatParam("tremolo", "Tremolo", 0, 100, 0, "", 0));
        addParam(floatParam("glide", "Glide", 0, 100, 0, "", 0));
        addParam(choiceParam("legato", "Legato", { "Off", "On" }, 0));
        addParam(intParam("bend", "Bend Range", 0, 12, 2));
        addParam(floatParam("ribbon", "Ribbon", -1.0f, 1.0f, 0.0f, "", 2));
        addParam(choiceParam("ribdest", "Ribbon To", { "Pitch", "Filter", "Model P1", "Vibrato" }, 0));
        addParam(intParam("ribrange", "Ribbon Range", 1, 12, 2));
        addParam(choiceParam("wheeldest", "Mod Wheel To", { "Vibrato", "Filter", "Model P1", "Breath" }, 0));
        addParam(choiceParam("after", "Pressure To", { "Off", "Vibrato", "Filter", "Breath" }, 1));
        addParam(floatParam("drive", "Drive", 0, 100, 0, "", 0));
        addParam(floatParam("chomix", "Chorus", 0, 100, 0, "", 0));
        addParam(floatParam("chorate", "Chorus Rate", 0, 100, 30, "", 0));
        addParam(floatParam("dlymix", "Delay", 0, 100, 0, "", 0));
        addParam(choiceParam("dlytime", "Delay Time", { "1/16", "1/16.", "1/8", "1/8.", "1/4", "1/4." }, 3));
        addParam(floatParam("dlyfb", "Delay Feedback", 0, 100, 35, "", 0));
        addParam(floatParam("revmix", "Reverb", 0, 100, 15, "", 0));
        addParam(floatParam("revsize", "Reverb Size", 0, 100, 55, "", 0));
        addParam(floatParam("pan", "Pan", -100, 100, 0, "", 0));
        for (int k = 0; k < 4; ++k)
        {
            char id[16], nm[16]; std::snprintf(id, sizeof id, "p%dname", k + 1); std::snprintf(nm, sizeof nm, "P%d Name", k + 1);
            addParam(intParam(id, nm, 0, 1000, 0));
        }
        addParam(floatParam("meter", "Meter", 0, 1, 0, "", 2));
        addParam(intParam("notelight", "Note Light", 0, 1, 0));
        addParam(floatParam("f1drive", "Filter Drive", 0, 100, 15, "", 0));
        addParam(floatParam("drift", "Analog Drift", 0, 100, 25, "", 0));
        for (auto& f : notify_) f.store(0);
    }
    ~HolyTrinity() override
    {
        running_.store(false);
        if (notifier_.joinable()) notifier_.join();
    }

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo i;
        i.name = "Holy Trinity"; i.vendor = "T-MU";
        i.uniqueId = MPC_FOURCC('T', 'h', 't', 'y');
        i.version = 1000; i.isInstrument = true; i.numInputs = 0; i.numOutputs = 2;
        i.tailSamples = 44100 * 4;
        return i;
    }

    bool formatValue(int index, float plain, std::string& out) override
    {
        char b[64];
        const int model = mpc::clamp(getInt(kModel), 0, 6);
        switch (index)
        {
            case kInfo: out = std::string("HOLY TRINITY  -  ") + kModelNames[model]; return true;
            case kP1Name: case kP2Name: case kP3Name: case kP4Name: out = kPNames[model][index - kP1Name]; return true;
            case kP1: case kP2: case kP3: case kP4:
                if (model == M_VPM && index == kP1) { std::snprintf(b, sizeof b, "x%.2f", vpmRatio(plain / 100.0f)); out = b; return true; }
                if (model == M_MOD && index == kP4) { std::snprintf(b, sizeof b, "x%.2f", 1.0f + plain / 100.0f * 3.0f); out = b; return true; }
                std::snprintf(b, sizeof b, "%d", (int)std::lround(plain)); out = b; return true;
            case kVolume: std::snprintf(b, sizeof b, "%+.1f dB", plain); out = b; return true;
            case kO2Semi: std::snprintf(b, sizeof b, "%+d st", (int)std::lround(plain)); out = b; return true;
            case kO2Fine: std::snprintf(b, sizeof b, "%+d ct", (int)std::lround(plain)); out = b; return true;
            case kCut1: case kCut2: { const float f = cutHz(plain / 100.0f);
                if (f >= 1000) std::snprintf(b, sizeof b, "%.1f kHz", f / 1000.0f); else std::snprintf(b, sizeof b, "%d Hz", (int)f);
                out = b; return true; }
            case kEgAmt1: std::snprintf(b, sizeof b, "%+d", (int)std::lround(plain)); out = b; return true;
            case kFA: case kFD: case kFR: case kAA: case kAD: case kAR:
            { const float ms = egMs(plain / 100.0f);
              if (ms >= 1000) std::snprintf(b, sizeof b, "%.2f s", ms / 1000.0f); else std::snprintf(b, sizeof b, "%d ms", (int)ms);
              out = b; return true; }
            case kL1Rate:
                if (getInt(kL1Sync)) { out = syncName(plain); return true; }
                std::snprintf(b, sizeof b, "%.2f Hz", lfoHz(plain / 100.0f)); out = b; return true;
            case kL2Rate: std::snprintf(b, sizeof b, "%.2f Hz", lfoHz(plain / 100.0f)); out = b; return true;
            case kGlide: { const float ms = plain < 0.5f ? 0.0f : egMs(plain / 100.0f * 0.8f);
                if (ms <= 0) out = "OFF"; else { std::snprintf(b, sizeof b, "%d ms", (int)ms); out = b; } return true; }
            case kBend: case kRibRange: std::snprintf(b, sizeof b, "%d st", (int)std::lround(plain)); out = b; return true;
            case kPan: if (std::fabs(plain) < 1) { out = "C"; return true; }
                std::snprintf(b, sizeof b, "%s%d", plain < 0 ? "L" : "R", (int)std::lround(std::fabs(plain))); out = b; return true;
            case kRibbon: case kMeter: case kNoteLight: out = ""; return true;
            default: return false;
        }
    }

    void prepare(double sr, int) override
    {
        sr_ = (float)sr;
        const int maxPeriod = (int)(sr / 20.0) + 8;
        wg_.init(maxPeriod * 2 + 16); wg2_.init(maxPeriod * 2 + 16); comb2_.init(maxPeriod * 2 + 16);
        cho_[0].init((int)(sr * 0.05)); cho_[1].init((int)(sr * 0.05));
        dly_[0].init((int)(sr * 3.2)); dly_[1].init((int)(sr * 3.2));
        verb_.prepare(sr);
        for (auto* f : { &f1_, &f2_, &body1_, &body2_ }) f->setSampleRate(sr);
        body1_.set(190.0f, 0.55f); body2_.set(520.0f, 0.45f);
        fEnv_.setSampleRate(sr); aEnv_.setSampleRate(sr);
        lastPatch_ = getInt(kPatch); lastModel_ = getInt(kModel);
        guard_ = 0.4f;
        if (!running_.exchange(true))
            notifier_ = std::thread([this] {
                while (running_.load())
                {
                    for (int i = 0; i < kNumParams; ++i)
                        if (notify_[i].load(std::memory_order_relaxed) && notify_[i].exchange(0)) notifyHostParameterChanged(i);
                    std::this_thread::sleep_for(std::chrono::milliseconds(30));
                }
            });
    }

    void reset() override
    {
        wg_.clear(); wg2_.clear(); comb2_.clear(); cho_[0].clear(); cho_[1].clear(); dly_[0].clear(); dly_[1].clear(); verb_.clear();
        f1_.reset(); f2_.reset(); body1_.reset(); body2_.reset(); fEnv_.reset(); aEnv_.reset();
        nHeld_ = 0; gate_ = false; dcX_ = dcY_ = 0; lipY1_ = lipY2_ = lipX1_ = lipX2_ = 0; boreLp_ = 0; pluckLp_ = 0;
        lastPatch_ = getInt(kPatch); lastModel_ = getInt(kModel); guard_ = 0.4f;
    }

    void process(mpc::ProcessContext& ctx) override
    {
        const int n = ctx.numFrames;
        float* outL = ctx.outputs[0];
        float* outR = ctx.numOutputs > 1 ? ctx.outputs[1] : ctx.outputs[0];
        const mpc::Transport& tr = ctx.transport;
        bpm_ = (tr.valid && tr.tempoValid && tr.bpm > 20) ? (float)tr.bpm : 120.0f;
        checkPatch();

        // control-rate settings
        const int model = mpc::clamp(getInt(kModel), 0, 6);
        if (model != lastModel_) { lastModel_ = model; newModel_ = true; bumpNames(); }
        float P[4] = { get(kP1) / 100.0f, get(kP2) / 100.0f, get(kP3) / 100.0f, get(kP4) / 100.0f };
        fEnv_.set(egMs(get(kFA) / 100.0f), egMs(get(kFD) / 100.0f), get(kFS) / 100.0f, egMs(get(kFR) / 100.0f));
        aEnv_.set(egMs(get(kAA) / 100.0f), egMs(get(kAD) / 100.0f), get(kAS) / 100.0f, egMs(get(kAR) / 100.0f));
        const float glideMs = get(kGlide) < 0.5f ? 0.0f : egMs(get(kGlide) / 100.0f * 0.8f);
        const float glideK = glideMs <= 0 ? 1.0f : 1.0f - std::exp(-1.0f / (glideMs * 0.001f * sr_));
        const float lfoRate = getInt(kL1Sync) ? bpm_ / 60.0f / syncBeats(get(kL1Rate)) : lfoHz(get(kL1Rate) / 100.0f);
        const float lfo2Rate = lfoHz(get(kL2Rate) / 100.0f);
        const float octave = (float)(mpc::clamp(getInt(kOctave), 0, 3) - 2) * 12.0f;
        const float velAmt = get(kVelo) / 100.0f;
        const float velGain = 1.0f - velAmt + velAmt * vel_;
        const float ribbon = get(kRibbon);
        const int ribDest = getInt(kRibDest), wheelDest = getInt(kWheelDest), afterDest = getInt(kAfter);
        // modulation sources this block
        float vib = get(kVibrato) / 100.0f, cutMod = 0, p1Mod = 0, breathMod = 1;
        if (wheelDest == 0) vib += wheel_; else if (wheelDest == 1) cutMod += wheel_ * 0.4f; else if (wheelDest == 2) p1Mod += wheel_ * 0.5f; else breathMod = 0.4f + 0.6f * wheel_;
        if (afterDest == 1) vib += pressure_; else if (afterDest == 2) cutMod += pressure_ * 0.4f; else if (afterDest == 3) breathMod *= 0.6f + 0.6f * pressure_;
        float ribPitch = 0;
        if (ribDest == 0) ribPitch = ribbon * (float)getInt(kRibRange);
        else if (ribDest == 1) cutMod += ribbon * 0.5f;
        else if (ribDest == 2) p1Mod += ribbon * 0.5f;
        else vib += std::fabs(ribbon);
        const float bendSemi = bend_ * (float)getInt(kBend);

        // oscillator 2 / mixer / filter settings
        const float driftAmt = get(kDrift) / 100.0f;
        const float fDrive = 1.0f + 9.0f * (get(kF1Drive) / 100.0f) * (get(kF1Drive) / 100.0f);
        f1_.setDrive(fDrive); f2_.setDrive(fDrive);
        const float scoopK = std::exp(-1.0f / (0.06f * sr_)), chiffK = std::exp(-1.0f / (0.03f * sr_));
        const float modelGain = kModelGain[model];
        const int o2mode = getInt(kO2Mode), o2wave = getInt(kO2Wave);
        const float o2ratio = std::pow(2.0f, ((float)getInt(kO2Semi) + get(kO2Fine) / 100.0f) / 12.0f);
        const float m1 = get(kMix1) / 100.0f, m2 = o2mode == 0 ? 0.0f : get(kMix2) / 100.0f, ms = get(kMixSub) / 100.0f, mn = get(kMixNoise) / 100.0f;
        const int shaper = getInt(kShaper); const float shAmt = get(kShapeAmt) / 100.0f;
        const int f1t = getInt(kF1Type), f2t = getInt(kF2Type); const bool parallel = getInt(kRouting) == 1;
        const float cut1 = get(kCut1) / 100.0f, cut2 = get(kCut2) / 100.0f, egAmt = get(kEgAmt1) / 100.0f * (0.4f + 0.6f * velGain);
        const float keyTrk = get(kKeyTrk) / 100.0f, res1 = get(kRes1) / 100.0f * 0.97f, res2 = get(kRes2) / 100.0f * 0.97f;
        const float l1cut = get(kL1Cut) / 100.0f, l1p1 = get(kL1P1) / 100.0f, trem = get(kTremolo) / 100.0f;
        const float vol = std::pow(10.0f, get(kVolume) / 20.0f);
        const float pan = get(kPan) / 100.0f;
        const float panL = std::cos((pan + 1) * 0.25f * (float)M_PI) * 1.41421356f, panR = std::sin((pan + 1) * 0.25f * (float)M_PI) * 1.41421356f;
        const float drive = get(kDrive) / 100.0f, choMix = get(kChoMix) / 100.0f, choRate = 0.1f + get(kChoRate) / 100.0f * 2.0f;
        const float dlyMix = get(kDlyMix) / 100.0f, dlyFb = get(kDlyFb) / 100.0f * 0.9f, revMix = get(kRevMix) / 100.0f, revSize = get(kRevSize) / 100.0f;
        const float dlyT = mpc::clamp(kDlyBeats[mpc::clamp(getInt(kDlyTime), 0, 5)] * 60.0f / bpm_ * sr_, 64.0f, sr_ * 3.0f);

        int mi = 0;
        float pk = 0;
        for (int i = 0; i < n; ++i)
        {
            while (mi < ctx.numMidiEvents && ctx.midi[mi].sampleOffset <= i) midi(ctx.midi[mi++]);

            // pitch: glide, bend, ribbon, vibrato
            curNote_ += (targetNote_ - curNote_) * glideK;
            lfoPh_ += lfoRate / sr_; if (lfoPh_ >= 1) { lfoPh_ -= 1; sh_ = rng_.next(); }
            lfo2Ph_ += lfo2Rate / sr_; if (lfo2Ph_ >= 1) lfo2Ph_ -= 1;
            const float lfo = lfoValue(getInt(kL1Wave));
            const float lfo2 = std::sin(2.0f * (float)M_PI * lfo2Ph_);
            // analog drift: a slow wander of a few cents, different on every note
            if (--driftCount_ <= 0) { driftCount_ = (int)(sr_ * 0.2f); driftT_ = rng_.next(); }
            driftV_ += (driftT_ + noteDrift_ - driftV_) * (4.0f / sr_);
            scoop_ *= scoopK; chiff_ *= chiffK;
            const float note = curNote_ + octave + bendSemi + ribPitch + lfo * vib * 0.5f + driftV_ * driftAmt * 0.1f + scoop_;
            const float hz = mpc::clamp(440.0f * std::pow(2.0f, (note - 69.0f) / 12.0f), 8.0f, sr_ * 0.45f);

            const float fe = fEnv_.process(), ae = aEnv_.process();
            float Pm[4] = { mpc::clamp(P[0] + p1Mod + lfo * l1p1 * 0.5f, 0.0f, 1.0f), P[1], P[2], P[3] };

            // ---- oscillator 1 (the model)
            const float breath = mpc::clamp(ae * breathMod, 0.0f, 1.2f);
            float o1 = osc1(model, hz, Pm, breath) * modelGain;
            if (chiff_ > 0.001f)
            {   // breath chiff on the attack of blown models
                const float nz = rng_.next(); chiffLp_ += (nz - chiffLp_) * 0.3f;
                o1 += (nz - chiffLp_) * chiff_ * 0.35f * breath;
            }
            // master phase (for sub, sync, ring)
            mPh_ += hz / sr_; bool wrapped = false; if (mPh_ >= 1) { mPh_ -= 1; wrapped = true; }

            // ---- oscillator 2
            float o2 = 0;
            if (o2mode != 0)
            {
                const float f2 = hz * o2ratio, dt = f2 / sr_;
                if (o2mode == 2 && wrapped) o2Ph_ = mPh_ * o2ratio - std::floor(mPh_ * o2ratio);   // sync to osc 1
                o2 = basicWave(o2wave, o2Ph_, dt, 0.5f);
                o2Ph_ += dt; if (o2Ph_ >= 1) o2Ph_ -= 1;
                if (o2mode == 3) o2 *= o1 * 1.5f;                                            // ring with osc 1
            }
            const float sub = mPh_ < 0.5f ? 1.0f : -1.0f;
            const float subOut = (sub0_ = sub0_ + (sub * (std::fmod(mPh_ * 0.5f + (subFlip_ ? 0.5f : 0.0f), 1.0f) < 0.5f ? 1.0f : -1.0f) - sub0_) * 0.5f);
            if (wrapped) subFlip_ = !subFlip_;
            float x = o1 * m1 + o2 * m2 * 0.8f + subOut * ms * 0.6f + rng_.next() * mn * 0.5f;

            // ---- shaper
            if (shaper == 1) x = std::tanh(x * (1.0f + shAmt * 6.0f)) / std::tanh(1.0f + shAmt * 6.0f) * 0.9f;
            else if (shaper == 2) x = std::sin(x * (1.0f + shAmt * 5.0f) * 1.5707963f);

            // ---- filters
            const float keyOct = (curNote_ + octave - 60.0f) / 12.0f * keyTrk;
            const float modOct = egAmt * fe * 6.0f + keyOct + lfo * l1cut * 2.0f + cutMod * 6.0f;
            if ((i & 15) == 0)
            {
                f1_.set(cutHz(cut1) * std::pow(2.0f, modOct), res1);
                f2_.set(cutHz(cut2) * std::pow(2.0f, modOct), res2);
            }
            float lp, bp, hp, y1;
            f1_.processAll(x, lp, bp, hp);
            y1 = f1t == 0 ? lp : f1t == 1 ? bp : f1t == 2 ? hp : lp + hp;
            float y = y1;
            if (f2t != 0)
            {
                f2_.processAll(parallel ? x : y1, lp, bp, hp);
                const float y2 = f2t == 1 ? lp : f2t == 2 ? bp : hp;
                y = parallel ? 0.5f * (y1 + y2) : y2;
            }

            // ---- amp (brass / reed: the breath is the envelope, so the VCA only declicks)
            const bool blown = model == M_BRASS || model == M_REED;
            const float amp = (blown ? std::min(1.0f, ae * 6.0f) : ae) * velGain * (1.0f - trem * 0.5f * (1.0f + lfo2));
            y *= amp;

            // ---- effects
            if (drive > 0.001f) y = std::tanh(y * (1.0f + drive * 8.0f)) / (1.0f + drive * 1.5f);
            float l = y * panL, r = y * panR;
            if (choMix > 0.001f)
            {
                choPh_ += choRate / sr_; if (choPh_ >= 1) choPh_ -= 1;
                cho_[0].push(l); cho_[1].push(r);
                const float s1 = std::sin(2.0f * (float)M_PI * choPh_), s2 = std::sin(2.0f * (float)M_PI * (choPh_ + 0.25f));
                const float cl = cho_[0].tap((0.012f + 0.004f * s1) * sr_), cr = cho_[1].tap((0.014f + 0.004f * s2) * sr_);
                l = l * (1.0f - 0.35f * choMix) + cl * choMix * 0.8f;
                r = r * (1.0f - 0.35f * choMix) + cr * choMix * 0.8f;
            }
            if (dlyMix > 0.001f)
            {
                const float dl = dly_[0].tap(dlyT), dr = dly_[1].tap(dlyT);
                dly_[0].push(l * 0.6f + dr * dlyFb);                 // ping-pong
                dly_[1].push(r * 0.6f + dl * dlyFb);
                l += dl * dlyMix; r += dr * dlyMix;
            }
            else { dly_[0].push(0.0f); dly_[1].push(0.0f); }
            if (revMix > 0.001f)
            {
                float rl, rr; verb_.run(l, r, revSize, rl, rr);
                l += rl * revMix * 1.4f; r += rr * revMix * 1.4f;
            }
            l = softClip(l * vol); r = softClip(r * vol);
            if (!std::isfinite(l) || !std::isfinite(r)) { l = r = 0; panic(); }
            outL[i] = l; outR[i] = r;
            pk = std::max(pk, std::max(std::fabs(l), std::fabs(r)));
        }
        while (mi < ctx.numMidiEvents) midi(ctx.midi[mi++]);
        publish((float)n / sr_, pk);
    }

private:
    // ------------------------------------------------------------------ mapping helpers
    static float cutHz(float t) { return 20.0f * std::pow(900.0f, mpc::clamp(t, 0.0f, 1.0f)); }        // 20 Hz .. 18 kHz
    static float egMs(float t) { return 1.0f + 9999.0f * t * t * t; }                                    // 1 ms .. 10 s
    static float lfoHz(float t) { return 0.05f * std::pow(400.0f, mpc::clamp(t, 0.0f, 1.0f)); }        // 0.05 .. 20 Hz
    static float vpmRatio(float t) { static const float r[] = { 0.5f, 1, 1.5f, 2, 2.5f, 3, 3.5f, 4, 5, 6, 7, 8 }; return r[mpc::clamp((int)(t * 11.99f), 0, 11)]; }
    static float syncBeats(float v) { static const float b[] = { 4, 2, 1, 0.5f, 0.333333f, 0.25f, 0.166667f, 0.125f }; return b[mpc::clamp((int)(v / 100.0f * 7.99f), 0, 7)]; }
    static std::string syncName(float v) { static const char* nm[] = { "1 bar", "1/2", "1/4", "1/8", "1/8T", "1/16", "1/16T", "1/32" }; return nm[mpc::clamp((int)(v / 100.0f * 7.99f), 0, 7)]; }
    static inline float softClip(float x) { const float a = std::fabs(x); if (a < 0.9f) return x; const float y = 0.9f + 0.1f * std::tanh((a - 0.9f) / 0.1f); return x < 0 ? -y : y; }

    float lfoValue(int wave) const
    {
        switch (wave)
        {
            case 1: return 1.0f - 2.0f * lfoPh_;
            case 2: return lfoPh_ < 0.5f ? 1.0f : -1.0f;
            case 3: return sh_;
            default: return 1.0f - 4.0f * std::fabs(lfoPh_ - 0.5f);
        }
    }
    static inline float basicWave(int wave, float ph, float dt, float pw)
    {
        switch (wave)
        {
            case 1: { float y = ph < pw ? 1.0f : -1.0f; y += polyBlep(ph, dt); float t2 = ph - pw; if (t2 < 0) t2 += 1; y -= polyBlep(t2, dt); return y; }
            case 2: return 1.0f - 4.0f * std::fabs(ph - 0.5f);
            case 3: return std::sin(2.0f * (float)M_PI * ph);
            default: return 2.0f * ph - 1.0f - polyBlep(ph, dt);
        }
    }

    // ------------------------------------------------------------------ oscillator 1: the seven models
    float osc1(int model, float hz, const float* P, float breath)
    {
        const float dt = hz / sr_;
        // the resonators' length slides (about 1 ms) instead of jumping, so note changes don't click
        smPeriod_ = smPeriod_ <= 0 ? sr_ / hz : smPeriod_ + (sr_ / hz - smPeriod_) * 0.02f;
        const float period = smPeriod_;
        if (newModel_) { newModel_ = false; wg_.clear(); wg2_.clear(); comb2_.clear(); lipY1_ = lipY2_ = lipX1_ = lipX2_ = 0; boreLp_ = 0; dcX_ = dcY_ = 0; }
        switch (model)
        {
            case M_STD:
            {   // saw <-> pulse, pulse width, wave folding, super saws
                float y = 0;
                const float pw = 0.05f + 0.9f * P[1];
                for (int k = 0; k < 3; ++k)
                {
                    if (k > 0 && P[3] < 0.01f) break;
                    const float det = k == 0 ? 1.0f : 1.0f + (k == 1 ? 1.0f : -1.0f) * P[3] * 0.012f;
                    float& ph = stdPh_[k];
                    const float d = dt * det;
                    const float saw = 2.0f * ph - 1.0f - polyBlep(ph, d);
                    float pul = ph < pw ? 1.0f : -1.0f; pul += polyBlep(ph, d); float t2 = ph - pw; if (t2 < 0) t2 += 1; pul -= polyBlep(t2, d);
                    y += ((1.0f - P[0]) * saw + P[0] * pul) * (k == 0 ? 1.0f : 0.7f * P[3]);
                    ph += d; if (ph >= 1) ph -= 1;
                }
                if (P[2] > 0.001f) y = std::sin(y * (1.0f + P[2] * 4.0f) * 1.5707963f);
                return y * 0.6f * (1.0f - 0.4f * P[0]);   // a square is louder than a saw: keep them even
            }
            case M_COMB:
            {   // excitation (noise <-> saw) through a tuned comb resonator with damping
                const float saw = 2.0f * stdPh_[0] - 1.0f - polyBlep(stdPh_[0], dt);
                stdPh_[0] += dt; if (stdPh_[0] >= 1) stdPh_[0] -= 1;
                exLp_ += ((rng_.next() * (1.0f - P[0]) + saw * P[0]) - exLp_) * 0.45f;   // soften the strike a little
                const float ex = exLp_ * 0.3f;
                const float fb = 0.5f + 0.495f * P[1];
                const float kC = 1.0f - P[2] * 0.85f;
                const float back = wg_.tap(std::max(2.0f, period - lpDelay(kC, 2.0f * (float)M_PI * dt)));
                combLp_ += (back - combLp_) * kC;
                const float y = ex + combLp_ * fb;
                wg_.push(y);
                float out = y;
                if (P[3] > 0.01f)
                {   // a second comb a few cents away for width
                    const float back2 = comb2_.tap(std::max(2.0f, period * (1.0f + P[3] * 0.01f) - lpDelay(kC, 2.0f * (float)M_PI * dt)));
                    comb2Lp_ += (back2 - comb2Lp_) * kC;
                    const float y2 = ex + comb2Lp_ * fb; comb2_.push(y2);
                    out = 0.5f * (out + y2);
                }
                return dcBlock(out) * (1.0f - fb * 0.6f) * 1.6f;
            }
            case M_VPM:
            {   // phase modulation: modulator at RATIO with feedback, carrier shaped
                const float ratio = vpmRatio(P[0]);
                const float mod = std::sin(2.0f * (float)M_PI * modPh_ + vpmFb_ * P[2] * 2.5f);
                vpmFb_ = mod;
                modPh_ += dt * ratio; modPh_ -= std::floor(modPh_);
                float car = std::sin(2.0f * (float)M_PI * stdPh_[0] + mod * P[1] * 4.0f);
                stdPh_[0] += dt; if (stdPh_[0] >= 1) stdPh_[0] -= 1;
                if (P[3] > 0.001f) car = std::tanh(car * (1.0f + P[3] * 5.0f)) / std::tanh(1.0f + P[3] * 5.0f);
                return car * 0.7f;
            }
            case M_MOD:
            {   // ring / cross / sync against an internal modulator at RATIO
                const float ratio = 1.0f + P[3] * 3.0f;
                const float m = std::sin(2.0f * (float)M_PI * modPh_);
                modPh_ += dt * ratio; modPh_ -= std::floor(modPh_);
                const float base = 2.0f * stdPh_[0] - 1.0f - polyBlep(stdPh_[0], dt);
                const float ring = base * m;
                const float cross = std::sin(2.0f * (float)M_PI * stdPh_[0] + m * 3.0f);
                // hard sync: slave saw at a higher pitch, reset by the master
                const float sr2 = 1.0f + P[2] * 4.0f;
                const float slave = 2.0f * slavePh_ - 1.0f;
                slavePh_ += dt * sr2; if (slavePh_ >= 1) slavePh_ -= std::floor(slavePh_);
                stdPh_[0] += dt; if (stdPh_[0] >= 1) { stdPh_[0] -= 1; slavePh_ = stdPh_[0] * sr2; slavePh_ -= std::floor(slavePh_); }
                const float wR = P[0], wC = P[1], wS = P[2];
                const float wB = std::max(0.0f, 1.0f - (wR + wC + wS));
                const float sum = std::max(1.0f, wR + wC + wS + wB);
                return (base * wB + ring * wR + cross * wC + slave * wS) / sum * 0.7f;
            }
            case M_BRASS:
            {   // lip buzz -> bore -> bell. The lips open once per cycle; the harder the breath and the
                // tighter the lips, the shorter (brighter) the opening - that is what makes brass "blat".
                const float blow = mpc::clamp(breath * (0.35f + 0.75f * P[0]), 0.0f, 1.2f);
                float& ph = stdPh_[0];
                const float open = mpc::clamp(0.85f - 0.55f * blow - 0.25f * P[1], 0.12f, 0.9f);
                float lip = ph < open ? 0.5f - 0.5f * std::cos(2.0f * (float)M_PI * ph / open) : 0.0f;
                ph += dt * (1.0f + rng_.next() * P[3] * 0.01f); if (ph >= 1) ph -= 1;
                lip = lip * blow * (1.0f + rng_.next() * P[3] * 0.6f);              // growl: rough breath
                lip += rng_.next() * blow * 0.03f;                                     // air in the horn
                // bore: tuned resonance that reinforces the harmonics of the note
                const float back = wg_.tap(period);
                boreLp_ += (back - boreLp_) * (0.35f + 0.5f * P[2]);
                const float bore = dcBlock(lip) + boreLp_ * (0.45f + 0.2f * P[1]);
                wg_.push(bore);
                // bell: a gentle high shelf; more BELL is brighter and brassier
                const float hiPass = bore - lipY1_; lipY1_ += (bore - lipY1_) * 0.12f;
                const float y = bore + hiPass * (0.2f + 1.6f * P[2]) * blow;
                return std::tanh(dcBlock2(y) * (1.2f + 2.0f * blow)) * 0.8f;
            }
            case M_REED:
            {   // reed waveguide (after the classic clarinet model): reed table + lossy bore.
                // Runs at twice the sample rate inside so the high notes stay in tune.
                const float pressure = breath * (0.5f + 0.5f * P[0]) + rng_.next() * P[3] * 0.08f * breath;
                const float kB1 = 0.25f + 0.7f * P[2];
                const float kB = 1.0f - std::sqrt(1.0f - kB1);                // same tone at 2x rate
                const float slope = -0.44f + 0.2f * P[1];                     // reed stiffness
                const float d = std::max(2.0f, period - lpDelay(kB, (float)M_PI * dt)); // half period at 2x rate
                float acc = 0;
                for (int k = 0; k < 2; ++k)
                {
                    const float back = wg_.tap(d);
                    boreLp_ += (back - boreLp_) * kB;
                    const float diff = -0.95f * boreLp_ - pressure;
                    const float reed = mpc::clamp(0.7f + slope * diff, -1.0f, 1.0f);
                    wg_.push(pressure + diff * reed);
                    acc += back;
                }
                return std::tanh(acc * 0.6f);
            }
            case M_PLUCK:
            default:
            {   // plucked string: the pick fills the string, the loop decays and darkens
                if (pluckFresh_)
                {
                    pluckFresh_ = false;
                    const int len = (int)period + 2;
                    wg_.clear();
                    float lpS = 0;
                    std::vector<float> ex((size_t)len);
                    for (int k = 0; k < len; ++k)
                    {   // a noise burst, softened by the pick hardness
                        lpS += (rng_.next() - lpS) * (0.08f + 0.9f * P[3]);
                        ex[(size_t)k] = lpS;
                    }
                    // pluck position: comb out the harmonics that have a node there
                    const int pp = std::max(1, (int)(len * (0.03f + 0.47f * P[0])));
                    for (int k = len - 1; k >= pp; --k) ex[(size_t)k] -= ex[(size_t)(k - pp)];
                    float m = 1e-6f; for (float v : ex) m = std::max(m, std::fabs(v));
                    for (int k = 0; k < len; ++k) wg_.push(ex[(size_t)k] / m * 0.8f * (0.4f + 0.6f * vel_));
                    pluckLp_ = 0;
                }
                const float loopGain = 0.985f + 0.0149f * std::sqrt(P[1]);
                const float kP = 1.0f - P[2] * 0.9f;
                const float back = wg_.tap(std::max(2.0f, period - lpDelay(kP, 2.0f * (float)M_PI * dt)));
                pluckLp_ += (back - pluckLp_) * kP;
                const float y = pluckLp_ * loopGain;
                wg_.push(y);
                // guitar body: two soft resonances under the string
                const float b1 = body1_.process(back, SVF::Mode::Bandpass), b2 = body2_.process(back, SVF::Mode::Bandpass);
                return back + 0.5f * b1 + 0.35f * b2;
            }
        }
    }
    // exact delay (in samples) of the one-pole y += k (x - y) at angular frequency w
    static inline float lpDelay(float k, float w)
    {
        const float a = 1.0f - k;
        return std::atan2(a * std::sin(w), 1.0f - a * std::cos(w)) / std::max(w, 1e-6f);
    }
    inline float dcBlock(float x) { const float y = x - dcX_ + 0.995f * dcY_; dcX_ = x; dcY_ = y; return y; }
    inline float dcBlock2(float x) { const float y = x - dc2X_ + 0.995f * dc2Y_; dc2X_ = x; dc2Y_ = y; return y; }

    // ------------------------------------------------------------------ MIDI: mono, last note priority
    void midi(const mpc::MidiEvent& e)
    {
        const uint8_t st = e.data[0] & 0xF0, d1 = e.data[1], d2 = e.data[2];
        if (st == 0x90 && d2 > 0) noteOn(d1, d2 / 127.0f);
        else if (st == 0x80 || (st == 0x90 && d2 == 0)) noteOff(d1);
        else if (st == 0xE0) bend_ = (float)(((int)d2 << 7 | d1) - 8192) / 8192.0f;
        else if (st == 0xB0)
        {
            if (d1 == 1) wheel_ = d2 / 127.0f;
            else if (d1 == 2) pressure_ = d2 / 127.0f;              // breath controller
            else if (d1 == 64) { sustain_ = d2 >= 64; if (!sustain_ && nHeld_ == 0) release(); }
            else if (d1 == 123 || d1 == 120) panic();
        }
        else if (st == 0xD0) pressure_ = d1 / 127.0f;
        else if (st == 0xA0) pressure_ = d2 / 127.0f;
    }
    void noteOn(int note, float vel)
    {
        const bool legato = getInt(kLegato) == 1 && (nHeld_ > 0 || (gate_ && sustain_));
        for (int k = 0; k < nHeld_; ++k) if (held_[k] == note) { std::memmove(&held_[k], &held_[k + 1], (size_t)(nHeld_ - k - 1) * sizeof(int)); --nHeld_; break; }
        if (nHeld_ < 16) held_[nHeld_++] = note;
        targetNote_ = (float)note;
        if (getFirst_) { curNote_ = targetNote_; getFirst_ = false; }
        if (get(kGlide) < 0.5f || (!legato && getInt(kLegato) == 1)) curNote_ = targetNote_;
        if (!legato)
        {
            vel_ = vel;
            fEnv_.noteOn(); aEnv_.noteOn();
            pluckFresh_ = true;
            const float P2 = get(kP2) / 100.0f;
            if (lastModel_ == M_BRASS) scoop_ = -(0.15f + 0.55f * (1.0f - P2)) * (0.5f + 0.5f * vel);   // lips slide up into the note
            else if (lastModel_ == M_REED) scoop_ = -0.12f;
            if (lastModel_ == M_BRASS || lastModel_ == M_REED || lastModel_ == M_COMB) chiff_ = 0.4f + 0.6f * vel;
            noteDrift_ = rng_.next() * 0.5f;
        }
        else if (lastModel_ == M_PLUCK) pluckFresh_ = true;               // a string is always plucked again
        gate_ = true;
        noteLight_ = true;
    }
    void noteOff(int note)
    {
        for (int k = 0; k < nHeld_; ++k) if (held_[k] == note) { std::memmove(&held_[k], &held_[k + 1], (size_t)(nHeld_ - k - 1) * sizeof(int)); --nHeld_; break; }
        if (nHeld_ > 0) { targetNote_ = (float)held_[nHeld_ - 1]; if (get(kGlide) < 0.5f) curNote_ = targetNote_; return; }   // back to the last held note
        if (!sustain_) release();
    }
    void release() { gate_ = false; fEnv_.noteOff(); aEnv_.noteOff(); noteLight_ = false; }
    void panic()
    {
        nHeld_ = 0; gate_ = false; fEnv_.reset(); aEnv_.reset(); wg_.clear(); wg2_.clear(); comb2_.clear();
        f1_.reset(); f2_.reset(); lipY1_ = lipY2_ = lipX1_ = lipX2_ = 0; boreLp_ = 0; dcX_ = dcY_ = 0; noteLight_ = false;
    }

    // ------------------------------------------------------------------ patches
    void checkPatch()
    {
        if (guard_ > 0) { guard_ -= 0.003f; lastPatch_ = getInt(kPatch); return; }
        const int p = getInt(kPatch);
        if (p == lastPatch_) return;
        lastPatch_ = p;
        const auto& list = patches();
        if (p < 0 || p >= (int)list.size()) return;
        // start from the defaults, then the patch's own settings
        for (int i = kModel; i <= kPan; ++i)
            if (i != kRibbon) writeNorm(i, param(i).toNormalised(param(i).def));
        for (const PatchVal& v : list[(size_t)p].vals) writeNorm(v.p, param(v.p).toNormalised(v.v));
        newModel_ = true;
        bumpNames();
    }
    void writeNorm(int i, float norm)
    {
        norm = mpc::clamp(norm, 0.0f, 1.0f);
        if (std::fabs(getNormalised(i) - norm) < 1e-6f) return;
        setNormalised(i, norm);
        notify_[i].store(1, std::memory_order_relaxed);
    }
    void bumpNames()
    {
        nameCount_ = (nameCount_ + 1) % 1000;
        for (int k = 0; k < 4; ++k) writeNorm(kP1Name + k, nameCount_ / 1000.0f);
        writeNorm(kInfo, nameCount_ / 1000.0f);
    }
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
        writeNorm(kNoteLight, noteLight_ ? 1.0f : 0.0f);
    }

    // ------------------------------------------------------------------ state
    float sr_ = 44100, bpm_ = 120, guard_ = 0.4f, timer_ = 0, peak_ = 0, meter_ = 0;
    int lastPatch_ = 0, lastModel_ = 0, nameCount_ = 0;
    bool newModel_ = true, pluckFresh_ = false, gate_ = false, sustain_ = false, getFirst_ = true, noteLight_ = false;
    int held_[16] = {}, nHeld_ = 0;
    float targetNote_ = 60, curNote_ = 60, vel_ = 0.8f, bend_ = 0, wheel_ = 0, pressure_ = 0;
    float stdPh_[3] = { 0, 0.33f, 0.66f }, modPh_ = 0, slavePh_ = 0, mPh_ = 0, o2Ph_ = 0, vpmFb_ = 0;
    float sub0_ = 0; bool subFlip_ = false;
    float driftV_ = 0, driftT_ = 0, noteDrift_ = 0, scoop_ = 0, chiff_ = 0, chiffLp_ = 0; int driftCount_ = 0;
    float lfoPh_ = 0, lfo2Ph_ = 0, sh_ = 0, choPh_ = 0;
    float smPeriod_ = 0, exLp_ = 0, lipX1_ = 0, lipX2_ = 0, dc2X_ = 0, dc2Y_ = 0;
    float combLp_ = 0, comb2Lp_ = 0, lipY1_ = 0, lipY2_ = 0, boreLp_ = 0, pluckLp_ = 0, dcX_ = 0, dcY_ = 0;
    Delay wg_, wg2_, comb2_, cho_[2], dly_[2];
    Reverb verb_;
    SVF f1_, f2_, body1_, body2_;
    ADSR fEnv_, aEnv_;
    Xor rng_;
    std::atomic<uint8_t> notify_[kNumParams];
    std::atomic<bool> running_{false};
    std::thread notifier_;
};

} // namespace

MPC_PLUGIN_ENTRY(HolyTrinity)
