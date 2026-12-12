// TM3 - multisample + morph workstation for Akai MPC standalone (T-MU).
// Forked from the FX8 engine. TM3 additions:
//   * clean pitch-up: every sample also exists at 1/2, 1/4, 1/8 rate (band-limited), and a
//     voice plays the copy that keeps it under ~1.4x speed, so high notes don't turn metallic
//   * smooth voice stealing, re-strike damping and an end-of-sample fade (no clicks)
//   * a dense 8-line FDN reverb with pre-delay, low cut and damping (no metallic comb ringing)
//   * MORPH: a second sound per note, a wave that morphs sine > triangle > saw > square > pulse
//     with 3-voice unison; MORPH blends sample <> synth, MOTION sweeps it, FILTER TYPE morphs
//     low pass > band pass > high pass
//
// SPDX-License-Identifier: MIT
//
// Patches come from .sf2 files in Content/ (make_fx8.py writes Content/index.txt).
// Each SoundFont preset is a patch; its layers (preset zones) are Tones 1-4.
//
// Per voice:  SF2 zone (key + velocity, loop, root, tune, pan, attenuation,
//             volume envelope, exclusive class) -> cubic interpolation
//             -> drive -> lowpass (patch cutoff x Cutoff macro, + env) -> amp env
// Master:     chorus send, reverb send (Freeverb-style), FX Level, Volume.
// Play:       Arpeggiator (tempo-synced), Hold (latch), Split (T1/T2 above the
//             split point, T3/T4 below), Octave shift, Panic, pitch bend +/-2,
//             mod wheel vibrato, sustain pedal.
//
// Only the selected patch's samples are in memory (16-bit). Loading happens on a
// background thread and is handed to the audio thread with an atomic swap.
//
// Parameters (order and ids are permanent: append only):
//   0 Volume 1 Category 2 Patch 3 Cutoff 4 Resonance 5 Env Amount 6 Drive
//   7 Attack 8 Release 9 Chorus 10 Reverb 11 FX Level 12-15 Tone 1-4
//   16 Arp 17 Arp Mode 18 Arp Rate 19 Arp Octaves 20 Hold 21 Split
//   22 Split Point 23 Octave 24 Panic
//   25 Morph 26 Wave 27 Osc Octave 28 Detune 29 Filter Type 30 Motion Rate 31 Motion Depth 32 Rev Size
//   33 Prev Patch 34 Next Patch (momentary buttons)
//   35-42 Chord Pad 1-8 (momentary) 43 Chord Key 44 Chord Scale 45 Chord Type 46 Chord Octave
//   47 Strum 48-55 chord names (display only, bumped when the chords change) 56 Pad Velocity
//
//   57 Amp Env (Patch/Custom) 58-61 Amp A D S R 62 Filter Env (Follows Amp/Own) 63-66 Filter A D S R
//   67 Vel > Amp 68 Vel > Filter 69 Key Track
//   70 Browse Scroll 71-78 Row 1-8 (display) 79-86 Row buttons 87 Page Up 88 Page Down
//   89 Category Scroll 90-97 Category rows (display) 98-105 Category buttons 106 Cat Up 107 Cat Down
//   108-133 Search keys A-Z 134 Space 135 Back 136 Clear 137 Search (display)
//
// ADSR page: AMP ENV = Patch uses each sound's own envelope (the PLAY Attack/Release faders
// adjust it); Custom uses the four ADSR faders. FILTER ENV = Follows Amp drives the filter
// with the amp envelope (as before); Own uses its own ADSR. ENV AMOUNT sets how far it opens.
// BROWSER page: category list, sound list (tap to load), page buttons and an A-Z search across
// every category. Only the chosen sound is in memory, so the library can be as big as the drive.
//
// CHORD PADS: pad 1..7 play the chords built on steps 1..7 of the chosen key and scale, pad 8
// plays chord 1 an octave up. Pads feed the same path as keys, so HOLD, ARP and SPLIT work on them.

#include "mpc_plugin.h"
#include "dsp/svf.h"
#include "dsp/delay_line.h"
#include "fx8_config.h"
#include "dsp/biquad.h"
#include "tm3_conv.h"
#include "tm3_samples.h"

#include <algorithm>
#include <array>
#include <cctype>
#include <atomic>
#include <memory>
#include <cstdio>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

namespace {

enum
{
    kVolume = 0, kCategory, kPatch, kCutoff, kReso, kEnvAmt, kDrive, kAttack, kRelease,
    kChorus, kReverb, kFxLevel, kTone1, kTone2, kTone3, kTone4,
    kArp, kArpMode, kArpRate, kArpOct, kHold, kSplit, kSplitPoint, kOctave, kPanic,
    kMorph, kWave, kOscOct, kDetune, kFiltType, kMotionRate, kMotionDepth, kRevSize, kPrevPatch, kNextPatch,
    kPad1, kPad8 = kPad1 + 7, kChordKey, kChordScale, kChordType, kChordOct, kStrum,
    kChordName1, kChordName8 = kChordName1 + 7, kPadVel,
    kAmpMode, kAmpA, kAmpD, kAmpS, kAmpR, kFenvMode, kFenvA, kFenvD, kFenvS, kFenvR, kVelAmp, kVelFilt, kKeyTrack,
    kBrowseScroll, kRow1, kRow8 = kRow1 + 7, kRowBtn1, kRowBtn8 = kRowBtn1 + 7, kPageUp, kPageDown,
    kCatScroll, kCatRow1, kCatRow8 = kCatRow1 + 7, kCatBtn1, kCatBtn8 = kCatBtn1 + 7, kCatUp, kCatDown,
    kKeyA, kKeyZ = kKeyA + 25, kKeySpace, kKeyBack, kKeyClear, kSearchDisp,
    // TM3 v3 additions (always append)
    kRevSpace, kStepMode, kStep1, kStep16 = kStep1 + 15, kArpGate, kArpSwing, kArpAccent,
    kMacro1, kMacro4 = kMacro1 + 3, kDlyTime, kDlyFb, kDlyMix, kEqLow, kEqMid, kEqHigh, kEqMidF,
    // TM3 v4 FX
    kDrvType, kDrvAmt, kDrvTone, kDrvMix, kModType, kModRate, kModDepth, kModFb, kModMix, kDlyMode, kDlyTone, kDlyWobble,
    // TM3 v4 browser
    kFamily, kBrowseCat, kPresetSel, kCatSel, kFamBtn1, kFamBtn7 = kFamBtn1 + 6, kRow9, kRow16 = kRow9 + 7, kRowBtn9, kRowBtn16 = kRowBtn9 + 7,
    kHdrInfo, kStatus, kCatPage, kPresetPage, kFxOn, kMeterL, kMeterR,
    kPadTrig, kPadBase, kPadLearn,
    kRow17, kRow24 = kRow17 + 7, kRowBtn17, kRowBtn24 = kRowBtn17 + 7,
    kBrowseOpen, kSearchOn, kFamBtn8, kFavBtn1, kFavBtn24 = kFavBtn1 + 23, kFavLit1, kFavLit24 = kFavLit1 + 23,
    // PHRASE engine (KARMA-style): style, scenes, latch, 8 real-time sliders
    kPhOn, kPhStyle, kPhLatch, kPhScene, kPhRate, kPhSwing, kPhLength, kPhDyn, kPhDensity, kPhRange, kPhVariation, kPhHuman, kPhRoll,
    // MPC hardware pads -> chord pads: which note each MPC pad sends (MPC default map, chromatic, or learned pad by pad)
    kPadMap, kPadNote1, kPadNote8 = kPadNote1 + 7, kPadLearnStep,
    kNumParams
};

constexpr int kNumVoices = 32;
// the MPC's own default pad notes for pads A01..A08 (A01 = C#1, A02 = C1, A03 = F#1, A04 = A#4, ...)
constexpr int kMpcPadMap[8] = {37, 36, 42, 82, 40, 38, 46, 44};
constexpr int kSub = 32;
constexpr int kMaxActive = 28;      // 4 spare voices so a stolen voice can fade out
constexpr int kSynthVoices = 16;
constexpr int kMips = 4;
#ifndef TM3_MIP_MAX
#define TM3_MIP_MAX 1.2
#endif

// ============================================================================
// Patch index (Content/index.txt)
// ============================================================================
struct PatchInfo { std::string name, file; int bank = 0, program = 0; };
struct CategoryInfo { std::string name; std::vector<PatchInfo> patches; };

std::vector<std::string> splitTabs(const std::string& s)
{
    std::vector<std::string> out; size_t a = 0;
    for (;;)
    {
        size_t t = s.find('\t', a);
        out.push_back(s.substr(a, t == std::string::npos ? std::string::npos : t - a));
        if (t == std::string::npos) break;
        a = t + 1;
    }
    return out;
}

std::vector<CategoryInfo> loadIndex()
{
    std::vector<CategoryInfo> cats; std::string text;
    if (!mpc::readTextFile(mpc::contentPath("index.txt"), text)) return cats;
    size_t pos = 0;
    while (pos < text.size())
    {
        size_t nl = text.find('\n', pos);
        std::string line = text.substr(pos, nl == std::string::npos ? std::string::npos : nl - pos);
        pos = nl == std::string::npos ? text.size() : nl + 1;
        if (!line.empty() && line.back() == '\r') line.pop_back();
        if (line.empty() || line[0] == '#') continue;
        auto f = splitTabs(line);
        if (f[0] == "CAT" && f.size() >= 2) { CategoryInfo c; c.name = f[1]; cats.push_back(c); }
        else if (f[0] == "PATCH" && f.size() >= 5 && !cats.empty())
        { PatchInfo p; p.name = f[1]; p.file = f[2]; p.bank = std::atoi(f[3].c_str()); p.program = std::atoi(f[4].c_str());
          cats.back().patches.push_back(p); }
    }
    std::vector<CategoryInfo> kept;
    for (auto& c : cats) if (!c.patches.empty()) kept.push_back(c);
    return kept;
}

// ============================================================================
// SoundFont reading
// ============================================================================
struct Zone
{
    const int16_t* data = nullptr;
    long len = 0, loopStart = 0, loopEnd = 0;
    int loopMode = 0;               // 0 none, 1 continuous, 3 until release
    float rate = 44100.0f;
    int root = 60;
    float tuneCents = 0.0f;         // coarse*100 + fine + sample correction
    float scaleTuning = 1.0f;       // 1 = 100 cents per key
    int lo = 0, hi = 127, vlo = 0, vhi = 127;
    float gain = 1.0f, pan = 0.0f;  // pan -0.5..0.5
    float delay = 0, attack = 0.001f, hold = 0, decay = 0.001f, sustain = 1.0f, release = 0.01f;   // seconds, level
    float fcHz = 20000.0f, q = 0.0f;
    int exclusive = 0;
    int tone = 0;                   // 0..3
    const int16_t* mip[kMips] = {};  // [0] = the sample, [k] = 2^k times shorter, band-limited
    long mlen[kMips] = {};
    int poolIdx = -1;
};

struct LoadedPatch
{
    int key = -1;
    std::vector<Zone> zones;
    std::vector<std::vector<int16_t>> pools;
};

inline uint16_t rd16(const uint8_t* p) { return (uint16_t)(p[0] | (p[1] << 8)); }
inline uint32_t rd32(const uint8_t* p) { return (uint32_t)p[0] | ((uint32_t)p[1] << 8) | ((uint32_t)p[2] << 16) | ((uint32_t)p[3] << 24); }

struct Gen { bool set[61] = {}; int16_t v[61] = {}; };

inline float tc2s(int tc) { return std::pow(2.0f, (float)tc / 1200.0f); }

LoadedPatch* loadSf2Patch(const std::string& path, int bank, int program, int key)
{
    FILE* fp = std::fopen(path.c_str(), "rb");
    if (!fp) return nullptr;
    uint8_t hdr[12];
    if (std::fread(hdr, 1, 12, fp) != 12 || std::memcmp(hdr, "RIFF", 4) || std::memcmp(hdr + 8, "sfbk", 4)) { std::fclose(fp); return nullptr; }

    long smplOffset = -1; uint32_t smplBytes = 0;
    std::vector<uint8_t> pdta;
    // walk top-level LISTs
    for (;;)
    {
        uint8_t ch[12];
        if (std::fread(ch, 1, 8, fp) != 8) break;
        uint32_t size = rd32(ch + 4);
        long bodyStart = std::ftell(fp);
        if (!std::memcmp(ch, "LIST", 4))
        {
            if (std::fread(ch + 8, 1, 4, fp) != 4) break;
            if (!std::memcmp(ch + 8, "sdta", 4))
            {
                long end = bodyStart + size; long p = bodyStart + 4;
                while (p + 8 <= end)
                {
                    std::fseek(fp, p, SEEK_SET); uint8_t sc[8];
                    if (std::fread(sc, 1, 8, fp) != 8) break;
                    uint32_t ssz = rd32(sc + 4);
                    if (!std::memcmp(sc, "smpl", 4)) { smplOffset = p + 8; smplBytes = ssz; }
                    p += 8 + ssz + (ssz & 1);
                }
            }
            else if (!std::memcmp(ch + 8, "pdta", 4))
            {
                pdta.resize(size - 4);
                if (std::fread(pdta.data(), 1, pdta.size(), fp) != pdta.size()) { pdta.clear(); }
            }
        }
        std::fseek(fp, bodyStart + size + (size & 1), SEEK_SET);
    }
    if (smplOffset < 0 || pdta.empty()) { std::fclose(fp); return nullptr; }

    // sub-chunks of pdta
    const uint8_t *phdr = nullptr, *pbag = nullptr, *pgen = nullptr, *inst = nullptr, *ibag = nullptr, *igen = nullptr, *shdr = nullptr;
    size_t nPhdr = 0, nPbag = 0, nPgen = 0, nInst = 0, nIbag = 0, nIgen = 0, nShdr = 0;
    for (size_t p = 0; p + 8 <= pdta.size();)
    {
        const uint8_t* c = &pdta[p]; uint32_t sz = rd32(c + 4); const uint8_t* b = c + 8;
        if (p + 8 + sz > pdta.size()) break;
        if (!std::memcmp(c, "phdr", 4)) { phdr = b; nPhdr = sz / 38; }
        else if (!std::memcmp(c, "pbag", 4)) { pbag = b; nPbag = sz / 4; }
        else if (!std::memcmp(c, "pgen", 4)) { pgen = b; nPgen = sz / 4; }
        else if (!std::memcmp(c, "inst", 4)) { inst = b; nInst = sz / 22; }
        else if (!std::memcmp(c, "ibag", 4)) { ibag = b; nIbag = sz / 4; }
        else if (!std::memcmp(c, "igen", 4)) { igen = b; nIgen = sz / 4; }
        else if (!std::memcmp(c, "shdr", 4)) { shdr = b; nShdr = sz / 46; }
        p += 8 + sz + (sz & 1);
    }
    if (!phdr || !pbag || !pgen || !inst || !ibag || !igen || !shdr || nPhdr < 2) { std::fclose(fp); return nullptr; }

    int pi = -1;
    for (size_t i = 0; i + 1 < nPhdr; ++i)
        if (rd16(phdr + i * 38 + 22) == (uint16_t)bank && rd16(phdr + i * 38 + 20) == (uint16_t)program) { pi = (int)i; break; }
    if (pi < 0) { std::fclose(fp); return nullptr; }

    auto readGens = [](const uint8_t* gens, size_t nGens, size_t from, size_t to, Gen& g) {
        for (size_t k = from; k < to && k < nGens; ++k)
        {
            uint16_t op = rd16(gens + k * 4);
            if (op < 61) { g.set[op] = true; g.v[op] = (int16_t)rd16(gens + k * 4 + 2); }
        }
    };
    auto rangeLo = [](const Gen& g, int op, int def) { return g.set[op] ? (int)(uint8_t)(g.v[op] & 0xff) : def; };
    auto rangeHi = [](const Gen& g, int op, int def) { return g.set[op] ? (int)(uint8_t)((uint16_t)g.v[op] >> 8) : def; };

    auto* lp = new LoadedPatch();
    lp->key = key;
    std::vector<int> sampleToPool((size_t)nShdr, -1);

    const size_t pb0 = rd16(phdr + pi * 38 + 24), pb1 = rd16(phdr + (pi + 1) * 38 + 24);
    Gen pGlobal; int toneIndex = 0;
    for (size_t b = pb0; b < pb1 && b + 1 < nPbag; ++b)
    {
        Gen pz; readGens(pgen, nPgen, rd16(pbag + b * 4), rd16(pbag + (b + 1) * 4), pz);
        if (!pz.set[41]) { if (b == pb0) pGlobal = pz; continue; }          // global preset zone
        Gen pg = pGlobal;                                                   // zone overrides global
        for (int o = 0; o < 61; ++o) if (pz.set[o]) { pg.set[o] = true; pg.v[o] = pz.v[o]; }
        const int instIdx = (uint16_t)pz.v[41];
        if (instIdx < 0 || (size_t)instIdx + 1 >= nInst) continue;
        const int tone = toneIndex < 3 ? toneIndex : 3;
        ++toneIndex;

        const size_t ib0 = rd16(inst + instIdx * 22 + 20), ib1 = rd16(inst + (instIdx + 1) * 22 + 20);
        Gen iGlobal;
        for (size_t ibg = ib0; ibg < ib1 && ibg + 1 < nIbag; ++ibg)
        {
            Gen iz; readGens(igen, nIgen, rd16(ibag + ibg * 4), rd16(ibag + (ibg + 1) * 4), iz);
            if (!iz.set[53]) { if (ibg == ib0) iGlobal = iz; continue; }    // global instrument zone
            Gen g = iGlobal;
            for (int o = 0; o < 61; ++o) if (iz.set[o]) { g.set[o] = true; g.v[o] = iz.v[o]; }
            const int sid = (uint16_t)g.v[53];
            if (sid < 0 || (size_t)sid + 1 >= nShdr) continue;
            const uint8_t* sh = shdr + sid * 46;
            const uint16_t stype = rd16(sh + 44);
            if (stype & 0x8000) continue;                                   // ROM sample: not available

            auto gi = [&](int op, int def) { return g.set[op] ? (int)g.v[op] : def; };     // instrument value
            auto gp = [&](int op) { return pg.set[op] ? (int)pg.v[op] : 0; };              // preset offset

            Zone z;
            z.lo = std::max(rangeLo(g, 43, 0), rangeLo(pg, 43, 0));  z.hi = std::min(rangeHi(g, 43, 127), rangeHi(pg, 43, 127));
            z.vlo = std::max(rangeLo(g, 44, 0), rangeLo(pg, 44, 0)); z.vhi = std::min(rangeHi(g, 44, 127), rangeHi(pg, 44, 127));
            if (z.lo > z.hi || z.vlo > z.vhi) continue;

            long start = (long)rd32(sh + 20), end = (long)rd32(sh + 24), ls = (long)rd32(sh + 28), le = (long)rd32(sh + 32);
            start += gi(0, 0) + gi(4, 0) * 32768L;
            end   += gi(1, 0) + gi(12, 0) * 32768L;
            ls    += gi(2, 0) + gi(45, 0) * 32768L;
            le    += gi(3, 0) + gi(50, 0) * 32768L;
            const long total = (long)(smplBytes / 2);
            if (start < 0) start = 0;
            if (end > total) end = total;
            if (end - start < 4) continue;

            // sample data (shared between zones that use the same sample + offsets)
            int poolIdx = (gi(0, 0) || gi(1, 0) || gi(4, 0) || gi(12, 0)) ? -1 : sampleToPool[(size_t)sid];
            long baseStart = start;
            if (poolIdx < 0)
            {
                std::vector<int16_t> pool((size_t)(end - start) + 4, 0);
                std::fseek(fp, smplOffset + start * 2, SEEK_SET);
                std::vector<uint8_t> raw((size_t)(end - start) * 2);
                size_t got = std::fread(raw.data(), 1, raw.size(), fp);
                for (size_t k = 0; k + 1 < got; k += 2) pool[k / 2] = (int16_t)rd16(&raw[k]);
                lp->pools.push_back(std::move(pool));
                poolIdx = (int)lp->pools.size() - 1;
                if (!(gi(0, 0) || gi(1, 0) || gi(4, 0) || gi(12, 0))) sampleToPool[(size_t)sid] = poolIdx;
            }
            z.data = nullptr;                    // pointers fixed after all pools exist
            z.len = end - baseStart;
            z.loopStart = ls - baseStart; z.loopEnd = le - baseStart;
            z.loopMode = gi(54, 0) & 3;
            if (z.loopMode == 2) z.loopMode = 0;
            if (z.loopEnd <= z.loopStart || z.loopStart < 0 || z.loopEnd > z.len) z.loopMode = 0;
            z.rate = (float)rd32(sh + 36);
            if (z.rate < 1000.0f) z.rate = 44100.0f;
            const int origPitch = sh[40];
            const int over = gi(58, -1);
            z.root = over >= 0 ? over : (origPitch <= 127 ? origPitch : 60);
            z.tuneCents = (float)((gi(51, 0) + gp(51)) * 100 + gi(52, 0) + gp(52) + (int8_t)sh[41]);
            z.scaleTuning = (float)gi(56, 100) / 100.0f;
            const float atten = (float)(gi(48, 0) + gp(48)) * 0.4f;          // centibels, E-mu scaled
            z.gain = std::pow(10.0f, -atten / 200.0f);
            z.pan = mpc::clamp((float)(gi(17, 0) + gp(17)) / 1000.0f, -0.5f, 0.5f);
            z.delay   = tc2s(gi(33, -12000) + gp(33));
            z.attack  = tc2s(gi(34, -12000) + gp(34));
            z.hold    = tc2s(gi(35, -12000) + gp(35));
            z.decay   = tc2s(gi(36, -12000) + gp(36));
            z.sustain = std::pow(10.0f, -mpc::clamp((float)(gi(37, 0) + gp(37)), 0.0f, 1440.0f) / 200.0f);
            z.release = tc2s(gi(38, -12000) + gp(38));
            if (z.delay < 0.002f) z.delay = 0.0f;
            const int fc = mpc::clamp(gi(8, 13500) + gp(8), 1500, 13500);
            z.fcHz = 8.176f * std::pow(2.0f, (float)fc / 1200.0f);
            z.q = mpc::clamp((float)(gi(9, 0) + gp(9)) / 960.0f, 0.0f, 0.9f);
            z.exclusive = gi(57, 0);
            z.tone = tone;
            // remember pool index in data pointer slot via len trick: store temporarily
            z.data = reinterpret_cast<const int16_t*>((intptr_t)(poolIdx + 1));
            lp->zones.push_back(z);
        }
    }
    std::fclose(fp);
    // band-limited half-rate copies of every pool (for clean pitch-up)
    const size_t nBase = lp->pools.size();
    std::vector<std::array<int, kMips>> mipIdx(nBase);
    {
        // 95-tap Blackman windowed sinc: passes to ~0.8 of the new Nyquist, blocks above it
        constexpr int T = 95; float h[T]; float sum = 0;
        for (int k = 0; k < T; ++k)
        {
            const float x = (float)(k - T / 2);
            const float fc = 0.21f;                           // of the old rate (stopband starts below the new Nyquist)
            const float sinc = x == 0 ? 2 * fc : std::sin(6.2831853f * fc * x) / (3.14159265f * x);
            const float w = 0.42f - 0.5f * std::cos(6.2831853f * k / (T - 1)) + 0.08f * std::cos(12.566371f * k / (T - 1));
            h[k] = sinc * w; sum += h[k];
        }
        for (float& v : h) v /= sum;
        for (size_t pi = 0; pi < nBase; ++pi)
        {
            mipIdx[pi][0] = (int)pi;
            int src = (int)pi;
            for (int m = 1; m < kMips; ++m)
            {
                const std::vector<int16_t>& a = lp->pools[(size_t)src];
                const long n = (long)a.size();
                if (n < 64) { mipIdx[pi][m] = src; continue; }
                std::vector<int16_t> b((size_t)(n / 2) + 4, 0);
                for (long o = 0; o < n / 2; ++o)
                {
                    float acc = 0; const long c = o * 2;
                    for (int k = 0; k < T; ++k) { long q = c + k - T / 2; if (q >= 0 && q < n) acc += h[k] * a[(size_t)q]; }
                    b[(size_t)o] = (int16_t)mpc::clamp((int)std::lround(acc), -32768, 32767);
                }
                lp->pools.push_back(std::move(b));
                src = (int)lp->pools.size() - 1;
                mipIdx[pi][m] = src;
            }
        }
    }
    for (Zone& z : lp->zones)
    {
        const int idx = (int)reinterpret_cast<intptr_t>(z.data) - 1;
        z.poolIdx = idx;
        z.data = lp->pools[(size_t)idx].data();
        for (int m = 0; m < kMips; ++m)
        {
            const int mi = mipIdx[(size_t)idx][m];
            z.mip[m] = lp->pools[(size_t)mi].data();
            z.mlen[m] = mi == idx && m > 0 ? 0 : (z.len >> m);
        }
    }
    return lp;
}

// ============================================================================
// Effects
// ============================================================================
struct FdnReverb    // 8 delay lines, Hadamard feedback, per-line damping, slow modulation
{
    std::vector<float> line[8]; int pos[8] = {}; float lpS[8] = {};
    std::vector<float> pre; int prePos = 0;
    float hpS = 0, sr = 44100, g = 0.8f, damp = 0.3f, ph = 0; int len[8] = {};
    void prepare(double s)
    {
        sr = (float)s;
        static const float ms[8] = {29.7f, 37.1f, 41.1f, 43.7f, 53.3f, 59.9f, 67.7f, 73.1f};
        for (int i = 0; i < 8; ++i) { len[i] = (int)(ms[i] * 0.001f * sr * 1.6f); line[i].assign((size_t)len[i] + 64, 0.0f); pos[i] = 0; }
        pre.assign((size_t)(0.12f * sr), 0.0f);
    }
    void clear() { for (auto& l : line) std::fill(l.begin(), l.end(), 0.0f); std::fill(pre.begin(), pre.end(), 0.0f); for (float& v : lpS) v = 0; hpS = 0; }
    void setSize(float size01)
    {
        const float rt = 0.6f + size01 * size01 * 5.4f;                       // 0.6 .. 6 s
        const float avg = 0.0532f * 1.6f;                                     // mean line length, s
        g = std::pow(10.0f, -3.0f * avg / rt);
        damp = 0.18f + 0.35f * (1.0f - size01);
    }
    inline void process(float in, float& outL, float& outR)
    {
        // low cut (~150 Hz) keeps the tail clean, pre-delay 22 ms
        hpS += (in - hpS) * (6.2831853f * 150.0f / sr);
        float x = in - hpS;
        const int pd = (int)(0.022f * sr);
        pre[(size_t)prePos] = x; int rp = prePos - pd; if (rp < 0) rp += (int)pre.size();
        x = pre[(size_t)rp]; if (++prePos >= (int)pre.size()) prePos = 0;
        ph += 0.7f / sr; if (ph >= 1) ph -= 1;
        float o[8];
        for (int i = 0; i < 8; ++i)
        {
            const float mod = (i < 2) ? (1.0f + std::sin(6.2831853f * (ph + i * 0.5f))) * 6.0f : 0.0f;
            const float d = (float)len[i] - mod;
            float rpf = (float)pos[i] - d; const int L = (int)line[i].size();
            while (rpf < 0) rpf += (float)L;
            const int r0 = (int)rpf; const float fr = rpf - (float)r0; const int r1 = (r0 + 1) % L;
            float v = line[i][(size_t)r0] * (1 - fr) + line[i][(size_t)r1] * fr;
            lpS[i] += (v - lpS[i]) * (1.0f - damp);                          // high damping
            o[i] = lpS[i];
        }
        // Hadamard 8x8 (fast)
        float h[8]; for (int i = 0; i < 8; ++i) h[i] = o[i];
        for (int w = 1; w < 8; w <<= 1)
            for (int i = 0; i < 8; i += 2 * w)
                for (int j = i; j < i + w; ++j) { const float a = h[j], b = h[j + w]; h[j] = a + b; h[j + w] = a - b; }
        const float norm = 0.35355339f * g;
        for (int i = 0; i < 8; ++i)
        {
            line[i][(size_t)pos[i]] = h[i] * norm + x * ((i & 1) ? 0.35f : -0.35f);
            if (++pos[i] >= (int)line[i].size()) pos[i] = 0;
        }
        outL = (o[0] - o[2] + o[4] - o[6]) * 0.6f;
        outR = (o[1] - o[3] + o[5] - o[7]) * 0.6f;
    }
};

struct SynthVoice
{
    int note = -1, playNote = -1; float vel = 1; bool held = false, releasing = false, on = false;
    float fenv = 0.0f; int fst = 0, est = 0;
    float env = 0, relRate = 0.0001f; double ph[3] = {0, 0.33, 0.67}; uint32_t order = 0;
    mpc::dsp::SVF f;
};

struct Voice
{
    enum Stage { Off, Delay, Attack, Hold, Decay, Sustain, Release };
    const Zone* z = nullptr;
    int note = -1, playNote = -1;
    float vel = 1.0f;
    double pos = 0.0;
    bool held = false, releasing = false;
    Stage st = Off;
    float env = 0.0f, t = 0.0f;
    float relRate = 0.001f;
    uint32_t order = 0;
    int mip = 0; float mipScale = 1.0f;
    float fenv = 0.0f; int fst = 0;                 // filter envelope: 0 attack 1 decay/sustain 2 release
    float nat = 1.0f, natMul = 1.0f;                // natural decay (pianos, bells, plucks...), per sample
    mpc::dsp::SVF fl, fr;
    bool active() const { return st != Off; }
};

} // namespace

// ============================================================================
// Plugin
// ============================================================================
class FX8 : public mpc::Plugin
{
public:
    FX8() : mpc::Plugin(makeInfo())
    {
        cats_ = loadIndex();
        std::vector<std::string> catNames;
        int maxP = 2;
        for (auto& c : cats_) { catNames.push_back(c.name); if ((int)c.patches.size() > maxP) maxP = (int)c.patches.size(); }
        if (catNames.empty()) catNames.push_back("No Sounds");

        addParam(mpc::floatParam("volume", "Volume", -48.0f, 6.0f, 0.0f, "dB", 1));
        int defCat = 0;
        for (size_t c = 0; c < catNames.size(); ++c) if (catNames[c] == "Pianos") defCat = (int)c;
        addParam(mpc::choiceParam("category", "Category", catNames, defCat));
        addParam(mpc::intParam("patch", "Patch", 1, maxP, 1));
        addParam(mpc::floatParam("cutoff", "Cutoff", -100.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("reso", "Resonance", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("envamt", "Env Amount", -100.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("drive", "Drive", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::logParam("attack", "Attack", 0.0f + 1.0f, 5001.0f, 1.0f, "ms", 0));
        addParam(mpc::logParam("release", "Release", 10.0f, 1000.0f, 100.0f, "%", 0));
        addParam(mpc::floatParam("chorus", "Chorus", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("reverb", "Reverb", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("fxlevel", "FX Level", 0.0f, 100.0f, 100.0f, "%", 0));
        addParam(mpc::boolParam("tone1", "Tone 1", true));
        addParam(mpc::boolParam("tone2", "Tone 2", true));
        addParam(mpc::boolParam("tone3", "Tone 3", true));
        addParam(mpc::boolParam("tone4", "Tone 4", true));
        addParam(mpc::boolParam("arp", "Arp", false));
        addParam(mpc::choiceParam("arpmode", "Arp Mode", {"Up", "Down", "Up/Down", "Random", "As Played"}, 0));
        addParam(mpc::choiceParam("arprate", "Arp Rate", {"1/4", "1/8", "1/8T", "1/16", "1/16T", "1/32"}, 3));
        addParam(mpc::intParam("arpoct", "Arp Octaves", 1, 4, 1));
        addParam(mpc::boolParam("hold", "Hold", false));
        addParam(mpc::boolParam("split", "Split", false));
        addParam(mpc::intParam("splitpt", "Split Point", 24, 96, 60));
        addParam(mpc::intParam("octave", "Octave", -3, 3, 0));
        addParam(mpc::boolParam("panic", "Panic", false));
        addParam(mpc::floatParam("morph", "Morph", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("wave", "Wave", 0.0f, 100.0f, 50.0f, "", 0));
        addParam(mpc::intParam("oscoct", "Osc Octave", -2, 1, 0));
        addParam(mpc::floatParam("detune", "Detune", 0.0f, 100.0f, 25.0f, "%", 0));
        addParam(mpc::floatParam("ftype", "Filter Type", 0.0f, 100.0f, 0.0f, "", 0));
        addParam(mpc::logParam("mrate", "Motion Rate", 0.05f, 10.0f, 0.4f, "Hz", 2));
        addParam(mpc::floatParam("mdepth", "Motion Depth", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("revsize", "Rev Size", 0.0f, 100.0f, 45.0f, "%", 0));
        addParam(mpc::boolParam("prevpatch", "Prev Patch", false));
        addParam(mpc::boolParam("nextpatch", "Next Patch", false));
        static const char* padId[8] = {"pad1", "pad2", "pad3", "pad4", "pad5", "pad6", "pad7", "pad8"};
        static const char* padNm[8] = {"Chord Pad 1", "Chord Pad 2", "Chord Pad 3", "Chord Pad 4", "Chord Pad 5", "Chord Pad 6", "Chord Pad 7", "Chord Pad 8"};
        static const char* cnId[8] = {"chordname1", "chordname2", "chordname3", "chordname4", "chordname5", "chordname6", "chordname7", "chordname8"};
        static const char* cnNm[8] = {"Chord 1", "Chord 2", "Chord 3", "Chord 4", "Chord 5", "Chord 6", "Chord 7", "Chord 8"};
        for (int i = 0; i < 8; ++i)
            addParam(mpc::boolParam(padId[i], padNm[i], false));
        addParam(mpc::choiceParam("chordkey", "Chord Key", {"C", "C#", "D", "Eb", "E", "F", "F#", "G", "Ab", "A", "Bb", "B"}, 0));
        addParam(mpc::choiceParam("chordscale", "Chord Scale", {"Major", "Minor", "Dorian", "Mixolydian", "Harmonic Minor"}, 1));
        addParam(mpc::choiceParam("chordtype", "Chord Type", {"Triad", "7th", "9th", "Sus2", "Sus4", "Spread"}, 1));
        addParam(mpc::intParam("chordoct", "Chord Octave", -2, 2, 0));
        addParam(mpc::floatParam("strum", "Strum", 0.0f, 100.0f, 0.0f, "ms", 0));
        for (int i = 0; i < 8; ++i)
            addParam(mpc::floatParam(cnId[i], cnNm[i], 0.0f, 1.0f, 0.0f, "", 2));
        addParam(mpc::intParam("padvel", "Pad Velocity", 1, 127, 100));
        addParam(mpc::choiceParam("ampmode", "Amp Env", {"Patch", "Custom"}, 0));
        addParam(mpc::logParam("ampa", "Amp Attack", 1.0f, 10000.0f, 2.0f, "ms", 0));
        addParam(mpc::logParam("ampd", "Amp Decay", 1.0f, 20000.0f, 1000.0f, "ms", 0));
        addParam(mpc::floatParam("amps", "Amp Sustain", 0.0f, 100.0f, 100.0f, "%", 0));
        addParam(mpc::logParam("ampr", "Amp Release", 1.0f, 20000.0f, 400.0f, "ms", 0));
        addParam(mpc::choiceParam("fenvmode", "Filter Env", {"Follows Amp", "Own ADSR"}, 0));
        addParam(mpc::logParam("fenva", "Filter Attack", 1.0f, 10000.0f, 2.0f, "ms", 0));
        addParam(mpc::logParam("fenvd", "Filter Decay", 1.0f, 20000.0f, 600.0f, "ms", 0));
        addParam(mpc::floatParam("fenvs", "Filter Sustain", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::logParam("fenvr", "Filter Release", 1.0f, 20000.0f, 400.0f, "ms", 0));
        addParam(mpc::floatParam("velamp", "Vel > Amp", 0.0f, 100.0f, 85.0f, "%", 0));
        addParam(mpc::floatParam("velfilt", "Vel > Filter", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("keytrack", "Key Track", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::intParam("bscroll", "Browse Scroll", 0, 9999, 0));
        static const char* rowId[8] = {"row1", "row2", "row3", "row4", "row5", "row6", "row7", "row8"};
        static const char* rowBId[8] = {"rowb1", "rowb2", "rowb3", "rowb4", "rowb5", "rowb6", "rowb7", "rowb8"};
        static const char* rowNm[8] = {"Row 1", "Row 2", "Row 3", "Row 4", "Row 5", "Row 6", "Row 7", "Row 8"};
        static const char* rowBNm[8] = {"Pick 1", "Pick 2", "Pick 3", "Pick 4", "Pick 5", "Pick 6", "Pick 7", "Pick 8"};
        for (int i = 0; i < 8; ++i) addParam(mpc::floatParam(rowId[i], rowNm[i], 0.0f, 1.0f, 0.0f, "", 2));
        for (int i = 0; i < 8; ++i) addParam(mpc::boolParam(rowBId[i], rowBNm[i], false));
        addParam(mpc::boolParam("pageup", "Page Up", false));
        addParam(mpc::boolParam("pagedown", "Page Down", false));
        addParam(mpc::intParam("cscroll", "Category Scroll", 0, 999, 0));
        static const char* crId[8] = {"crow1", "crow2", "crow3", "crow4", "crow5", "crow6", "crow7", "crow8"};
        static const char* crBId[8] = {"crowb1", "crowb2", "crowb3", "crowb4", "crowb5", "crowb6", "crowb7", "crowb8"};
        static const char* crNm[8] = {"Cat Row 1", "Cat Row 2", "Cat Row 3", "Cat Row 4", "Cat Row 5", "Cat Row 6", "Cat Row 7", "Cat Row 8"};
        static const char* crBNm[8] = {"Cat Pick 1", "Cat Pick 2", "Cat Pick 3", "Cat Pick 4", "Cat Pick 5", "Cat Pick 6", "Cat Pick 7", "Cat Pick 8"};
        for (int i = 0; i < 8; ++i) addParam(mpc::floatParam(crId[i], crNm[i], 0.0f, 1.0f, 0.0f, "", 2));
        for (int i = 0; i < 8; ++i) addParam(mpc::boolParam(crBId[i], crBNm[i], false));
        addParam(mpc::boolParam("catup", "Cat Up", false));
        addParam(mpc::boolParam("catdown", "Cat Down", false));
        static const char* keyId[26] = {"ka","kb","kc","kd","ke","kf","kg","kh","ki","kj","kk","kl","km","kn","ko","kp","kq","kr","ks","kt","ku","kv","kw","kx","ky","kz"};
        static const char* keyNm[26] = {"Key A","Key B","Key C","Key D","Key E","Key F","Key G","Key H","Key I","Key J","Key K","Key L","Key M",
                                        "Key N","Key O","Key P","Key Q","Key R","Key S","Key T","Key U","Key V","Key W","Key X","Key Y","Key Z"};
        for (int i = 0; i < 26; ++i) addParam(mpc::boolParam(keyId[i], keyNm[i], false));
        addParam(mpc::boolParam("kspace", "Key Space", false));
        addParam(mpc::boolParam("kback", "Key Back", false));
        addParam(mpc::boolParam("kclear", "Key Clear", false));
        addParam(mpc::floatParam("searchdisp", "Search", 0.0f, 1.0f, 0.0f, "", 2));
        // ---- v3: reverb spaces, step groove, macros, delay, EQ
        {
            for (const std::string& f : tm3::readLines(mpc::contentPath("IR/index.txt")))
            {
                tm3::ImpulseResponse ir;
                if (tm3::loadImpulse(f, ir)) { irNames_.push_back(f.size() > 4 ? f.substr(0, f.size() - 4) : f); irs_.push_back(std::move(ir)); }
            }
            std::vector<std::string> spaces{ "Classic" };
            for (const std::string& n : irNames_) spaces.push_back(n);
            addParam(mpc::choiceParam("revspace", "Rev Space", spaces, 0));
        }
        addParam(mpc::choiceParam("stepmode", "Step Groove", {"Off", "On"}, 0));
        {
            const float defSteps[16] = { 100, 45, 70, 45, 90, 45, 70, 45, 100, 45, 70, 45, 90, 45, 70, 60 };
            for (int i = 0; i < 16; ++i)
            {
                char id[16], nm[16];
                std::snprintf(id, sizeof id, "step%d", i + 1); std::snprintf(nm, sizeof nm, "Step %d", i + 1);
                addParam(mpc::floatParam(id, nm, 0.0f, 100.0f, defSteps[i], "", 0));
            }
        }
        addParam(mpc::floatParam("arpgate", "Arp Gate", 5.0f, 100.0f, 60.0f, "%", 0));
        addParam(mpc::floatParam("arpswing", "Arp Swing", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("arpaccent", "Arp Accent", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("macro1", "Macro Tone", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(mpc::floatParam("macro2", "Macro Morph", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(mpc::floatParam("macro3", "Macro Motion", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(mpc::floatParam("macro4", "Macro Space", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(mpc::choiceParam("dlytime", "Delay Time", {"1/16", "1/8T", "3/16", "1/8", "1/4T", "3/8", "1/4"}, 3));
        addParam(mpc::floatParam("dlyfb", "Delay Feedback", 0.0f, 90.0f, 35.0f, "%", 0));
        addParam(mpc::floatParam("dlymix", "Delay Mix", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("eqlow", "EQ Low", -12.0f, 12.0f, 0.0f, "dB", 1));
        addParam(mpc::floatParam("eqmid", "EQ Mid", -12.0f, 12.0f, 0.0f, "dB", 1));
        addParam(mpc::floatParam("eqhigh", "EQ High", -12.0f, 12.0f, 0.0f, "dB", 1));
        addParam(mpc::logParam("eqmidf", "EQ Mid Freq", 200.0f, 5000.0f, 1000.0f, "Hz", 0));
        addParam(mpc::choiceParam("drvtype", "Drive Type", {"Off", "Tape", "Tube", "Fuzz", "Lo-Fi"}, 0));
        addParam(mpc::floatParam("drvamt", "Drive Amount", 0.0f, 100.0f, 35.0f, "%", 0));
        addParam(mpc::floatParam("drvtone", "Drive Tone", 0.0f, 100.0f, 60.0f, "%", 0));
        addParam(mpc::floatParam("drvmix", "Drive Mix", 0.0f, 100.0f, 100.0f, "%", 0));
        addParam(mpc::choiceParam("modtype", "Mod FX", {"Off", "Chorus", "Ensemble", "Phaser", "Flanger", "Rotary"}, 0));
        addParam(mpc::logParam("modrate", "Mod Rate", 0.05f, 10.0f, 0.6f, "Hz", 2));
        addParam(mpc::floatParam("moddepth", "Mod Depth", 0.0f, 100.0f, 50.0f, "%", 0));
        addParam(mpc::floatParam("modfb", "Mod Feedback", 0.0f, 95.0f, 30.0f, "%", 0));
        addParam(mpc::floatParam("modmix", "Mod Mix", 0.0f, 100.0f, 50.0f, "%", 0));
        addParam(mpc::choiceParam("dlymode", "Delay Mode", {"Stereo", "Ping-Pong", "Tape", "Dub"}, 1));
        addParam(mpc::floatParam("dlytone", "Delay Tone", 0.0f, 100.0f, 50.0f, "", 0));
        addParam(mpc::floatParam("dlywob", "Delay Wobble", 0.0f, 100.0f, 0.0f, "%", 0));
        // browser: family filter, the category being browsed, and the lit rows
        addParam(mpc::intParam("family", "Family", 0, 7, 0));
        addParam(mpc::intParam("browsecat", "Browse Category", 0, std::max(1, (int)catNames.size() - 1), defCat));
        addParam(mpc::intParam("presetsel", "Sound Row", 0, 24, 24));
        addParam(mpc::intParam("catsel", "Category Row", 0, 8, 8));
        for (int i = 0; i < 7; ++i) addParam(mpc::boolParam((std::string("fambtn") + std::to_string(i + 1)).c_str(), (std::string("Family ") + std::to_string(i + 1)).c_str(), false));
        for (int i = 8; i < 16; ++i) addParam(mpc::floatParam((std::string("row") + std::to_string(i + 1)).c_str(), (std::string("Row ") + std::to_string(i + 1)).c_str(), 0.0f, 1.0f, 0.0f, "", 2));
        for (int i = 8; i < 16; ++i) addParam(mpc::boolParam((std::string("rowb") + std::to_string(i + 1)).c_str(), (std::string("Row Button ") + std::to_string(i + 1)).c_str(), false));
        addParam(mpc::floatParam("hdrinfo", "Sound Info", 0.0f, 1.0f, 0.0f, "", 2));
        addParam(mpc::floatParam("status", "Status", 0.0f, 1.0f, 0.0f, "", 2));
        addParam(mpc::floatParam("catpage", "Category Page", 0.0f, 1.0f, 0.0f, "", 2));
        addParam(mpc::floatParam("presetpage", "Sound Page", 0.0f, 1.0f, 0.0f, "", 2));
        addParam(mpc::boolParam("fxon", "FX On", true));
        addParam(mpc::floatParam("meterl", "Meter L", 0.0f, 1.0f, 0.0f, "", 2));
        addParam(mpc::floatParam("meterr", "Meter R", 0.0f, 1.0f, 0.0f, "", 2));
        // the MPC's own pads play the chord pads: pad 1 note .. +7 -> chord pads 1-8
        addParam(mpc::boolParam("padtrig", "Pads Play Chords", true));
        addParam(mpc::intParam("padbase", "Pad 1 Note", 0, 120, 36));
        addParam(mpc::boolParam("padlearn", "Pad Learn", false));
        for (int i = 16; i < 24; ++i) addParam(mpc::floatParam((std::string("row") + std::to_string(i + 1)).c_str(), (std::string("Row ") + std::to_string(i + 1)).c_str(), 0.0f, 1.0f, 0.0f, "", 2));
        for (int i = 16; i < 24; ++i) addParam(mpc::boolParam((std::string("rowb") + std::to_string(i + 1)).c_str(), (std::string("Row Button ") + std::to_string(i + 1)).c_str(), false));
        // pop-up browser (opens over any page), search inside it, favorites
        addParam(mpc::boolParam("browseopen", "Browser Open", false));
        addParam(mpc::boolParam("searchon", "Search On", false));
        addParam(mpc::boolParam("fambtn8", "Family 8", false));
        for (int i = 0; i < 24; ++i) addParam(mpc::boolParam((std::string("favb") + std::to_string(i + 1)).c_str(), (std::string("Fav Button ") + std::to_string(i + 1)).c_str(), false));
        for (int i = 0; i < 24; ++i) addParam(mpc::boolParam((std::string("favl") + std::to_string(i + 1)).c_str(), (std::string("Fav Lit ") + std::to_string(i + 1)).c_str(), false));
        loadFavorites();
        addParam(mpc::boolParam("phon", "Phrase On", false));
        addParam(mpc::choiceParam("phstyle", "Phrase Style", {"Groove Chords", "Stabs", "Bass Line", "Glide Run", "Strum Up", "Strum Down-Up", "Rhythm Arp",
                                                              "Trance Gate", "Funk Comp", "Bounce Octaves", "Ballad Pick", "Trap Rolls"}, 0));
        addParam(mpc::boolParam("phlatch", "Phrase Latch", false));
        addParam(mpc::intParam("phscene", "Phrase Scene", 0, 7, 0));
        addParam(mpc::choiceParam("phrate", "Phrase Rate", {"1/8", "1/8T", "1/16", "1/16T", "1/32"}, 2));
        addParam(mpc::floatParam("phswing", "Phrase Swing", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("phlen", "Phrase Length", 10.0f, 200.0f, 80.0f, "%", 0));
        addParam(mpc::floatParam("phdyn", "Phrase Dynamics", 0.0f, 100.0f, 60.0f, "%", 0));
        addParam(mpc::floatParam("phdens", "Phrase Density", 0.0f, 100.0f, 50.0f, "%", 0));
        addParam(mpc::intParam("phrange", "Phrase Range", 1, 4, 1, "oct"));
        addParam(mpc::floatParam("phvar", "Phrase Variation", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::floatParam("phhum", "Phrase Humanize", 0.0f, 100.0f, 10.0f, "%", 0));
        addParam(mpc::floatParam("phroll", "Phrase Rolls", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(mpc::choiceParam("padmap", "Pad Map", {"MPC Default", "Chromatic", "Learned"}, 0));
        {
            static const char* pnId[8] = {"padnote1", "padnote2", "padnote3", "padnote4", "padnote5", "padnote6", "padnote7", "padnote8"};
            static const char* pnNm[8] = {"Pad Note 1", "Pad Note 2", "Pad Note 3", "Pad Note 4", "Pad Note 5", "Pad Note 6", "Pad Note 7", "Pad Note 8"};
            for (int i = 0; i < 8; ++i) addParam(mpc::intParam(pnId[i], pnNm[i], 0, 127, kMpcPadMap[i]));
        }
        addParam(mpc::intParam("padlstep", "Pad Learn Step", 0, 8, 0));
        buildFamilies();

        int count = 0;
        for (size_t ci = 0; ci < cats_.size(); ++ci)                  // the program list starts with the default category
            for (size_t p = 0, c = (ci + (size_t)getInt(kCategory)) % cats_.size(); p < cats_[c].patches.size() && count < 2048; ++p, ++count)
            {
                std::vector<float> v;
                for (int i = 0; i < kNumParams; ++i) v.push_back(param(i).def);
                v[kCategory] = (float)c; v[kPatch] = (float)(p + 1);
                if (p == 0) { if (progStart_.size() < cats_.size()) progStart_.resize(cats_.size(), -1); progStart_[c] = count; }
                addProgram(cats_[c].patches[p].name.c_str(), v);
            }
    }

    ~FX8() override
    {
        stopLoader();
        delete pending_.exchange(nullptr);
        delete retired_.exchange(nullptr);
        delete live_;
    }

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo i;
        i.name = FX8_NAME; i.vendor = FX8_VENDOR;
        i.uniqueId = MPC_FOURCC(FX8_UID_A, FX8_UID_B, FX8_UID_C, FX8_UID_D);
        i.version = 1000; i.isInstrument = true; i.numInputs = 0; i.numOutputs = 2;
        return i;
    }

    // a small marker in the saved state, so loading can tell the chord-name displays to stay put
    void saveExtraState(std::vector<uint8_t>& out) override { out = {'T', 'M', '3', 1}; }
    void loadExtraState(const uint8_t*, size_t) override { stateLoaded_.store(true); stateBtns_.store(true); syncPrograms(); lastSyncKey_ = -1; }
    // ---- MPC preset list <-> TM3 browser
    // A preset from the MPC's PRESET list only picks the sound: every program carries the plugin's
    // current settings for everything else, so FX, pads, arp and browser stay as they are.
    // And whatever picks the sound (browser, PREV/NEXT, knob) moves the MPC's preset to match.
    std::vector<int> progStart_;
    std::atomic<bool> progDirty_{false};
    int lastSyncKey_ = -1;
    static bool soundParam(int i) { return i == kCategory || i == kPatch; }
    static bool noisyParam(int i) { return i == kMeterL || i == kMeterR || i == kStatus || i == kHdrInfo || i == kCatPage || i == kPresetPage ||
                                           (i >= kRow1 && i <= kRow8) || (i >= kRow9 && i <= kRow16) || (i >= kRow17 && i <= kRow24) || i == kBrowseOpen || i == kSearchOn || (i >= kFavLit1 && i <= kFavLit24) || (i >= kCatRow1 && i <= kCatRow8) || i == kSearchDisp || i == kPadLearnStep; }
    void syncPrograms()
    {
        progDirty_.store(false);
        std::vector<float> cur((size_t)kNumParams);
        for (int k = 0; k < kNumParams; ++k) cur[(size_t)k] = get(k);
        for (auto& pr : programs_)
            for (int k = 0; k < kNumParams && k < (int)pr.plainValues.size(); ++k)
                if (!soundParam(k)) pr.plainValues[(size_t)k] = cur[(size_t)k];
    }
    int programFor(int cat, int patch) const
    {
        if (cat < 0 || cat >= (int)progStart_.size() || progStart_[(size_t)cat] < 0) return -1;
        const int n = (int)cats_[(size_t)cat].patches.size();
        if (patch < 1 || patch > n) return -1;
        return progStart_[(size_t)cat] + patch - 1;
    }
    static bool momentary(int i)
    {
        return i == kPanic || i == kPrevPatch || i == kNextPatch || (i >= kPad1 && i <= kPad8) ||
               (i >= kRowBtn1 && i <= kRowBtn8) || i == kPageUp || i == kPageDown ||
               (i >= kCatBtn1 && i <= kCatBtn8) || i == kCatUp || i == kCatDown || (i >= kKeyA && i <= kKeyClear) ||
               (i >= kFamBtn1 && i <= kFamBtn7) || (i >= kRowBtn9 && i <= kRowBtn16) || (i >= kRowBtn17 && i <= kRowBtn24) || i == kFamBtn8 || (i >= kFavBtn1 && i <= kFavBtn24);
    }
    // The MPC can deliver a screen tap's press and its release together, between two process calls,
    // so process() would only ever see 0. Remember every press here, where the host writes it.
    void parameterChanged(int index, float plain) override
    {
        if (index >= 0 && index < kNumParams && plain >= 0.5f && momentary(index) && !stateBtns_.load() && !selfWrite_)
            hit_[index].store(true);
        if (index == kCategory && !stateBtns_.load()) catHit_.store(true);
        if (!soundParam(index) && !noisyParam(index)) progDirty_.store(true);
        if (index == kPatch) patchHit_.store(true);
        if (index == kPhScene && !selfWrite_ && !stateBtns_.load()) phSceneHit_.store(true);
    }
    std::atomic<bool> catHit_{false}, patchHit_{false}, phSceneHit_{false};
    std::atomic<bool> hit_[kNumParams] = {};
    bool takeHit(int i) { return hit_[i].exchange(false); }

    bool formatValue(int index, float plain, std::string& out) override
    {
        if (index == kPatch)
        {
            const PatchInfo* p = patchFor(getInt(kCategory), (int)std::lround(plain));
            if (!p) { out = "-"; return true; }
            // names that already carry a slot number ("H120 Skydiver") are shown as they are
            const std::string& n = p->name;
            if (n.size() > 2 && std::isalpha((unsigned char)n[0]) && std::isdigit((unsigned char)n[1])) { out = n; return true; }
            char num[16]; std::snprintf(num, sizeof num, "%03d ", (int)std::lround(plain));
            out = std::string(num) + n; return true;
        }
        if (index == kSplitPoint)
        {
            static const char* n[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
            const int k = (int)std::lround(plain);
            out = std::string(n[k % 12]) + std::to_string(k / 12 - 2); return true;   // MIDI 60 = C3
        }
        if (index == kCutoff || index == kEnvAmt)
        {
            const int v = (int)std::lround(plain);
            out = (v > 0 ? "+" : "") + std::to_string(v) + " %"; return true;
        }
        if (index >= kChordName1 && index <= kChordName8) { out = chordName(index - kChordName1); return true; }
        if (index >= kRow1 && index <= kRow8) { out = rowText(index - kRow1); return true; }
        if (index >= kRow9 && index <= kRow16) { out = rowText(8 + index - kRow9); return true; }
        if (index >= kRow17 && index <= kRow24) { out = rowText(16 + index - kRow17); return true; }
        if ((index >= kRowBtn17 && index <= kRowBtn24)) { out = ""; return true; }
        if (index == kHdrInfo) { out = hdrInfo(); return true; }
        if (index == kPadBase) { static const char* nn[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
                                 const int v = (int)std::lround(plain); out = std::string("pad 1 = ") + nn[v % 12] + std::to_string(v / 12 - 2); return true; }
        if (index == kPadLearnStep) { out = getBool(kPadLearn) ? "hit MPC pad " + std::to_string((int)std::lround(plain) + 1) : ""; return true; }
        if (index >= kPadNote1 && index <= kPadNote8) { static const char* nn[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
                                 const int v = (int)std::lround(plain); out = nn[v % 12] + std::to_string(v / 12 - 2) + "  (" + std::to_string(v) + ")"; return true; }
        if (index == kStatus) { out = plain >= 0.5f ? "LOADING" : "READY"; return true; }
        if (index == kCatPage) { out = pageText(catTop(), 8, (int)famList().size()); return true; }
        if (index == kPresetPage) { const int n = countList(), t = listTop(); out = n == 0 ? std::string("0 sounds") : std::to_string(t + 1) + "-" + std::to_string(std::min(n, t + kPage)) + " of " + std::to_string(n); return true; }
        if ((index >= kFavBtn1 && index <= kFavBtn24) || (index >= kFavLit1 && index <= kFavLit24) || index == kFamBtn8) { out = ""; return true; }
        if (index == kFamily) { out = famName((int)std::lround(plain)); return true; }
        if (index == kBrowseCat) { const int c = (int)std::lround(plain); out = (c >= 0 && c < (int)cats_.size()) ? cats_[(size_t)c].name : std::string("-"); return true; }
        if (index == kMeterL || index == kMeterR || (index >= kFamBtn1 && index <= kFamBtn7) || (index >= kRowBtn9 && index <= kRowBtn16) || index == kPresetSel || index == kCatSel) { out = ""; return true; }
        if (index >= kCatRow1 && index <= kCatRow8) { out = catRowText(index - kCatRow1); return true; }
        if (index == kSearchDisp)
        {
            const int n = searchLen_.load();
            if (n == 0) { out = "type to search"; return true; }
            out = std::string(search_, (size_t)n) + "_  (" + std::to_string(countList()) + ")"; return true;
        }
        if ((index >= kRowBtn1 && index <= kRowBtn8) || (index >= kCatBtn1 && index <= kCatBtn8) ||
            (index >= kKeyA && index <= kKeyClear) || index == kPageUp || index == kPageDown || index == kCatUp || index == kCatDown)
        { out = ""; return true; }
        if (index == kAmpA || index == kAmpD || index == kAmpR || index == kFenvA || index == kFenvD || index == kFenvR)
        {
            out = plain < 1000 ? std::to_string((int)std::lround(plain)) + " ms" : std::to_string(plain / 1000.0f).substr(0, plain < 10000 ? 4 : 5) + " s";
            return true;
        }
        if (index >= kPad1 && index <= kPad8) { out = chordName(index - kPad1); return true; }
        if (index >= kMacro1 && index <= kMacro4) { const int v = (int)std::lround(plain); out = v == 0 ? "0" : (v > 0 ? "+" : "") + std::to_string(v); return true; }
        if (index >= kStep1 && index <= kStep16) { out = std::to_string((int)std::lround(plain)); return true; }
        if (index == kStrum) { const int v = (int)std::lround(plain); out = v == 0 ? "Off" : std::to_string(v) + " ms"; return true; }
        if (index == kChordOct) { const int v = (int)std::lround(plain); out = v == 0 ? "0" : (v > 0 ? "+" : "") + std::to_string(v); return true; }
        if (index == kWave)
        {
            static const char* w[5] = {"Sine", "Triangle", "Saw", "Square", "Pulse"};
            const float x = plain * 0.04f; const int a = mpc::clamp((int)x, 0, 4); const float t = x - (float)a;
            if (a >= 4 || t < 0.12f) out = w[a]; else if (t > 0.88f) out = w[a + 1]; else out = std::string(w[a]) + " > " + w[a + 1];
            return true;
        }
        if (index == kFiltType)
        {
            out = plain < 8 ? "Low Pass" : plain < 42 ? "LP > BP" : plain < 58 ? "Band Pass" : plain < 92 ? "BP > HP" : "High Pass"; return true;
        }
        if (index == kMorph)
        {
            const int v = (int)std::lround(plain);
            out = v == 0 ? "Sample" : v == 100 ? "Synth" : std::to_string(v) + " %"; return true;
        }
        if (index == kOscOct) { static const char* o[4] = {"32'", "16'", "8'", "4'"}; out = o[mpc::clamp((int)std::lround(plain) + 2, 0, 3)]; return true; }
        if (index == kAttack)
        {
            const float ms = plain - 1.0f;
            out = ms < 0.5f ? std::string("Patch") : (ms < 1000 ? std::to_string((int)ms) + " ms" : std::to_string(ms / 1000.0f).substr(0, 4) + " s");
            return true;
        }
        return false;
    }

    void prepare(double sr, int) override
    {
        sr_ = (float)sr; limRel_ = std::exp(-1.0f / (0.15f * sr_)); limEnv_ = 0; limGain_ = 1.0f;
        for (Voice& v : voices_) { v.fl.setSampleRate(sr_); v.fr.setSampleRate(sr_); }
        reverb_.prepare(sr);
        for (SynthVoice& v : synth_) v.f.setSampleRate(sr_);
        chorusL_.prepare((int)(sr * 0.05)); chorusR_.prepare((int)(sr * 0.05));
        revIn_.assign(4096, 0.0f); wetL_.assign(4096, 0.0f); wetR_.assign(4096, 0.0f);
        dlyL_.assign((size_t)(sr * 4.2) + 4, 0.0f); dlyR_.assign(dlyL_.size(), 0.0f); dlyPos_ = 0;
        modL_.prepare((int)(sr * 0.04)); modR_.prepare((int)(sr * 0.04)); fxClear();
        conv_.prepare(); convOn_ = false;
        for (int b = 0; b < 3; ++b) { eqL_[b].reset(); eqR_[b].reset(); }
        const int want = requestedKey();
        if (loadedKey_.load() != want) { LoadedPatch* lp = loadFor(want); if (lp) delete pending_.exchange(lp); loadedKey_.store(want); }
        startLoader();
    }

    void reset() override
    {
        allOff(true);
        reverb_.clear(); chorusL_.reset(); chorusR_.reset(); conv_.clear();
        std::fill(dlyL_.begin(), dlyL_.end(), 0.0f); std::fill(dlyR_.begin(), dlyR_.end(), 0.0f);
        modL_.reset(); modR_.reset(); fxClear();
        for (SynthVoice& v : synth_) { v.on = false; v.env = 0; v.f.reset(); }
        bend_ = 0; mod_ = 0; pedal_ = false; heldCount_ = 0; arpCount_ = 0; latchFresh_ = true;
    }

    void process(mpc::ProcessContext& ctx) override
    {
        takePending();
        float* L = ctx.outputs[0];
        float* R = ctx.numOutputs > 1 ? ctx.outputs[1] : ctx.outputs[0];
        for (int i = 0; i < ctx.numFrames; ++i) { L[i] = 0; R[i] = 0; }

        readParams();
        const bool panic = getBool(kPanic);
        if (takeHit(kPanic) || (panic && !lastPanic_)) { allOff(true); heldCount_ = 0; arpCount_ = 0; }
        { const bool lrn = getBool(kPadLearn); if (lrn != lastLearn_ && getInt(kPadLearnStep) != 0) writeParam(kPadLearnStep, 0.0f); lastLearn_ = lrn; }
        lastPanic_ = panic;
        {
            // PREV / NEXT patch buttons (wrap around inside the category)
            const bool pv = getBool(kPrevPatch), nx = getBool(kNextPatch);
            if (stateBtns_.exchange(false)) { lastPrev_ = pv; lastNext_ = nx; for (auto& h : hit_) h.store(false); catHit_.store(false); phSceneHit_.store(false); stateJust_ = true; }   // a loaded state is not a button press
            const bool goPrev = takeHit(kPrevPatch) || (pv && !lastPrev_);
            const bool goNext = takeHit(kNextPatch) || (nx && !lastNext_);
            if (goPrev || goNext)
            {
                const int c = cats_.empty() ? 0 : mpc::clamp(getInt(kCategory), 0, (int)cats_.size() - 1);
                const int n = cats_.empty() ? 1 : (int)cats_[(size_t)c].patches.size();
                int cur = getInt(kPatch) + (goNext ? 1 : -1);
                if (cur < 1) cur = n;
                if (cur > n) cur = 1;
                setNormalised(kPatch, param(kPatch).toNormalised((float)cur));
                patchNotify_.store(true);          // the loader thread tells the host (not from audio)
            }
            lastPrev_ = pv; lastNext_ = nx;
        }
        chordPads(ctx.numFrames);
        browser();
        const bool hold = holdOn();
        if (!hold && lastHold_) { releaseLatched(); }
        lastHold_ = hold;
        const bool phrase = getBool(kPhOn);
        const bool arp = getBool(kArp) && !phrase;          // the phrase engine takes over from the arp
        if (arp != lastArp_) { lastArp_ = arp; allOff(false); arpStep_ = 0; arpPhase_ = 1.0; }
        if (phrase != lastPhrase_) { lastPhrase_ = phrase; phraseAllOff(); allOff(false); phStep_ = 0; phPhase_ = 1.0; phBar_ = 0; }
        if (phSceneHit_.exchange(false)) applyScene(getInt(kPhScene));
        bpm_ = (ctx.transport.valid && ctx.transport.tempoValid && ctx.transport.bpm > 20) ? (float)ctx.transport.bpm : 120.0f;

        int ev = 0, f = 0;
        while (f < ctx.numFrames)
        {
            while (ev < ctx.numMidiEvents && ctx.midi[ev].sampleOffset <= f) handleMidi(ctx.midi[ev++]);
            int end = std::min(ctx.numFrames, f + kSub);
            if (ev < ctx.numMidiEvents && ctx.midi[ev].sampleOffset > f && ctx.midi[ev].sampleOffset < end) end = ctx.midi[ev].sampleOffset;
            if (arp) runArp(end - f);
            if (phrase) runPhrase(end - f);
            render(L, R, f, end - f);
            f = end;
        }
        while (ev < ctx.numMidiEvents) handleMidi(ctx.midi[ev++]);

        // effects + master
        effects(L, R, ctx.numFrames);
    }

    // chorus -> tempo delay -> reverb (classic FDN or one of the 60 M3 spaces) -> EQ -> volume
    void effects(float* L, float* R, int n)
    {
        if (n > (int)revIn_.size()) return;
        const float g = std::pow(10.0f, get(kVolume) / 20.0f);
        if (!getBool(kFxOn)) { outGain(L, R, n, g); return; }
        const float fxl = get(kFxLevel) * 0.01f, mSpace = get(kMacro1 + 3) * 0.01f;
        const float cho = mpc::clamp(get(kChorus) * 0.01f + mSpace * 0.25f, 0.0f, 1.0f) * fxl;
        const float rev = mpc::clamp(get(kReverb) * 0.01f + mSpace * 0.35f, 0.0f, 1.0f) * fxl;
        const float size = mpc::clamp(get(kRevSize) * 0.01f + mSpace * 0.3f, 0.0f, 1.0f);
        const int space = getInt(kRevSpace);
        const float dMix = get(kDlyMix) * 0.01f * fxl, dFb = get(kDlyFb) * 0.01f;
        static const float dBeats[7] = { 0.25f, 1.0f / 3.0f, 0.375f, 0.5f, 2.0f / 3.0f, 0.75f, 1.0f };
        const int dn = (int)dlyL_.size();
        const int dsamp = mpc::clamp((int)(60.0f / bpm_ * dBeats[mpc::clamp(getInt(kDlyTime), 0, 6)] * sr_), 1, dn - 2);
        reverb_.setSize(size);
        if (rev > 0.001f) revTail_ = (int)(sr_ * 6.0f);
        driveFx(L, R, n);
        modFx(L, R, n);
        // delay settings
        const int dMode = mpc::clamp(getInt(kDlyMode), 0, 3);
        const float dTone = get(kDlyTone) * 0.01f, dWob = get(kDlyWobble) * 0.01f + (dMode == 2 ? 0.3f : 0.0f);
        const float dLpHz = dTone < 0.5f ? 1200.0f * std::pow(2.0f, dTone * 8.0f) : 19000.0f;
        const float dHpHz = (dMode == 3 ? 220.0f : 20.0f) + (dTone > 0.5f ? 20.0f * std::pow(2.0f, (dTone - 0.5f) * 10.0f) : 0.0f);
        const float dLpA = 1.0f - std::exp(-6.2831853f * std::min(dLpHz, sr_ * 0.45f) / sr_);
        const float dHpA = 1.0f - std::exp(-6.2831853f * dHpHz / sr_);
        const float dFbK = dMode == 3 ? dFb * 1.18f : dFb;
        const bool dSat = dMode >= 2;
        for (int i = 0; i < n; ++i)
        {
            float l = L[i], r = R[i];
            if (cho > 0.001f)
            {
                chorusPh_ += 0.8f / sr_; if (chorusPh_ >= 1.0f) chorusPh_ -= 1.0f;
                const float m = std::sin(6.2831853f * chorusPh_);
                const float dl = sr_ * (0.012f + 0.004f * m), dr = sr_ * (0.012f - 0.004f * m);
                chorusL_.write(l); chorusR_.write(r);
                const float wl = chorusL_.readLinear(dl), wr = chorusR_.readLinear(dr);
                l += wr * cho * 0.7f; r += wl * cho * 0.7f;
            }
            if ((dMix > 0.001f || dlyTail_ > 0) && dn > 8)
            {
                float ds = (float)dsamp;
                if (dWob > 0.001f)
                {
                    wowPh_ += 0.55f / sr_; if (wowPh_ >= 1.0f) wowPh_ -= 1.0f;
                    flutPh_ += 6.3f / sr_; if (flutPh_ >= 1.0f) flutPh_ -= 1.0f;
                    ds *= 1.0f + dWob * (0.006f * std::sin(6.2831853f * wowPh_) + 0.0012f * std::sin(6.2831853f * flutPh_));
                }
                ds = mpc::clamp(ds, 2.0f, (float)(dn - 3));
                const float yl = dlyRead(dlyL_, ds), yr = dlyRead(dlyR_, dMode == 0 ? ds * 1.012f : ds);
                // feedback path: tone filters (and tape / dub saturation)
                dLpL_ += (yl - dLpL_) * dLpA; dLpR_ += (yr - dLpR_) * dLpA;
                dHpL_ += (dLpL_ - dHpL_) * dHpA; dHpR_ += (dLpR_ - dHpR_) * dHpA;
                float fl = (dLpL_ - dHpL_) * dFbK, fr = (dLpR_ - dHpR_) * dFbK;
                if (dSat) { fl = std::tanh(fl * 1.2f) * 0.84f; fr = std::tanh(fr * 1.2f) * 0.84f; }
                const float inL = dMix > 0.001f ? l : 0.0f, inR = dMix > 0.001f ? r : 0.0f;
                if (dMode == 0 || dMode == 2) { dlyL_[(size_t)dlyPos_] = inL + fl; dlyR_[(size_t)dlyPos_] = inR + fr; }
                else { dlyL_[(size_t)dlyPos_] = 0.5f * (inL + inR) + fr; dlyR_[(size_t)dlyPos_] = fl; }
                const float wm = dMix > 0.001f ? dMix : lastDMix_;
                l += yl * wm; r += yr * wm;
                if (++dlyPos_ >= dn) dlyPos_ = 0;
            }
            L[i] = l; R[i] = r;
            revIn_[(size_t)i] = (l + r) * 0.5f;
        }
        if (space > 0 && !irs_.empty())
        {
            if (rev > 0.001f || revTail_ > 0)
            {
                if (!convOn_) { conv_.clear(); convOn_ = true; }
                conv_.request(&irs_[(size_t)mpc::clamp(space - 1, 0, (int)irs_.size() - 1)], 0.1f + 0.9f * size);
                for (int i = 0; i < n; ++i) { if (rev <= 0.001f) revIn_[(size_t)i] = 0.0f; wetL_[(size_t)i] = wetR_[(size_t)i] = 0.0f; }
                conv_.process(revIn_.data(), wetL_.data(), wetR_.data(), n);
                const float amt = rev > 0.001f ? rev : lastRev_;
                for (int i = 0; i < n; ++i) { L[i] += wetL_[(size_t)i] * amt * 1.4f; R[i] += wetR_[(size_t)i] * amt * 1.4f; }
                revTail_ -= n;
            }
            else convOn_ = false;
        }
        else
        {
            convOn_ = false;
            for (int i = 0; i < n; ++i)
            {
                if (rev > 0.001f) { float rl, rr; reverb_.process(revIn_[(size_t)i], rl, rr); L[i] += rl * rev; R[i] += rr * rev; }
                else if (revTail_ > 0) { float rl, rr; reverb_.process(0.0f, rl, rr); --revTail_; }
            }
        }
        if (rev > 0.001f) lastRev_ = rev;
        if (dMix > 0.001f) { lastDMix_ = dMix; dlyTail_ = (int)(sr_ * 12.0f); } else if (dlyTail_ > 0) dlyTail_ -= n;
        // EQ (only bands that are not flat); TONE macro tilts the top
        const float lo = get(kEqLow), mid = get(kEqMid), hi = get(kEqHigh) + get(kMacro1) * 0.04f, mf = get(kEqMidF);
        if (lo != eqSet_[0] || mid != eqSet_[1] || hi != eqSet_[2] || mf != eqSet_[3])
        {
            eqSet_[0] = lo; eqSet_[1] = mid; eqSet_[2] = hi; eqSet_[3] = mf;
            using mpc::dsp::BiquadCoeffs;
            const BiquadCoeffs c0 = BiquadCoeffs::lowShelf(sr_, 160.0f, 0.7f, lo), c1 = BiquadCoeffs::peak(sr_, mf, 0.8f, mid), c2 = BiquadCoeffs::highShelf(sr_, 6000.0f, 0.7f, hi);
            eqL_[0].setCoeffs(c0); eqR_[0].setCoeffs(c0); eqL_[1].setCoeffs(c1); eqR_[1].setCoeffs(c1); eqL_[2].setCoeffs(c2); eqR_[2].setCoeffs(c2);
        }
        const float bands[3] = { lo, mid, hi };
        for (int b = 0; b < 3; ++b)
            if (std::fabs(bands[b]) > 0.05f)
                for (int i = 0; i < n; ++i) { L[i] = eqL_[b].process(L[i]); R[i] = eqR_[b].process(R[i]); }
        outGain(L, R, n, g);
    }
    void outGain(float* L, float* R, int n, float g)
    {
        float pl = 0, pr = 0;
        for (int i = 0; i < n; ++i)
        {
            gain_ += (g - gain_) * 0.002f;
            float l = L[i] * gain_, r = R[i] * gain_;
            // transparent peak limiter at -1.5 dBFS: fast attack, smooth release, so stacked
            // chords get quieter instead of hitting the clipper (that was the ring)
            const float pk = std::max(std::fabs(l), std::fabs(r));
            limEnv_ = std::max(pk, limEnv_ * limRel_);                 // peak hold with a smooth fall
            const float tgt = limEnv_ > 0.75f ? 0.75f / limEnv_ : 1.0f;
            limGain_ = tgt < limGain_ ? tgt : limGain_ + (tgt - limGain_) * 0.0008f;
            l = soft(l * limGain_); r = soft(r * limGain_);
            L[i] = std::fabs(l) < 1e-20f ? 0.0f : l; R[i] = std::fabs(r) < 1e-20f ? 0.0f : r;
            pl = std::max(pl, std::fabs(L[i])); pr = std::max(pr, std::fabs(R[i]));
        }
        // output meters: -48 dB .. 0 dB, quick rise, slow fall, sent about 20 times a second
        auto toM = [](float p) { return p < 0.004f ? 0.0f : mpc::clamp(1.0f + 20.0f * std::log10(p) / 48.0f, 0.0f, 1.0f); };
        const float fall = std::exp(-(float)n / (0.35f * sr_));
        mL_ = std::max(toM(pl), mL_ * fall); mR_ = std::max(toM(pr), mR_ * fall);
        meterCnt_ += n;
        if (meterCnt_ >= (int)(sr_ * 0.05f))
        {
            meterCnt_ = 0;
            if (std::fabs(mL_ - get(kMeterL)) > 0.004f || std::fabs(mR_ - get(kMeterR)) > 0.004f || ((mL_ == 0) != (get(kMeterL) == 0)))
            { setNormalised(kMeterL, mL_); setNormalised(kMeterR, mR_); notify_[kMeterL].store(true); notify_[kMeterR].store(true); }
        }
    }
    float mL_ = 0, mR_ = 0; int meterCnt_ = 0;
    float limEnv_ = 0, limGain_ = 1.0f, limAtk_ = 0.6f, limRel_ = 0.9998f;

private:
    // ---------------- TM3 v4 FX
    void fxClear()
    {
        dLpL_ = dLpR_ = dHpL_ = dHpR_ = 0; drvLpL_ = drvLpR_ = drvDcL_ = drvDcR_ = 0; drvHoldL_ = drvHoldR_ = 0; drvCnt_ = 0;
        for (int k = 0; k < 6; ++k) { apL_[k] = apR_[k] = 0; } modFbL_ = modFbR_ = 0; rotLp_ = 0; dlyTail_ = 0;
    }
    float dlyRead(const std::vector<float>& b, float d) const
    {
        const int dn = (int)b.size();
        float rp = (float)dlyPos_ - d; while (rp < 0) rp += (float)dn;
        int i0 = (int)rp; const float f = rp - (float)i0; if (i0 >= dn) i0 -= dn;
        int i1 = i0 + 1; if (i1 >= dn) i1 = 0;
        return b[(size_t)i0] + (b[(size_t)i1] - b[(size_t)i0]) * f;
    }
    static inline float satTape(float x) { x = mpc::clamp(x, -3.0f, 3.0f); return x * (27.0f + x * x) / (27.0f + 9.0f * x * x); }
    static inline float satTube(float x) { return x >= 0 ? 1.0f - std::exp(-x) : -(1.0f - std::exp(x * 1.4f)) / 1.4f; }
    static inline float satFuzz(float x) { const float y = x / (1.0f + std::fabs(x)); return mpc::clamp(y * 1.6f, -0.8f, 0.8f); }
    void driveFx(float* L, float* R, int n)
    {
        const int type = mpc::clamp(getInt(kDrvType), 0, 4);
        if (type == 0) return;
        const float a = get(kDrvAmt) * 0.01f, mix = get(kDrvMix) * 0.01f, tone = get(kDrvTone) * 0.01f;
        const float lpHz = 700.0f * std::pow(2.0f, tone * 4.8f);
        const float lpA = tone > 0.98f ? 1.0f : 1.0f - std::exp(-6.2831853f * std::min(lpHz, sr_ * 0.45f) / sr_);
        const float dcA = 1.0f - std::exp(-6.2831853f * 12.0f / sr_);
        float pre = 1.0f + a * a * 30.0f, make = std::pow(pre, -0.62f);   // about level-matched
        if (type == 3) { pre *= 2.0f; make *= 0.8f; }
        const float bits = std::pow(2.0f, 15.0f - a * 12.5f);
        const int hold = 1 + (int)(a * a * 14.0f);
        for (int i = 0; i < n; ++i)
        {
            const float dl = L[i], dr = R[i];
            float l, r;
            if (type == 4)
            {
                if (++drvCnt_ >= hold) { drvCnt_ = 0; drvHoldL_ = std::round(dl * bits) / bits; drvHoldR_ = std::round(dr * bits) / bits; }
                l = drvHoldL_; r = drvHoldR_;
            }
            else if (type == 1) { l = satTape(dl * pre) * make; r = satTape(dr * pre) * make; }
            else if (type == 2) { l = satTube(dl * pre) * make; r = satTube(dr * pre) * make; }
            else { l = satFuzz(dl * pre) * make; r = satFuzz(dr * pre) * make; }
            drvLpL_ += (l - drvLpL_) * lpA; drvLpR_ += (r - drvLpR_) * lpA;
            l = drvLpL_; r = drvLpR_;
            drvDcL_ += (l - drvDcL_) * dcA; drvDcR_ += (r - drvDcR_) * dcA;    // asymmetric drive makes DC
            l -= drvDcL_; r -= drvDcR_;
            L[i] = dl + (l - dl) * mix; R[i] = dr + (r - dr) * mix;
        }
    }
    void modFx(float* L, float* R, int n)
    {
        const int type = mpc::clamp(getInt(kModType), 0, 5);
        if (type == 0) return;
        const float rate = get(kModRate), depth = get(kModDepth) * 0.01f, fb = get(kModFb) * 0.01f, mix = get(kModMix) * 0.01f;
        const float inc = rate / sr_, ms = sr_ * 0.001f;
        for (int i = 0; i < n; ++i)
        {
            const float dl = L[i], dr = R[i];
            modPh_ += inc; if (modPh_ >= 1.0f) modPh_ -= 1.0f;
            const float s0 = std::sin(6.2831853f * modPh_), c0 = std::cos(6.2831853f * modPh_);
            float wl = 0, wr = 0;
            switch (type)
            {
            case 1:   // chorus: two voices in quadrature
                modL_.write(dl); modR_.write(dr);
                wl = modL_.readLinear(ms * (9.0f + depth * 5.0f * (1.0f + s0)));
                wr = modR_.readLinear(ms * (9.0f + depth * 5.0f * (1.0f + c0)));
                break;
            case 2:   // ensemble: three voices 120 degrees apart with a little fast vibrato
            {
                modL_.write(dl); modR_.write(dr);
                modPh2_ += inc * 7.3f; if (modPh2_ >= 1.0f) modPh2_ -= 1.0f;
                const float v = 0.25f * std::sin(6.2831853f * modPh2_);
                for (int k = 0; k < 3; ++k)
                {
                    const float ph = 6.2831853f * (modPh_ + k / 3.0f);
                    wl += modL_.readLinear(ms * (11.0f + depth * 4.0f * (1.0f + std::sin(ph) + v)));
                    wr += modR_.readLinear(ms * (11.0f + depth * 4.0f * (1.0f + std::cos(ph) + v)));
                }
                wl *= 0.45f; wr *= 0.45f;
                break;
            }
            case 3:   // phaser: 6 allpass stages, left and right sweeps 90 degrees apart
            {
                if ((i & 15) == 0)
                {
                    const float fl = 160.0f * std::pow(2.0f, depth * 4.8f * (0.5f + 0.5f * s0));
                    const float fr = 160.0f * std::pow(2.0f, depth * 4.8f * (0.5f + 0.5f * c0));
                    const float tl = std::tan(3.14159265f * std::min(fl, sr_ * 0.45f) / sr_), tr = std::tan(3.14159265f * std::min(fr, sr_ * 0.45f) / sr_);
                    apAL_ = (tl - 1.0f) / (tl + 1.0f); apAR_ = (tr - 1.0f) / (tr + 1.0f);
                }
                float xl = dl + modFbL_ * fb * 0.9f, xr = dr + modFbR_ * fb * 0.9f;
                for (int k = 0; k < 6; ++k)
                {
                    const float yl = apAL_ * xl + apL_[k]; apL_[k] = xl - apAL_ * yl; xl = yl;
                    const float yr = apAR_ * xr + apR_[k]; apR_[k] = xr - apAR_ * yr; xr = yr;
                }
                modFbL_ = mpc::clamp(xl, -4.0f, 4.0f); modFbR_ = mpc::clamp(xr, -4.0f, 4.0f);
                wl = xl; wr = xr;
                break;
            }
            case 4:   // flanger
            {
                const float tl = ms * (0.35f + depth * 4.5f * (0.5f + 0.5f * s0)), tr = ms * (0.35f + depth * 4.5f * (0.5f + 0.5f * c0));
                wl = modL_.readLinear(std::max(1.0f, tl)); wr = modR_.readLinear(std::max(1.0f, tr));
                modL_.write(dl + mpc::clamp(wl * fb, -2.0f, 2.0f)); modR_.write(dr + mpc::clamp(wr * fb, -2.0f, 2.0f));
                break;
            }
            default:  // rotary speaker: horn (doppler + pan) over the drum (pan), split at 800 Hz
            {
                const float m = 0.5f * (dl + dr);
                rotLp_ += (m - rotLp_) * (1.0f - std::exp(-6.2831853f * 800.0f / sr_));
                const float hi = m - rotLp_;
                modL_.write(hi);
                modPh2_ += inc * 0.83f; if (modPh2_ >= 1.0f) modPh2_ -= 1.0f;
                const float ds = std::sin(6.2831853f * modPh2_);
                const float horn = modL_.readLinear(ms * (1.2f + 0.7f * depth * (1.0f + s0)));
                const float hp = 0.5f * depth * c0, dp = 0.3f * depth * ds;
                wl = 1.4f * (horn * (1.0f + hp) + rotLp_ * (1.0f + dp));
                wr = 1.4f * (horn * (1.0f - hp) + rotLp_ * (1.0f - dp));
                break;
            }
            }
            if (type == 5) { L[i] = dl + (wl - dl) * mix; R[i] = dr + (wr - dr) * mix; }
            else if (type <= 2) { L[i] = dl * (1.0f - 0.35f * mix) + wl * mix * 0.85f; R[i] = dr * (1.0f - 0.35f * mix) + wr * mix * 0.85f; }
            else { L[i] = dl * (1.0f - 0.5f * mix) + wl * 0.5f * mix; R[i] = dr * (1.0f - 0.5f * mix) + wr * 0.5f * mix; }
        }
    }
    mpc::dsp::DelayLine modL_, modR_;
    float modPh_ = 0, modPh2_ = 0, apL_[6] = {}, apR_[6] = {}, apAL_ = 0, apAR_ = 0, modFbL_ = 0, modFbR_ = 0, rotLp_ = 0;
    float drvLpL_ = 0, drvLpR_ = 0, drvDcL_ = 0, drvDcR_ = 0, drvHoldL_ = 0, drvHoldR_ = 0; int drvCnt_ = 0;
    float dLpL_ = 0, dLpR_ = 0, dHpL_ = 0, dHpR_ = 0, wowPh_ = 0, flutPh_ = 0, lastDMix_ = 0; int dlyTail_ = 0;

    // ---------------- patch selection / loading
    const PatchInfo* patchFor(int cat, int number) const
    {
        if (cats_.empty()) return nullptr;
        cat = mpc::clamp(cat, 0, (int)cats_.size() - 1);
        const auto& ps = cats_[(size_t)cat].patches;
        if (ps.empty()) return nullptr;
        return &ps[(size_t)mpc::clamp(number - 1, 0, (int)ps.size() - 1)];
    }
    int requestedKey() const
    {
        if (cats_.empty()) return -1;
        const int c = mpc::clamp(getInt(kCategory), 0, (int)cats_.size() - 1);
        const int n = (int)cats_[(size_t)c].patches.size();
        return c * 8192 + mpc::clamp(getInt(kPatch) - 1, 0, n - 1);
    }
    LoadedPatch* loadFor(int key) const
    {
        if (key < 0) return nullptr;
        const PatchInfo* p = patchFor(key / 8192, key % 8192 + 1);
        if (!p) return nullptr;
        return loadSf2Patch(mpc::contentPath(p->file), p->bank, p->program, key);
    }
    void startLoader()
    {
        if (running_.exchange(true)) return;
        loader_ = std::thread([this] {
            while (running_.load())
            {
                delete retired_.exchange(nullptr);
                if (patchNotify_.exchange(false)) notifyHostParameterChanged(kPatch);
                if (namesNotify_.exchange(false)) for (int i = 0; i < 8; ++i) notifyHostParameterChanged(kChordName1 + i);
                for (int i = 0; i < kNumParams; ++i) if (notify_[i].exchange(false)) notifyHostParameterChanged(i);
                if (progDirty_.load()) syncPrograms();
                if (favDirty_.load()) saveFavorites();
                {
                    const int key = requestedKey();
                    if (key != lastSyncKey_)
                    {
                        lastSyncKey_ = key;
                        const int pi = programFor(curCat(), getInt(kPatch));
                        if (pi >= 0 && pi != currentProgram_) { currentProgram_ = pi; requestDisplayUpdate(); }
                    }
                }
                const int want = requestedKey();
                if (want != loadedKey_.load())
                {
                    LoadedPatch* lp = loadFor(want);
                    if (lp) delete pending_.exchange(lp);
                    loadedKey_.store(want);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }
        });
    }
    void stopLoader() { if (!running_.exchange(false)) return; if (loader_.joinable()) loader_.join(); }
    void takePending()
    {
        if (!pending_.load() || retired_.load()) return;
        LoadedPatch* p = pending_.exchange(nullptr);
        if (!p) return;
        for (Voice& v : voices_) { v.st = Voice::Off; v.z = nullptr; }
        retired_.store(live_);
        live_ = p;
    }

    // ---------------- params
    void readParams()
    {
        const float mTone = get(kMacro1) * 0.01f, mMorph = get(kMacro1 + 1) * 0.01f, mMotion = get(kMacro1 + 2) * 0.01f;
        cutoffOct_ = get(kCutoff) * 0.01f * 5.0f + mTone * 2.5f;          // +/- 5 octaves (TONE macro adds +/- 2.5)
        reso_ = get(kReso) * 0.01f * 0.95f;
        envAmt_ = get(kEnvAmt) * 0.01f * 6.0f;
        drive_ = 1.0f + get(kDrive) * 0.01f * 7.0f;
        addAttack_ = (get(kAttack) - 1.0f) * 0.001f;
        relScale_ = get(kRelease) * 0.01f;
        for (int i = 0; i < 4; ++i) toneOn_[i] = getBool(kTone1 + i);
        split_ = getBool(kSplit); splitPt_ = getInt(kSplitPoint);
        octave_ = getInt(kOctave);
        morph_ = mpc::clamp(get(kMorph) * 0.01f + mMorph * 0.5f, 0.0f, 1.0f); wave_ = get(kWave) * 0.01f; oscOct_ = getInt(kOscOct);
        detune_ = get(kDetune) * 0.01f; ftype_ = get(kFiltType) * 0.01f;
        mRate_ = get(kMotionRate) * (mMotion >= 0 ? 1.0f + mMotion : 1.0f + 0.5f * mMotion);
        mDepth_ = mpc::clamp(get(kMotionDepth) * 0.01f + mMotion * 0.5f, 0.0f, 1.0f);
        ampCustom_ = getInt(kAmpMode) == 1;
        aA_ = get(kAmpA) * 0.001f; aD_ = get(kAmpD) * 0.001f; aS_ = get(kAmpS) * 0.01f; aR_ = get(kAmpR) * 0.001f;
        fOwn_ = getInt(kFenvMode) == 1;
        fA_ = get(kFenvA) * 0.001f; fD_ = get(kFenvD) * 0.001f; fS_ = get(kFenvS) * 0.01f; fR_ = get(kFenvR) * 0.001f;
        velAmp_ = get(kVelAmp) * 0.01f; velFilt_ = get(kVelFilt) * 0.01f; keyTrack_ = get(kKeyTrack) * 0.01f;
    }

    // ---------------- MIDI + play logic
    bool selfWrite_ = false, lastLearn_ = false; int hwVel_[8] = {}; bool hwHeld_[8] = {};
    void hwPad(int p, bool down, int vel)
    {
        hwHeld_[p] = down; if (down) hwVel_[p] = vel;
        selfWrite_ = true; writeParam(kPad1 + p, down ? 1.0f : 0.0f); selfWrite_ = false;   // lights the pad on screen too
    }
    int padFor(int note)
    {
        const int mode = getInt(kPadMap);
        if (mode == 1) { const int p = note - getInt(kPadBase); return p >= 0 && p < 8 ? p : -1; }
        for (int i = 0; i < 8; ++i) if ((mode == 2 ? getInt(kPadNote1 + i) : kMpcPadMap[i]) == note) return i;
        return -1;
    }
    void handleMidi(const mpc::MidiEvent& e)
    {
        if ((e.isNoteOn() || e.isNoteOff()) && getBool(kPadTrig))
        {
            if (getBool(kPadLearn))
            {
                // LEARN: hit MPC pads 1..8 in order; each note is stored for that chord pad
                if (!e.isNoteOn()) return;
                int st = mpc::clamp(getInt(kPadLearnStep), 0, 7);
                for (int i = 0; i < st; ++i) if (getInt(kPadNote1 + i) == e.note()) return;   // same pad twice: ignore
                writeParam(kPadNote1 + st, (float)e.note()); ++st;
                if (st >= 8) { writeParam(kPadLearnStep, 0.0f); writeParam(kPadMap, 2.0f); writeParam(kPadLearn, 0.0f); }
                else writeParam(kPadLearnStep, (float)st);
                return;
            }
            const int p = padFor(e.note());
            if (p >= 0) { hwPad(p, e.isNoteOn(), e.velocity()); return; }
        }
        if (e.isNoteOn()) keyDown(e.note(), e.velocity());
        else if (e.isNoteOff()) keyUp(e.note());
        else if (e.isPitchBend()) bend_ = (float)e.pitchBend() / 8192.0f * 2.0f;
        else if (e.isAllNotesOff()) { allOff(false); heldCount_ = 0; arpCount_ = 0; }
        else if (e.isController() && e.controller() == 1) mod_ = e.controllerValue() / 127.0f;
        else if (e.isController() && e.controller() == 64)
        {
            pedal_ = e.controllerValue() >= 64;
            if (!pedal_) { for (Voice& v : voices_) if (v.active() && !v.held && !v.releasing) startRelease(v);
                           for (SynthVoice& s : synth_) if (s.on && !s.held) releaseSynth(s); }
        }
    }

    bool generating() const { return getBool(kArp) || getBool(kPhOn); }
    bool holdOn() const { return getBool(kHold) || (getBool(kPhOn) && getBool(kPhLatch)); }
    void keyDown(int note, int vel)
    {
        const bool hold = holdOn();
        if (hold && latchFresh_) { latchClear(); }      // a new chord replaces the latched one
        latchFresh_ = false;
        addHeld(note, vel);
        if (!generating()) startNote(note, vel);
    }
    void keyUp(int note)
    {
        const bool hold = holdOn();
        removeHeld(note, hold);
        if (!hold && !generating()) stopNote(note);
        if (hold && physicalDown() == 0) latchFresh_ = true;
    }

    // held-note list (also drives the arpeggiator); 'down' tracks physical keys for latch
    struct Held { int note, vel; bool down; uint32_t order; };
    Held heldNotes_[32]; int heldCount_ = 0; uint32_t heldOrder_ = 0;
    void addHeld(int n, int v)
    {
        for (int i = 0; i < heldCount_; ++i) if (heldNotes_[i].note == n) { heldNotes_[i].down = true; heldNotes_[i].vel = v; return; }
        if (heldCount_ < 32) heldNotes_[heldCount_++] = {n, v, true, ++heldOrder_};
    }
    void removeHeld(int n, bool latch)
    {
        for (int i = 0; i < heldCount_; ++i)
            if (heldNotes_[i].note == n)
            {
                if (latch) { heldNotes_[i].down = false; return; }
                for (int j = i; j + 1 < heldCount_; ++j) heldNotes_[j] = heldNotes_[j + 1];
                --heldCount_; return;
            }
    }
    int physicalDown() const { int c = 0; for (int i = 0; i < heldCount_; ++i) if (heldNotes_[i].down) ++c; return c; }
    void latchClear()
    {
        for (int i = 0; i < heldCount_; ++i) if (!heldNotes_[i].down && !generating()) stopNote(heldNotes_[i].note);
        int k = 0;
        for (int i = 0; i < heldCount_; ++i) if (heldNotes_[i].down) heldNotes_[k++] = heldNotes_[i];
        heldCount_ = k;
    }
    void releaseLatched()
    {
        for (int i = 0; i < heldCount_; ++i) if (!heldNotes_[i].down && !generating()) stopNote(heldNotes_[i].note);
        int k = 0;
        for (int i = 0; i < heldCount_; ++i) if (heldNotes_[i].down) heldNotes_[k++] = heldNotes_[i];
        heldCount_ = k; latchFresh_ = true;
    }

    // ---------------- PHRASE engine: a pattern generator in the spirit of the M3's KARMA (our own design)
    // Hold a chord; each style turns it into a moving part in time with the MPC. 8 scenes recall
    // slider sets; the sliders reshape the pattern while it plays.
    struct PhEv { int note, vel; int startIn, offIn; bool on, used; };
    PhEv phEv_[96] = {}; bool lastPhrase_ = false; int phStep_ = 0, phBar_ = 0; double phPhase_ = 1.0; uint32_t phRng_ = 777;
    void phraseAllOff() { for (auto& e : phEv_) { if (e.used && e.on) stopNote(e.note); e.used = false; } }
    void phAdd(int note, int vel, int delay, int len)
    {
        if (note < 0 || note > 127) return;
        for (auto& e : phEv_) if (!e.used) { e = {note, mpc::clamp(vel, 1, 127), std::max(0, delay), std::max(1, delay + len), false, true}; return; }
    }
    void applyScene(int sc)
    {
        // rate, swing, length, dynamics, density, range, variation, humanize, rolls
        static const float S[8][9] = {
            {2, 0, 80, 60, 50, 1, 0, 10, 0},  {2, 45, 90, 55, 50, 1, 15, 30, 0}, {2, 10, 70, 70, 75, 2, 40, 15, 10}, {2, 0, 120, 50, 25, 1, 10, 10, 0},
            {2, 15, 85, 60, 55, 3, 60, 15, 0}, {2, 0, 35, 100, 55, 1, 20, 5, 0},  {4, 0, 60, 70, 40, 2, 30, 10, 25}, {0, 20, 140, 45, 45, 1, 10, 20, 0}};
        const auto& v = S[mpc::clamp(sc, 0, 7)];
        const int ids[9] = {kPhRate, kPhSwing, kPhLength, kPhDyn, kPhDensity, kPhRange, kPhVariation, kPhHuman, kPhRoll};
        selfWrite_ = true;
        for (int k = 0; k < 9; ++k) writeParam(ids[k], v[k]);
        selfWrite_ = false;
    }
    uint32_t hash3(uint32_t a, uint32_t b, uint32_t c) const { uint32_t h = a * 0x9E3779B1u ^ (b + 0x7F4A7C15u) * 0x85EBCA77u ^ (c + 0x165667B1u) * 0xC2B2AE3Du; h ^= h >> 15; h *= 0x2C1B3C6Du; h ^= h >> 12; return h; }
    float chance(uint32_t a, uint32_t b, uint32_t c) const { return (hash3(a, b, c) & 0xFFFF) / 65535.0f; }
    void runPhrase(int n)
    {
        // run pending events
        for (auto& e : phEv_)
        {
            if (!e.used) continue;
            if (!e.on && e.startIn <= 0) { startNote(e.note, e.vel); e.on = true; }
            if (e.on && e.offIn <= 0) { stopNote(e.note); e.used = false; continue; }
            e.startIn -= n; e.offIn -= n;
        }
        static const double perQuarter[5] = {2.0, 3.0, 4.0, 6.0, 8.0};
        const double stepsPerSec = bpm_ / 60.0 * perQuarter[mpc::clamp(getInt(kPhRate), 0, 4)];
        const double sw = get(kPhSwing) * 0.01 / 3.0;
        phPhase_ += stepsPerSec * n / sr_ / ((phStep_ & 1) ? 1.0 + sw : 1.0 - sw);
        if (phPhase_ < 1.0) return;
        phPhase_ -= std::floor(phPhase_);
        if (heldCount_ == 0) { phStep_ = 0; phBar_ = 0; return; }
        const int stepLen = (int)(sr_ / stepsPerSec);
        phraseStep(phStep_ % 16, phBar_, stepLen);
        if (++phStep_ % 16 == 0) ++phBar_;
    }
    void phraseStep(int st, int bar, int stepLen)
    {
        // the chord, low to high
        int c[32], nc = 0, baseVel = 0;
        for (int i = 0; i < heldCount_ && nc < 32; ++i) { c[nc++] = heldNotes_[i].note; baseVel += heldNotes_[i].vel; }
        for (int i = 1; i < nc; ++i) for (int j = i; j > 0 && c[j - 1] > c[j]; --j) std::swap(c[j], c[j - 1]);
        baseVel = nc ? baseVel / nc : 100;
        const int style = mpc::clamp(getInt(kPhStyle), 0, 11);
        const float dens = get(kPhDensity) * 0.01f, var = get(kPhVariation) * 0.01f, dyn = get(kPhDyn) * 0.01f;
        const float hum = get(kPhHuman) * 0.01f, roll = get(kPhRoll) * 0.01f, lenK = get(kPhLength) * 0.01f;
        const int range = mpc::clamp(getInt(kPhRange), 1, 4);
        // variation: some bars shift the pattern by a step and flip the voicing
        const bool alt = var > 0.01f && chance(77, (uint32_t)bar, 3) < var;
        const int s = alt ? (st + 1 + (int)(var * 2.0f)) % 16 : st;
        // each style: does this step play, how strong (0..1), how long (in steps), and which notes
        static const uint16_t HITS[12] = {0x4949, 0x4444, 0x4929, 0xFFFF, 0x1141, 0x5151, 0xFFFF, 0xDB6D, 0xAA9A, 0x5555, 0x5555, 0xC111};
        const float accents[16] = {1.0f, 0.55f, 0.7f, 0.6f, 0.85f, 0.55f, 0.75f, 0.6f, 0.95f, 0.55f, 0.7f, 0.6f, 0.85f, 0.55f, 0.75f, 0.65f};
        bool hit = (HITS[style] >> s) & 1;
        if (hit && s % 4 != 0 && dens < 0.5f && chance(11, (uint32_t)bar, (uint32_t)s) > dens * 2.0f) hit = false;            // thinner
        bool ghost = false;
        if (!hit && dens > 0.5f && chance(13, (uint32_t)bar, (uint32_t)s) < (dens - 0.5f) * 1.2f) { hit = true; ghost = true; } // busier
        if (!hit) return;
        float lvl = 1.0f - dyn + dyn * accents[s];
        if (ghost) lvl *= 0.55f;
        auto vel = [&](float k) {
            float v = baseVel * lvl * k;
            if (hum > 0) { phRng_ = phRng_ * 1664525u + 1013904223u; v += ((int)(phRng_ >> 24) - 128) / 128.0f * 18.0f * hum; }
            return mpc::clamp((int)std::lround(v), 1, 127);
        };
        auto jitter = [&]() { if (hum <= 0) return 0; phRng_ = phRng_ * 1664525u + 1013904223u; return (int)((phRng_ >> 20) % 4096 / 4096.0f * hum * 0.018f * sr_); };
        auto len = [&](float steps) { return std::max(16, (int)(stepLen * steps * lenK)); };
        const int top = c[nc - 1], root = c[0];
        // the run: chord tones over 'range' octaves
        int run[128], nr = 0;
        for (int o = 0; o < range; ++o) for (int i = 0; i < nc && nr < 128; ++i) run[nr++] = c[i] + 12 * o;
        auto chord = [&](float steps, float k, int from = 0) { const int j = jitter(); for (int i = from; i < nc; ++i) phAdd(c[i] + (alt && i == 0 && nc > 2 ? 12 : 0), vel(k), j, len(steps)); };
        switch (style)
        {
        case 0: chord(1.6f, 1.0f); break;                                                         // Groove Chords
        case 1: chord(0.45f, 1.0f); break;                                                        // Stabs
        case 2: { int n = root - 12; if (s % 8 == 6) n += 12; else if (alt && s % 8 == 3) n += 7; phAdd(n, vel(1.1f), jitter(), len(0.9f)); break; } // Bass Line
        case 3: { const int span = nr > 1 ? 2 * nr - 2 : 1; const int k = (bar * 16 + st) % span; phAdd(run[k < nr ? k : span - k], vel(1.0f), jitter(), len(1.15f)); break; } // Glide Run
        case 4: { const int gap = (int)(0.018f * sr_); for (int i = 0; i < nc; ++i) phAdd(c[i], vel(1.0f - i * 0.04f), i * gap + jitter(), len(3.0f)); break; }      // Strum Up
        case 5: { const bool up = (s % 4) == 2; const int gap = (int)(0.014f * sr_);                                                                                // Strum Down-Up
                  for (int i = 0; i < nc; ++i) { const int idx = up ? i : nc - 1 - i; phAdd(c[idx], vel(up ? 0.75f : 1.0f), i * gap + jitter(), len(1.8f)); } break; }
        case 6: { const int span = nr > 1 ? 2 * nr - 2 : 1; const int k = (bar * 16 + st) % span; phAdd(run[k < nr ? k : span - k], vel(1.0f), jitter(), len(0.8f)); break; } // Rhythm Arp
        case 7: chord(0.5f, 1.0f); break;                                                         // Trance Gate
        case 8: chord(0.3f, s & 1 ? 0.6f : 1.0f, nc > 2 ? nc - 3 : 0); break;                     // Funk Comp: the top three notes
        case 9: { const int n = (s / 2) % 2 ? root + 12 : root; phAdd(n, vel(1.0f), jitter(), len(1.6f)); if (s % 8 == 0) chord(1.6f, 0.7f, 1); break; } // Bounce Octaves
        case 10: { static const int pick[8] = {-1, 2, 1, 2, 3, 2, 1, 2};                                                                                          // Ballad Pick
                   const int p_ = pick[(s / 2) % 8]; const int n = p_ < 0 ? root - 12 : c[std::min(nc - 1, p_)]; phAdd(n, vel(p_ < 0 ? 1.0f : 0.8f), jitter(), len(3.5f)); break; }
        default: phAdd(top, vel(1.0f), jitter(), len(0.5f)); break;                               // Trap Rolls (rolls below)
        }
        // rolls: quick repeats of the top note inside this step
        const float rollChance = style == 11 ? 0.25f + roll * 0.75f : roll * 0.6f;
        if (rollChance > 0.01f && chance(17, (uint32_t)bar, (uint32_t)s) < rollChance && (s % 4) >= 2)
        {
            const int reps = (chance(19, (uint32_t)bar, (uint32_t)s) < 0.5f) ? 2 : 3;
            for (int r = 1; r <= reps; ++r) phAdd(top, vel(0.7f), stepLen * r / (reps + 1), std::max(16, stepLen / (reps + 2)));
        }
    }

    // arpeggiator
    int arpCount_ = 0, arpStep_ = 0, arpNote_ = -1, groovePos_ = 0; double arpPhase_ = 1.0; uint32_t rng_ = 22222;
    void runArp(int n)
    {
        static const double perQuarter[6] = {1.0, 2.0, 3.0, 4.0, 6.0, 8.0};
        const double stepsPerSec = bpm_ / 60.0 * perQuarter[mpc::clamp(getInt(kArpRate), 0, 5)];
        // swing: even steps last longer, odd steps shorter (100 % = triplet feel)
        const double sw = get(kArpSwing) * 0.01 / 3.0;
        const double inc = stepsPerSec * n / sr_ / ((arpStep_ & 1) ? 1.0 + sw : 1.0 - sw);
        const double gateOff = get(kArpGate) * 0.01;
        const double before = arpPhase_;
        arpPhase_ += inc;
        if (arpNote_ >= 0 && before < gateOff && arpPhase_ >= gateOff) { stopNote(arpNote_); arpNote_ = -1; }
        if (arpPhase_ >= 1.0)
        {
            arpPhase_ -= std::floor(arpPhase_);
            if (arpNote_ >= 0) { stopNote(arpNote_); arpNote_ = -1; }
            if (heldCount_ == 0) { arpStep_ = 0; groovePos_ = 0; return; }
            // build the pattern: sorted (or played) notes over N octaves
            int notes[32 * 4]; int vels[32 * 4]; int cnt = 0;
            Held sorted[32]; for (int i = 0; i < heldCount_; ++i) sorted[i] = heldNotes_[i];
            const int mode = getInt(kArpMode);
            if (mode != 4)
                for (int i = 1; i < heldCount_; ++i) for (int j = i; j > 0 && sorted[j - 1].note > sorted[j].note; --j) std::swap(sorted[j], sorted[j - 1]);
            const int octs = mpc::clamp(getInt(kArpOct), 1, 4);
            for (int o = 0; o < octs; ++o) for (int i = 0; i < heldCount_; ++i) { notes[cnt] = sorted[i].note + 12 * o; vels[cnt] = sorted[i].vel; ++cnt; }
            int idx = 0;
            if (mode == 0 || mode == 4) idx = arpStep_ % cnt;
            else if (mode == 1) idx = cnt - 1 - (arpStep_ % cnt);
            else if (mode == 2) { const int span = cnt > 1 ? 2 * cnt - 2 : 1; int s = arpStep_ % span; idx = s < cnt ? s : span - s; }
            else { rng_ = rng_ * 1664525u + 1013904223u; idx = (int)((rng_ >> 8) % (uint32_t)cnt); }
            const int stepNo = groovePos_++ % 16;
            int vel = vels[idx];
            if (getInt(kStepMode) == 1)
            {
                // STEP GROOVE: every step has its own velocity; 0 = a rest
                const float lvl = get(kStep1 + stepNo) * 0.01f * ((stepNo & 3) == 0 ? 1.0f + get(kArpAccent) * 0.01f : 1.0f);
                if (lvl <= 0.0f) return;
                vel = mpc::clamp((int)std::lround(vel * lvl), 1, 127);
            }
            else if ((stepNo & 3) == 0) vel = mpc::clamp((int)std::lround(vel * (1.0f + get(kArpAccent) * 0.01f)), 1, 127);
            ++arpStep_;
            arpNote_ = notes[idx];
            startNote(arpNote_, vel);
        }
    }

    // The M3 sounds decay on their own (piano, bells, plucks), but the SF2 zones only carry a loop,
    // which held a pure looped tone forever: the 'ring'. Fade these like the instrument would,
    // shorter for higher notes. Sustaining sounds (organs, strings, pads, synths) are left alone.
    float naturalDecay(int note) const
    {
        if (cats_.empty()) return 1.0f;
        const std::string& c = cats_[(size_t)curCat()].name;
        float t60 = 0;
        if (c == "Pianos") t60 = 10.0f; else if (c == "E Pianos") t60 = 8.0f; else if (c == "Synth Pianos") t60 = 7.0f;
        else if (c == "Bells") t60 = 7.0f; else if (c == "Plucked") t60 = 3.5f; else if (c == "Guitars") t60 = 5.0f;
        else if (c == "Basses" || c == "Acoustic Basses") t60 = 3.5f; else if (c == "Hits") t60 = 2.5f;
        if (t60 <= 0) return 1.0f;
        t60 = mpc::clamp(t60 * std::exp2(-(float)(note - 60) / 30.0f), 0.8f, 25.0f);
        return std::exp(std::log(0.001f) / (t60 * sr_));
    }
    void startNote(int note, int vel)
    {
        if (!live_) return;
        const int playNote = mpc::clamp(note + 12 * octave_, 0, 127);
        for (const Zone& z : live_->zones)
        {
            if (playNote < z.lo || playNote > z.hi || vel < z.vlo || vel > z.vhi) continue;
            if (!toneOn_[z.tone]) continue;
            if (split_) { const bool upper = note >= splitPt_; if (upper != (z.tone < 2)) continue; }
            if (z.exclusive)
                for (Voice& o : voices_) if (o.active() && o.z && o.z->exclusive == z.exclusive) { o.relRate = 1.0f / (0.005f * sr_); o.st = Voice::Release; o.releasing = true; }
            // re-striking a note: the old one fades quickly instead of piling up and ringing
            for (Voice& o : voices_)
                if (o.active() && o.z == &z && o.playNote == playNote && !o.held)
                { const float r = 1.0f / (0.06f * sr_); if (!o.releasing || o.relRate < r) { o.relRate = r; o.releasing = true; o.st = Voice::Release; } }
            Voice& v = findVoice();
            v.z = &z; v.note = note; v.playNote = playNote; v.vel = vel / 127.0f;
            v.pos = 0; v.held = true; v.releasing = false; v.order = ++counter_;
            v.fenv = 0.0f; v.fst = 0;
            {
                const float semis0 = ((float)(playNote - z.root)) * z.scaleTuning + z.tuneCents * 0.01f;
                const double step0 = (double)z.rate / sr_ * std::exp2(semis0 / 12.0);
                int m = 0;
                while (m + 1 < kMips && z.mlen[m + 1] > 0 && step0 / (double)(1 << m) > TM3_MIP_MAX) ++m;
                v.mip = m; v.mipScale = 1.0f / (float)(1 << m);
            }
            v.env = 0; v.t = 0;
            v.nat = 1.0f; v.natMul = naturalDecay(playNote);
            v.st = z.delay > 0 ? Voice::Delay : Voice::Attack;
            v.fl.reset(); v.fr.reset();
        }
        startSynth(note, playNote, vel);
    }
    void startSynth(int note, int playNote, int vel)
    {
        SynthVoice* best = nullptr;
        for (SynthVoice& s : synth_) if (!s.on) { best = &s; break; }
        if (!best) for (SynthVoice& s : synth_) if (!best || s.order < best->order) best = &s;
        SynthVoice& s = *best;
        if (!s.on) { s.env = 0; s.f.reset(); }
        s.on = true; s.note = note; s.playNote = playNote; s.vel = vel / 127.0f; s.held = true; s.releasing = false; s.order = ++counter_;
        s.fenv = 0.0f; s.fst = 0; s.est = 0;
    }
    void stopNote(int note)
    {
        for (SynthVoice& s : synth_)
            if (s.on && s.note == note && s.held) { s.held = false; if (!pedal_) releaseSynth(s); }
        for (Voice& v : voices_)
            if (v.active() && v.note == note && v.held)
            {
                v.held = false;
                if (!pedal_) startRelease(v);
            }
    }
    void releaseSynth(SynthVoice& s)
    {
        if (s.releasing) return;
        s.releasing = true;
        s.relRate = 1.0f / ((ampCustom_ ? std::max(0.001f, aR_) : std::max(0.01f, 0.45f * relScale_)) * sr_);
    }
    void startRelease(Voice& v)
    {
        if (v.releasing) return;
        v.releasing = true;
        const float rel = ampCustom_ ? std::max(0.001f, aR_) : std::max(0.003f, v.z->release * relScale_);
        v.relRate = 1.0f / (rel * sr_);
        v.st = Voice::Release;
    }
    void allOff(bool hard)
    {
        strumN_ = 0;
        for (SynthVoice& s : synth_) { if (!s.on) continue; if (hard) { s.on = false; s.env = 0; } else { s.held = false; releaseSynth(s); } }
        for (Voice& v : voices_)
        {
            if (!v.active()) continue;
            if (hard) { v.st = Voice::Off; v.env = 0; }
            else { v.held = false; startRelease(v); }
        }
        arpNote_ = -1;
    }
    Voice& findVoice()
    {
        int active = 0; for (Voice& v : voices_) if (v.active() && !(v.releasing && v.relRate >= 1.0f / (0.0061f * sr_))) ++active;
        if (active >= kMaxActive)
        {
            // fade the oldest voice out over 6 ms instead of cutting it (cutting clicks)
            Voice* old = nullptr;
            for (Voice& v : voices_) if (v.active() && v.releasing && (!old || v.order < old->order)) old = &v;
            if (!old) for (Voice& v : voices_) if (v.active() && (!old || v.order < old->order)) old = &v;
            if (old) { old->releasing = true; old->st = Voice::Release; old->relRate = 1.0f / (0.006f * sr_); }
        }
        for (Voice& v : voices_) if (!v.active()) return v;
        Voice* best = nullptr;
        for (Voice& v : voices_) if (v.releasing && (!best || v.order < best->order)) best = &v;
        if (!best) for (Voice& v : voices_) if (!best || v.order < best->order) best = &v;
        return *best;
    }

    // clean below -2 dB, rounds off peaks above it so big chords never hard-clip
    static inline float soft(float x)
    {
        const float ax = std::fabs(x);
        if (ax <= 0.8f) return x;
        const float y = 0.8f + 0.2f * std::tanh((ax - 0.8f) * 5.0f);
        return x < 0 ? -y : y;
    }
    static inline float herm(float a, float b, float c, float d, float t)
    {
        const float c1 = (c - a) * 0.5f, v = b - c, w = c1 + v, aa = w + v + (d - b) * 0.5f, bb = w + aa;
        return (((aa * t) - bb) * t + c1) * t + b;
    }

    void render(float* L, float* R, int start, int n)
    {
        if (n <= 0) return;
        vibPh_ += 5.5f * n / sr_; if (vibPh_ >= 1) vibPh_ -= 1;
        const float vib = std::sin(6.2831853f * vibPh_) * mod_ * 0.35f;
        constexpr float k16 = 1.0f / 32768.0f;
        const float dt = 1.0f / sr_;
        mPh_ += mRate_ * n / sr_; if (mPh_ >= 1) mPh_ -= 1;
        const float lfo = std::sin(6.2831853f * mPh_) * mDepth_ * 0.5f;
        const float morph = mpc::clamp(morph_ + lfo, 0.0f, 1.0f);
        const float sampG = std::cos(morph * 1.5707963f), synG = std::sin(morph * 1.5707963f);
        const float ft = ftype_;
        const float wLP = ft < 0.5f ? 1.0f - 2 * ft : 0.0f, wBP = ft < 0.5f ? 2 * ft : 2 - 2 * ft, wHP = ft > 0.5f ? 2 * ft - 1 : 0.0f;
        renderSynth(L, R, start, n, synG, mpc::clamp(wave_ + lfo, 0.0f, 1.0f), wLP, wBP, wHP, vib);
        if (sampG < 0.0005f) { quietVoices(n); return; }
        for (Voice& v : voices_)
        {
            if (!v.active() || !v.z) { v.st = Voice::Off; continue; }
            const Zone& z = *v.z;
            const float semis = ((float)(v.playNote - z.root)) * z.scaleTuning + z.tuneCents * 0.01f + bend_ + vib;
            const double step = (double)z.rate / sr_ * std::exp2(semis / 12.0) * v.mipScale;
            const int16_t* data = z.mip[v.mip]; const long len = v.mip ? z.mlen[v.mip] : z.len;
            const double lS = (double)z.loopStart * v.mipScale, lE = (double)z.loopEnd * v.mipScale;
            const long lSi = (long)lS, lEi = std::min(len, (long)lE);
            const float velGain = (1.0f - velAmp_) + velAmp_ * v.vel * v.vel;
            const float g = z.gain * velGain * sampG;
            const float pl = std::sqrt(0.5f - z.pan), pr = std::sqrt(0.5f + z.pan);
            const float fe = fOwn_ ? stepFenv(v.fenv, v.fst, v.releasing, dt * n) : v.env;
            const float oct = cutoffOct_ + envAmt_ * fe + velFilt_ * (v.vel - 0.6f) * 4.0f
                              + keyTrack_ * (float)(v.playNote - 60) / 12.0f;
            const float fc = mpc::clamp(z.fcHz * std::exp2(oct), 30.0f, 0.45f * sr_);
            const float q = mpc::clamp(z.q + reso_, 0.0f, 0.97f);
            const bool filt = !(fc > 17000.0f && q < 0.01f && wLP > 0.999f);
            if (filt) { v.fl.set(fc, q); v.fr.set(fc, q); }
            const bool loopOn = (z.loopMode == 1) || (z.loopMode == 3 && !v.releasing);
            const float atk = ampCustom_ ? aA_ : z.attack + addAttack_;
            const float dec = ampCustom_ ? aD_ : z.decay, sus = ampCustom_ ? aS_ : z.sustain;
            const float hold = ampCustom_ ? 0.0f : z.hold;
            for (int i = 0; i < n; ++i)
            {
                switch (v.st)
                {
                    case Voice::Delay: v.t += dt; if (v.t >= z.delay) { v.st = Voice::Attack; v.t = 0; } break;
                    case Voice::Attack:
                        v.env += dt / std::max(atk, 0.0005f);
                        if (v.env >= 1) { v.env = 1; v.st = Voice::Hold; v.t = 0; } break;
                    case Voice::Hold: v.t += dt; if (v.t >= hold) { v.st = Voice::Decay; } break;
                    case Voice::Decay:
                    {
                        // exponential decay toward sustain; decay time = time to fall 100 dB
                        const float coef = 1.0f - std::exp(-dt * 11.5f / std::max(dec, 0.001f));
                        v.env += (sus - v.env) * coef;
                        if (std::fabs(v.env - sus) < 0.0002f) { v.env = sus; v.st = Voice::Sustain; }
                        break;
                    }
                    case Voice::Sustain:
                        if (std::fabs(v.env - sus) > 0.002f) { v.st = Voice::Decay; break; }   // sustain fader moved
                        if (sus < 0.0005f) v.st = Voice::Off;
                        break;
                    case Voice::Release:
                        v.env -= v.env * v.relRate * 11.5f;
                        if (v.env < 0.0002f) { v.env = 0; v.st = Voice::Off; } break;
                    case Voice::Off: break;
                }
                if (v.st == Voice::Off) break;
                if (v.st == Voice::Delay) continue;

                long ip = (long)v.pos;
                if (ip >= len) { v.st = Voice::Off; break; }
                const float tt = (float)(v.pos - (double)ip);
                long a = ip > 0 ? ip - 1 : 0, b1 = ip + 1, b2 = ip + 2;
                if (loopOn && lEi > lSi + 4) { const long ll = lEi - lSi; if (b1 >= lEi) b1 -= ll; if (b2 >= lEi) b2 -= ll; }
                if (b1 >= len) b1 = len - 1;
                if (b2 >= len) b2 = len - 1;
                float s = herm(data[a] * k16, data[ip] * k16, data[b1] * k16, data[b2] * k16, tt);
                if (!loopOn) { const long left = len - ip; if (left < 512) s *= (float)left * (1.0f / 512.0f); }   // no click at the end
                if (drive_ > 1.01f) s = std::tanh(s * drive_) / std::tanh(drive_);
                float sl = s, sr = s;
                if (filt) { float lp, bp, hp; v.fl.processAll(s, lp, bp, hp); sl = lp * wLP + bp * wBP + hp * wHP; sr = sl; }
                const float o = v.env * v.nat * g * 0.5f;
                if (!ampCustom_) { v.nat *= v.natMul; if (v.nat < 0.0003f) { v.st = Voice::Off; break; } }
                L[start + i] += sl * o * pl;
                R[start + i] += sr * o * pr;
                v.pos += step;
                if (loopOn && lEi > lSi + 4 && v.pos >= (double)lEi) v.pos -= (double)(lEi - lSi);
            }
        }
    }

    // envelopes keep running while the sample side is fully morphed away
    void quietVoices(int n)
    {
        for (Voice& v : voices_)
        {
            if (!v.active() || !v.z) continue;
            const Zone& z = *v.z;
            const double step = (double)z.rate / sr_ * std::exp2(((float)(v.playNote - z.root)) / 12.0) * v.mipScale;
            v.pos += step * n;
            if (v.st == Voice::Attack) { v.env = 1; v.st = Voice::Sustain; }
            if (!ampCustom_) { v.nat *= std::pow(v.natMul, (float)n); if (v.nat < 0.0003f) { v.st = Voice::Off; continue; } }
            if (v.st == Voice::Release) { v.env *= std::pow(1.0f - v.relRate * 11.5f, (float)n); if (v.env < 0.0002f) v.st = Voice::Off; }
            const long len = v.mip ? z.mlen[v.mip] : z.len;
            const bool loopOn = (z.loopMode == 1) || (z.loopMode == 3 && !v.releasing);
            if (loopOn) { const double lS = z.loopStart * v.mipScale, lE = z.loopEnd * v.mipScale; while (lE > lS + 4 && v.pos >= lE) v.pos -= lE - lS; }
            else if ((long)v.pos >= len) v.st = Voice::Off;
        }
    }

    // the morph oscillator: sine > triangle > saw > square > pulse, 3-voice unison, polyBLEP
    static inline float blep(double t, double dt)
    {
        if (t < dt) { const double x = t / dt; return (float)(x + x - x * x - 1.0); }
        if (t > 1.0 - dt) { const double x = (t - 1.0) / dt; return (float)(x * x + x + x + 1.0); }
        return 0.0f;
    }
    static inline float shape(double ph, double dt, float w)
    {
        const float x = w * 4.0f; const int a = mpc::clamp((int)x, 0, 3); const float t = mpc::clamp(x - (float)a, 0.0f, 1.0f);
        auto one = [&](int k) -> float {
            switch (k)
            {
                case 0: return (float)std::sin(6.283185307 * ph);
                case 1: { const float v = (float)(ph < 0.5 ? 4.0 * ph - 1.0 : 3.0 - 4.0 * ph); return v; }
                case 2: return (float)(2.0 * ph - 1.0) - blep(ph, dt);
                case 3: { double p2 = ph + 0.5; if (p2 >= 1) p2 -= 1; return (ph < 0.5 ? 1.0f : -1.0f) + blep(ph, dt) - blep(p2, dt); }
                default: { const double pw = 0.18; double p2 = ph + (1.0 - pw); if (p2 >= 1) p2 -= 1;
                           return (ph < pw ? 1.0f : -1.0f) + blep(ph, dt) - blep(p2, dt) + (float)(1.0 - 2.0 * pw); }
            }
        };
        return one(a) * (1.0f - t) + (t > 0.0001f ? one(a + 1) * t : 0.0f);
    }
    void renderSynth(float* L, float* R, int start, int n, float g, float wave, float wLP, float wBP, float wHP, float vib)
    {
        const float dt = 1.0f / sr_;
        for (SynthVoice& s : synth_)
        {
            if (!s.on) continue;
            const float note = (float)(s.playNote + 12 * oscOct_) + bend_ + vib;
            const double f0 = 440.0 * std::exp2((note - 69.0) / 12.0);
            const double cents[3] = {0.0, 0.18 * detune_, -0.18 * detune_};          // up to +/- 18 cents
            double inc[3]; for (int u = 0; u < 3; ++u) inc[u] = std::min(0.45, f0 * std::exp2(cents[u] / 12.0) * dt);
            const float uni = detune_ > 0.01f ? 1.0f : 0.0f;
            const float fe = fOwn_ ? stepFenv(s.fenv, s.fst, s.releasing, dt * n) : s.env;
            const float oct = cutoffOct_ + envAmt_ * fe + velFilt_ * (s.vel - 0.6f) * 4.0f
                              + keyTrack_ * (float)(s.playNote - 60) / 12.0f;
            const float fc = mpc::clamp(9000.0f * std::exp2(oct) * (0.5f + 0.5f * s.vel), 30.0f, 0.45f * sr_);
            s.f.set(fc, mpc::clamp(reso_, 0.0f, 0.97f));
            const float atk = ampCustom_ ? std::max(0.001f, aA_) : std::max(0.002f, addAttack_);
            const float sus = ampCustom_ ? aS_ : 1.0f;
            const float dcoef = 1.0f - std::exp(-dt * 11.5f / std::max(aD_, 0.001f));
            const float amp = g * ((1.0f - velAmp_) + velAmp_ * s.vel * s.vel) * 0.16f;
            for (int i = 0; i < n; ++i)
            {
                if (!s.releasing)
                {
                    if (s.est == 0) { s.env += dt / atk; if (s.env >= 1) { s.env = 1; s.est = 1; } }
                    else s.env += (sus - s.env) * dcoef;
                    if (s.est == 1 && sus < 0.0005f && s.env < 0.0002f) { s.on = false; s.env = 0; break; }
                }
                else { s.env -= s.env * s.relRate * 11.5f; if (s.env < 0.0002f) { s.on = false; s.env = 0; break; } }
                float x = shape(s.ph[0], inc[0], wave);
                if (uni > 0) x = (x + 0.7f * (shape(s.ph[1], inc[1], wave) + shape(s.ph[2], inc[2], wave))) * 0.6f;
                for (int u = 0; u < 3; ++u) { s.ph[u] += inc[u]; if (s.ph[u] >= 1) s.ph[u] -= 1; }
                if (drive_ > 1.01f) x = std::tanh(x * drive_) / std::tanh(drive_);
                float lp, bp, hp; s.f.processAll(x, lp, bp, hp);
                const float y = (lp * wLP + bp * wBP + hp * wHP) * s.env * amp;
                if (g > 0.0005f) { L[start + i] += y; R[start + i] += y; }
            }
        }
    }

    // ---------------- state
    std::vector<CategoryInfo> cats_;
    std::atomic<LoadedPatch*> pending_{nullptr}, retired_{nullptr};
    LoadedPatch* live_ = nullptr;
    std::atomic<int> loadedKey_{-2};
    std::atomic<bool> running_{false};
    std::thread loader_;

    Voice voices_[kNumVoices];
    uint32_t counter_ = 0;
    float sr_ = 44100, gain_ = 1, bpm_ = 120;
    float cutoffOct_ = 0, reso_ = 0, envAmt_ = 0, drive_ = 1, addAttack_ = 0, relScale_ = 1;
    bool ampCustom_ = false, fOwn_ = false;
    float aA_ = 0.002f, aD_ = 1, aS_ = 1, aR_ = 0.4f, fA_ = 0.002f, fD_ = 0.6f, fS_ = 0, fR_ = 0.4f, velAmp_ = 0.85f, velFilt_ = 0, keyTrack_ = 0;
    bool toneOn_[4] = {true, true, true, true};
    bool split_ = false; int splitPt_ = 60, octave_ = 0;
    float bend_ = 0, mod_ = 0, vibPh_ = 0;
    bool pedal_ = false, lastPanic_ = false, lastHold_ = false, lastArp_ = false, latchFresh_ = true;

    FdnReverb reverb_; int revTail_ = 0;
    std::atomic<bool> stateBtns_{false};
    tm3::ConvolutionReverb conv_; bool convOn_ = false; float lastRev_ = 0.0f;
    std::vector<tm3::ImpulseResponse> irs_; std::vector<std::string> irNames_;
    std::vector<float> revIn_, wetL_, wetR_, dlyL_, dlyR_; int dlyPos_ = 0;
    mpc::dsp::Biquad eqL_[3], eqR_[3]; float eqSet_[4] = { -999, -999, -999, -999 };
    bool lastPrev_ = false, lastNext_ = false;
    std::atomic<bool> patchNotify_{false}, namesNotify_{false}, stateLoaded_{false};
    bool padDown_[8] = {}; int padNotes_[8][6] = {}; int padCount_[8] = {}; int padHeld_[8] = {};
    struct Strum { int wait, note, vel, pad; };
    Strum strumQ_[48]; int strumN_ = 0;
    int chordKey_ = -1;

    // ---------------- filter envelope (block rate; it only moves the cutoff)
    float stepFenv(float& e, int& st, bool releasing, float t) const
    {
        if (releasing && st < 2) st = 2;
        if (st == 0) { e += t / std::max(fA_, 0.001f); if (e >= 1) { e = 1; st = 1; } }
        else if (st == 1) e += (fS_ - e) * (1.0f - std::exp(-t * 11.5f / std::max(fD_, 0.001f)));
        else e -= e * (1.0f - std::exp(-t * 11.5f / std::max(fR_, 0.001f)));
        return e;
    }

    // ---------------- browser
    char search_[25] = {}; std::atomic<int> searchLen_{0};
    static inline char low(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c; }
    bool matches(const std::string& name) const
    {
        const int n = searchLen_.load();
        if (n == 0) return true;
        const size_t L = name.size();
        for (size_t a = 0; a + (size_t)n <= L; ++a)
        {
            int k = 0;
            while (k < n && low(name[a + (size_t)k]) == search_[k]) ++k;
            if (k == n) return true;
        }
        return false;
    }
    // ---------------- browser (Romulus style: FAMILY | CATEGORY | SOUNDS, 16 sounds a page)
    static constexpr int kPage = 24;
    std::vector<int> fam_[8];
    static const char* famName(int f)
    {
        static const char* n[8] = {"All Sounds", "Keys", "Basses", "Synths & Pads", "Orchestral", "Guitars & Plucked", "Drums & FX", "Favorites"};
        return n[mpc::clamp(f, 0, 7)];
    }
    void buildFamilies()
    {
        static const char* groups[6][6] = {
            {"Pianos", "E Pianos", "Synth Pianos", "Organs", "Bells", nullptr},
            {"Basses", "Acoustic Basses", "Synth Basses", nullptr},
            {"Fast Synths", "Lead Synths", "Slow Synths", "Motion Pads", nullptr},
            {"Strings", "Choirs", "Brass", "Woodwinds", nullptr},
            {"Guitars", "Plucked", nullptr},
            {"Drum Kits", "Hits", "FX", nullptr}};
        for (auto& f : fam_) f.clear();
        for (int c = 0; c < (int)cats_.size(); ++c) fam_[0].push_back(c);
        for (int f = 0; f < 6; ++f)
            for (int k = 0; k < 6 && groups[f][k]; ++k)
                for (int c = 0; c < (int)cats_.size(); ++c)
                    if (cats_[(size_t)c].name == groups[f][k]) fam_[f + 1].push_back(c);
    }
    int famOf(int cat) const
    {
        for (int f = 1; f < 7; ++f) for (int c : fam_[f]) if (c == cat) return f;
        return 0;
    }
    int curFam() const { return mpc::clamp(getInt(kFamily), 0, 7); }
    static constexpr int kFavFam = 7;
    static int famBtnParam(int f) { return f < 7 ? kFamBtn1 + f : kFamBtn8; }
    // ---- favorites: one flag per sound, kept in Content/favorites.txt so they follow you to every project
    std::vector<int> catOff_; std::unique_ptr<std::atomic<uint8_t>[]> fav_; int nSounds_ = 0; std::atomic<bool> favDirty_{false};
    int flatOf(int cat, int num) const { return (cat >= 0 && cat < (int)catOff_.size()) ? catOff_[(size_t)cat] + num - 1 : -1; }
    bool isFav(int cat, int num) const { const int k = flatOf(cat, num); return fav_ && k >= 0 && k < nSounds_ && fav_[(size_t)k].load(); }
    int favCount() const { int n = 0; for (int k = 0; k < nSounds_; ++k) if (fav_[(size_t)k].load()) ++n; return n; }
    void loadFavorites()
    {
        catOff_.clear(); nSounds_ = 0;
        for (auto& c : cats_) { catOff_.push_back(nSounds_); nSounds_ += (int)c.patches.size(); }
        fav_.reset(new std::atomic<uint8_t>[(size_t)std::max(1, nSounds_)]);
        for (int k = 0; k < std::max(1, nSounds_); ++k) fav_[(size_t)k].store(0);
        std::string text;
        if (!mpc::readTextFile(mpc::contentPath("favorites.txt"), text)) return;
        size_t a = 0;
        while (a < text.size())
        {
            size_t b = text.find('\n', a); if (b == std::string::npos) b = text.size();
            std::string line = text.substr(a, b - a); a = b + 1;
            if (!line.empty() && line.back() == '\r') line.pop_back();
            const size_t t = line.find('\t'); if (t == std::string::npos) continue;
            const std::string cn = line.substr(0, t), pn = line.substr(t + 1);
            for (int c = 0; c < (int)cats_.size(); ++c) if (cats_[(size_t)c].name == cn)
                for (int p = 0; p < (int)cats_[(size_t)c].patches.size(); ++p) if (cats_[(size_t)c].patches[(size_t)p].name == pn) fav_[(size_t)flatOf(c, p + 1)].store(1);
        }
    }
    void saveFavorites()   // loader thread
    {
        favDirty_.store(false);
        std::string out;
        for (int c = 0; c < (int)cats_.size(); ++c)
            for (int p = 0; p < (int)cats_[(size_t)c].patches.size(); ++p)
                if (isFav(c, p + 1)) out += cats_[(size_t)c].name + "\t" + cats_[(size_t)c].patches[(size_t)p].name + "\n";
        if (FILE* f = std::fopen(mpc::contentPath("favorites.txt").c_str(), "wb")) { std::fwrite(out.data(), 1, out.size(), f); std::fclose(f); }
    }
    const std::vector<int>& famList() const { return fam_[curFam()]; }
    int browseCat() const { return cats_.empty() ? 0 : mpc::clamp(getInt(kBrowseCat), 0, (int)cats_.size() - 1); }
    static int rowParam(int r) { return r < 8 ? kRow1 + r : r < 16 ? kRow9 + (r - 8) : kRow17 + (r - 16); }
    static int rowBtnParam(int r) { return r < 8 ? kRowBtn1 + r : r < 16 ? kRowBtn9 + (r - 8) : kRowBtn17 + (r - 16); }
    // the sound list: a search over every category, or the sounds of the category being browsed
    int countList() const
    {
        if (cats_.empty()) return 0;
        if (searchLen_.load() == 0)
            return curFam() == kFavFam ? favCount() : (int)cats_[(size_t)browseCat()].patches.size();
        int c = 0;
        for (const CategoryInfo& ci : cats_) for (const PatchInfo& pi : ci.patches) if (matches(pi.name)) ++c;
        return c;
    }
    bool listItem(int idx, int& cat, int& num) const
    {
        if (cats_.empty() || idx < 0) return false;
        if (searchLen_.load() == 0 && curFam() == kFavFam)
        {
            int c = 0;
            for (int ci = 0; ci < (int)cats_.size(); ++ci)
                for (int pi = 0; pi < (int)cats_[(size_t)ci].patches.size(); ++pi)
                    if (isFav(ci, pi + 1)) { if (c == idx) { cat = ci; num = pi + 1; return true; } ++c; }
            return false;
        }
        if (searchLen_.load() == 0)
        {
            cat = browseCat(); num = idx + 1;
            return idx < (int)cats_[(size_t)cat].patches.size();
        }
        int c = 0;
        for (int ci = 0; ci < (int)cats_.size(); ++ci)
        {
            const auto& ps = cats_[(size_t)ci].patches;
            for (int pi = 0; pi < (int)ps.size(); ++pi)
                if (matches(ps[(size_t)pi].name)) { if (c == idx) { cat = ci; num = pi + 1; return true; } ++c; }
        }
        return false;
    }
    int curCat() const { return cats_.empty() ? 0 : mpc::clamp(getInt(kCategory), 0, (int)cats_.size() - 1); }
    int listTop() const
    {
        const int pages = std::max(1, (countList() + kPage - 1) / kPage);
        return mpc::clamp(getInt(kBrowseScroll) / kPage, 0, pages - 1) * kPage;
    }
    int catTop() const
    {
        const int n = (int)famList().size(), pages = std::max(1, (n + 7) / 8);
        return mpc::clamp(getInt(kCatScroll) / 8, 0, pages - 1) * 8;
    }
    std::string rowText(int r) const
    {
        int cat = 0, num = 0;
        if (!listItem(listTop() + r, cat, num))
            return (r == 0 && countList() == 0) ? std::string("no sounds match") : std::string();
        const std::string& nm = cats_[(size_t)cat].patches[(size_t)num - 1].name;
        char no[8]; std::snprintf(no, sizeof no, "%03d", num);
        std::string t = (searchLen_.load() > 0 || curFam() == kFavFam) ? nm + "  /  " + cats_[(size_t)cat].name : std::string(no) + "    " + nm;
        if (t.size() > 31) t = t.substr(0, 30) + "~";
        return t;
    }
    std::string catRowText(int r) const
    {
        if (curFam() == kFavFam) return r == 0 ? "Favorites  (" + std::to_string(favCount()) + ")" : std::string();
        const auto& fl = famList();
        const int k = catTop() + r;
        if (k < 0 || k >= (int)fl.size()) return std::string();
        const int c = fl[(size_t)k];
        std::string t = cats_[(size_t)c].name;
        if (t.size() > 20) t = t.substr(0, 19) + "~";
        return t + "  (" + std::to_string(cats_[(size_t)c].patches.size()) + ")";
    }
    std::string pageText(int top, int per, int count) const
    {
        const int pages = std::max(1, (count + per - 1) / per);
        return std::to_string(top / per + 1) + " / " + std::to_string(pages);
    }
    std::string hdrInfo() const
    {
        if (cats_.empty()) return "no sounds installed";
        const int c = curCat();
        const int n = (int)cats_[(size_t)c].patches.size();
        char b[96]; std::snprintf(b, sizeof b, "%s   %03d / %03d", cats_[(size_t)c].name.c_str(), mpc::clamp(getInt(kPatch), 1, std::max(1, n)), n);
        return b;
    }
    bool loading() const { return loadedKey_.load() != requestedKey() || pending_.load() != nullptr; }
    bool lastBtn_[kNumParams] = {};
    bool pressed(int i) { const bool d = getBool(i); const bool h = takeHit(i); const bool e = h || (d && !lastBtn_[i]); lastBtn_[i] = d; return e; }
    // rows are tap-to-toggle switches: answer the tap, then put the switch back
    bool tapped(int i) { const bool e = pressed(i); if (getBool(i)) { setNormalised(i, 0.0f); lastBtn_[i] = false; notify_[i].store(true); } return e; }
    void writeParam(int i, float plain) { setNormalised(i, param(i).toNormalised(plain)); notify_[i].store(true); }
    void nudge(int i) { setNormalised(i, std::fmod(get(i) + 0.37f, 1.0f)); notify_[i].store(true); }
    std::atomic<bool> notify_[kNumParams] = {};
    bool stateJust_ = false, lastSearchOn_ = false;
    int browseKey_ = -1, lastCatSeen_ = -1, lastCurKey_ = -1, lastLoading_ = -1;
    void clearSearch() { if (searchLen_.load() > 0) { searchLen_.store(0); nudge(kSearchDisp); } }
    void showCurrent()   // browse the category of the sound that is playing, on the page that holds it
    {
        if (curFam() == kFavFam && isFav(curCat(), getInt(kPatch)))   // stay in Favorites, on the page that holds it
        {
            int idx = 0;
            for (int ci = 0; ci < (int)cats_.size(); ++ci) for (int pi = 0; pi < (int)cats_[(size_t)ci].patches.size(); ++pi)
                if (isFav(ci, pi + 1)) { if (ci == curCat() && pi + 1 == getInt(kPatch)) { writeParam(kBrowseScroll, (float)(idx / kPage * kPage)); return; } ++idx; }
        }
        const int c = curCat();
        if (getInt(kBrowseCat) != c) writeParam(kBrowseCat, (float)c);
        const int f = curFam();
        bool inFam = false; for (int x : fam_[f]) if (x == c) inFam = true;
        if (!inFam) writeParam(kFamily, (float)famOf(c));
        const auto& fl = fam_[curFam()];
        for (int k = 0; k < (int)fl.size(); ++k) if (fl[(size_t)k] == c) { writeParam(kCatScroll, (float)(k / 8 * 8)); break; }
        writeParam(kBrowseScroll, (float)((getInt(kPatch) - 1) / kPage * kPage));
    }
    void browser()
    {
        bool searchChanged = false;
        // a category picked on its own (knob on the PLAY page): start at its first sound
        {
            const bool ph = patchHit_.exchange(false);
            if (catHit_.exchange(false) && curCat() != lastCatSeen_ && !ph) writeParam(kPatch, 1.0f);
            lastCatSeen_ = curCat();
        }
        for (int k = 0; k < 26; ++k)
            if (pressed(kKeyA + k)) { const int n = searchLen_.load(); if (n < 24) { search_[n] = (char)('a' + k); searchLen_.store(n + 1); searchChanged = true; } }
        if (pressed(kKeySpace)) { const int n = searchLen_.load(); if (n > 0 && n < 24 && search_[n - 1] != ' ') { search_[n] = ' '; searchLen_.store(n + 1); searchChanged = true; } }
        if (pressed(kKeyBack)) { const int n = searchLen_.load(); if (n > 0) { searchLen_.store(n - 1); searchChanged = true; } }
        if (pressed(kKeyClear)) { if (searchLen_.load() > 0) { searchLen_.store(0); searchChanged = true; } }
        if (searchChanged) { writeParam(kBrowseScroll, 0.0f); nudge(kSearchDisp); }
        // FAMILY
        // search on/off (the keyboard shows inside the pop-up); turning it off clears the text
        { const bool so = getBool(kSearchOn); if (!so && lastSearchOn_ && searchLen_.load() > 0) { searchLen_.store(0); searchChanged = true; } lastSearchOn_ = so; }
        if (searchChanged) { writeParam(kBrowseScroll, 0.0f); nudge(kSearchDisp); }
        for (int f = 0; f < 8; ++f)
            if (tapped(famBtnParam(f)))
            {
                writeParam(kFamily, (float)f); writeParam(kCatScroll, 0.0f);
                if (f == kFavFam) { writeParam(kBrowseScroll, 0.0f); clearSearch(); continue; }
                const auto& fl = fam_[f];
                bool has = false; for (int x : fl) if (x == browseCat()) has = true;
                if (!has && !fl.empty()) { writeParam(kBrowseCat, (float)fl[0]); writeParam(kBrowseScroll, 0.0f); }
                clearSearch();
            }
        // CATEGORY
        const int nfc = (int)famList().size();
        if (pressed(kCatUp)) writeParam(kCatScroll, (float)std::max(0, catTop() - 8));
        if (pressed(kCatDown)) writeParam(kCatScroll, (float)mpc::clamp(catTop() + 8, 0, std::max(0, (nfc - 1) / 8 * 8)));
        for (int r = 0; r < 8; ++r)
            if (tapped(kCatBtn1 + r))
            {
                const int k = catTop() + r;
                if (k < nfc && curFam() != kFavFam)
                {
                    const int c = famList()[(size_t)k];
                    writeParam(kBrowseCat, (float)c);
                    writeParam(kBrowseScroll, c == curCat() ? (float)((getInt(kPatch) - 1) / kPage * kPage) : 0.0f);
                    clearSearch();
                }
            }
        // SOUNDS
        const int cnt = countList();
        if (pressed(kPageUp)) writeParam(kBrowseScroll, (float)std::max(0, listTop() - kPage));
        if (pressed(kPageDown)) writeParam(kBrowseScroll, (float)mpc::clamp(listTop() + kPage, 0, std::max(0, (cnt - 1) / kPage * kPage)));
        for (int r = 0; r < kPage; ++r)
            if (tapped(rowBtnParam(r)))
            {
                int cat = 0, num = 0;
                if (listItem(listTop() + r, cat, num))
                {
                    if (cat != curCat()) writeParam(kCategory, (float)cat);
                    writeParam(kPatch, (float)num);
                    lastCurKey_ = requestedKey();        // picked from the list: leave the list where it is
                }
            }
        // favorite stars
        for (int r = 0; r < kPage; ++r)
            if (tapped(kFavBtn1 + r))
            {
                int cat = 0, num = 0;
                if (listItem(listTop() + r, cat, num)) { const int k = flatOf(cat, num); if (k >= 0 && k < nSounds_) { fav_[(size_t)k].store(fav_[(size_t)k].load() ? 0 : 1); favDirty_.store(true); browseKey_ = -3; } }
            }
        // the sound changed some other way (PREV/NEXT, SOUND knob, a program): follow it
        const int ck = requestedKey();
        if (stateJust_) { stateJust_ = false; lastCurKey_ = ck; }
        if (ck != lastCurKey_) { if (searchLen_.load() == 0) showCurrent(); lastCurKey_ = ck; }
        // lit rows
        {
            int sel = kPage;
            for (int r = 0; r < kPage; ++r) { int cat = 0, num = 0; if (listItem(listTop() + r, cat, num) && cat == curCat() && num == getInt(kPatch)) { sel = r; break; } }
            if (getInt(kPresetSel) != sel) writeParam(kPresetSel, (float)sel);
            int csel = 8;
            const auto& fl = famList();
            for (int r = 0; r < 8; ++r) { const int k = catTop() + r; if (k < (int)fl.size() && fl[(size_t)k] == browseCat()) { csel = r; break; } }
            if (curFam() == kFavFam) csel = 0;
            if (getInt(kCatSel) != csel) writeParam(kCatSel, (float)csel);
            for (int r = 0; r < kPage; ++r)
            {
                int cat = 0, num = 0;
                const bool on = listItem(listTop() + r, cat, num) && isFav(cat, num);
                if (getBool(kFavLit1 + r) != on) writeParam(kFavLit1 + r, on ? 1.0f : 0.0f);
            }
        }
        // refresh the text displays when anything they show changes (derived from the state, so a
        // re-opened project saves back identically)
        const int key = (int)((((uint32_t)browseCat() * 131u + (uint32_t)getInt(kPatch) * 7u + (uint32_t)curCat() * 4099u) * 977u + (uint32_t)listTop() * 31u
                               + (uint32_t)catTop() * 7u + (uint32_t)curFam() * 5003u + (uint32_t)searchLen_.load() * 1009u
                               + (uint32_t)(searchLen_.load() ? search_[searchLen_.load() - 1] : 0)) % 9973u);
        if (browseKey_ == -2) browseKey_ = key;
        if (key != browseKey_)
        {
            browseKey_ = key;
            for (int i = 0; i < kPage; ++i) { setNormalised(rowParam(i), (float)((key * 37 + i * 11) % 100) * 0.01f); notify_[rowParam(i)].store(true); }
            for (int i = 0; i < 8; ++i) { setNormalised(kCatRow1 + i, (float)((key * 53 + i * 13) % 100) * 0.01f); notify_[kCatRow1 + i].store(true); }
            setNormalised(kCatPage, (float)((key * 17) % 100) * 0.01f); notify_[kCatPage].store(true);
            setNormalised(kPresetPage, (float)((key * 19) % 100) * 0.01f); notify_[kPresetPage].store(true);
            setNormalised(kHdrInfo, (float)((key * 23) % 100) * 0.01f); notify_[kHdrInfo].store(true);
        }
        const int ld = loading() ? 1 : 0;
        if (ld != lastLoading_) { lastLoading_ = ld; setNormalised(kStatus, ld ? 1.0f : 0.0f); notify_[kStatus].store(true); }
    }

    // ---------------- chord pads
    void chordNotes(int pad, int* out, int& n) const
    {
        static const int scales[5][7] = {{0, 2, 4, 5, 7, 9, 11}, {0, 2, 3, 5, 7, 8, 10}, {0, 2, 3, 5, 7, 9, 10},
                                         {0, 2, 4, 5, 7, 9, 10}, {0, 2, 3, 5, 7, 8, 11}};
        const int sc = mpc::clamp(getInt(kChordScale), 0, 4), type = mpc::clamp(getInt(kChordType), 0, 5);
        const int base = 60 + getInt(kChordKey) + 12 * getInt(kChordOct) + (pad == 7 ? 12 : 0);
        const int deg = pad % 7;
        auto step = [&](int k) { const int d = deg + k; return scales[sc][d % 7] + 12 * (d / 7); };
        n = 0;
        switch (type)
        {
            case 0: for (int k : {0, 2, 4}) out[n++] = base + step(k); break;
            case 1: for (int k : {0, 2, 4, 6}) out[n++] = base + step(k); break;
            case 2: for (int k : {0, 2, 4, 6, 8}) out[n++] = base + step(k); break;
            case 3: for (int k : {0, 1, 4}) out[n++] = base + step(k); break;
            case 4: for (int k : {0, 3, 4}) out[n++] = base + step(k); break;
            default:   // open "spread" voicing: low root, 5th, 3rd and 7th on top
                out[n++] = base + step(0) - 12; out[n++] = base + step(4) - 12; out[n++] = base + step(2);
                out[n++] = base + step(6); break;
        }
        for (int i = 0; i < n; ++i) out[i] = mpc::clamp(out[i], 0, 127);
    }
    std::string chordName(int pad) const
    {
        static const char* nm[12] = {"C", "C#", "D", "Eb", "E", "F", "F#", "G", "Ab", "A", "Bb", "B"};
        int nt[6]; int n = 0; chordNotes(pad, nt, n);
        const int type = mpc::clamp(getInt(kChordType), 0, 5);
        const int root = type == 5 ? nt[0] + 12 : nt[0];
        int iv[6]; for (int i = 0; i < n; ++i) iv[i] = ((nt[i] - root) % 12 + 12) % 12;
        auto has = [&](int x) { for (int i = 0; i < n; ++i) if (iv[i] == x) return true; return false; };
        std::string q;
        if (type == 3) q = has(1) ? "sus(b2)" : "sus2";
        else if (type == 4) q = has(5) && has(6) ? "sus4(b5)" : has(6) ? "sus(#4)" : "sus4";
        else
        {
            const bool mi = has(3), dim = has(6) && !has(7), aug = has(8) && !has(7) && has(4);
            const bool sev = type == 1 || type == 2 || type == 5;
            const bool maj7 = has(11), min7 = has(10), dim7 = has(9) && dim;
            if (!sev) q = dim ? "dim" : aug ? "aug" : mi ? "m" : "";
            else if (dim) q = dim7 ? "dim7" : "m7b5";
            else if (mi) q = maj7 ? "mMaj7" : "m7";
            else q = maj7 ? "maj7" : min7 ? "7" : "";
            if (type == 2 && !q.empty())
            {
                if (has(1)) q += "(b9)";
                else { const size_t k = q.find('7'); if (k != std::string::npos) q.replace(k, 1, "9"); }
            }
        }
        return std::string(nm[((root % 12) + 12) % 12]) + q;
    }
    void chordPads(int frames)
    {
        // chord names follow key / scale / type / octave
        const int key = getInt(kChordKey) | getInt(kChordScale) << 4 | getInt(kChordType) << 8 | (getInt(kChordOct) + 4) << 12;
        if (stateLoaded_.exchange(false))
        {
            chordKey_ = key;                               // names were saved with the project
            for (int p = 0; p < 8; ++p) padDown_[p] = getBool(kPad1 + p);
            for (int i = 0; i < kNumParams; ++i) lastBtn_[i] = getBool(i);
            browseKey_ = -2;                               // re-derived below without a change
        }
        if (key != chordKey_)
        {
            chordKey_ = key;
            for (int i = 0; i < 8; ++i)
            {
                // the value only has to change when the chords change; deriving it from the settings
                // (not counting up) keeps saved projects identical when they are re-opened
                setNormalised(kChordName1 + i, (float)((key * 37 + i * 11) % 100) * 0.01f);
            }
            namesNotify_.store(true);
        }
        const int padVel = mpc::clamp(getInt(kPadVel), 1, 127);
        const int strum = (int)(get(kStrum) * 0.001f * sr_);
        if (!getBool(kPadTrig)) for (int p = 0; p < 8; ++p) if (hwHeld_[p]) hwPad(p, false, 0);
        for (int p = 0; p < 8; ++p)
        {
            const bool tapped = takeHit(kPad1 + p);
            bool d = getBool(kPad1 + p) || tapped;
            if (padDown_[p] && tapped && padHeld_[p] > 0) { padHeld_[p] = 0; }   // re-tap while a short tap still rings: restart
            if (padDown_[p] && !d && padHeld_[p] < (int)(0.12f * sr_)) { padHeld_[p] += frames; continue; }
            if (padDown_[p]) padHeld_[p] += frames;
            if (d == padDown_[p]) continue;
            padDown_[p] = d;
            if (d)
            {
                padHeld_[p] = 0;
                const int vel = hwVel_[p] > 0 ? hwVel_[p] : padVel;   // the MPC pad's own velocity
                hwVel_[p] = 0;
                int nt[6], n = 0; chordNotes(p, nt, n);
                padCount_[p] = n;
                for (int i = 0; i < n; ++i)
                {
                    padNotes_[p][i] = nt[i];
                    if (strum > 0 && i > 0 && strumN_ < 48) strumQ_[strumN_++] = {strum * i, nt[i], vel, p};
                    else keyDown(nt[i], vel);
                }
            }
            else
            {
                for (int i = 0; i < strumN_;) if (strumQ_[i].pad == p) strumQ_[i] = strumQ_[--strumN_]; else ++i;
                for (int i = 0; i < padCount_[p]; ++i)
                {
                    const int note = padNotes_[p][i];
                    bool other = false;                         // another pad still holds this note
                    for (int q = 0; q < 8 && !other; ++q)
                        if (q != p && padDown_[q]) for (int k = 0; k < padCount_[q]; ++k) if (padNotes_[q][k] == note) { other = true; break; }
                    if (!other) keyUp(note);
                }
                padCount_[p] = 0;
            }
        }
        for (int i = 0; i < strumN_;)
        {
            strumQ_[i].wait -= frames;
            if (strumQ_[i].wait <= 0) { keyDown(strumQ_[i].note, strumQ_[i].vel); strumQ_[i] = strumQ_[--strumN_]; }
            else ++i;
        }
    }
    SynthVoice synth_[kSynthVoices];
    float morph_ = 0, wave_ = 0.5f, detune_ = 0.25f, ftype_ = 0, mRate_ = 0.4f, mDepth_ = 0, mPh_ = 0; int oscOct_ = 0;
    mpc::dsp::DelayLine chorusL_, chorusR_;
    float chorusPh_ = 0;
};

MPC_PLUGIN_ENTRY(FX8)
