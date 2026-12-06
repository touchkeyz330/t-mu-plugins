// PlayerJr.cpp - "Player Jr.": a free one-shot player for the MPC built around DJ Idea's
// "The Player Essentials" (50 sounds from the Player VST 2 library).
//
// SPDX-License-Identifier: MIT
//
// Pages: PLAYER (category / sound / volume / pan / ADSR, mono, glide, kit mode)
//        TONE   (filter, drive, tuning, velocity, bend)
//        SPACE  (reverb, tempo delay, width)
//        MOTION (vibrato, tempo wobble on the filter, tempo tremolo)
// Sounds: Content/index.txt  "Category<TAB>Name<TAB>file<TAB>root note<TAB>kit(0/1)"

#include "mpc_plugin.h"
#include "dsp/math.h"
#include "dsp/svf.h"
#include "dsp/adsr.h"
#include "dsp/tempo.h"
#include "dsp/wav.h"
#include <atomic>
#include <thread>
#include <chrono>
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

namespace {

struct Sound { std::string cat, name; int root = 60; bool kit = false; double rate = 44100; std::vector<float> L, R; };
struct Category { std::string name; std::vector<int> sounds; };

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


std::vector<std::string> split(const std::string& s, char c) { std::vector<std::string> out; std::string cur; for (char ch : s) { if (ch == c) { out.push_back(cur); cur.clear(); } else if (ch != '\r') cur += ch; } out.push_back(cur); return out; }

} // namespace

class PlayerJr : public mpc::Plugin
{
public:
    enum Params
    {
        // PLAYER
        kVolume, kCategory, kSound, kPan, kAttack, kDecay, kSustain, kRelease, kMono, kGlide, kGlideTime, kKit, kKitStart,
        kPrev, kNext, kCount, kStatus,
        // TONE
        kCutoff, kReso, kDrive, kTone, kTune, kFine, kVelSens, kBend,
        // SPACE
        kRevMix, kRevSize, kRevDamp, kDlyTime, kDlyFb, kDlyMix, kDlyPing, kWidth,
        // MOTION
        kVibRate, kVibDepth, kVibDelay, kWobDiv, kWobDepth, kWobShape, kTremDiv, kTremDepth,
        kNumParams
    };

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo i;
        i.name = "Player Jr"; i.vendor = "Meltdown Empire";
        i.uniqueId = MPC_FOURCC('P', 'j', 'R', '1');
        i.version = 1000; i.isInstrument = true; i.numInputs = 0; i.numOutputs = 2;
        return i;
    }

    PlayerJr() : mpc::Plugin(makeInfo())
    {
        loadIndex();
        using namespace mpc;
        std::vector<std::string> catNames; for (auto& c : cats_) catNames.push_back(c.name);
        if (catNames.empty()) catNames.push_back("(no sounds)");
        int maxN = 1; for (auto& c : cats_) maxN = std::max(maxN, (int)c.sounds.size());
        const std::vector<std::string> divs = {"1/32", "1/16T", "1/16", "1/8T", "1/8", "1/8D", "1/4T", "1/4", "1/4D", "1/2", "1 bar", "2 bars"};
        addParam(floatParam("vol", "Volume", -40.0f, 6.0f, 0.0f, "dB", 1));
        addParam(choiceParam("cat", "Category", catNames, defaultCat()));
        addParam(intParam("sound", "Sound", 1, maxN, 1));
        addParam(floatParam("pan", "Pan", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(floatParam("atk", "Attack", 0.0f, 2000.0f, 0.0f, "ms", 0, 0.35f));
        addParam(floatParam("dec", "Decay", 10.0f, 10000.0f, 10000.0f, "ms", 0, 0.35f));
        addParam(floatParam("sus", "Sustain", 0.0f, 100.0f, 100.0f, "%", 0));
        addParam(floatParam("rel", "Release", 5.0f, 5000.0f, 180.0f, "ms", 0, 0.35f));
        addParam(boolParam("mono", "Mono", false));
        addParam(boolParam("glide", "Glide", false));
        addParam(floatParam("glidet", "Glide Time", 5.0f, 1000.0f, 120.0f, "ms", 0, 0.4f));
        addParam(boolParam("kit", "Kit Mode", false));
        addParam(intParam("kitstart", "Kit Start", 0, 112, 36));
        addParam(boolParam("prev", "Prev Sound", false));
        addParam(boolParam("next", "Next Sound", false));
        addParam(floatParam("count", "Sound Count", 0.0f, 1.0f, 0.0f, "", 2));
        addParam(floatParam("status", "Play Status", 0.0f, 1.0f, 0.0f, "", 2));
        addParam(logParam("cutoff", "Cutoff", 40.0f, 20000.0f, 20000.0f, "Hz", 0));
        addParam(floatParam("reso", "Resonance", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("drive", "Drive", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("tone", "Tone", -100.0f, 100.0f, 0.0f, "", 0));
        addParam(intParam("tune", "Tune", -24, 24, 0, "st"));
        addParam(floatParam("fine", "Fine", -100.0f, 100.0f, 0.0f, "ct", 0));
        addParam(floatParam("velsens", "Velocity", 0.0f, 100.0f, 70.0f, "%", 0));
        addParam(intParam("bend", "Bend Range", 0, 24, 2, "st"));
        addParam(floatParam("revmix", "Reverb", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("revsize", "Room Size", 0.0f, 100.0f, 50.0f, "%", 0));
        addParam(floatParam("revdamp", "Rev Tone", 0.0f, 100.0f, 50.0f, "%", 0));
        addParam(choiceParam("dlytime", "Delay Time", divs, 5));
        addParam(floatParam("dlyfb", "Feedback", 0.0f, 90.0f, 35.0f, "%", 0));
        addParam(floatParam("dlymix", "Delay", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(boolParam("dlyping", "Ping-Pong", true));
        addParam(floatParam("width", "Width", 0.0f, 200.0f, 100.0f, "%", 0));
        addParam(logParam("vibrate", "Vib Rate", 0.1f, 12.0f, 5.5f, "Hz", 1));
        addParam(floatParam("vibdepth", "Vib Depth", 0.0f, 100.0f, 0.0f, "ct", 0));
        addParam(floatParam("vibdelay", "Vib Delay", 0.0f, 2000.0f, 250.0f, "ms", 0, 0.5f));
        addParam(choiceParam("wobdiv", "Wobble Rate", divs, 4));
        addParam(floatParam("wobdepth", "Wobble", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(choiceParam("wobshape", "Wobble Shape", {"Sine", "Triangle", "Saw Down", "Square"}, 0));
        addParam(choiceParam("tremdiv", "Trem Rate", divs, 4));
        addParam(floatParam("tremdepth", "Tremolo", 0.0f, 100.0f, 0.0f, "%", 0));
        if (numParams() != kNumParams) mpc::log("PlayerJr: parameter count mismatch (%d vs %d)", numParams(), (int)kNumParams);
        // one program per sound, so the MPC's preset browser lists all 50
        for (int c = 0; c < (int)cats_.size(); ++c)
            for (int k = 0; k < (int)cats_[(size_t)c].sounds.size(); ++k)
            {
                std::vector<float> v((size_t)numParams());
                for (int i = 0; i < numParams(); ++i) v[(size_t)i] = param(i).def;
                v[kCategory] = (float)c; v[kSound] = (float)(k + 1);
                const Sound& s = sounds_[(size_t)cats_[(size_t)c].sounds[(size_t)k]];
                if (s.cat == "Bass" || s.cat == "808") { v[kMono] = 1; v[kGlide] = s.name.find("Slide") != std::string::npos ? 1.0f : 0.0f; }
                addProgram((s.cat + " - " + s.name).c_str(), std::move(v));
            }
    }
    ~PlayerJr() override { stopNotifier(); }

    void prepare(double sr, int) override
    {
        sr_ = (float)sr;
        for (auto& v : voices_) { v.env.setSampleRate(sr); v.fl.setSampleRate(sr); v.fr.setSampleRate(sr); }
        reverb_.prepare(sr);
        dlyL_.assign((size_t)(sr * 8.5) + 8, 0.0f); dlyR_.assign(dlyL_.size(), 0.0f); dlyPos_ = 0;
        limRel_ = std::exp(-1.0f / (0.15f * sr_));
        reset();
        startNotifier();
    }
    void reset() override
    {
        for (auto& v : voices_) { v.on = false; v.env.reset(); v.fl.reset(); v.fr.reset(); }
        reverb_.clear(); std::fill(dlyL_.begin(), dlyL_.end(), 0.0f); std::fill(dlyR_.begin(), dlyR_.end(), 0.0f);
        held_ = 0; bend_ = 0; limGain_ = 1; limEnv_ = 0;
    }
    void saveExtraState(std::vector<uint8_t>& out) override { out = {'P', 'J', 'R', 1}; }
    void loadExtraState(const uint8_t*, size_t) override { stateLoaded_.store(true); }

    void parameterChanged(int index, float plain) override
    {
        if ((index == kPrev || index == kNext) && plain >= 0.5f && !selfWrite_) hit_[index].store(true);
        if (index == kCategory && !selfWrite_) catHit_.store(true);
        if (index == kSound) soundHit_.store(true);
        if (index == kCategory || index == kSound || index == kMono || index == kGlide || index == kKit) for (int i : {kCount, kStatus}) notify_[i].store(true);
    }

    bool formatValue(int index, float plain, std::string& out) override
    {
        if (index == kSound) { const Sound* s = soundAt(getInt(kCategory), (int)std::lround(plain)); out = s ? s->name : "-"; return true; }
        if (index == kCount)
        {
            const int c = mpc::clamp(getInt(kCategory), 0, std::max(0, (int)cats_.size() - 1));
            const int n = cats_.empty() ? 0 : (int)cats_[(size_t)c].sounds.size();
            out = std::to_string(mpc::clamp(getInt(kSound), 1, std::max(1, n))) + " / " + std::to_string(n) + "   (" + std::to_string(sounds_.size()) + " sounds)";
            return true;
        }
        if (index == kStatus)
        {
            std::string t = getBool(kMono) ? "MONO" : "POLY";
            if (getBool(kGlide)) t += "  -  GLIDE";
            if (getBool(kKit)) t += "  -  KIT ON";
            out = t; return true;
        }
        if (index == kPan) { const int p = (int)std::lround(plain); out = p == 0 ? "C" : (p < 0 ? "L" + std::to_string(-p) : "R" + std::to_string(p)); return true; }
        if (index == kCutoff && plain > 19500.0f) { out = "Open"; return true; }
        if (index == kDecay && plain > 9900.0f) { out = "Full"; return true; }
        if (index == kTone) { const int t = (int)std::lround(plain); out = t == 0 ? "Flat" : (t < 0 ? "Dark " + std::to_string(-t) : "Bright " + std::to_string(t)); return true; }
        if (index == kKitStart) { static const char* nn[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"}; const int v = (int)std::lround(plain); out = std::string(nn[v % 12]) + std::to_string(v / 12 - 2); return true; }
        return false;
    }

    void process(mpc::ProcessContext& ctx) override
    {
        bpm_ = (ctx.transport.valid && ctx.transport.tempoValid && ctx.transport.bpm > 20) ? (float)ctx.transport.bpm : 120.0f;
        if (ctx.transport.valid && ctx.transport.playing && ctx.transport.ppqValid) { ppq_ = ctx.transport.ppqPos; ppqValid_ = true; } else ppqValid_ = false;
        controls();
        float* L = ctx.outputs[0];
        float* R = ctx.numOutputs > 1 ? ctx.outputs[1] : ctx.outputs[0];
        const int n = ctx.numFrames;
        std::memset(L, 0, sizeof(float) * (size_t)n); if (R != L) std::memset(R, 0, sizeof(float) * (size_t)n);
        int pos = 0;
        for (int e = 0; e < ctx.numMidiEvents; ++e)
        {
            const mpc::MidiEvent& ev = ctx.midi[e];
            if (ev.sampleOffset > pos) { render(L, R, pos, ev.sampleOffset); pos = ev.sampleOffset; }
            midi(ev);
        }
        render(L, R, pos, n);
        effects(L, R, n);
    }

private:
    // ---------------------------------------------------------------- sounds
    std::vector<Sound> sounds_; std::vector<Category> cats_;
    void loadIndex()
    {
        std::string text;
        if (!mpc::readTextFile(mpc::contentPath("index.txt"), text)) { mpc::log("PlayerJr: no Content/index.txt"); return; }
        for (const std::string& line : split(text, '\n'))
        {
            const auto f = split(line, '\t');
            if (f.size() < 5 || f[0].empty()) continue;
            Sound s; s.cat = f[0]; s.name = f[1]; s.root = std::atoi(f[3].c_str()); s.kit = f[4] == "1";
            dsp::WavData w;
            if (!dsp::loadWav(mpc::contentPath(f[2]), w) || w.numFrames() < 2) { mpc::log("PlayerJr: missing %s", f[2].c_str()); continue; }
            s.rate = w.sampleRate; s.L = std::move(w.channels[0]); s.R = w.numChannels() > 1 ? std::move(w.channels[1]) : s.L;
            int ci = -1; for (int c = 0; c < (int)cats_.size(); ++c) if (cats_[(size_t)c].name == s.cat) ci = c;
            if (ci < 0) { cats_.push_back({s.cat, {}}); ci = (int)cats_.size() - 1; }
            cats_[(size_t)ci].sounds.push_back((int)sounds_.size());
            sounds_.push_back(std::move(s));
        }
        for (const Sound& s : sounds_) if (s.kit) kitList_.push_back((int)(&s - sounds_.data()));
    }
    int defaultCat() const { for (int c = 0; c < (int)cats_.size(); ++c) if (cats_[(size_t)c].name == "Bass") return c; return 0; }
    const Sound* soundAt(int cat, int num) const
    {
        if (cats_.empty()) return nullptr;
        const Category& c = cats_[(size_t)mpc::clamp(cat, 0, (int)cats_.size() - 1)];
        if (c.sounds.empty()) return nullptr;
        return &sounds_[(size_t)c.sounds[(size_t)mpc::clamp(num, 1, (int)c.sounds.size()) - 1]];
    }
    int curSound() const
    {
        const Sound* s = soundAt(getInt(kCategory), getInt(kSound));
        return s ? (int)(s - sounds_.data()) : -1;
    }
    std::vector<int> kitList_;

    // ---------------------------------------------------------------- controls (audio thread)
    std::atomic<bool> hit_[kNumParams] = {}; std::atomic<bool> catHit_{false}, soundHit_{false}, stateLoaded_{false};
    std::atomic<bool> notify_[kNumParams] = {};
    bool selfWrite_ = false, lastPrev_ = false, lastNext_ = false;
    void writeParam(int i, float plain) { selfWrite_ = true; setNormalised(i, param(i).toNormalised(plain)); selfWrite_ = false; notify_[i].store(true); }
    void controls()
    {
        if (stateLoaded_.exchange(false)) { hit_[kPrev].store(false); hit_[kNext].store(false); catHit_.store(false); soundHit_.store(false); lastPrev_ = getBool(kPrev); lastNext_ = getBool(kNext); }
        // a category picked on its own: start at its first sound
        const bool sh = soundHit_.exchange(false);
        if (catHit_.exchange(false) && !sh) writeParam(kSound, 1.0f);
        const bool pv = getBool(kPrev), nx = getBool(kNext);
        const bool goPrev = hit_[kPrev].exchange(false) || (pv && !lastPrev_), goNext = hit_[kNext].exchange(false) || (nx && !lastNext_);
        lastPrev_ = pv; lastNext_ = nx;
        if ((goPrev || goNext) && !cats_.empty())
        {
            int c = mpc::clamp(getInt(kCategory), 0, (int)cats_.size() - 1);
            int s = getInt(kSound) + (goNext ? 1 : -1);
            if (s > (int)cats_[(size_t)c].sounds.size()) { c = (c + 1) % (int)cats_.size(); s = 1; }
            if (s < 1) { c = (c + (int)cats_.size() - 1) % (int)cats_.size(); s = (int)cats_[(size_t)c].sounds.size(); }
            if (c != getInt(kCategory)) writeParam(kCategory, (float)c);
            writeParam(kSound, (float)s);
        }
        // per-block settings
        mono_ = getBool(kMono); glide_ = getBool(kGlide); kit_ = getBool(kKit);
        glideCoef_ = 1.0f - std::exp(-1.0f / (std::max(5.0f, get(kGlideTime)) * 0.001f * sr_ / 3.0f));
        const float a = get(kAttack), d = get(kDecay), su = get(kSustain) * 0.01f, r = get(kRelease);
        for (auto& v : voices_) v.env.set(std::max(0.5f, a), d, d > 9900.0f ? 1.0f : su, r);
        tune_ = (float)getInt(kTune) + get(kFine) * 0.01f;
        velSens_ = get(kVelSens) * 0.01f;
        const float p = get(kPan) * 0.01f; panL_ = std::cos((p + 1.0f) * 0.7853982f) * 1.4142f; panR_ = std::sin((p + 1.0f) * 0.7853982f) * 1.4142f;
        cutoff_ = get(kCutoff); reso_ = get(kReso) * 0.01f;
    }

    // ---------------------------------------------------------------- voices
    struct Voice
    {
        bool on = false; int snd = -1, note = -1; double pos = 0; float pitch = 0, target = 0, vel = 1, age = 0; bool kitHit = false; uint32_t order = 0;
        mpc::dsp::ADSR env; mpc::dsp::SVF fl, fr;
    };
    static constexpr int kVoices = 16;
    Voice voices_[kVoices]; uint32_t counter_ = 0;
    int heldNotes_[16] = {}; int held_ = 0; float bend_ = 0;
    bool mono_ = false, glide_ = false, kit_ = false; float glideCoef_ = 0.01f, tune_ = 0, velSens_ = 0.7f, panL_ = 1, panR_ = 1, cutoff_ = 20000, reso_ = 0;
    Voice& freeVoice()
    {
        for (auto& v : voices_) if (!v.on) return v;
        Voice* o = &voices_[0];
        for (auto& v : voices_) if (v.order < o->order) o = &v;
        return *o;
    }
    void startVoice(int snd, int note, int vel, bool kitHit, float fromPitch = -999)
    {
        Voice& v = freeVoice();
        v.on = true; v.snd = snd; v.note = note; v.pos = 0; v.kitHit = kitHit; v.order = ++counter_; v.age = 0;
        v.target = (float)note; v.pitch = fromPitch > -900 ? fromPitch : (float)note;
        v.vel = 1.0f - velSens_ + velSens_ * (vel / 127.0f);
        v.env.reset(); v.env.noteOn(); v.fl.reset(); v.fr.reset();
    }
    Voice* monoVoice() { Voice* m = nullptr; for (auto& v : voices_) if (v.on && !v.kitHit && v.env.isHeld() && (!m || v.order > m->order)) m = &v; return m; }
    void noteOn(int note, int vel)
    {
        if (kit_ && !kitList_.empty() && note >= getInt(kKitStart) && note < getInt(kKitStart) + (int)kitList_.size())
        {
            const int snd = kitList_[(size_t)(note - getInt(kKitStart))];
            for (auto& v : voices_) if (v.on && v.kitHit && v.note == note) v.env.noteOff();      // re-hit: let the old one go
            startVoice(snd, note, vel, true); return;
        }
        const int snd = curSound(); if (snd < 0) return;
        if (held_ < 16) heldNotes_[held_++] = note;
        if (mono_)
        {
            Voice* m = monoVoice();
            if (m && glide_) { m->target = (float)note; m->note = note; return; }       // legato slide: the West Coast glide
            const float from = (m && glide_) ? m->pitch : -999;
            for (auto& v : voices_) if (v.on && !v.kitHit) v.env.noteOff();
            startVoice(snd, note, vel, false, from);
            return;
        }
        startVoice(snd, note, vel, false);
    }
    void noteOff(int note)
    {
        for (auto& v : voices_) if (v.on && v.kitHit && v.note == note) { /* one-shots ring out */ }
        int k = -1; for (int i = 0; i < held_; ++i) if (heldNotes_[i] == note) k = i;
        if (k >= 0) { for (int i = k; i + 1 < held_; ++i) heldNotes_[i] = heldNotes_[i + 1]; --held_; }
        if (mono_)
        {
            Voice* m = monoVoice();
            if (m && m->note == note)
            {
                if (held_ > 0 && glide_) { m->note = heldNotes_[held_ - 1]; m->target = (float)m->note; }   // slide back to the key still held
                else m->env.noteOff();
            }
            return;
        }
        for (auto& v : voices_) if (v.on && !v.kitHit && v.note == note && v.env.isHeld()) v.env.noteOff();
    }
    void midi(const mpc::MidiEvent& e)
    {
        if (e.isNoteOn()) noteOn(e.note(), e.velocity());
        else if (e.isNoteOff()) noteOff(e.note());
        else if (e.isPitchBend()) bend_ = (float)e.pitchBend() / 8192.0f;
        else if (e.isAllNotesOff()) { for (auto& v : voices_) v.env.noteOff(); held_ = 0; }
    }

    // ---------------------------------------------------------------- render
    float vibPh_ = 0, wobPh_ = 0, tremPh_ = 0;
    static float shape(int sh, float ph)   // ph 0..1 -> -1..1
    {
        switch (sh) { case 1: return 4.0f * std::fabs(ph - 0.5f) - 1.0f; case 2: return 1.0f - 2.0f * ph; case 3: return ph < 0.5f ? 1.0f : -1.0f; default: return std::sin(6.2831853f * ph); }
    }
    float divHz(int idx) const
    {
        static const float beats[12] = {0.125f, 1.0f / 6.0f, 0.25f, 1.0f / 3.0f, 0.5f, 0.75f, 2.0f / 3.0f, 1.0f, 1.5f, 2.0f, 4.0f, 8.0f};
        return bpm_ / 60.0f / beats[mpc::clamp(idx, 0, 11)];
    }
    void render(float* L, float* R, int start, int end)
    {
        if (end <= start) return;
        const float vibHz = get(kVibRate), vibCt = get(kVibDepth), vibDelay = get(kVibDelay) * 0.001f;
        const float wobHz = divHz(getInt(kWobDiv)), wobD = get(kWobDepth) * 0.01f; const int wobSh = getInt(kWobShape);
        const float tremHz = divHz(getInt(kTremDiv)), tremD = get(kTremDepth) * 0.01f;
        const float bendSt = bend_ * (float)getInt(kBend);
        const float dt = 1.0f / sr_;
        for (int i0 = start; i0 < end; i0 += 32)
        {
            const int i1 = std::min(end, i0 + 32), n = i1 - i0;
            // LFOs at control rate (tempo-locked to the song when it plays)
            float wPh, tPh;
            if (ppqValid_) { const double beatsNow = ppq_ + (double)i0 * bpm_ / 60.0 / sr_; wPh = (float)std::fmod(beatsNow * wobHz * 60.0 / bpm_, 1.0); tPh = (float)std::fmod(beatsNow * tremHz * 60.0 / bpm_, 1.0); }
            else { wobPh_ = std::fmod(wobPh_ + wobHz * n * dt, 1.0f); tremPh_ = std::fmod(tremPh_ + tremHz * n * dt, 1.0f); wPh = wobPh_; tPh = tremPh_; }
            vibPh_ = std::fmod(vibPh_ + vibHz * n * dt, 1.0f);
            const float vib = std::sin(6.2831853f * vibPh_);
            const float wob = shape(wobSh, wPh);
            const float trem = 1.0f - tremD * (0.5f - 0.5f * std::sin(6.2831853f * tPh));
            const float fc = mpc::clamp(cutoff_ * std::exp2(wob * wobD * 3.0f), 30.0f, 0.45f * sr_);
            const bool filt = fc < 19000.0f || reso_ > 0.01f;
            for (auto& v : voices_)
            {
                if (!v.on) continue;
                const Sound& s = sounds_[(size_t)v.snd];
                const long len = (long)s.L.size();
                // pitch: glide toward the target, vibrato after its delay
                for (int k = 0; k < n; ++k) v.pitch += (v.target - v.pitch) * (glide_ ? glideCoef_ : 1.0f);
                v.age += n * dt;
                const float vibAmt = v.age > vibDelay ? std::min(1.0f, (v.age - vibDelay) * 4.0f) : 0.0f;
                const float semis = v.kitHit ? tune_ : (v.pitch - (float)s.root + tune_ + bendSt + vib * vibCt * 0.01f * vibAmt);
                const double step = s.rate / (double)sr_ * std::exp2((double)semis / 12.0);
                if (filt) { v.fl.set(fc, reso_ * 0.95f); v.fr.set(fc, reso_ * 0.95f); }
                for (int i = i0; i < i1; ++i)
                {
                    const float e = v.env.process();
                    if (!v.env.isActive()) { v.on = false; break; }
                    const long ip = (long)v.pos;
                    if (ip + 2 >= len) { v.on = false; break; }
                    const float t = (float)(v.pos - (double)ip);
                    const long a = ip > 0 ? ip - 1 : 0;
                    float l = herm(s.L[(size_t)a], s.L[(size_t)ip], s.L[(size_t)ip + 1], s.L[(size_t)ip + 2], t);
                    float r = herm(s.R[(size_t)a], s.R[(size_t)ip], s.R[(size_t)ip + 1], s.R[(size_t)ip + 2], t);
                    const long left = len - ip; if (left < 256) { const float f = (float)left / 256.0f; l *= f; r *= f; }
                    if (filt) { l = v.fl.process(l, mpc::dsp::SVF::Mode::Lowpass); r = v.fr.process(r, mpc::dsp::SVF::Mode::Lowpass); }
                    const float g = e * v.vel * trem * 0.7f;
                    L[i] += l * g * panL_; R[i] += r * g * panR_;
                    v.pos += step;
                }
            }
        }
    }
    static inline float herm(float xm1, float x0, float x1, float x2, float t)
    {
        const float c = (x1 - xm1) * 0.5f, v = x0 - x1, w = c + v, a = w + v + (x2 - x0) * 0.5f, b = w + a;
        return ((a * t - b) * t + c) * t + x0;
    }

    // ---------------------------------------------------------------- effects
    FdnReverb reverb_;
    std::vector<float> dlyL_, dlyR_; int dlyPos_ = 0;
    float sr_ = 44100, bpm_ = 120; double ppq_ = 0; bool ppqValid_ = false;
    float toneLp_[2] = {}, gain_ = 1, limEnv_ = 0, limGain_ = 1, limRel_ = 0.9998f;
    void effects(float* L, float* R, int n)
    {
        // drive
        const float drv = get(kDrive) * 0.01f;
        if (drv > 0.001f)
        {
            const float pre = 1.0f + drv * drv * 20.0f, make = std::pow(pre, -0.6f);
            for (int i = 0; i < n; ++i) { L[i] = std::tanh(L[i] * pre) * make; R[i] = std::tanh(R[i] * pre) * make; }
        }
        // tone tilt around 800 Hz
        const float tone = get(kTone) * 0.01f;
        if (std::fabs(tone) > 0.005f)
        {
            const float a = 1.0f - std::exp(-6.2831853f * 800.0f / sr_);
            const float lo = 1.0f - 0.6f * tone, hi = 1.0f + 0.6f * tone;
            for (int i = 0; i < n; ++i)
            {
                toneLp_[0] += (L[i] - toneLp_[0]) * a; toneLp_[1] += (R[i] - toneLp_[1]) * a;
                L[i] = toneLp_[0] * lo + (L[i] - toneLp_[0]) * hi; R[i] = toneLp_[1] * lo + (R[i] - toneLp_[1]) * hi;
            }
        }
        // delay (tempo), ping-pong or stereo
        const float dMix = get(kDlyMix) * 0.01f, dFb = get(kDlyFb) * 0.01f; const bool ping = getBool(kDlyPing);
        const int dn = (int)dlyL_.size();
        if (dn > 8)
        {
            const int ds = mpc::clamp((int)(sr_ / divHz(getInt(kDlyTime))), 1, dn - 2);
            for (int i = 0; i < n; ++i)
            {
                int rp = dlyPos_ - ds; if (rp < 0) rp += dn;
                const float yl = dlyL_[(size_t)rp], yr = dlyR_[(size_t)rp];
                const float inL = L[i] * (dMix > 0.001f ? 1.0f : 0.0f), inR = R[i] * (dMix > 0.001f ? 1.0f : 0.0f);
                if (ping) { dlyL_[(size_t)dlyPos_] = 0.5f * (inL + inR) + yr * dFb; dlyR_[(size_t)dlyPos_] = yl * dFb; }
                else { dlyL_[(size_t)dlyPos_] = inL + yl * dFb; dlyR_[(size_t)dlyPos_] = inR + yr * dFb; }
                L[i] += yl * dMix; R[i] += yr * dMix;
                if (++dlyPos_ >= dn) dlyPos_ = 0;
            }
        }
        // reverb
        const float rev = get(kRevMix) * 0.01f;
        reverb_.setSize(get(kRevSize) * 0.01f); reverb_.damp = 0.1f + 0.8f * (1.0f - get(kRevDamp) * 0.01f);
        if (rev > 0.001f || revTail_ > 0)
        {
            if (rev > 0.001f) revTail_ = (int)(sr_ * 8.0f); else revTail_ -= n;
            for (int i = 0; i < n; ++i) { float rl, rr; reverb_.process(0.5f * (L[i] + R[i]) * (rev > 0.001f ? 1.0f : 0.0f), rl, rr); L[i] += rl * rev; R[i] += rr * rev; }
        }
        // width (mid/side)
        const float w = get(kWidth) * 0.01f;
        if (std::fabs(w - 1.0f) > 0.01f)
            for (int i = 0; i < n; ++i) { const float m = 0.5f * (L[i] + R[i]), s = 0.5f * (L[i] - R[i]) * w; L[i] = m + s; R[i] = m - s; }
        // volume + limiter
        const float g = std::pow(10.0f, get(kVolume) / 20.0f);
        for (int i = 0; i < n; ++i)
        {
            gain_ += (g - gain_) * 0.002f;
            float l = L[i] * gain_, r = R[i] * gain_;
            const float pk = std::max(std::fabs(l), std::fabs(r));
            limEnv_ = std::max(pk, limEnv_ * limRel_);
            const float tgt = limEnv_ > 0.89f ? 0.89f / limEnv_ : 1.0f;
            limGain_ = tgt < limGain_ ? tgt : limGain_ + (tgt - limGain_) * 0.0008f;
            l *= limGain_; r *= limGain_;
            L[i] = std::fabs(l) < 1e-20f ? 0.0f : l; R[i] = std::fabs(r) < 1e-20f ? 0.0f : r;
        }
    }
    int revTail_ = 0;

    // ---------------------------------------------------------------- tells the screen when the text displays change
    std::thread notifier_; std::atomic<bool> running_{false};
    void startNotifier()
    {
        if (running_.exchange(true)) return;
        notifier_ = std::thread([this] {
            while (running_.load())
            {
                for (int i = 0; i < kNumParams; ++i) if (notify_[i].exchange(false)) notifyHostParameterChanged(i);
                std::this_thread::sleep_for(std::chrono::milliseconds(15));
            }
        });
    }
    void stopNotifier() { if (running_.exchange(false) && notifier_.joinable()) notifier_.join(); }
};

MPC_PLUGIN_ENTRY(PlayerJr)
