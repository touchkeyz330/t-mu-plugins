// ms_instruments.h - Melt Station's instruments.
//
// SPDX-License-Identifier: MIT
//
// An instrument is a set of mono sample regions (key range, velocity range, root key, loop).
// Two sources:
//   1. BUILT-IN: original multisamples synthesized here when the instrument is chosen
//      (FM e-piano, felt piano, choir, strings, kalimba, sub boom, bells). Nothing is shipped
//      as files and nothing is taken from any other product.
//   2. YOUR OWN: any folder holding an .sfz file or WAV files, in a "T-MU Instruments" or
//      "Melt Station Instruments" folder on any drive, or in the plugin's Content/Instruments.
//      WAV names may carry the root note ("Piano C3.wav", "Bass_F#2.wav", "60.wav").
// Everything here runs on Melt Station's worker thread, never in process().

#pragma once
#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <string>
#include <vector>
#if defined(_WIN32)
#include <filesystem>
#else
#include <dirent.h>
#include <sys/stat.h>
#endif
#include "dsp/wav.h"

namespace ms {

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

struct Region
{
    int lo = 0, hi = 127, lovel = 0, hivel = 127, root = 60;
    float tuneCents = 0, gain = 1;
    int buf = 0;
    long loopStart = -1, loopEnd = -1;
};

struct Instrument
{
    std::string name;
    std::vector<std::vector<float>> bufs;
    std::vector<float> rates;
    std::vector<Region> regions;
    bool ok() const { return !regions.empty(); }
    // the region for a key / velocity: exact match, else the nearest root
    int find(int key, int vel) const
    {
        int best = -1, bestD = 1000;
        for (int i = 0; i < (int)regions.size(); ++i)
        {
            const Region& r = regions[(size_t)i];
            if (key >= r.lo && key <= r.hi && vel >= r.lovel && vel <= r.hivel) return i;
            const int d = std::abs(key - r.root) + ((vel >= r.lovel && vel <= r.hivel) ? 0 : 200);
            if (d < bestD) { bestD = d; best = i; }
        }
        return best;
    }
};

// ------------------------------------------------------------------ small file helpers
inline std::string lower(std::string s) { for (char& c : s) c = (char)std::tolower((unsigned char)c); return s; }
inline bool endsWith(const std::string& s, const char* e) { const size_t n = std::strlen(e); return s.size() >= n && lower(s.substr(s.size() - n)) == e; }

inline std::vector<std::string> listDir(const std::string& dir, bool wantDirs)
{
    std::vector<std::string> out;
#if defined(_WIN32)
    std::error_code ec;
    for (auto& e : std::filesystem::directory_iterator(std::filesystem::u8path(dir), ec))
    {
        const std::string n = e.path().filename().u8string();
        if (n.empty() || n[0] == '.') continue;
        if (e.is_directory(ec) == wantDirs) out.push_back(n);
    }
#else
    DIR* d = opendir(dir.c_str());
    if (!d) return out;
    while (dirent* e = readdir(d))
    {
        const std::string n = e->d_name;
        if (n.empty() || n[0] == '.') continue;
        struct stat st;
        if (stat((dir + "/" + n).c_str(), &st) != 0) continue;
        if (S_ISDIR(st.st_mode) == wantDirs) out.push_back(n);
    }
    closedir(d);
#endif
    std::sort(out.begin(), out.end(), [](const std::string& a, const std::string& b) { return lower(a) < lower(b); });
    return out;
}

inline bool readFile(const std::string& path, std::vector<uint8_t>& out)
{
#if defined(_WIN32)
    std::FILE* f = _wfopen(std::filesystem::u8path(path).wstring().c_str(), L"rb");
#else
    std::FILE* f = std::fopen(path.c_str(), "rb");
#endif
    if (!f) return false;
    std::fseek(f, 0, SEEK_END);
    const long n = std::ftell(f);
    std::fseek(f, 0, SEEK_SET);
    if (n <= 0 || n > 400L * 1024 * 1024) { std::fclose(f); return false; }
    out.resize((size_t)n);
    const bool ok = std::fread(out.data(), 1, (size_t)n, f) == (size_t)n;
    std::fclose(f);
    return ok;
}

// mono float data for one sample file
inline bool loadMono(const std::string& path, std::vector<float>& mono, float& rate)
{
    std::vector<uint8_t> bytes;
    if (!readFile(path, bytes)) return false;
    dsp::WavData w;
    if (!dsp::parseWav(bytes, w) || w.channels.empty() || w.channels[0].empty()) return false;
    const size_t n = w.channels[0].size();
    mono.assign(n, 0.0f);
    for (const auto& ch : w.channels) for (size_t i = 0; i < n && i < ch.size(); ++i) mono[i] += ch[i] / (float)w.channels.size();
    rate = (float)w.sampleRate;
    return true;
}

// "C3", "F#2", "Bb4", "c-1", or a MIDI number -> key (C3 = 60, the MPC / Akai convention)
inline int parseKey(const std::string& s)
{
    if (s.empty()) return -1;
    if (std::isdigit((unsigned char)s[0])) { const int v = std::atoi(s.c_str()); return v >= 0 && v <= 127 ? v : -1; }
    static const int base[7] = { 9, 11, 0, 2, 4, 5, 7 };          // a b c d e f g
    const char c = (char)std::tolower((unsigned char)s[0]);
    if (c < 'a' || c > 'g') return -1;
    int k = base[c - 'a'];
    size_t i = 1;
    if (i < s.size() && (s[i] == '#' || s[i] == 's')) { ++k; ++i; }
    else if (i < s.size() && s[i] == 'b' && i + 1 < s.size() && (std::isdigit((unsigned char)s[i + 1]) || s[i + 1] == '-')) { --k; ++i; }
    if (i >= s.size()) return -1;
    int oct = std::atoi(s.c_str() + i);
    if (!(std::isdigit((unsigned char)s[i]) || s[i] == '-')) return -1;
    const int key = (oct + 2) * 12 + k;
    return key >= 0 && key <= 127 ? key : -1;
}

// the root note written in a file name, or -1
inline int keyFromName(const std::string& stem)
{
    // look at each token split by space, _, -, .
    std::vector<std::string> tok; std::string cur;
    for (char ch : stem) { if (ch == ' ' || ch == '_' || ch == '.' || ch == '(' || ch == ')') { if (!cur.empty()) tok.push_back(cur); cur.clear(); } else cur += ch; }
    if (!cur.empty()) tok.push_back(cur);
    for (int i = (int)tok.size() - 1; i >= 0; --i)
    {
        const std::string& t = tok[(size_t)i];
        if (t.size() >= 2 && t.size() <= 4 && std::isalpha((unsigned char)t[0]))
        { const int k = parseKey(t); if (k >= 0) return k; }
        if (t.size() <= 3 && std::all_of(t.begin(), t.end(), [](char c) { return std::isdigit((unsigned char)c); }))
        { const int k = std::atoi(t.c_str()); if (k >= 12 && k <= 120) return k; }
    }
    return -1;
}

// ------------------------------------------------------------------ SFZ
inline bool loadSfz(const std::string& file, Instrument& inst, std::string& err)
{
    std::vector<uint8_t> bytes;
    if (!readFile(file, bytes)) { err = "can't read the .sfz"; return false; }
    std::string text(bytes.begin(), bytes.end());
    const size_t sl = file.find_last_of("/\\");
    const std::string dir = sl == std::string::npos ? "." : file.substr(0, sl);
    // strip comments
    std::string clean; clean.reserve(text.size());
    for (size_t i = 0; i < text.size(); ++i)
    {
        if (text[i] == '/' && i + 1 < text.size() && text[i + 1] == '/') { while (i < text.size() && text[i] != '\n') ++i; clean += '\n'; continue; }
        if (text[i] == '/' && i + 1 < text.size() && text[i + 1] == '*') { i += 2; while (i + 1 < text.size() && !(text[i] == '*' && text[i + 1] == '/')) ++i; ++i; continue; }
        clean += text[i] == '\r' || text[i] == '\t' ? ' ' : text[i];
    }
    std::map<std::string, std::string> global, group, region, control;
    std::string section;
    std::map<std::string, int> bufOf;
    auto flush = [&]()
    {
        if (section != "region") return;
        std::map<std::string, std::string> o = control;
        for (auto& kv : global) o[kv.first] = kv.second;
        for (auto& kv : group) o[kv.first] = kv.second;
        for (auto& kv : region) o[kv.first] = kv.second;
        if (!o.count("sample")) return;
        std::string s = o["default_path"] + o["sample"];
        for (char& c : s) if (c == '\\') c = '/';
        const std::string path = s.size() && s[0] == '/' ? s : dir + "/" + s;
        if (!bufOf.count(path))
        {
            std::vector<float> mono; float rate = 44100;
            if (!loadMono(path, mono, rate)) return;
            bufOf[path] = (int)inst.bufs.size();
            inst.bufs.push_back(std::move(mono)); inst.rates.push_back(rate);
        }
        Region r;
        r.buf = bufOf[path];
        auto key = [&](const char* k, int def) { return o.count(k) ? std::max(0, std::min(127, parseKey(o[k]) >= 0 ? parseKey(o[k]) : def)) : def; };
        if (o.count("key")) r.lo = r.hi = r.root = key("key", 60);
        r.lo = key("lokey", r.lo); r.hi = key("hikey", r.hi);
        r.root = key("pitch_keycenter", o.count("key") ? r.root : (o.count("lokey") || o.count("hikey") ? (r.lo + r.hi) / 2 : 60));
        r.lovel = o.count("lovel") ? std::atoi(o["lovel"].c_str()) : 0;
        r.hivel = o.count("hivel") ? std::atoi(o["hivel"].c_str()) : 127;
        r.tuneCents = (float)std::atof(o["tune"].c_str()) + 100.0f * (float)std::atof(o["transpose"].c_str());
        r.gain = o.count("volume") ? std::pow(10.0f, (float)std::atof(o["volume"].c_str()) / 20.0f) : 1.0f;
        const std::string lm = o["loop_mode"];
        if (lm == "loop_continuous" || lm == "loop_sustain")
        {
            r.loopStart = o.count("loop_start") ? std::atol(o["loop_start"].c_str()) : (o.count("loopstart") ? std::atol(o["loopstart"].c_str()) : 0);
            r.loopEnd = o.count("loop_end") ? std::atol(o["loop_end"].c_str()) : (o.count("loopend") ? std::atol(o["loopend"].c_str()) : (long)inst.bufs[(size_t)r.buf].size() - 1);
            if (r.loopEnd <= r.loopStart + 8 || r.loopEnd >= (long)inst.bufs[(size_t)r.buf].size()) r.loopStart = r.loopEnd = -1;
        }
        inst.regions.push_back(r);
        if (inst.regions.size() > 2000) return;
    };
    size_t i = 0;
    while (i < clean.size())
    {
        while (i < clean.size() && (clean[i] == ' ' || clean[i] == '\n')) ++i;
        if (i >= clean.size()) break;
        if (clean[i] == '<')
        {
            const size_t e = clean.find('>', i);
            if (e == std::string::npos) break;
            flush();
            section = lower(clean.substr(i + 1, e - i - 1));
            if (section == "group") group.clear();
            if (section == "global") { global.clear(); group.clear(); }
            region.clear();
            i = e + 1;
            continue;
        }
        const size_t eq = clean.find('=', i);
        if (eq == std::string::npos) break;
        const std::string name = lower(clean.substr(i, eq - i));
        size_t v = eq + 1, end = v;
        // a value runs to the end of the line or to the next "name=" / "<"
        while (end < clean.size() && clean[end] != '\n' && clean[end] != '<')
        {
            if (clean[end] == ' ')
            {
                size_t k = end + 1; while (k < clean.size() && clean[k] == ' ') ++k;
                size_t m = k; while (m < clean.size() && (std::isalnum((unsigned char)clean[m]) || clean[m] == '_')) ++m;
                if (m < clean.size() && clean[m] == '=' && m > k) break;
            }
            ++end;
        }
        std::string value = clean.substr(v, end - v);
        while (!value.empty() && value.back() == ' ') value.pop_back();
        auto& target = section == "region" ? region : section == "group" ? group : section == "control" ? control : global;
        target[name] = value;
        i = end;
    }
    flush();
    if (inst.regions.empty()) { err = "no samples it could open"; return false; }
    return true;
}

} // namespace ms
#include "ms_formats.h"
namespace ms {

// ------------------------------------------------------------------ a folder of WAVs
inline bool loadWavFolder(const std::string& dir, Instrument& inst, std::string& err)
{
    struct F { std::string path; int root; };
    std::vector<F> files;
    for (const std::string& n : listDir(dir, false))
        if (endsWith(n, ".wav")) files.push_back({ dir + "/" + n, keyFromName(n.substr(0, n.size() - 4)) });
    if (files.empty()) { err = "no instrument files inside"; return false; }
    if (files.size() > 128) files.resize(128);
    const bool named = std::all_of(files.begin(), files.end(), [](const F& f) { return f.root >= 0; });
    if (!named)
    {   // no notes in the names: one file plays across the keyboard; several spread one per key from C3
        for (size_t k = 0; k < files.size(); ++k) files[k].root = files.size() == 1 ? 60 : (int)std::min<size_t>(127, 60 + k);
    }
    std::sort(files.begin(), files.end(), [](const F& a, const F& b) { return a.root < b.root; });
    for (size_t k = 0; k < files.size(); ++k)
    {
        std::vector<float> mono; float rate = 44100;
        if (!loadMono(files[k].path, mono, rate)) continue;
        Region r;
        r.buf = (int)inst.bufs.size();
        r.root = files[k].root;
        std::vector<uint8_t> bytes;
        if (readFile(files[k].path, bytes))
        {
            const SmplInfo si = readSmpl(bytes);
            if (si.root >= 0) r.root = si.root;                                       // the WAV's own root is the surest
            else if (named) r.root = fixOctave(mono, rate, r.root);                    // note name: check its octave
            r.loopStart = si.loopStart; r.loopEnd = si.loopEnd;
            if (r.loopStart < 0 || r.loopEnd <= r.loopStart + 8 || r.loopEnd >= (long)mono.size()) r.loopStart = r.loopEnd = -1;
        }
        inst.bufs.push_back(std::move(mono)); inst.rates.push_back(rate);
        inst.regions.push_back(r);
    }
    if (inst.regions.empty()) { err = "no WAVs it could open"; return false; }
    if (inst.regions.size() > 1 && named)
        for (size_t k = 0; k < inst.regions.size(); ++k)
        {
            Region& r = inst.regions[k];
            r.lo = k == 0 ? 0 : (inst.regions[k - 1].root + r.root) / 2 + 1;
            r.hi = k + 1 == inst.regions.size() ? 127 : (r.root + inst.regions[k + 1].root) / 2;
        }
    else if (inst.regions.size() > 1)
        for (auto& r : inst.regions) r.lo = r.hi = r.root;              // a kit: one sound per key
    return true;
}

// ------------------------------------------------------------------ built-in instruments (synthesized)
// sine/cos rotor: a cheap, exact oscillator for additive synthesis
struct Rotor
{
    double c = 1, s = 0, kc = 1, ks = 0;
    void set(double w) { kc = std::cos(w); ks = std::sin(w); }
    inline double next() { const double nc = c * kc - s * ks; s = s * kc + c * ks; c = nc; return s; }
    void renorm() { const double m = 1.0 / std::sqrt(c * c + s * s); c *= m; s *= m; }
};
struct Rng { uint32_t s = 0x1234567u; inline float next() { s ^= s << 13; s ^= s >> 17; s ^= s << 5; return (float)(int32_t)s * (1.0f / 2147483648.0f); } };

enum BuiltIn { B_GLASS_EP, B_FELT_KEYS, B_AIR_CHOIR, B_SILK_STRINGS, B_KALIMBA, B_SUB_BOOM, B_BELL_TINES, B_COUNT };
inline const char* builtInName(int b)
{
    static const char* n[B_COUNT] = { "Glass EP", "Felt Keys", "Air Choir", "Silk Strings", "Kalimba", "Sub Boom", "Bell Tines" };
    return b >= 0 && b < B_COUNT ? n[b] : "";
}

// cross-fade the end of the loop into the audio just before its start, so it loops without a click
inline void makeLoop(std::vector<float>& x, long ls, long le, long xf)
{
    for (long i = 0; i < xf; ++i)
    {
        const float t = (float)i / (float)xf;
        const long a = le - xf + i, b = ls - xf + i;
        if (a < 0 || b < 0) continue;
        x[(size_t)a] = x[(size_t)a] * (1.0f - t) + x[(size_t)b] * t;
    }
}
inline void normalise(std::vector<float>& x, float peak)
{
    float m = 1e-6f; for (float v : x) m = std::max(m, std::fabs(v));
    const float g = peak / m; for (float& v : x) v *= g;
}

inline std::vector<float> renderBuiltIn(int which, int root, float sr, long& ls, long& le)
{
    const double f = 440.0 * std::pow(2.0, (root - 69) / 12.0);
    const double nyq = sr * 0.45;
    ls = le = -1;
    Rng rng; rng.s ^= (uint32_t)(root * 2654435761u);
    auto out = [&](double secs) { return std::vector<float>((size_t)(secs * sr), 0.0f); };
    switch (which)
    {
        case B_GLASS_EP:
        {   // two-operator FM tine: bright strike that mellows, a short metallic tine on top
            auto x = out(3.0);
            const double decay = 1.6 * std::pow(220.0 / f, 0.35);
            double pc = 0, pm = 0, pt = 0;
            for (size_t i = 0; i < x.size(); ++i)
            {
                const double t = i / (double)sr;
                const double idx = 1.9 * std::exp(-t / 0.45) + 0.35;
                const double mod = std::sin(pm) * idx;
                double y = std::sin(pc + mod);
                y += 0.10 * std::sin(pt) * std::exp(-t / 0.025);
                const double env = std::min(1.0, t / 0.002) * std::exp(-t / decay);
                x[i] = (float)(y * env);
                pc += 2 * M_PI * f / sr; pm += 2 * M_PI * f / sr; pt += 2 * M_PI * std::min(f * 14.0, nyq) / sr;
            }
            normalise(x, 0.8f);
            return x;
        }
        case B_FELT_KEYS:
        {   // stretched partials of a struck string, damped by felt, with a soft hammer thump
            auto x = out(3.5);
            const int N = std::max(1, std::min(24, (int)(nyq / f)));
            std::vector<Rotor> r((size_t)N); std::vector<double> a((size_t)N), dk((size_t)N);
            for (int n = 1; n <= N; ++n)
            {
                const double fn = n * f * std::sqrt(1.0 + 0.0004 * n * n);
                if (fn > nyq) { a[(size_t)n - 1] = 0; continue; }
                r[(size_t)n - 1].set(2 * M_PI * fn / sr);
                a[(size_t)n - 1] = 1.0 / std::pow(n, 1.4) * (n == 1 ? 1.0 : 0.8);
                dk[(size_t)n - 1] = std::exp(-(0.55 + 0.45 * n) * std::pow(f / 261.0, 0.25) / sr);
            }
            float lp = 0;
            for (size_t i = 0; i < x.size(); ++i)
            {
                double y = 0;
                for (int n = 0; n < N; ++n) { y += r[(size_t)n].next() * a[(size_t)n]; a[(size_t)n] *= dk[(size_t)n]; }
                if ((i & 1023) == 0) for (auto& q : r) q.renorm();
                const double t = i / (double)sr;
                lp += (rng.next() - lp) * 0.05f;
                y += lp * 0.6 * std::exp(-t / 0.006);
                x[i] = (float)(y * std::min(1.0, t / 0.003));
            }
            normalise(x, 0.8f);
            return x;
        }
        case B_AIR_CHOIR:
        case B_SILK_STRINGS:
        {   // an ensemble of voices: harmonics shaped by formants (choir) or a bright body (strings),
            // each voice with its own slow vibrato, then looped
            const bool choir = which == B_AIR_CHOIR;
            const double secs = 2.6;
            auto x = out(secs);
            const int voices = choir ? 3 : 4;
            const int N = std::max(1, std::min(choir ? 36 : 40, (int)(nyq / (f * 1.01))));
            auto formant = [&](double fr)
            {
                if (!choir) return std::pow(std::max(1.0, fr / 300.0), -0.55) * (1.0 + 0.6 * std::exp(-std::pow((fr - 450) / 250, 2)) + 0.4 * std::exp(-std::pow((fr - 2500) / 600, 2)));
                static const double F[3] = { 700, 1220, 2600 }, B[3] = { 130, 140, 200 }, G[3] = { 1.0, 0.5, 0.25 };
                double g = 0.02;
                for (int k = 0; k < 3; ++k) g += G[k] / (1.0 + std::pow((fr - F[k]) / B[k], 2));
                return g;
            };
            for (int v = 0; v < voices; ++v)
            {
                const double det = std::pow(2.0, ((v - (voices - 1) * 0.5) * (choir ? 7.0 : 9.0)) / 1200.0);
                const double vibHz = (choir ? 4.8 : 5.4) + 0.37 * v, vibDepth = choir ? 0.0045 : 0.0035;
                std::vector<double> ph((size_t)N, 0.0), amp((size_t)N);
                for (int n = 1; n <= N; ++n) { ph[(size_t)n - 1] = rng.next() * M_PI; amp[(size_t)n - 1] = (1.0 / n) * formant(n * f * det); }
                double vp = rng.next() * M_PI;
                // each harmonic is a rotating phasor (two multiplies a sample, no sin()):
                // fast enough to build these on the MPC in a moment
                std::vector<float> pc((size_t)N), ps((size_t)N);
                for (int n = 0; n < N; ++n) { pc[(size_t)n] = (float)std::cos(ph[(size_t)n]); ps[(size_t)n] = (float)std::sin(ph[(size_t)n]); }
                for (size_t i = 0; i < x.size(); i += 64)
                {
                    const double fv = f * det * (1.0 + vibDepth * std::sin(vp));
                    vp += 2 * M_PI * vibHz * 64 / sr;
                    const size_t end = std::min(x.size(), i + 64);
                    // the fundamental's step, then each harmonic's step by repeated rotation
                    const double w1 = 2 * M_PI * fv / sr;
                    const float k1c = (float)std::cos(w1), k1s = (float)std::sin(w1);
                    float kc = k1c, ks = k1s;
                    for (int n = 1; n <= N; ++n)
                    {
                        if (n * fv > nyq) break;
                        float c = pc[(size_t)n - 1], sn = ps[(size_t)n - 1];
                        const float a = (float)amp[(size_t)n - 1];
                        for (size_t j = i; j < end; ++j) { const float nc = c * kc - sn * ks; sn = sn * kc + c * ks; c = nc; x[j] += a * sn; }
                        const float m = 1.0f / std::sqrt(c * c + sn * sn);
                        pc[(size_t)n - 1] = c * m; ps[(size_t)n - 1] = sn * m;
                        const float nkc = kc * k1c - ks * k1s; ks = ks * k1c + kc * k1s; kc = nkc;   // next harmonic's step
                    }
                }
            }
            float lp = 0;
            for (size_t i = 0; i < x.size(); ++i)
            {   // a breath of air
                lp += (rng.next() - lp) * (choir ? 0.25f : 0.1f);
                x[i] += lp * (choir ? 0.05f : 0.02f);
                const double t = i / (double)sr;
                x[i] *= (float)std::min(1.0, t / 0.08);
            }
            ls = (long)(0.7 * sr); le = (long)(2.5 * sr);
            makeLoop(x, ls, le, (long)(0.25 * sr));
            normalise(x, 0.7f);
            return x;
        }
        case B_KALIMBA:
        {   // a plucked metal tine: three modes, a fast click
            auto x = out(2.2);
            const double ratios[3] = { 1.0, 5.93, 13.2 }, amps[3] = { 1.0, 0.22, 0.06 }, dec[3] = { 1.1, 0.14, 0.04 };
            for (size_t i = 0; i < x.size(); ++i)
            {
                const double t = i / (double)sr;
                double y = 0;
                for (int k = 0; k < 3; ++k)
                    if (f * ratios[k] < nyq) y += amps[k] * std::sin(2 * M_PI * f * ratios[k] * t) * std::exp(-t / (dec[k] * std::pow(330.0 / f, 0.3)));
                y += rng.next() * 0.25 * std::exp(-t / 0.002);
                x[i] = (float)(y * std::min(1.0, t / 0.0008));
            }
            normalise(x, 0.8f);
            return x;
        }
        case B_SUB_BOOM:
        {   // an 808-style boom: pitch drop into a long sine, a little saturation
            auto x = out(2.4);
            double ph = 0;
            for (size_t i = 0; i < x.size(); ++i)
            {
                const double t = i / (double)sr;
                const double fr = f * (1.0 + 1.6 * std::exp(-t / 0.035));
                ph += 2 * M_PI * fr / sr;
                const double env = std::min(1.0, t / 0.001) * std::exp(-t / 1.1);
                x[i] = (float)std::tanh(std::sin(ph) * 1.6 * env) ;
            }
            normalise(x, 0.85f);
            return x;
        }
        case B_BELL_TINES:
        default:
        {   // an inharmonic bell: partials with their own decays
            auto x = out(4.0);
            const double ratios[8] = { 0.5, 1.0, 1.19, 1.51, 2.0, 2.52, 2.66, 3.01 };
            const double amps[8] = { 0.35, 1.0, 0.55, 0.45, 0.4, 0.25, 0.2, 0.15 };
            const double dec[8] = { 2.6, 2.2, 1.6, 1.2, 0.9, 0.6, 0.5, 0.35 };
            Rotor r[8]; double a[8], dk[8];
            for (int k = 0; k < 8; ++k)
            {
                r[k].set(2 * M_PI * f * ratios[k] / sr); r[k].c = std::cos((double)k); r[k].s = std::sin((double)k);
                a[k] = f * ratios[k] < nyq ? amps[k] : 0.0;
                dk[k] = std::exp(-1.0 / (dec[k] * std::pow(440.0 / f, 0.3) * sr));
            }
            for (size_t i = 0; i < x.size(); ++i)
            {
                double y = 0;
                for (int k = 0; k < 8; ++k) { y += r[k].next() * a[k]; a[k] *= dk[k]; }
                if ((i & 1023) == 0) for (auto& q : r) q.renorm();
                x[i] = (float)(y * std::min(1.0, i / (0.001 * sr)));
            }
            normalise(x, 0.75f);
            return x;
        }
    }
}

inline Instrument makeBuiltIn(int which)
{
    Instrument inst;
    inst.name = builtInName(which);
    const float sr = 44100.0f;
    std::vector<int> roots;
    for (int k = 24; k <= 96; k += 6) roots.push_back(k);
    for (size_t k = 0; k < roots.size(); ++k)
    {
        long ls, le;
        inst.bufs.push_back(renderBuiltIn(which, roots[k], sr, ls, le));
        inst.rates.push_back(sr);
        Region r;
        r.buf = (int)k; r.root = roots[k];
        r.lo = k == 0 ? 0 : roots[k] - 2;
        r.hi = k + 1 == roots.size() ? 127 : roots[k] + 3;
        r.loopStart = ls; r.loopEnd = le;
        inst.regions.push_back(r);
    }
    return inst;
}

// ------------------------------------------------------------------ the list of instruments
enum Kind { K_BUILTIN, K_SFZ, K_WAVS, K_SF2, K_XPM, K_DSP };
struct Entry { std::string name, path; int builtIn = -1; bool sfz = false; int kind = K_BUILTIN, preset = 0; };

// one folder (or the root itself): an .sfz, .dspreset or .xpm program, SoundFont presets, or WAVs
inline void scanFolder(const std::string& dir, const std::string& label, std::vector<Entry>& out, bool wavsToo)
{
    static std::map<std::string, std::vector<std::string>> sf2Cache;     // SoundFont preset names, read once per file
    const auto files = listDir(dir, false);
    bool program = false;
    for (const std::string& f : files)
    {
        Entry e;
        const std::string stem = f.substr(0, f.find_last_of('.'));
        if (endsWith(f, ".sfz")) { e.kind = K_SFZ; e.sfz = true; }
        else if (endsWith(f, ".dspreset")) e.kind = K_DSP;
        else if (endsWith(f, ".xpm")) e.kind = K_XPM;
        else if (endsWith(f, ".sf2"))
        {
            const std::string path = dir + "/" + f;
            auto it = sf2Cache.find(path);
            if (it == sf2Cache.end()) it = sf2Cache.emplace(path, sf2::presetNames(path)).first;
            for (int k = 0; k < (int)it->second.size(); ++k)
            {
                Entry pe; pe.kind = K_SF2; pe.path = path; pe.preset = k;
                pe.name = stem + ": " + it->second[(size_t)k];
                out.push_back(pe);
                if (out.size() >= 1000) return;
            }
            program = true;
            continue;
        }
        else continue;
        e.path = dir + "/" + f;
        e.name = label.empty() ? stem : (files.size() > 1 && (stem != label) ? label + ": " + stem : label);
        out.push_back(e);
        program = true;
        if (out.size() >= 1000) return;
    }
    if (!program && wavsToo)
        for (const std::string& f : files)
            if (endsWith(f, ".wav")) { Entry e; e.kind = K_WAVS; e.path = dir; e.name = label; out.push_back(e); break; }
}

inline std::vector<Entry> scanInstruments(const std::vector<std::string>& roots)
{
    std::vector<Entry> out;
    for (int b = 0; b < B_COUNT; ++b) { Entry e; e.name = builtInName(b); e.builtIn = b; out.push_back(e); }
    for (const std::string& root : roots)
    {
        scanFolder(root, "", out, false);                                  // files right in the folder
        for (const std::string& d : listDir(root, true))
        {
            scanFolder(root + "/" + d, d, out, true);
            if (out.size() >= 1000) return out;
        }
    }
    return out;
}

inline bool loadEntry(const Entry& e, Instrument& inst, std::string& err)
{
    if (e.builtIn >= 0) { inst = makeBuiltIn(e.builtIn); return true; }
    inst = Instrument();
    inst.name = e.name;
    switch (e.kind)
    {
        case K_SFZ: return loadSfz(e.path, inst, err);
        case K_SF2: return sf2::load(e.path, e.preset, inst, err);
        case K_XPM: return loadXpm(e.path, inst, err);
        case K_DSP: return loadDsPreset(e.path, inst, err);
        default:    return loadWavFolder(e.path, inst, err);
    }
}

} // namespace ms
