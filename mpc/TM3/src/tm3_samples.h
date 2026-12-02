// tm3_samples.h - loads TM3's sounds from the plugin's Content/ folder.
//
//   Content/Multisamples/index.txt                 category|name per line (order = menu order)
//   Content/Multisamples/<category>/<name>/map.txt file|root note|velocity low|velocity high|round robin
//   Content/Multisamples/<category>/<name>/*.wav   16-bit (or 24-bit) WAV, mono or stereo
//   Content/IR/index.txt                    one impulse response file name per line
//   Content/IR/*.wav
//
// Multisamples are loaded by TM3's loader thread when a layer selects them (never on the
// audio thread) and kept in memory as 16-bit samples. To add sounds later, put a new folder
// in Multisamples, give it a map.txt and add its line at the END of index.txt.

#pragma once
#include "mpc_plugin.h"
#include "tm3_conv.h"

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

namespace tm3 {

struct Zone
{
    std::vector<int16_t> data;   // interleaved
    int channels = 0;
    int frames = 0;
    double sampleRate = 44100.0;
    int root = 60, velLo = 0, velHi = 127, rr = 1;
    int loopStart = 0, loopEnd = 0;   // loopEnd > loopStart: the sound sustains by looping
    int keyLo = -1, keyHi = -1;       // -1: stretch to the neighbouring notes; else only these keys (drum kits)
};

struct Multisample
{
    std::string name;
    std::vector<Zone> zones;
    // pick[note][velocity] -> up to 4 round-robin zone indices
    struct Pick { int16_t z[4]; uint8_t n; };
    std::vector<Pick> pick;      // 128 * 128
    const Pick& at(int note, int vel) const { return pick[(size_t)(note & 127) * 128 + (size_t)(vel & 127)]; }
};

// --- WAV reading straight into 16-bit (no float copy, to keep memory low) -------------------
inline bool loadWav16(const std::string& path, std::vector<int16_t>& out, int& channels, int& frames, double& rate)
{
    std::vector<uint8_t> d;
    if (!mpc::readFile(path, d) || d.size() < 44) return false;
    auto u16 = [&](size_t p) { return (uint32_t)d[p] | ((uint32_t)d[p + 1] << 8); };
    auto u32 = [&](size_t p) { return u16(p) | (u16(p + 2) << 16); };
    if (std::memcmp(d.data(), "RIFF", 4) != 0 || std::memcmp(d.data() + 8, "WAVE", 4) != 0) return false;
    uint32_t fmt = 0, ch = 0, sr = 0, bits = 0;
    size_t pos = 0, len = 0;
    for (size_t p = 12; p + 8 <= d.size();)
    {
        const uint32_t l = u32(p + 4);
        const size_t body = p + 8, avail = d.size() - body;
        if (std::memcmp(d.data() + p, "fmt ", 4) == 0 && l >= 16 && avail >= 16)
        {
            fmt = u16(body); ch = u16(body + 2); sr = u32(body + 4); bits = u16(body + 14);
            if (fmt == 0xFFFE && l >= 26 && avail >= 26) fmt = u16(body + 24);
        }
        else if (std::memcmp(d.data() + p, "data", 4) == 0) { pos = body; len = l < avail ? l : avail; break; }
        p = body + l + (l & 1u);
    }
    if (pos == 0 || fmt != 1 || ch < 1 || ch > 2 || (bits != 16 && bits != 24) || sr == 0) return false;
    const size_t bytes = bits / 8;
    frames = (int)(len / (bytes * ch));
    channels = (int)ch;
    rate = (double)sr;
    out.resize((size_t)frames * ch);
    const uint8_t* s = d.data() + pos;
    if (bits == 16) std::memcpy(out.data(), s, out.size() * 2);
    else for (size_t i = 0; i < out.size(); ++i, s += 3) out[i] = (int16_t)(s[1] | (s[2] << 8));
    return frames > 0;
}

inline std::vector<std::string> readLines(const std::string& path)
{
    std::vector<std::string> lines;
    std::string text;
    if (!mpc::readTextFile(path, text)) return lines;
    size_t a = 0;
    while (a <= text.size())
    {
        size_t b = text.find('\n', a);
        if (b == std::string::npos) b = text.size();
        std::string l = text.substr(a, b - a);
        while (!l.empty() && (l.back() == '\r' || l.back() == ' ')) l.pop_back();
        if (!l.empty() && l[0] != '#') lines.push_back(l);
        a = b + 1;
    }
    return lines;
}

inline std::vector<std::string> split(const std::string& s, char sep)
{
    std::vector<std::string> parts;
    size_t a = 0;
    while (true)
    {
        size_t b = s.find(sep, a);
        parts.push_back(s.substr(a, b == std::string::npos ? std::string::npos : b - a));
        if (b == std::string::npos) break;
        a = b + 1;
    }
    return parts;
}

// Build the note/velocity table: for each note and velocity, the zones of the nearest root
// whose velocity range fits (all its round robins).
inline void buildPicks(Multisample& ms)
{
    ms.pick.assign(128 * 128, Multisample::Pick{{0, 0, 0, 0}, 0});
    for (int vel = 0; vel < 128; ++vel)
    {
        std::vector<int> fit;
        for (int z = 0; z < (int)ms.zones.size(); ++z)
            if (vel >= ms.zones[(size_t)z].velLo && vel <= ms.zones[(size_t)z].velHi) fit.push_back(z);
        if (fit.empty())   // no layer covers this velocity: use the nearest layer
        {
            int best = -1, bestD = 1000;
            for (int z = 0; z < (int)ms.zones.size(); ++z)
            {
                const Zone& zz = ms.zones[(size_t)z];
                const int d = vel < zz.velLo ? zz.velLo - vel : vel - zz.velHi;
                if (d < bestD) { bestD = d; best = z; }
            }
            if (best < 0) continue;
            for (int z = 0; z < (int)ms.zones.size(); ++z)
                if (ms.zones[(size_t)z].velLo == ms.zones[(size_t)best].velLo) fit.push_back(z);
        }
        for (int note = 0; note < 128; ++note)
        {
            int bestRoot = -1, bestD = 1000;
            for (int z : fit)
            {
                const Zone& zz = ms.zones[(size_t)z];
                if (zz.keyLo >= 0 && (note < zz.keyLo || note > zz.keyHi)) continue;   // kit: exact keys only
                const int r = zz.root;
                const int d = std::abs(note - r) * 2 + (r > note ? 1 : 0);   // tie: prefer the lower root
                if (d < bestD) { bestD = d; bestRoot = r; }
            }
            Multisample::Pick& p = ms.pick[(size_t)note * 128 + (size_t)vel];
            if (bestRoot < 0) continue;
            for (int z : fit)
            {
                const Zone& zz = ms.zones[(size_t)z];
                if (zz.keyLo >= 0 && (note < zz.keyLo || note > zz.keyHi)) continue;
                if (zz.root == bestRoot && p.n < 4) p.z[p.n++] = (int16_t)z;
            }
        }
    }
}

inline bool loadMultisample(const std::string& folder, Multisample& ms)
{
    const std::string dir = "Multisamples/" + folder + "/";
    for (const std::string& line : readLines(mpc::contentPath(dir + "map.txt")))
    {
        std::vector<std::string> f = split(line, '|');
        if (f.size() < 4) continue;
        Zone z;
        if (!loadWav16(mpc::contentPath(dir + f[0]), z.data, z.channels, z.frames, z.sampleRate)) continue;
        z.root = std::atoi(f[1].c_str());
        z.velLo = std::atoi(f[2].c_str());
        z.velHi = std::atoi(f[3].c_str());
        z.rr = f.size() > 4 ? std::atoi(f[4].c_str()) : 1;
        if (f.size() > 6)
        {
            z.loopStart = std::atoi(f[5].c_str());
            z.loopEnd = std::atoi(f[6].c_str());
            if (z.loopEnd > z.frames - 2 || z.loopStart < 0 || z.loopEnd - z.loopStart < 64) z.loopStart = z.loopEnd = 0;
        }
        if (f.size() > 8) { z.keyLo = std::atoi(f[7].c_str()); z.keyHi = std::atoi(f[8].c_str()); }
        ms.zones.push_back(std::move(z));
    }
    if (ms.zones.empty()) return false;
    buildPicks(ms);
    return true;
}

inline bool loadImpulse(const std::string& file, ImpulseResponse& ir)
{
    double rate = 44100.0;
    if (!loadWav16(mpc::contentPath("IR/" + file), ir.data, ir.channels, ir.frames, rate)) return false;
    // Loudness matching: equal energy for every IR.
    double e = 0.0;
    for (int16_t v : ir.data) e += (double)v * v;
    e /= (32768.0 * 32768.0) * (double)ir.channels;
    ir.norm = e > 1e-9 ? (float)(0.18 / std::sqrt(e)) : 1.0f;
    return true;
}

} // namespace tm3
