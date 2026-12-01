// ms_formats.h - more instrument formats for Melt Station, read on the worker thread.
//
// SPDX-License-Identifier: MIT
//
//   SoundFont 2 (.sf2)          every preset becomes an instrument: key / velocity zones, root key,
//                               tuning, attenuation, sample offsets and loops (left channel of stereo)
//   MPC keygroup program (.xpm) keygroups with up to 4 velocity layers; samples are the WAVs beside it
//   DecentSampler (.dspreset)   <group> / <sample> zones with root, key and velocity ranges, loops
//   WAV 'smpl' chunk            a WAV's own root note and loop points
// All written from the published / plain-text descriptions of these formats.

#pragma once
#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <string>
#include <vector>

namespace ms {

// ------------------------------------------------------------------ WAV smpl chunk
struct SmplInfo { int root = -1; long loopStart = -1, loopEnd = -1; };
inline SmplInfo readSmpl(const std::vector<uint8_t>& d)
{
    SmplInfo s;
    if (d.size() < 12 || std::memcmp(d.data(), "RIFF", 4) != 0) return s;
    size_t p = 12;
    while (p + 8 <= d.size())
    {
        const uint32_t len = (uint32_t)d[p + 4] | (uint32_t)d[p + 5] << 8 | (uint32_t)d[p + 6] << 16 | (uint32_t)d[p + 7] << 24;
        if (std::memcmp(d.data() + p, "smpl", 4) == 0 && len >= 36 && p + 8 + len <= d.size())
        {
            const uint8_t* c = d.data() + p + 8;
            auto u32 = [&](int o) { return (uint32_t)c[o] | (uint32_t)c[o + 1] << 8 | (uint32_t)c[o + 2] << 16 | (uint32_t)c[o + 3] << 24; };
            const uint32_t unity = u32(12);
            if (unity > 0 && unity < 128) s.root = (int)unity;
            if (u32(28) > 0 && len >= 60) { s.loopStart = (long)u32(36 + 8); s.loopEnd = (long)u32(36 + 12); }
            return s;
        }
        p += 8 + len + (len & 1);
    }
    return s;
}

// ------------------------------------------------------------------ a small XML reader (tags, attributes, text)
struct XmlTok { int type = 0; std::string name, text; std::map<std::string, std::string> attr; };   // 1 open 2 close 3 empty 4 text
inline std::vector<XmlTok> xmlTokens(const std::string& s)
{
    std::vector<XmlTok> out;
    size_t i = 0;
    auto unesc = [](std::string v)
    {
        const char* from[] = { "&amp;", "&lt;", "&gt;", "&quot;", "&apos;" }; const char to[] = { '&', '<', '>', '"', '\'' };
        for (int k = 0; k < 5; ++k) for (size_t q; (q = v.find(from[k])) != std::string::npos;) v.replace(q, std::strlen(from[k]), 1, to[k]);
        return v;
    };
    while (i < s.size())
    {
        if (s[i] != '<')
        {
            const size_t e = s.find('<', i);
            std::string t = s.substr(i, e == std::string::npos ? std::string::npos : e - i);
            size_t a = t.find_first_not_of(" \t\r\n"), b = t.find_last_not_of(" \t\r\n");
            if (a != std::string::npos) { XmlTok k; k.type = 4; k.text = unesc(t.substr(a, b - a + 1)); out.push_back(k); }
            if (e == std::string::npos) break;
            i = e; continue;
        }
        if (s.compare(i, 4, "<!--") == 0) { const size_t e = s.find("-->", i); if (e == std::string::npos) break; i = e + 3; continue; }
        if (s.compare(i, 2, "<?") == 0 || s.compare(i, 2, "<!") == 0) { const size_t e = s.find('>', i); if (e == std::string::npos) break; i = e + 1; continue; }
        const size_t e = s.find('>', i);
        if (e == std::string::npos) break;
        std::string tag = s.substr(i + 1, e - i - 1);
        XmlTok k;
        if (!tag.empty() && tag[0] == '/') { k.type = 2; k.name = tag.substr(1); }
        else
        {
            k.type = (!tag.empty() && tag.back() == '/') ? 3 : 1;
            if (k.type == 3) tag.pop_back();
            size_t q = tag.find_first_of(" \t\r\n");
            k.name = tag.substr(0, q);
            while (q != std::string::npos && q < tag.size())
            {
                const size_t eq = tag.find('=', q);
                if (eq == std::string::npos) break;
                std::string an = tag.substr(q, eq - q);
                an.erase(0, an.find_first_not_of(" \t\r\n"));
                an.erase(an.find_last_not_of(" \t\r\n") + 1);
                const size_t v0 = tag.find_first_of("\"'", eq);
                if (v0 == std::string::npos) break;
                const size_t v1 = tag.find(tag[v0], v0 + 1);
                if (v1 == std::string::npos) break;
                k.attr[an] = unesc(tag.substr(v0 + 1, v1 - v0 - 1));
                q = v1 + 1;
            }
        }
        while (!k.name.empty() && (k.name.back() == ' ' || k.name.back() == '\n')) k.name.pop_back();
        out.push_back(k);
        i = e + 1;
    }
    return out;
}

// find a sample file next to a program: exact, then case-insensitive, with or without ".wav"
inline std::string findSample(const std::string& dir, std::string name, const std::vector<std::string>& files)
{
    for (char& c : name) if (c == '\\') c = '/';
    if (name.empty()) return "";
    const std::string base = name.substr(name.find_last_of('/') == std::string::npos ? 0 : name.find_last_of('/') + 1);
    const std::string want = lower(base), want2 = lower(base) + ".wav";
    for (const std::string& f : files) { const std::string l = lower(f); if (l == want || l == want2) return dir + "/" + f; }
    // a relative path such as "Samples/x.wav"
    std::vector<uint8_t> probe;
    if (name[0] != '/' && readFile(dir + "/" + name, probe)) return dir + "/" + name;
    if (name[0] == '/' && readFile(name, probe)) return name;
    return "";
}

// load a WAV once per program; returns the buffer index and its smpl info
struct BufCache
{
    std::map<std::string, int> idx;
    std::map<int, SmplInfo> smpl;
    int get(Instrument& inst, const std::string& path)
    {
        auto it = idx.find(path);
        if (it != idx.end()) return it->second;
        std::vector<uint8_t> bytes;
        if (!readFile(path, bytes)) return idx[path] = -1;
        dsp::WavData w;
        if (!dsp::parseWav(bytes, w) || w.channels.empty() || w.channels[0].empty()) return idx[path] = -1;
        std::vector<float> mono(w.channels[0].size(), 0.0f);
        for (const auto& ch : w.channels) for (size_t i = 0; i < mono.size() && i < ch.size(); ++i) mono[i] += ch[i] / (float)w.channels.size();
        const int b = (int)inst.bufs.size();
        inst.bufs.push_back(std::move(mono)); inst.rates.push_back((float)w.sampleRate);
        smpl[b] = readSmpl(bytes);
        return idx[path] = b;
    }
};
inline void fixLoop(const Instrument& inst, Region& r)
{
    const long n = (long)inst.bufs[(size_t)r.buf].size();
    if (r.loopStart < 0 || r.loopEnd <= r.loopStart + 8 || r.loopEnd >= n) r.loopStart = r.loopEnd = -1;
}

// A note name in a file says which note, but not reliably which octave: some libraries call middle C
// "C3" (MPC, Ableton), others "C4". Measure the sample's pitch and take the octave that matches.
// Unpitched sounds (drums) give no clear pitch and keep the name's octave.
inline int fixOctave(const std::vector<float>& x, float rate, int key)
{
    if (key < 0 || x.size() < 4096) return key;
    const size_t from = std::min(x.size() - 2048, (size_t)(rate * 0.08f));
    const size_t len = std::min<size_t>(2048, x.size() - from - 1);
    const int maxLag = std::min<int>((int)(rate / 25.0f), (int)(x.size() - from - len - 1));
    if (maxLag < 16) return key;
    double e0 = 0; for (size_t i = 0; i < len; ++i) e0 += (double)x[from + i] * x[from + i];
    if (e0 < 1e-6) return key;
    int bestLag = -1; double best = 0;
    std::vector<double> r((size_t)maxLag + 2, 0.0);
    for (int L = 8; L <= maxLag; ++L)
    {
        double sxy = 0, e1 = 0;
        for (size_t i = 0; i < len; ++i) { sxy += (double)x[from + i] * x[from + i + L]; e1 += (double)x[from + i + L] * x[from + i + L]; }
        r[(size_t)L] = sxy / std::sqrt(e0 * e1 + 1e-12);
        if (r[(size_t)L] > best) { best = r[(size_t)L]; bestLag = L; }
    }
    if (best < 0.85 || bestLag < 0) return key;
    for (int L = 9; L < bestLag; ++L) if (r[(size_t)L] > r[(size_t)L - 1] && r[(size_t)L] >= r[(size_t)L + 1] && r[(size_t)L] > best * 0.97) { bestLag = L; break; }
    const double midi = 69.0 + 12.0 * std::log2((rate / bestLag) / 440.0);
    int pick = key; double bestD = 100;
    for (int k : { key - 12, key, key + 12 })
    {
        const double dist = std::fabs(midi - k);
        if (dist < bestD) { bestD = dist; pick = k; }
    }
    return bestD < 1.0 && pick >= 0 && pick <= 127 ? pick : key;
}

// ------------------------------------------------------------------ MPC keygroup / drum program (.xpm)
inline bool loadXpm(const std::string& file, Instrument& inst, std::string& err)
{
    std::vector<uint8_t> bytes;
    if (!readFile(file, bytes)) { err = "can't read the .xpm"; return false; }
    const auto toks = xmlTokens(std::string(bytes.begin(), bytes.end()));
    const size_t sl = file.find_last_of("/\\");
    const std::string dir = sl == std::string::npos ? "." : file.substr(0, sl);
    const auto files = listDir(dir, false);
    BufCache cache;
    bool inInstr = false, inLayer = false;
    int number = 0, lo = -1, hi = -1;
    std::map<std::string, std::string> L;
    struct Pending { std::map<std::string, std::string> v; };
    std::vector<Pending> layers;
    std::string field;
    auto finishInstrument = [&]()
    {
        for (auto& ly : layers)
        {
            const std::string name = ly.v["SampleName"];
            if (name.empty()) continue;
            std::string path = findSample(dir, ly.v.count("SampleFile") && !ly.v["SampleFile"].empty() ? ly.v["SampleFile"] : name, files);
            if (path.empty()) path = findSample(dir, name, files);
            if (path.empty()) continue;
            const int b = cache.get(inst, path);
            if (b < 0) continue;
            Region r;
            r.buf = b;
            r.lo = lo >= 0 ? lo : number; r.hi = hi >= 0 ? hi : number;
            r.lovel = ly.v.count("VelStart") ? std::atoi(ly.v["VelStart"].c_str()) : 0;
            r.hivel = ly.v.count("VelEnd") ? std::atoi(ly.v["VelEnd"].c_str()) : 127;
            // root: a note in the sample's name, else the WAV's own, else the program's value
            int root = cache.smpl[b].root;                                   // the WAV's own root is the surest
            if (root < 0) root = fixOctave(inst.bufs[(size_t)b], inst.rates[(size_t)b], keyFromName(name));
            if (root < 0 && ly.v.count("RootNote"))
            {
                const int rn = std::atoi(ly.v["RootNote"].c_str());
                if (rn > 0) root = (rn - 1 >= r.lo && rn - 1 <= r.hi && !(rn >= r.lo && rn <= r.hi)) ? rn - 1 : rn;
            }
            if (root < 0) root = (r.lo + r.hi) / 2;
            r.root = std::max(0, std::min(127, root));
            r.tuneCents = 100.0f * (float)std::atof(ly.v["TuneCoarse"].c_str()) + (float)std::atof(ly.v["TuneFine"].c_str());
            if (ly.v.count("Volume")) { const float v = (float)std::atof(ly.v["Volume"].c_str()); if (v > 0 && v <= 2) r.gain = v; }
            r.loopStart = cache.smpl[b].loopStart; r.loopEnd = cache.smpl[b].loopEnd;
            fixLoop(inst, r);
            if (r.lo > r.hi) std::swap(r.lo, r.hi);
            inst.regions.push_back(r);
        }
        layers.clear();
    };
    for (const auto& t : toks)
    {
        if (t.type == 1 && t.name == "Instrument") { inInstr = true; number = t.attr.count("number") ? std::atoi(t.attr.at("number").c_str()) : 0; lo = hi = -1; layers.clear(); }
        else if (t.type == 2 && t.name == "Instrument") { finishInstrument(); inInstr = false; }
        else if (inInstr && t.type == 1 && t.name == "Layer") { inLayer = true; layers.push_back({}); }
        else if (inInstr && t.type == 2 && t.name == "Layer") inLayer = false;
        else if (t.type == 1) field = t.name;
        else if (t.type == 2) field.clear();
        else if (t.type == 4 && !field.empty() && inInstr)
        {
            if (inLayer && !layers.empty()) layers.back().v[field] = t.text;
            else if (field == "LowNote") lo = std::atoi(t.text.c_str());
            else if (field == "HighNote") hi = std::atoi(t.text.c_str());
        }
        if (inst.regions.size() > 2000) break;
    }
    if (inst.regions.empty()) { err = "no samples found next to the .xpm"; return false; }
    return true;
}

// ------------------------------------------------------------------ DecentSampler (.dspreset)
inline bool loadDsPreset(const std::string& file, Instrument& inst, std::string& err)
{
    std::vector<uint8_t> bytes;
    if (!readFile(file, bytes)) { err = "can't read the .dspreset"; return false; }
    const auto toks = xmlTokens(std::string(bytes.begin(), bytes.end()));
    const size_t sl = file.find_last_of("/\\");
    const std::string dir = sl == std::string::npos ? "." : file.substr(0, sl);
    const auto files = listDir(dir, false);
    BufCache cache;
    std::vector<std::map<std::string, std::string>> stack;            // <groups> and <group> attributes
    auto val = [&](const std::map<std::string, std::string>& own, const char* k) -> std::string
    {
        if (own.count(k)) return own.at(k);
        for (auto it = stack.rbegin(); it != stack.rend(); ++it) if (it->count(k)) return it->at(k);
        return "";
    };
    auto gainOf = [](std::string v) { if (v.empty()) return 1.0f; const bool db = lower(v).find("db") != std::string::npos; const float x = (float)std::atof(v.c_str()); return db ? std::pow(10.0f, x / 20.0f) : (x > 0 ? x : 1.0f); };
    for (const auto& t : toks)
    {
        if ((t.name == "groups" || t.name == "group") && t.type == 1) stack.push_back(t.attr);
        else if ((t.name == "groups" || t.name == "group") && t.type == 2) { if (!stack.empty()) stack.pop_back(); }
        else if (t.name == "sample" && (t.type == 1 || t.type == 3))
        {
            const std::string path = findSample(dir, val(t.attr, "path"), files);
            if (path.empty()) continue;
            const int b = cache.get(inst, path);
            if (b < 0) continue;
            Region r;
            r.buf = b;
            auto num = [&](const char* k, int def) { const std::string v = val(t.attr, k); if (v.empty()) return def; const int key = parseKey(v); return key >= 0 ? key : std::atoi(v.c_str()); };
            r.root = num("rootNote", cache.smpl[b].root >= 0 ? cache.smpl[b].root : 60);
            r.lo = num("loNote", 0); r.hi = num("hiNote", 127);
            r.lovel = num("loVel", 0); r.hivel = num("hiVel", 127);
            r.tuneCents = 100.0f * (float)std::atof(val(t.attr, "tuning").c_str());
            r.gain = gainOf(val(t.attr, "volume"));
            const std::string le = lower(val(t.attr, "loopEnabled"));
            if (le == "true" || le == "1" || (le.empty() && cache.smpl[b].loopStart >= 0))
            {
                r.loopStart = val(t.attr, "loopStart").empty() ? cache.smpl[b].loopStart : std::atol(val(t.attr, "loopStart").c_str());
                r.loopEnd = val(t.attr, "loopEnd").empty() ? cache.smpl[b].loopEnd : std::atol(val(t.attr, "loopEnd").c_str());
            }
            fixLoop(inst, r);
            inst.regions.push_back(r);
            if (inst.regions.size() > 2000) break;
        }
    }
    if (inst.regions.empty()) { err = "no samples it could open"; return false; }
    return true;
}

// ------------------------------------------------------------------ SoundFont 2
namespace sf2 {
inline uint16_t u16(const uint8_t* p) { return (uint16_t)(p[0] | p[1] << 8); }
inline uint32_t u32(const uint8_t* p) { return (uint32_t)p[0] | (uint32_t)p[1] << 8 | (uint32_t)p[2] << 16 | (uint32_t)p[3] << 24; }
struct Chunks { const uint8_t* smpl = nullptr; uint32_t smplLen = 0; std::map<std::string, std::pair<const uint8_t*, uint32_t>> pdta; };

inline bool walk(const std::vector<uint8_t>& d, Chunks& c)
{
    if (d.size() < 12 || std::memcmp(d.data(), "RIFF", 4) != 0 || std::memcmp(d.data() + 8, "sfbk", 4) != 0) return false;
    size_t p = 12;
    while (p + 8 <= d.size())
    {
        const uint32_t len = u32(d.data() + p + 4);
        if (p + 8 + len > d.size()) break;
        if (std::memcmp(d.data() + p, "LIST", 4) == 0 && len >= 4)
        {
            const std::string type((const char*)d.data() + p + 8, 4);
            size_t q = p + 12;
            const size_t end = p + 8 + len;
            while (q + 8 <= end)
            {
                const std::string id((const char*)d.data() + q, 4);
                const uint32_t l = u32(d.data() + q + 4);
                if (q + 8 + l > end) break;
                if (type == "sdta" && id == "smpl") { c.smpl = d.data() + q + 8; c.smplLen = l; }
                if (type == "pdta") c.pdta[id] = { d.data() + q + 8, l };
                q += 8 + l + (l & 1);
            }
        }
        p += 8 + len + (len & 1);
    }
    return c.pdta.count("phdr") && c.pdta.count("pbag") && c.pdta.count("pgen") && c.pdta.count("inst") && c.pdta.count("ibag") && c.pdta.count("igen") && c.pdta.count("shdr");
}

// the preset names, read without loading the samples
inline std::vector<std::string> presetNames(const std::string& path)
{
    std::vector<std::string> out;
#if defined(_WIN32)
    std::FILE* f = _wfopen(std::filesystem::u8path(path).wstring().c_str(), L"rb");
#else
    std::FILE* f = std::fopen(path.c_str(), "rb");
#endif
    if (!f) return out;
    uint8_t h[12];
    if (std::fread(h, 1, 12, f) != 12 || std::memcmp(h, "RIFF", 4) != 0 || std::memcmp(h + 8, "sfbk", 4) != 0) { std::fclose(f); return out; }
    for (int guard = 0; guard < 16; ++guard)
    {
        uint8_t c[12];
        if (std::fread(c, 1, 8, f) != 8) break;
        const uint32_t len = u32(c + 4);
        if (std::memcmp(c, "LIST", 4) == 0 && std::fread(c + 8, 1, 4, f) == 4 && std::memcmp(c + 8, "pdta", 4) == 0 && len < 64u * 1024 * 1024)
        {
            std::vector<uint8_t> pd(len - 4);
            if (std::fread(pd.data(), 1, pd.size(), f) != pd.size()) break;
            size_t q = 0;
            while (q + 8 <= pd.size())
            {
                const uint32_t l = u32(pd.data() + q + 4);
                if (std::memcmp(pd.data() + q, "phdr", 4) == 0)
                {
                    const size_t n = l / 38;
                    std::vector<std::pair<int, std::string>> list;
                    for (size_t k = 0; k + 1 < n; ++k)
                    {
                        const uint8_t* r = pd.data() + q + 8 + k * 38;
                        std::string nm((const char*)r, strnlen((const char*)r, 20));
                        while (!nm.empty() && nm.back() == ' ') nm.pop_back();
                        list.push_back({ (int)u16(r + 22) * 1000 + (int)u16(r + 20), nm.empty() ? "Preset" : nm });
                    }
                    // keep the file's order (bank, program) so the list reads like a sound bank
                    std::vector<size_t> order(list.size());
                    for (size_t k = 0; k < order.size(); ++k) order[k] = k;
                    std::stable_sort(order.begin(), order.end(), [&](size_t a, size_t b) { return list[a].first < list[b].first; });
                    for (size_t k : order) out.push_back(list[k].second);
                    break;
                }
                q += 8 + l + (l & 1);
            }
            break;
        }
        if (std::memcmp(c, "LIST", 4) == 0) std::fseek(f, (long)len - 4, SEEK_CUR);
        else std::fseek(f, (long)len + (len & 1), SEEK_CUR);
    }
    std::fclose(f);
    return out;
}

// load preset number `which` (in the same bank / program order as presetNames)
inline bool load(const std::string& path, int which, Instrument& inst, std::string& err)
{
    std::vector<uint8_t> d;
    if (!readFile(path, d)) { err = "can't read the .sf2"; return false; }
    Chunks c;
    if (!walk(d, c) || !c.smpl) { err = "not a SoundFont 2 file"; return false; }
    const auto& phdr = c.pdta["phdr"]; const auto& pbag = c.pdta["pbag"]; const auto& pgen = c.pdta["pgen"];
    const auto& ins = c.pdta["inst"]; const auto& ibag = c.pdta["ibag"]; const auto& igen = c.pdta["igen"]; const auto& shdr = c.pdta["shdr"];
    const int nP = (int)(phdr.second / 38) - 1, nI = (int)(ins.second / 22) - 1, nS = (int)(shdr.second / 46);
    const int nPB = (int)(pbag.second / 4), nIB = (int)(ibag.second / 4), nPG = (int)(pgen.second / 4), nIG = (int)(igen.second / 4);
    if (nP <= 0) { err = "no presets"; return false; }
    std::vector<int> order((size_t)nP);
    for (int k = 0; k < nP; ++k) order[(size_t)k] = k;
    std::stable_sort(order.begin(), order.end(), [&](int a, int b)
    {
        const uint8_t* ra = phdr.first + a * 38; const uint8_t* rb = phdr.first + b * 38;
        return (int)u16(ra + 22) * 1000 + (int)u16(ra + 20) < (int)u16(rb + 22) * 1000 + (int)u16(rb + 20);
    });
    if (which < 0 || which >= nP) which = 0;
    const int p = order[(size_t)which];
    using Gens = std::map<int, int>;     // generator -> amount (ranges packed as lo | hi << 8)
    auto readGens = [](const std::pair<const uint8_t*, uint32_t>& g, int from, int to, int count)
    {
        Gens out;
        for (int k = from; k < to && k < count; ++k)
        {
            const uint8_t* r = g.first + k * 4;
            const int op = u16(r);
            out[op] = (op == 43 || op == 44) ? (int)(r[2] | r[3] << 8) : (int)(int16_t)u16(r + 2);
        }
        return out;
    };
    auto rangeOf = [](const Gens& g, int op, int& lo, int& hi) { auto it = g.find(op); if (it != g.end()) { lo = std::max(lo, it->second & 0xff); hi = std::min(hi, (it->second >> 8) & 0xff); } };
    auto gv = [](const Gens& a, const Gens& b, int op, int def) { auto it = a.find(op); if (it != a.end()) return it->second; it = b.find(op); return it != b.end() ? it->second : def; };
    std::map<std::pair<uint32_t, uint32_t>, int> bufOf;
    struct Tmp { Region r; int type; };
    std::vector<Tmp> tmp;
    const int pb0 = u16(phdr.first + p * 38 + 24), pb1 = u16(phdr.first + (p + 1) * 38 + 24);
    Gens pGlobal;
    for (int z = pb0; z < pb1 && z + 1 < nPB; ++z)
    {
        const Gens pz = readGens(pgen, u16(pbag.first + z * 4), u16(pbag.first + (z + 1) * 4), nPG);
        if (!pz.count(41)) { if (z == pb0) pGlobal = pz; continue; }
        const int ii = pz.at(41);
        if (ii < 0 || ii >= nI) continue;
        int pLo = 0, pHi = 127, pVlo = 0, pVhi = 127;
        rangeOf(pGlobal, 43, pLo, pHi); rangeOf(pz, 43, pLo, pHi); rangeOf(pGlobal, 44, pVlo, pVhi); rangeOf(pz, 44, pVlo, pVhi);
        const int pTune = 100 * gv(pz, pGlobal, 51, 0) + gv(pz, pGlobal, 52, 0);
        const int ib0 = u16(ins.first + ii * 22 + 20), ib1 = u16(ins.first + (ii + 1) * 22 + 20);
        Gens iGlobal;
        for (int iz = ib0; iz < ib1 && iz + 1 < nIB; ++iz)
        {
            const Gens g = readGens(igen, u16(ibag.first + iz * 4), u16(ibag.first + (iz + 1) * 4), nIG);
            if (!g.count(53)) { if (iz == ib0) iGlobal = g; continue; }
            const int si = g.at(53);
            if (si < 0 || si >= nS) continue;
            const uint8_t* sh = shdr.first + si * 46;
            const int type = u16(sh + 44);
            if (type & 0x8000) continue;                                            // ROM samples
            const long s0 = (long)u32(sh + 20) + gv(g, iGlobal, 0, 0) + 32768L * gv(g, iGlobal, 4, 0);
            const long s1 = (long)u32(sh + 24) + gv(g, iGlobal, 1, 0) + 32768L * gv(g, iGlobal, 12, 0);
            const long l0 = (long)u32(sh + 28) + gv(g, iGlobal, 2, 0) + 32768L * gv(g, iGlobal, 45, 0);
            const long l1 = (long)u32(sh + 32) + gv(g, iGlobal, 3, 0) + 32768L * gv(g, iGlobal, 50, 0);
            if (s0 < 0 || s1 <= s0 + 8 || (uint64_t)s1 * 2 > c.smplLen) continue;
            const auto key = std::make_pair((uint32_t)s0, (uint32_t)s1);
            if (!bufOf.count(key))
            {
                std::vector<float> buf((size_t)(s1 - s0));
                for (long k = 0; k < s1 - s0; ++k) buf[(size_t)k] = (float)(int16_t)u16(c.smpl + (s0 + k) * 2) / 32768.0f;
                bufOf[key] = (int)inst.bufs.size();
                inst.bufs.push_back(std::move(buf)); inst.rates.push_back((float)std::max<uint32_t>(4000, u32(sh + 36)));
            }
            Tmp t; t.type = type;
            Region& r = t.r;
            r.buf = bufOf[key];
            r.lo = pLo; r.hi = pHi; r.lovel = pVlo; r.hivel = pVhi;
            rangeOf(iGlobal, 43, r.lo, r.hi); rangeOf(g, 43, r.lo, r.hi);
            rangeOf(iGlobal, 44, r.lovel, r.hivel); rangeOf(g, 44, r.lovel, r.hivel);
            if (r.lo > r.hi || r.lovel > r.hivel) continue;
            const int orig = sh[40];
            const int over = gv(g, iGlobal, 58, -1);
            r.root = over >= 0 && over < 128 ? over : (orig < 128 ? orig : 60);
            r.tuneCents = (float)(pTune + 100 * gv(g, iGlobal, 51, 0) + gv(g, iGlobal, 52, 0) + (int8_t)sh[41]);
            const int att = gv(g, iGlobal, 48, 0) + gv(pz, pGlobal, 48, 0);
            r.gain = std::pow(10.0f, -0.4f * (float)att / 200.0f);          // centibels, scaled the way most players do
            const int mode = gv(g, iGlobal, 54, 0);
            if (mode == 1 || mode == 3) { r.loopStart = l0 - s0; r.loopEnd = l1 - s0; }
            fixLoop(inst, r);
            tmp.push_back(t);
            if (tmp.size() > 2000) break;
        }
    }
    // stereo pairs: keep the left (or mono) half so a sound isn't doubled
    const bool hasLeftOrMono = std::any_of(tmp.begin(), tmp.end(), [](const Tmp& t) { return (t.type & 2) == 0; });
    for (const Tmp& t : tmp) if (!hasLeftOrMono || (t.type & 2) == 0) inst.regions.push_back(t.r);
    if (inst.regions.empty()) { err = "that preset has no samples it could use"; return false; }
    return true;
}
} // namespace sf2

} // namespace ms
