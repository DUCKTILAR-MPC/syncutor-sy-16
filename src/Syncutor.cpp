// Syncutor.cpp - Ducktilar Syncutor SY-16
// 16 independent percussion voices (inspired by dual analog percussion synths),
// one per pad, with per-voice random, voice presets, kit programs, a mixer
// (level / pan / mute / echo send) and a tempo-syncable stereo echo.
//
// Self-contained: only depends on mpc_plugin.h from the MPC Plugin SDK.
// SPDX-License-Identifier: MIT

#include "mpc_plugin.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <direct.h>
#else
#include <dlfcn.h>
#include <sys/stat.h>
#endif
#include <cstdlib>
#include <mutex>
#include <vector>

namespace syn {

constexpr int   kVoices   = 16;
constexpr int   kMaxBlock = 2048;
constexpr float kPi       = 3.14159265359f;
constexpr float kTwoPi    = 6.28318530718f;

// ---- small DSP helpers ------------------------------------------------------

// sin(2*pi*ph) for ph in [0,1), parabolic approximation (error < 0.1%).
inline float sin01(float ph)
{
    if (ph >= 0.5f) ph -= 1.0f;            // -> [-0.5, 0.5)
    const float x = ph * kTwoPi;           // [-pi, pi)
    float y = 1.27323954f * x - 0.405284735f * x * std::fabs(x);
    return 0.225f * (y * std::fabs(y) - y) + y;
}

inline float wrap01(float p) { return p - std::floor(p); }

// 2.3.2 (CPU): 2^x without libm. Range-reduced to [-0.5, 0.5] and a degree-6 polynomial: relative error ~1e-7 (far below 0.001 cent),
// used where the audio thread needs an exp2 / pow10 for every sample (pitch sweep, noise low-pass, reverb damping).
inline float fastExp2(float x)
{
    x = x < -120.0f ? -120.0f : (x > 120.0f ? 120.0f : x);
    const float fi = std::floor(x + 0.5f), f = x - fi;
    const float p = 1.0f + f * (0.693147181f + f * (0.240226507f + f * (0.0555041087f + f * (0.00961812911f + f * (0.00133335581f + f * 0.000154035304f)))));
    union { uint32_t u; float fl; } b; b.u = (uint32_t)((int)fi + 127) << 23;
    return p * b.fl;
}

inline float softClip(float x)
{
    if (x > 3.0f) x = 3.0f; else if (x < -3.0f) x = -3.0f;
    return x * (27.0f + x * x) / (27.0f + 9.0f * x * x);
}

// 2.4: voice fader law. Square law, 5 dB of extra headroom, and a hot zone only at the very top of the fader (above 90 %)
constexpr float kLvlTrim = 0.55f;
inline float lvlGainOf(float lv)      // lv 0..1 -> linear gain
{
    float t = (lv - 0.9f) * 10.0f; t = t < 0.0f ? 0.0f : (t > 1.0f ? 1.0f : t);
    return kLvlTrim * lv * lv * (1.0f + 1.2f * t * t * (3.0f - 2.0f * t));
}
inline float levelForGain(float g)    // inverse of lvlGainOf, as a 0..100 fader value
{
    float a = 0.0f, b = 1.0f;
    for (int i = 0; i < 30; ++i) { const float m = 0.5f * (a + b); if (lvlGainOf(m) < g) a = m; else b = m; }
    return std::min(100.0f, std::round(100.0f * 0.5f * (a + b)));
}
inline float legacyLevel(float oldLevel) { const float q = oldLevel * 0.01f; return levelForGain(q * q); }   // the level a pre-2.4 fader value needs now to sound the same

struct DelayLine
{
    std::vector<float> b; int w = 0; int n = 0;
    void init(int size) { b.assign((size_t)size, 0.0f); n = size; w = 0; }
    void clear() { std::fill(b.begin(), b.end(), 0.0f); w = 0; }
    float read(float d) const
    {
        float r = (float)w - d;
        while (r < 0.0f) r += (float)n;
        int i0 = (int)r; const float f = r - (float)i0;
        if (i0 >= n) i0 -= n;
        int i1 = i0 + 1; if (i1 >= n) i1 = 0;
        return b[(size_t)i0] * (1.0f - f) + b[(size_t)i1] * f;
    }
    void write(float x) { b[(size_t)w] = x; if (++w >= n) w = 0; }
};


// ---- master section: resonant multimode filter, reverb, limiter -----------------

// Zero-delay-feedback state-variable filter (stereo), types: 0 LP, 1 BP, 2 HP, 3 Notch.
struct StereoSVF
{
    float ic1[2] = {0, 0}, ic2[2] = {0, 0};
    void clear() { ic1[0] = ic1[1] = ic2[0] = ic2[1] = 0.0f; }
    inline float tick(int c, float x, float a1, float a2, float a3, float k, int type)
    {
        const float v3 = x - ic2[c];
        const float v1 = a1 * ic1[c] + a2 * v3;
        const float v2 = ic2[c] + a2 * ic1[c] + a3 * v3;
        ic1[c] = 2.0f * v1 - ic1[c];
        ic2[c] = 2.0f * v2 - ic2[c];
        switch (type)
        {
            case 0:  return v2;
            case 1:  return v1 * k;
            case 2:  return x - k * v1 - v2;
            default: return x - k * v1;
        }
    }
};

// 8-line feedback delay network with Householder mixing, input diffusion and
// slow delay modulation.  Wet output only.
struct Reverb
{
    static constexpr int N = 8;
    DelayLine line[N], apL[4], apR[4], erA, erB;
    float lp[N] = {0}, ph[N] = {0};
    float sizeS = 0.5f;
    float preS = 0.1f, tailT = 100.0f, envF = 0.0f, tailG = 1.0f; int quiet = 1 << 30;    // V2.1: Size also sets the early-reflection delay (0.1 .. 2 s) and a fade-in of the tail (0 .. 1.7 s)
    float dmp[2][2] = {{0, 0}, {0, 0}};      // wet damping filter states [channel][stage]
    float sr = 44100.0f;
    float gain[N];
    int   apLen[4];
    static constexpr float kBase[N] = {0.0297f, 0.0371f, 0.0411f, 0.0437f, 0.0533f, 0.0599f, 0.0671f, 0.0737f};
    static constexpr int kTaps = 7;     // early reflections
    static constexpr float kErL[kTaps] = {0.0071f, 0.0131f, 0.0211f, 0.0293f, 0.0407f, 0.0523f, 0.0671f};
    static constexpr float kErR[kTaps] = {0.0089f, 0.0167f, 0.0251f, 0.0371f, 0.0467f, 0.0589f, 0.0733f};
    static constexpr float kErG[kTaps] = {0.85f, -0.72f, 0.61f, -0.52f, 0.43f, -0.35f, 0.28f};

    void init(float sampleRate)
    {
        sr = sampleRate;
        const int maxLen = (int)(0.0737f * 1.6f * sr) + 64;
        erA.init((int)(0.6f * sr) + 16); erB.init((int)(0.6f * sr) + 16);
        for (int i = 0; i < N; ++i) line[i].init(maxLen);
        static const int ap44[4] = {142, 107, 379, 277};
        for (int k = 0; k < 4; ++k)
        {
            apLen[k] = std::max(8, (int)((float)ap44[k] * sr / 44100.0f));
            apL[k].init(apLen[k] + 4); apR[k].init(apLen[k] + 4 + 11);
        }
        clear();
    }
    void clear()
    {
        for (int i = 0; i < N; ++i) { line[i].clear(); lp[i] = 0.0f; ph[i] = (float)i * 0.131f; gain[i] = 0.0f; }
        for (int k = 0; k < 4; ++k) { apL[k].clear(); apR[k].clear(); }
        erA.clear(); erB.clear();
        tailT = 100.0f; envF = 0.0f; tailG = 1.0f; quiet = 1 << 30;
        dmp[0][0] = dmp[0][1] = dmp[1][0] = dmp[1][1] = 0.0f;
    }
    void snap(float size01) { sizeS = 0.5f + size01; preS = 0.03f + 0.15f * size01; }     // used when the reverb wakes up: no glide from an old Size
    static inline float allpass(DelayLine& d, int len, float x)
    {
        int ri = d.w - len; if (ri < 0) ri += d.n;                 // 2.3.2 (CPU): no integer modulo per sample
        const float del = d.b[(size_t)ri];
        const float w = x + 0.6f * del;
        d.write(w);
        return del - 0.6f * w;
    }
    // Send reverb: L/R hold the summed sends on entry and the WET signal on exit.
    // rt60 in seconds, size01 in 0..1, damp in -1..1 (negative low-pass, positive high-pass),
    // balance 0..1: 0 = early reflections only, 1 = tail only, 0.5 = both at full level
    void processBlock(float* L, float* R, int n, float rt60, float size01, float damp, float balance)
    {
        const float sizeT = 0.5f + size01;                       // 0.5 .. 1.5
        const float preT = 0.03f + 0.15f * size01;               // 2.4: early reflections arrive 30 .. 180 ms after the sound
        const float fadeT = 0.0f;                                // 2.4: no tail fade-in any more   //                      // 2.3.1: the tail blooms in over 0 .. 150 ms after a pause (restarts when the input was silent for 250 ms)
        const float gapS = 0.25f * sr, invSr = 1.0f / sr, tgC = 1.0f - std::exp(-1.0f / (0.004f * sr));
        const float dampA = 1.0f - std::exp(-kTwoPi * 11000.0f / sr);
        const float tailG_ = std::min(1.0f, 2.0f * balance);
        const float erG = 0.6f * std::min(1.0f, 2.0f * (1.0f - balance));
        bool useDamp = std::fabs(damp) > 0.005f;
        float dA = 0.0f, dK = 1.0f, dA1 = 0.0f, dA2 = 0.0f, dA3 = 0.0f;
        if (useDamp)
        {
            const float fc = damp < 0.0f ? 6000.0f * std::pow(380.0f / 6000.0f, -damp)              // 2.4: low-pass 6 kHz .. 380 Hz
                                         : 380.0f * std::pow(6000.0f / 380.0f, damp);                //         high-pass 380 Hz .. 6 kHz
            dA = std::tan(3.14159265f * std::min(fc, 0.45f * sr) / sr);                 // SVF g
            dK = 1.4142f * std::pow(0.045f, 0.1f * std::fabs(damp));                   // 2.3.1: resonance 10 % at both ends of the knob, 0 % in the middle
            dA1 = 1.0f / (1.0f + dA * (dA + dK)); dA2 = dA * dA1; dA3 = dA * dA2;
        }
        for (int i = 0; i < n; ++i)
        {
            sizeS += (sizeT - sizeS) * 0.0005f;
            preS += (preT - preS) * 0.0002f;
            float dl = L[i], dr = R[i];
            const float inL = dl, inR = dr;
            {   // tail bloom: the ramp restarts on the first sound after a pause
                envF += (std::fabs(inL) + std::fabs(inR) - envF) * 0.01f;
                if (envF > 2.0e-4f) { if (quiet > (int)gapS) tailT = 0.0f; quiet = 0; } else if (quiet < (1 << 30)) ++quiet;
                tailT = std::min(100.0f, tailT + invSr);
                const float tgT = fadeT < 0.005f ? 1.0f : std::min(1.0f, tailT / fadeT);
                tailG += (tgT - tailG) * tgC;
            }
            // early reflections from the raw input
            erA.write(inL); erB.write(inR);
            float eL = 0.0f, eR = 0.0f;
            for (int t = 0; t < kTaps; ++t)
            {
                const float dL = (kErL[t] * sizeS + preS) * sr, dR = (kErR[t] * sizeS + preS) * sr;
                eL += kErG[t] * ((t & 1) ? erB.read(dL) : erA.read(dL));
                eR += kErG[t] * ((t & 1) ? erA.read(dR) : erB.read(dR));
            }
            for (int k = 0; k < 4; ++k) { dl = allpass(apL[k], apLen[k], dl); dr = allpass(apR[k], apLen[k] + 11, dr); }
            float x[N]; float sum = 0.0f;
            for (int j = 0; j < N; ++j)
            {
                ph[j] += (0.07f + 0.013f * (float)j) / sr; if (ph[j] >= 1.0f) ph[j] -= 1.0f;
                const float len = kBase[j] * sizeS * sr + 5.0f * sin01(ph[j]);
                const float g = fastExp2(-9.96578428f * len / (std::max(0.3f, rt60) * sr));     // 10^(-3 len / (rt60 sr))
                float y = line[j].read(len);
                lp[j] += dampA * (y - lp[j]);
                y = lp[j] * g;
                x[j] = y; sum += y;
            }
            const float fb = sum * 0.25f;
            for (int j = 0; j < N; ++j) line[j].write(x[j] - fb + ((j & 1) ? dr : dl) * 0.35f);
            float wl = (x[0] + x[2] + x[4] + x[6]) * 0.5f;
            float wr = (x[1] + x[3] + x[5] + x[7]) * 0.5f;
            if (useDamp)
            {
                float* w[2] = {&wl, &wr};
                for (int c = 0; c < 2; ++c)
                {
                    float v = *w[c];
                    const float v3 = v - dmp[c][1], v1 = dA1 * dmp[c][0] + dA2 * v3, v2 = dmp[c][1] + dA2 * dmp[c][0] + dA3 * v3;
                    dmp[c][0] = 2.0f * v1 - dmp[c][0]; dmp[c][1] = 2.0f * v2 - dmp[c][1];
                    *w[c] = damp < 0.0f ? v2 : v - dK * v1 - v2;
                }
            }
            L[i] = eL * erG + wl * tailG_ * tailG;
            R[i] = eR * erG + wr * tailG_ * tailG;
        }
    }
};


// ---- glitch module: Retrigger -> Shuffler -> Sample-rate reducer -> Compressor ----------

// Comb filter (feedback), cutoff sets the delay (fc = sr / delay).
struct StereoComb
{
    DelayLine d[2];
    void init() { d[0].init(8192); d[1].init(8192); }
    void clear() { d[0].clear(); d[1].clear(); }
    inline float tick(int c, float x, float delay, float fb, float norm)
    {
        const float y = x + fb * d[c].read(delay);
        d[c].write(y);
        return y * norm;
    }
};

// Retrigger: captures the last slice (1/4 .. 1/64 note) and loops it while engaged.
struct Retrigger
{
    static constexpr int kMax = 1 << 18;
    std::vector<float> bl, br;
    int w = 0, start = 0, len = 0, pos = 0, curDiv = 0, heldCount = 0, refresh = 0;   // refresh > 0: grab a new slice every `refresh` samples
    bool holding = false;
    float mix = 0.0f, wetTarget = 0.4f;
    void init() { bl.assign((size_t)kMax, 0.0f); br.assign((size_t)kMax, 0.0f); clear(); }
    void clear() { std::fill(bl.begin(), bl.end(), 0.0f); std::fill(br.begin(), br.end(), 0.0f); w = 0; holding = false; mix = 0.0f; curDiv = 0; }
    void process(float* L, float* R, int n, int div, float sliceSamples)
    {
        if (bl.empty()) return;
        if (div == 0 && mix < 0.0005f && !holding) { for (int i = 0; i < n; ++i) { bl[(size_t)w] = L[i]; br[(size_t)w] = R[i]; if (++w >= kMax) w = 0; } return; }
        const float mc = 1.0f - std::exp(-1.0f / (0.002f * 44100.0f));
        for (int i = 0; i < n; ++i)
        {
            if (holding && refresh > 0 && ++heldCount >= refresh) holding = false;
            if (div != 0 && (!holding || div != curDiv))
            {
                holding = true; curDiv = div; heldCount = 0;
                len = std::min(kMax - 16, std::max(128, (int)sliceSamples));
                start = w - len; if (start < 0) start += kMax;
                pos = 0;
            }
            else if (div == 0) holding = false;
            float lw = 0.0f, rw = 0.0f;
            if (holding)
            {
                int k = start + pos; if (k >= kMax) k -= kMax;
                const int xf = 48;
                float g = 1.0f;
                if (pos < xf) g = (float)pos / (float)xf; else if (pos > len - xf) g = (float)(len - pos) / (float)xf;
                lw = bl[(size_t)k] * g; rw = br[(size_t)k] * g;
                if (++pos >= len) pos = 0;
            }
            bl[(size_t)w] = L[i]; br[(size_t)w] = R[i]; if (++w >= kMax) w = 0;
            mix += ((holding ? wetTarget : 0.0f) - mix) * mc;
            L[i] = L[i] * (1.0f - mix) + lw * mix;
            R[i] = R[i] * (1.0f - mix) + rw * mix;
        }
    }
};


// Time stretch (granular, pitch preserving): two Hann-windowed grains (1024 samples, 50% overlap) read the recent input while the
// read position advances at rate r < 1 per output sample (r = 1 at 0% .. 0.1 at 100%). When the read position falls too far behind
// the live signal it jumps back to "now". From 50% up the stretched signal is also fed to a stutter (see Retrigger).
// The effect is mixed from 65% dry / 35% wet (just above 0%) to 15% dry / 85% wet (100%).
struct Stretcher
{
    static constexpr int kBuf = 1 << 17, N = 1024, H = 512;
    std::vector<float> bl, br;
    long long wa = 0; double rp = 0.0; int hop = 0, g = 0; float envF = 0.0f, envS = 0.0f; int cool = 0; bool jump = false; int age[2] = {0, 0}; double st[2] = {0, 0}; bool on[2] = {false, false}; bool active = false;
    void init() { bl.assign((size_t)kBuf, 0.0f); br.assign((size_t)kBuf, 0.0f); clear(); }
    void clear() { std::fill(bl.begin(), bl.end(), 0.0f); std::fill(br.begin(), br.end(), 0.0f); wa = 0; rp = 0; hop = 0; g = 0; on[0] = on[1] = false; active = false; }
    inline void rd(double pos, float& l, float& r) const
    {
        const long long i0 = (long long)pos; const float f = (float)(pos - (double)i0);
        const size_t a = (size_t)(i0 & (kBuf - 1)), b = (size_t)((i0 + 1) & (kBuf - 1));
        l = bl[a] + (bl[b] - bl[a]) * f; r = br[a] + (br[b] - br[a]) * f;
    }
    // writes the stretched signal into oL/oR (inputs are L/R); amount 0..1
    void process(const float* L, const float* R, float* oL, float* oR, int n, float amount, float maxLag)
    {
        if (bl.empty()) return;
        const double r = std::exp(-4.2 * std::pow((double)amount, 1.5));      // 2.1.1: read speed 1 -> 1/66 at 100 % (was 1/10)
        const double kLagMin = 300.0;
        for (int i = 0; i < n; ++i)
        {
            bl[(size_t)(wa & (kBuf - 1))] = L[i]; br[(size_t)(wa & (kBuf - 1))] = R[i]; ++wa;
            { const float e = std::fabs(L[i]) + std::fabs(R[i]); envF += (e - envF) * 0.02f; envS += (e - envS) * 0.0006f; if (cool > 0) --cool;
              if (cool == 0 && envF > 3.0f * envS + 2e-3f) { cool = 2205; jump = true; } }      // onset: restart the slow read just before the attack
            if (!active) { oL[i] = L[i]; oR[i] = R[i]; continue; }
            if (jump) { jump = false; rp = (double)wa - kLagMin; hop = 0; }
            if (hop <= 0)
            {
                if ((double)wa - rp > (double)maxLag || (double)wa - rp < 8.0) rp = (double)wa - kLagMin;
                g ^= 1; st[g] = rp; age[g] = 0; on[g] = true; rp += r * (double)H; hop = H;
            }
            --hop;
            float sl = 0.0f, sr = 0.0f;
            for (int k = 0; k < 2; ++k)
            {
                if (!on[k]) continue;
                const float win = 0.5f - 0.5f * std::cos(6.2831853f * (float)age[k] / (float)N);
                float a, b; rd(st[k] + (double)age[k], a, b);
                sl += a * win; sr += b * win;
                if (++age[k] >= N) on[k] = false;
            }
            oL[i] = sl; oR[i] = sr;
        }
    }
};

// Granular scatter (2.4: locked to the tempo): Hann-windowed grains (fade in / fade out, no clicks), one grain per half slice (1/8 .. 1/32 note
// as the zone goes up), always on the song grid. Each grain replays a slice of the recent past chosen by a repeating 8-step pattern
// (stutter, ascending, shuffled...); a new pattern is picked every 2 beats. Hop = half the grain length, so the overlapped windows add up to a constant level.
struct Granulator
{
    static constexpr int kBuf = 1 << 18, kMask = kBuf - 1;
    std::vector<float> bl, br;
    long long w = 0; int hop = 0; double beat = 0.0; long long lastStep = -1;
    struct G { long long pos = 0; int age = 0, len = 1; bool on = false; } g[4];
    void init() { bl.assign((size_t)kBuf, 0.0f); br.assign((size_t)kBuf, 0.0f); clear(); }
    void clear() { std::fill(bl.begin(), bl.end(), 0.0f); std::fill(br.begin(), br.end(), 0.0f); w = 0; hop = 0; lastStep = -1; for (auto& x : g) x.on = false; }
    static float hash01(uint32_t h) { h ^= h >> 16; h *= 0x7feb352dU; h ^= h >> 15; h *= 0x846ca68bU; h ^= h >> 16; return (float)(h >> 8) * (1.0f / 16777216.0f); }
    // t 0..1 = position inside the granular zone. run=false only records.
    void process(const float* L, const float* R, float* oL, float* oR, int n, float t, float beatS, float sr, bool run, double ppq, bool ppqOk)
    {
        if (bl.empty()) return;
        static const int kPat[4][8] = {{1, 1, 1, 1, 1, 1, 1, 1}, {1, 2, 3, 4, 1, 2, 3, 4}, {2, 1, 4, 3, 2, 1, 4, 3}, {1, 1, 3, 3, 2, 2, 4, 1}};
        const double sub = t < 0.34f ? 0.5 : (t < 0.67f ? 0.25 : 0.125);            // grain length in beats (1/8, 1/16, 1/32 note)
        const double step = sub * 0.5;                                                // a grain starts every half grain
        const int len = std::max(64, (int)(sub * (double)beatS));
        const double invBeat = 1.0 / std::max(1.0, (double)beatS);
        if (ppqOk) beat = ppq;
        const int maxPat = std::min(3, (int)(t * 4.0f));
        for (int i = 0; i < n; ++i)
        {
            bl[(size_t)(w & kMask)] = L[i]; br[(size_t)(w & kMask)] = R[i]; ++w;
            if (!run) { oL[i] = L[i]; oR[i] = R[i]; beat += invBeat; continue; }
            const long long st = (long long)std::floor(beat / step);
            if (st != lastStep)
            {
                lastStep = st;
                const long long grp = (long long)std::floor(beat / 2.0);
                const int pi = (int)(hash01((uint32_t)(grp * 2654435761ULL) ^ 0x9E3779B9u) * (float)(maxPat + 1)) % (maxPat + 1);
                const int mult = kPat[pi][(size_t)(((st % 8) + 8) % 8)];
                for (auto& x : g) if (!x.on) { x.on = true; x.age = 0; x.len = len; x.pos = w - (long long)len * (long long)(mult + 1); break; }
            }
            float sl = 0.0f, sr_ = 0.0f;
            for (auto& x : g)
            {
                if (!x.on) continue;
                const float win = 0.5f - 0.5f * std::cos(6.2831853f * (float)x.age / (float)x.len);
                const size_t k = (size_t)((x.pos + x.age) & kMask);
                sl += bl[k] * win; sr_ += br[k] * win;
                if (++x.age >= x.len) x.on = false;
            }
            oL[i] = sl; oR[i] = sr_; beat += invBeat;
        }
    }
};

// Shuffler (2.1.1). The knob works in two zones:
//   0..80 %   BUFFER BREAK: the recent audio is cut into tempo-synced slices (1/4 ... 1/32 as the knob goes up: six steps) and re-ordered by patterns:
//             stutter loop, 4-slice re-order, random skip-back, pair swap, half-gate and reversed slices. A new pattern is chosen every 8 slices;
//             the more knob, the more often a pattern runs and the more complex the patterns. The slices follow the song position when the host plays.
//   80..100 % REVERSE: the last chunk of audio is played backwards (1/4 note at 80 % down to 1/32 at 100 %), chunk length varying from cycle to cycle.
// The effect is mixed 45 % dry / 55 % effect.
struct Shuffler
{
    static constexpr int kMax = 1 << 19, kMask = kMax - 1;
    std::vector<float> bl, br;
    long long w = 0;                                   // absolute write position (the buffer is indexed with & kMask)
    double beat = 0.0; long long lastIdx = -1, grpSeed = -1 << 20;
    long long src = -1, prevSrc = -1, capA = 0, capB = 0; bool srcRev = false, prevRev = false;
    int cnt = 0, fade = 64, sliceLen = 4410, prevLen = 4410, pid = 0, perm = 0; bool altered = false;
    uint32_t rng = 12345u;
    float rcnt = 0.0f, rcurLen = 1.0f; int revStart = 0; bool lastRev = false;     // (old reverse zone, unused)
    long long mIdx = -1, mStart = 0; int mLen = 4410, mCnt = 0, mOp = 0;                // mangler
    void init() { bl.assign((size_t)kMax, 0.0f); br.assign((size_t)kMax, 0.0f); clear(); }
    void clear() { std::fill(bl.begin(), bl.end(), 0.0f); std::fill(br.begin(), br.end(), 0.0f); w = 0; resetState(); }
    void resetState() { lastIdx = -1; grpSeed = -1 << 20; src = prevSrc = -1; srcRev = prevRev = false; cnt = 0; fade = 64; altered = false; rcnt = 0; rcurLen = 1; revStart = 0; lastRev = false; mIdx = -1; mOp = 0; mCnt = 0; }
    float rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (float)(rng >> 8) * (1.0f / 16777216.0f); }
    static float hash01(uint32_t h) { h ^= h >> 16; h *= 0x7feb352dU; h ^= h >> 15; h *= 0x846ca68bU; h ^= h >> 16; return (float)(h >> 8) * (1.0f / 16777216.0f); }
    void process(float* L, float* R, int n, float amount, float beatSamples, double ppq, bool ppqOk)
    {
        if (bl.empty()) return;
        if (amount <= 0.001f)    // off: only keep recording so that it can start with history
        {
            for (int i = 0; i < n; ++i) { bl[(size_t)(w & kMask)] = L[i]; br[(size_t)(w & kMask)] = R[i]; ++w; }
            resetState(); return;
        }
        const double invBeat = 1.0 / std::max(1.0, (double)beatSamples);
        if (ppqOk) beat = ppq;
        const bool reverse = amount >= 0.8f;            // (name kept) 80..100 %: the mangler
        const float wet = 0.55f * std::min(1.0f, amount / 0.25f), dry = 1.0f - wet;       // 2.4: continuous growth
        if (reverse != lastRev) { lastRev = reverse; lastIdx = -1; src = prevSrc = -1; fade = 64; mIdx = -1; mOp = 0; }
        if (reverse)
        {
            // MANGLER (2.3.1): every slice is locked to the song position (1/4 at 80 % .. 1/32 at 100 %); each one is either live or one of seven
            // manglings of the slice that just passed: reversed, stutter x2 / x4, reversed stutter, half speed, double speed x2, reversed half speed.
            const float rr = std::min(1.0f, std::max(0.0f, (amount - 0.8f) / 0.2f));
            static const double kMang[6] = {2.0, 1.0, 0.5, 0.25, 1.0 / 6.0, 0.125};          // 2.4: from half a bar down
            const double mb = kMang[std::min(5, (int)(rr * 6.0f))];
            const long long mS = std::max<long long>(256, (long long)(mb * (double)beatSamples));
            const float pm = 0.6f + 0.4f * rr;
            for (int i = 0; i < n; ++i)
            {
                const float inL = L[i], inR = R[i];
                const long long sidx = (long long)std::floor(beat / mb);
                if (sidx != mIdx && mIdx - sidx != 1)
                {
                    mIdx = sidx; mStart = w; mLen = (int)std::min<long long>(mS, kMax / 4); mCnt = 0; mOp = 0;
                    const uint32_t h = (uint32_t)(sidx * 2654435761ULL) ^ 0x85EBCA6Bu;
                    if (hash01(h) < pm) mOp = 1 + (int)(hash01(h * 1664525u + 1013904223u) * 7.0f) % 7;
                    if (mStart - mLen < 0 || w - (mStart - mLen) > kMax - 2 * mLen - 128) mOp = 0;
                }
                float al = inL, ar = inR; float wg = 0.0f;
                if (mOp > 0)
                {
                    const double B = (double)(mStart - mLen); const int len = mLen; const int c = std::min(mCnt, len - 1);
                    double pos = B; int per = 0;
                    switch (mOp)
                    {
                        case 1: pos = B + (double)(len - 1 - c); break;
                        case 2: per = std::max(64, len / 2); pos = B + (double)(len - per) + (double)(c % per); break;
                        case 3: per = std::max(64, len / 4); pos = B + (double)(len - per) + (double)(c % per); break;
                        case 4: per = std::max(64, len / 2); pos = B + (double)(len - 1 - (c % per)); break;
                        case 5: pos = B + 0.5 * (double)c; break;
                        case 6: per = std::max(64, len / 2); pos = B + (double)((2 * c) % len); break;
                        default: pos = B + 0.5 * (double)(len - c); break;
                    }
                    const long long i0 = (long long)std::floor(pos); const float fr = (float)(pos - (double)i0);
                    const size_t a0 = (size_t)(i0 & kMask), a1 = (size_t)((i0 + 1) & kMask);
                    float sl = bl[a0] + (bl[a1] - bl[a0]) * fr, srr = br[a0] + (br[a1] - br[a0]) * fr;
                    float es = 1.0f;
                    if (per > 0) { const int q = c % per; es = std::min(1.0f, std::min((float)q, (float)(per - q)) / 48.0f); }
                    wg = std::min(1.0f, std::min((float)c, (float)(len - c)) / 96.0f);          // slice edges: live signal fills the gaps
                    al = sl * es; ar = srr * es;
                }
                L[i] = inL * (1.0f - wet * wg) + wet * wg * al; R[i] = inR * (1.0f - wet * wg) + wet * wg * ar;
                bl[(size_t)(w & kMask)] = inL; br[(size_t)(w & kMask)] = inR; ++w;
                beat += invBeat; ++mCnt;
            }
            return;
        }
        // ---- buffer break zone
        const float t = amount / 0.8f;                                                 // 0..1 over the zone
        static const double kSliceBeats[6] = {1.0, 0.5, 1.0 / 3.0, 0.25, 1.0 / 6.0, 0.125};     // 1/4, 1/8, 1/8T, 1/16, 1/16T, 1/32
        const double sliceBeats = kSliceBeats[std::min(5, (int)(t * 6.0f))];
        const long long sliceS = std::max<long long>(64, (long long)(sliceBeats * (double)beatSamples));
        const float prob = 0.25f + 0.75f * t;
        for (int i = 0; i < n; ++i)
        {
            const float inL = L[i], inR = R[i];
            const long long sidx = (long long)std::floor(beat / sliceBeats);
            if (sidx != lastIdx && lastIdx - sidx != 1)         // a new slice starts (a tiny step back of the song position is ignored)
            {
                lastIdx = sidx;
                prevSrc = src; prevRev = srcRev; prevLen = sliceLen; sliceLen = (int)std::min<long long>(sliceS, kMax / 4); cnt = 0; fade = 0;
                const int j = (int)(((sidx % 8) + 8) % 8); const long long grp = (sidx - j) / 8;
                if (grp != grpSeed)
                {
                    grpSeed = grp; const uint32_t h = (uint32_t)(grp * 2654435761ULL) ^ 0x9E3779B9u;
                    altered = hash01(h) < prob; pid = (int)(hash01(h * 1664525u + 1013904223u) * (t < 0.4f ? 3.0f : 6.0f)); perm = (int)((h >> 8) % 3u);
                }
                src = -1; srcRev = false;
                if (altered)
                {
                    const long long sl = sliceLen;
                    switch (pid)
                    {
                        case 0: if (j == 0) capA = w - sl; src = capA; break;                                            // stutter: loop the slice that just passed
                        case 1:                                                                                          // re-order the last 4 slices
                        {
                            static const int kPerm[3][4] = {{2, 0, 3, 1}, {3, 2, 1, 0}, {1, 3, 0, 2}};
                            if (j % 4 == 0) capB = w - 4 * sl;
                            src = capB + (long long)kPerm[perm][j % 4] * sl; break;
                        }
                        case 2: src = w - (long long)(1 + std::min(5, (int)(rnd() * 6.0f))) * sl; break;                 // skip back to a random earlier slice
                        case 3: if (j % 2 == 0) capB = w - 2 * sl; src = (j % 2 == 0) ? capB + sl : capB; break;         // swap the order of pairs
                        case 4: if (j % 2 == 0) { if (j % 4 == 0) capA = w - sl; src = capA; } break;                    // half-gate: stutter / live
                        default: if (j % 2 == 1) { src = w - sl; srcRev = true; } break;                                 // reversed slices alternating with live
                    }
                    if (src >= 0 && (src < 0 || src + sl > w || w - src > kMax - 2 * sl - 128)) src = -1;               // not (yet) in the buffer: stay live
                }
            }
            float al = inL, ar = inR;
            if (src >= 0)
            {
                const int c = std::min(cnt, sliceLen - 1);
                const long long idx = srcRev ? src + sliceLen - 1 - c : src + c;
                al = bl[(size_t)(idx & kMask)]; ar = br[(size_t)(idx & kMask)];
            }
            if (fade < 64)
            {
                float pl = inL, pr = inR;
                if (prevSrc >= 0)
                {
                    const long long idx = prevRev ? prevSrc - 1 - fade : prevSrc + prevLen + fade;
                    if (idx < w && w - idx < kMax - 64) { pl = bl[(size_t)(idx & kMask)]; pr = br[(size_t)(idx & kMask)]; }
                }
                const float f = (float)fade / 64.0f; ++fade;
                al = pl * (1.0f - f) + al * f; ar = pr * (1.0f - f) + ar * f;
            }
            L[i] = inL * dry + wet * al; R[i] = inR * dry + wet * ar;
            bl[(size_t)(w & kMask)] = inL; br[(size_t)(w & kMask)] = inR; ++w;
            beat += invBeat; ++cnt;
        }
    }
};

// Sample-rate reducer, 300 Hz at full (sample & hold at a lowered rate, no anti-aliasing: that is the effect).
struct Crusher
{
    float ph = 0, hl = 0, hr = 0, gg = 1.0f, lpl = 0, lpr = 0, wS = 0; double gph = 0.0;
    void clear() { ph = hl = hr = 0; gg = 1.0f; gph = 0.0; lpl = lpr = 0; wS = 0; }
    // gateBeats > 0: rhythmic gate (50% duty) of that length in beats; gph0 = position in that grid (0..1) at the start of the block
    void process(float* L, float* R, int n, float rate, float sr, float gateBeats, float bpm, double gph0, float wide = 0.0f)
    {
        const float inc = rate / sr;
        const bool gate = gateBeats > 0.0f;
        const double ginc = gate ? (double)bpm / 60.0 / (double)sr / (double)gateBeats : 0.0;
        if (gate) gph = gph0;
        const float gc = 1.0f - std::exp(-1.0f / (0.002f * sr));
        const float lg = 1.0f - std::exp(-6.2831853f * 0.45f * rate / sr);        // V2.1: gentle low-pass at the new Nyquist before the hold (less harsh aliasing)
        for (int i = 0; i < n; ++i)
        {
            lpl += lg * (L[i] - lpl); lpr += lg * (R[i] - lpr);
            ph += inc;
            if (ph >= 1.0f) { ph -= 1.0f; hl = lpl; hr = lpr; }
            float yl = hl, yr = hr;
            gg += ((gate ? (gph < 0.5 ? 1.0f : 0.0f) : 1.0f) - gg) * gc;
            if (gate) { gph += ginc; if (gph >= 1.0) gph -= 1.0; }
            yl *= gg; yr *= gg;
            wS += (wide - wS) * 0.002f;
            if (wS > 1.0e-4f)                      // 2.3: the mid moves into the side (wide = how much, 0.9 at SRReduce 100 %)
            {
                const float m = 0.5f * (yl + yr), sd = 0.5f * (yl - yr), m2 = m * (1.0f - wS), s2 = sd + m * wS;
                yl = m2 + s2; yr = m2 - s2;
            }
            L[i] = yl; R[i] = yr;
        }
    }
};

// Rhythmic gater (2.3.1): smooth gate shape (no hard edges), 50 % open / 50 % closed. `depth` 0..1 is how far the closed half drops.
// Synced to the host position when it is playing. When the note value changes the gate first opens (15 ms), then switches grid, then closes again: no clicks.
struct Gater
{
    float gg = 1.0f, dEff = 0.0f; double gph = 0.0; float cur = 0.0f;
    void clear() { gg = 1.0f; dEff = 0.0f; gph = 0.0; cur = 0.0f; }
    void process(float* L, float* R, int n, float beats, float bpm, float sr, float depth, bool sync, double gph0)
    {
        const float dc = 1.0f - std::exp(-1.0f / (0.015f * sr)), gc = 1.0f - std::exp(-1.0f / (0.0015f * sr));
        bool change = cur > 0.0f && std::fabs(beats - cur) > 1.0e-4f;
        if (cur <= 0.0f) { cur = beats; if (sync) gph = gph0; }
        double ginc = (double)bpm / 60.0 / (double)sr / (double)cur;
        if (sync && !change) gph = gph0;
        for (int i = 0; i < n; ++i)
        {
            const float tgtD = change ? 0.0f : depth;
            dEff += (tgtD - dEff) * dc;
            if (change && dEff < 0.01f) { cur = beats; change = false; ginc = (double)bpm / 60.0 / (double)sr / (double)cur; if (sync) gph = gph0; }
            float x = 0.5f + 2.0f * std::cos(6.2831853f * (float)gph); x = x < 0.0f ? 0.0f : (x > 1.0f ? 1.0f : x);
            x = x * x * (3.0f - 2.0f * x);
            const float tg = 1.0f - (1.0f - x) * dEff;
            gg += (tg - gg) * gc;
            gph += ginc; if (gph >= 1.0) gph -= 1.0;
            L[i] *= gg; R[i] *= gg;
        }
    }
};

// Reverser (2.4): replaces the old gater in the top zone of TStretch. Each slice (1/4, 1/8, 1/16 or 1/32 note, locked to the host position)
// plays the slice that just passed BACKWARDS. Short edge fades, no clicks. depth fades in/out over 15 ms.
struct Reverser
{
    static constexpr int kMax = 1 << 20, kMask = kMax - 1;
    std::vector<float> bl, br;
    long long w = 0, idx = -1, start = 0, rec = 0; int len = 4410, cnt = 0; double beat = 0.0; float dEff = 0.0f;
    void init() { bl.assign((size_t)kMax, 0.0f); br.assign((size_t)kMax, 0.0f); clear(); }
    void clear() { std::fill(bl.begin(), bl.end(), 0.0f); std::fill(br.begin(), br.end(), 0.0f); w = 0; idx = -1; start = 0; rec = 0; cnt = 0; dEff = 0.0f; }
    void process(float* L, float* R, int n, double sliceBeats, float beatSamples, double ppq, bool ppqOk, float depth, float sr)
    {
        if (bl.empty()) return;
        const double invBeat = 1.0 / std::max(1.0, (double)beatSamples);
        if (ppqOk) beat = ppq;
        const float dc = 1.0f - std::exp(-1.0f / (0.015f * sr));
        const long long mS = std::max<long long>(256, (long long)(sliceBeats * (double)beatSamples));
        for (int i = 0; i < n; ++i)
        {
            const float inL = L[i], inR = R[i];
            dEff += (depth - dEff) * dc;
            const long long sidx = (long long)std::floor(beat / sliceBeats);
            if (sidx != idx && idx - sidx != 1) { idx = sidx; start = w; len = (int)std::min<long long>(mS, kMax / 4); cnt = 0; }
            if (dEff > 0.001f && cnt < len && start - len >= 0 && w - (start - len) < kMax - 256)
            {
                const int c = cnt;
                const long long pos = start - 1 - c;
                const float wg = std::min(1.0f, std::min((float)c, (float)(len - c)) / 96.0f) * dEff;
                const size_t a = (size_t)(pos & kMask);
                L[i] = inL * (1.0f - wg) + bl[a] * wg; R[i] = inR * (1.0f - wg) + br[a] * wg;
            }
            bl[(size_t)(w & kMask)] = inL; br[(size_t)(w & kMask)] = inR; ++w; ++rec; ++cnt;
            beat += invBeat;
        }
    }
};

// Compressor with automatic make-up. One knob: threshold goes 0 .. -38 dB, ratio 1 .. 20.
struct GlitchComp
{
    float env = 0.0f;
    void clear() { env = 0.0f; }
    void process(float* L, float* R, int n, float amount, float sr)
    {
        const float thr = -38.0f * amount, ratio = 1.0f + 19.0f * amount;
        const float slope = 1.0f - 1.0f / ratio;
        const float makeup = std::pow(10.0f, (-thr * slope * (0.6f + 0.25f * amount * amount)) / 20.0f);
        const float ac = 1.0f - std::exp(-1.0f / (0.004f * sr)), rc = 1.0f - std::exp(-1.0f / (0.12f * sr));
        for (int i = 0; i < n; ++i)
        {
            const float pk = std::max(std::fabs(L[i]), std::fabs(R[i]));
            env += (pk - env) * (pk > env ? ac : rc);
            float g = 1.0f;
            if (env > 1.0e-5f)
            {
                const float db = 20.0f * std::log10(env);
                const float over = db - thr;
                if (over > 0.0f) g = std::pow(10.0f, -over * slope / 20.0f);
            }
            g *= makeup;
            L[i] *= g; R[i] *= g;
        }
    }
};

// Fixed look-ahead peak limiter: +5 dB make-up gain, -0.2 dBFS ceiling.
struct Limiter
{
    static constexpr int kMax = 256;
    float bufL[kMax], bufR[kMax], tgt[kMax];
    int len = 64, w = 0;
    float env = 1.0f, g = 1.0f, relCoef = 0.0005f, atkCoef = 0.1f;
    static constexpr float kPre = 1.99526231f;       // +6 dB (2.4)
    static constexpr float kCeil = 0.97723722f;      // -0.2 dBFS
    void init(float sr)
    {
        len = std::min(kMax - 1, std::max(16, (int)(0.0015f * sr)));
        relCoef = 1.0f - std::exp(-1.0f / (0.08f * sr));
        atkCoef = 1.0f - std::exp(-1.0f / ((float)len * 0.2f));
        clear();
    }
    void clear()
    {
        for (int i = 0; i < kMax; ++i) { bufL[i] = bufR[i] = 0.0f; tgt[i] = 1.0f; }
        w = 0; env = g = 1.0f;
    }
    inline void tick(float& l, float& r)
    {
        l *= kPre; r *= kPre;
        const float pk = std::max(std::fabs(l), std::fabs(r));
        tgt[w] = pk > kCeil ? kCeil / pk : 1.0f;
        bufL[w] = l; bufR[w] = r;
        float mn = 1.0f;
        for (int i = 0; i < len; ++i) { int k = w - i; if (k < 0) k += kMax; mn = std::min(mn, tgt[k]); }
        if (mn < env) env = mn; else env += (mn - env) * relCoef;
        g += (env - g) * atkCoef;
        int rd = w - (len - 1); if (rd < 0) rd += kMax;
        l = bufL[rd] * g; r = bufR[rd] * g;
        l = std::min(std::max(l, -kCeil), kCeil); r = std::min(std::max(r, -kCeil), kCeil);
        if (++w >= kMax) w = 0;
    }
};

// ---- voice presets ------------------------------------------------------------

struct VoicePatch
{
    const char* name;
    int mode; float tune, decay, sens, width, swpSpd, swpRng; int dir;
    float lfoSpd, lfoDep; int lfoShp; bool sh;
};

// dir: 0 Off, 1 Up, 2 Down.  lfoShp: 0 Off, 1 Square, 2 Triangle.  mode: 0..11 = A..L
const VoicePatch kPatches[] = {
    {"Hat",     5, 1200, 220, 60, 12000,  20,  0, 0,  5,  0, 0, false},
    {"Bass",    0,   55,1100, 70,  2500, 150, 25, 2,  5,  0, 0, false},
    {"Kick",    0,   55, 300, 70,  3000,  40, 60, 2,  5,  0, 0, false},
    {"SubKick", 0,   42, 700, 70,  1200,  70, 45, 2,  5,  0, 0, false},
    {"Snare",   4,  190, 180, 80,  9000,  25, 30, 2,  5,  0, 0, false},
    {"Tick",    2,  900,  40, 80, 11000,  10, 20, 2,  5,  0, 0, false},
    {"CHat",    5, 1000,  45, 60, 12000,  20,  0, 0,  5,  0, 0, false},
    {"OHat",    5, 1000, 400, 60, 12000,  20,  0, 0,  5,  0, 0, false},
    {"Tom",     1,  120, 350, 70,  5000,  90, 40, 2,  5,  0, 0, false},
    {"Clap",    5,  150, 150, 80,  3500,  20,  0, 0,  5,  0, 0, false},
    {"Zap",     3, 1200, 200, 80,  9000, 100, 90, 2,  5,  0, 0, false},
    {"Laser",   1,  800, 300, 70, 10000, 180, 85, 2, 12, 20, 2, false},
    {"Bell",    1,  520, 900, 60, 12000,  60,  0, 0,  5,  0, 0, false},
    {"Noise",   5,  500, 600, 60,  6000,  60,  0, 0,  5,  0, 0, false},
    // 12..
    {"DeepKick", 0,  48, 900, 70,   800, 120, 70, 2,  5,  0, 0, false},
    {"PunchKick",0,  65, 220, 70,  5000,  60, 50, 2,  5,  0, 0, false},
    {"ClickKick",2,  80, 160, 70,  7000,  35, 60, 2,  5,  0, 0, false},
    {"Rim",      2, 420,  60, 80,  9000,  15, 25, 2,  5,  0, 0, false},
    {"Snare2",   4, 230, 260, 80,  8000,  30, 35, 2,  5,  0, 0, false},
    {"FMSnare",  1, 260, 200, 80, 10000,  40, 40, 2,  5,  0, 0, false},
    {"HatClosed",5,1400,  40, 60, 12000,  20,  0, 0,  5,  0, 0, false},
    {"HatOpen",  5,1400, 600, 60, 12000,  20,  0, 0,  5,  0, 0, false},
    {"Shaker",   5, 800, 180, 60,  8000,  20,  0, 0,  5,  0, 0, false},
    {"Conga",    1, 330, 260, 70,  7000,  80, 25, 2,  5,  0, 0, false},
    {"LowTom",   1,  90, 500, 70,  4000, 100, 45, 2,  5,  0, 0, false},
    {"HiTom",    1, 220, 280, 70,  6000,  70, 35, 2,  5,  0, 0, false},
    {"Cowbell",  2, 540, 350, 70,  9000,  20,  0, 0,  5,  0, 0, false},
    {"Blip",     0,1500,  70, 80, 12000,  30, 60, 1,  5,  0, 0, false},
    {"Pew",      3,2000, 250, 80, 12000, 150, 95, 2,  5,  0, 0, false},
    {"WobbleBass",0, 55,1800, 70,  2500, 200,  0, 0,  6, 40, 2, false},
    {"SubDrone", 0,  36,2800, 70,   600, 200,  0, 0, 0.4f, 20, 2, false},
    {"Metal",    4, 700, 500, 60, 12000,  60,  0, 0,  5,  0, 0, false},
    {"Rise",     3, 300,1200, 80,  9000,2000, 80, 1,  5,  0, 0, false},
    {"Bleeps",   1, 900, 150, 70, 11000,  50,  0, 0, 12, 30, 0, true},
    {"ZapDown",  3,3000, 180, 80, 12000, 100, 90, 2,  5,  0, 0, false},
    {"TickHi",   2,1800,  30, 80, 12000,  10,  0, 0,  5,  0, 0, false},
    {"Crash",    5,3000,1800, 60, 12000,  20,  0, 0,  5,  0, 0, false},
    {"Kick808",  0,  50,1400, 70,   900,  90, 55, 2,  5,  0, 0, false},
    {"Bongo",    1, 420, 180, 70,  7000,  60, 30, 2,  5,  0, 0, false},
    {"TomElec",  3, 150, 400, 70,  5000, 200, 70, 2,  5,  0, 0, false},
    {"Laser2",   1,1200, 400, 70, 10000, 250, 90, 2, 18, 25, 2, false},
    // ---- V2 modes: G phase modulation + feedback, H ring/AM, I hard sync, J wavefolder, K 6-osc metal, L Karplus-Strong
    {"PMBass",    6,  55, 700, 70,  3500, 100, 25, 2,  5,  0, 0, false},
    {"PMKick",    6,  52, 380, 70,  4500,  70, 75, 2,  5,  0, 0, false},
    {"RubberTom", 6, 110, 450, 70,  6000, 180, 65, 2,  5,  0, 0, false},
    {"PMBell",    6, 520,1800, 60, 10000, 100,  0, 0,  5,  0, 0, false},
    {"PMZap",     6,1100, 260, 80, 11000, 140, 95, 2,  5,  0, 0, false},
    {"PMSnare",   6, 200, 220, 80,  9000,  45, 40, 2,  5,  0, 0, false},
    {"RingBell",  7, 480,1500, 60, 12000, 100,  0, 0,  5,  0, 0, false},
    {"RingRim",   7, 700, 130, 80,  9000,  20, 30, 2,  5,  0, 0, false},
    {"Industrial",7, 140, 520, 70,  7000,  60, 40, 2,  9, 15, 2, false},
    {"RingZap",   7,1500, 300, 80, 11000, 200,100, 2,  5,  0, 0, false},
    {"RingTom",   7, 100, 380, 70,  5000,  90, 45, 2,  5,  0, 0, false},
    {"SyncLaser", 8, 220, 380, 70, 11000, 350, 95, 2,  5,  0, 0, false},
    {"SyncKick",  8,  52, 420, 70,  5000, 120, 85, 2,  5,  0, 0, false},
    {"SyncSnap",  8, 160, 200, 80,  9000,  80, 70, 2,  5,  0, 0, false},
    {"SyncRise",  8,  90,1600, 70,  9000,1800, 90, 1,  5,  0, 0, false},
    {"SyncBass",  8,  42,1400, 70,  3000, 200, 40, 2, 0.8f,20, 2, false},
    {"FoldKick",  9,  50, 500, 70,  6000,  80, 55, 2,  5,  0, 0, false},
    {"FoldBass",  9,  41,1600, 70,  4500, 250, 30, 2,  4, 25, 2, false},
    {"FoldTom",   9, 120, 420, 70,  7000, 110, 50, 2,  5,  0, 0, false},
    {"FoldPluck", 9, 330, 280, 80, 10000,  60,  0, 0,  5,  0, 0, false},
    {"FoldSnare", 9, 210, 230, 80, 10000,  40, 35, 2,  5,  0, 0, false},
    {"MetalHatC",10, 210, 100, 60, 12000,  20,  0, 0,  5,  0, 0, false},
    {"MetalHatO",10, 210, 500, 60, 12000,  20,  0, 0,  5,  0, 0, false},
    {"MetalCrash",10,180,2000, 60, 12000,  20,  0, 0,  5,  0, 0, false},
    {"MetalRide",10, 330,1300, 60, 12000,  20,  0, 0,  5,  0, 0, false},
    {"MetalClang",10, 90, 900, 60,  9000,  60, 20, 2,  5,  0, 0, false},
    {"MetalClap",10, 150, 160, 60,  9000,  30,  0, 0,  5,  0, 0, false},
    {"KSString", 11, 110,1400, 70,  5000, 100,  0, 0,  5,  0, 0, false},
    {"KSMarimba",11, 262, 650, 70,  2500, 100,  0, 0,  5,  0, 0, false},
    {"KSPluck",  11, 196, 900, 70,  9000, 100,  0, 0,  5,  0, 0, false},
    {"KSTube",   11, 330,1900, 70,  3000, 100,  0, 0,  5,  0, 0, false},
    {"KSTabla",  11, 140, 520, 70,  2500,  60, 35, 2,  5,  0, 0, false},
    {"KSBass",   11,  55,1800, 70,  3500, 100,  0, 0,  5,  0, 0, false},
    {"KSDrum",   11,  90, 420, 70,  1500,  80, 40, 2,  5,  0, 0, false},
    {"KSHarp",   11, 440,2200, 70,  7000, 100,  0, 0,  5,  0, 0, false},
    // ---- 2.4: tonal patches for the chromatic factory presets (leads, strings, stabs, boings)
    {"SawLead",   0, 262, 900, 70,  7000, 100,  0, 0, 5.5f, 12, 2, false},
    {"SyncLead",  8, 262, 900, 70,  9000, 100,  0, 0, 5.5f, 10, 2, false},
    {"PulseLead", 4, 262, 800, 70,  3500, 100,  0, 0, 5.5f, 10, 2, false},
    {"PMLead",    6, 262, 900, 70,  8000, 100,  0, 0, 5.5f, 10, 2, false},
    {"FoldLead",  9, 262, 900, 70,  9000, 100,  0, 0,  5,  10, 2, false},
    {"SawStr",    0, 220,2200, 70,  4000, 100,  0, 0, 0.6f, 0.5, 2, false},
    {"PMStr",     6, 220,2200, 70,  4500, 100,  0, 0, 0.7f, 0.5, 2, false},
    {"SyncStr",   8, 220,2200, 70,  5000, 100,  0, 0, 0.5f, 0.5, 2, false},
    {"FoldStr",   9, 220,2200, 70,  4500, 100,  0, 0, 0.8f, 0.5, 2, false},
    {"Boing",     6, 180, 600, 70,  6000, 220, 70, 1,  6,  60, 2, false},
    {"Boing2",    1, 240, 500, 70,  7000, 300, 80, 2,  7,  45, 2, false},
    // 2.4: one set of 11 patches per genre kit (no sound is shared between factory presets)
    // 2.4: variants so that a patch is never shared between two category presets
    {"LdBlip", 4, 1500, 70, 80, 4000, 40, 25, 2, 5, 0, 0, false},
    {"StFold", 1, 262, 900, 70, 6500, 60, 20, 2, 5, 0, 0, false},
    {"LdFPluck", 3, 330, 280, 80, 7000, 90, 30, 2, 5, 0, 0, false},
    {"PlKSBass", 11, 55, 1800, 70, 6500, 100, 0, 0, 5, 0, 0, false},
    {"BlHarp", 7, 440, 2200, 70, 9000, 100, 0, 0, 5, 0, 0, false},
    {"BlMarimba", 1, 262, 650, 70, 4500, 60, 0, 0, 5, 0, 0, false},
    {"StMarimba", 6, 262, 650, 70, 5000, 70, 15, 2, 5, 0, 0, false},
    {"LdKSPl", 6, 196, 900, 70, 6000, 100, 0, 0, 5, 0, 0, false},
    {"BlKSPl", 1, 196, 900, 70, 7000, 100, 0, 0, 5, 0, 0, false},
    {"StKSPl", 7, 196, 900, 70, 8000, 50, 10, 2, 5, 0, 0, false},
    {"BpKSPl", 2, 196, 900, 70, 9000, 30, 30, 2, 5, 0, 0, false},
    {"PlKSTube", 11, 330, 1900, 70, 5500, 100, 0, 0, 5, 0, 0, false},
    {"LdPMBell", 8, 520, 1800, 60, 9000, 100, 0, 0, 5, 0, 0, false},
    {"StPMBell", 10, 520, 1800, 60, 10000, 100, 0, 0, 5, 0, 0, false},
    {"PlPMBell", 9, 520, 1800, 60, 8000, 100, 0, 0, 5, 0, 0, false},
    {"StPMLead", 7, 262, 900, 70, 7500, 50, 10, 2, 5.5f, 0, 0, false},
    {"BpPMZap", 1, 1100, 260, 80, 11000, 120, 80, 2, 5, 0, 0, false},
    {"LsPMZap", 8, 1100, 260, 80, 11000, 140, 95, 2, 5, 0, 0, false},
    {"LdPew", 4, 2000, 250, 80, 9000, 200, 90, 2, 5, 0, 0, false},
    {"BpPew", 1, 2000, 250, 80, 11000, 60, 60, 2, 5, 0, 0, false},
    {"LsPew", 7, 2000, 250, 80, 10000, 150, 85, 2, 5, 0, 0, false},
    {"StPulse", 3, 262, 800, 70, 5000, 80, 20, 2, 5.5f, 0, 0, false},
    {"StRingBell", 10, 480, 1500, 60, 11000, 100, 0, 0, 5, 0, 0, false},
    {"BsRubber", 9, 110, 450, 70, 5000, 150, 60, 2, 5, 0, 0, false},
    {"StSaw", 2, 262, 900, 70, 6000, 60, 15, 2, 5.5f, 0, 0, false},
    {"StSyncBass", 9, 42, 1400, 70, 4000, 120, 40, 2, 0.8f, 0, 0, false},
    {"StSyncLead", 11, 262, 900, 70, 8000, 100, 0, 0, 5.5f, 0, 0, false},
    // 2.4: 16 patches per genre kit (kick, rim, snare, clap, e-snare, low/mid/high tom, closed/pedal/open hat, crash, ride, 3 percussion): no sound is shared between presets
    {"ElKick", 0, 50, 520, 70, 3500, 55, 95, 2, 5, 0, 0, false},
    {"ElRim", 2, 520, 60, 70, 9000, 25, 85, 2, 5, 0, 0, false},
    {"ElSnare", 4, 240, 230, 70, 11000, 45, 85, 2, 5, 0, 0, false},
    {"ElClap", 5, 180, 170, 70, 4500, 40, 70, 2, 5, 0, 0, false},
    {"ElESnare", 1, 300, 190, 70, 10000, 60, 90, 2, 5, 0, 0, false},
    {"ElTomL", 3, 102, 532, 70, 4500, 280, 90, 2, 5, 0, 0, false},
    {"ElTomM", 3, 170, 380, 70, 6000, 200, 90, 2, 5, 0, 0, false},
    {"ElTomH", 3, 263.5, 285, 70, 7800, 140, 90, 2, 5, 0, 0, false},
    {"ElHatC", 5, 1500, 38, 70, 12000, 40, 60, 2, 5, 0, 0, false},
    {"ElHatP", 2, 2200, 28, 70, 12000, 30, 70, 2, 5, 0, 0, false},
    {"ElHatO", 5, 1300, 480, 70, 11000, 60, 60, 2, 5, 0, 0, false},
    {"ElCrash", 5, 2500, 1100, 70, 12000, 120, 60, 2, 5, 0, 0, false},
    {"ElRide", 2, 560, 300, 70, 8000, 50, 80, 2, 5, 0, 0, false},
    {"ElP1", 2, 1250, 70, 70, 9000, 20, 70, 2, 5, 0, 0, false},
    {"ElP2", 3, 900, 260, 70, 10000, 150, 90, 2, 5, 0, 0, false},
    {"ElP3", 5, 2800, 60, 70, 10000, 30, 50, 2, 5, 0, 0, false},
    {"LfKick", 0, 52, 420, 70, 1800, 35, 40, 2, 5, 0, 0, false},
    {"LfRim", 2, 330, 70, 70, 4500, 15, 25, 2, 5, 0, 0, false},
    {"LfSnare", 4, 170, 300, 70, 4200, 25, 25, 2, 5, 0, 0, false},
    {"LfClap", 5, 140, 190, 70, 2800, 15, 0, 0, 5, 0, 0, false},
    {"LfESnare", 5, 300, 300, 70, 2000, 20, 0, 0, 5, 0, 0, false},
    {"LfTomL", 1, 70, 602, 70, 2250, 84, 30, 2, 5, 0, 0, false},
    {"LfTomM", 1, 100, 430, 70, 3000, 60, 30, 2, 5, 0, 0, false},
    {"LfTomH", 1, 160, 322, 70, 3900, 50, 30, 2, 5, 0, 0, false},
    {"LfHatC", 5, 900, 55, 70, 5500, 20, 0, 0, 5, 0, 0, false},
    {"LfHatP", 5, 700, 150, 70, 4500, 20, 0, 0, 5, 0, 0, false},
    {"LfHatO", 5, 900, 420, 70, 5000, 20, 0, 0, 5, 0, 0, false},
    {"LfCrash", 5, 2200, 1600, 70, 6000, 20, 0, 0, 5, 0, 0, false},
    {"LfRide", 1, 380, 800, 70, 5000, 40, 20, 2, 5, 0, 0, false},
    {"LfP1", 5, 1800, 140, 70, 4000, 20, 0, 0, 5, 0, 0, false},
    {"LfP2", 1, 220, 300, 70, 3500, 60, 25, 2, 5, 0, 0, false},
    {"LfP3", 2, 1400, 180, 70, 4000, 20, 0, 0, 5, 0, 0, false},
    {"DnKick", 2, 90, 200, 70, 8500, 25, 75, 2, 5, 0, 0, false},
    {"DnRim", 2, 1100, 35, 70, 12000, 10, 20, 2, 5, 0, 0, false},
    {"DnSnare", 4, 280, 150, 70, 12000, 20, 35, 2, 5, 0, 0, false},
    {"DnClap", 5, 200, 120, 70, 7000, 15, 0, 0, 5, 0, 0, false},
    {"DnESnare", 8, 190, 150, 70, 10500, 55, 55, 2, 5, 0, 0, false},
    {"DnTomL", 1, 148.8, 322, 70, 5250, 84, 30, 2, 5, 0, 0, false},
    {"DnTomM", 1, 240, 230, 70, 7000, 60, 30, 2, 5, 0, 0, false},
    {"DnTomH", 1, 360, 172, 70, 9100, 50, 30, 2, 5, 0, 0, false},
    {"DnHatC", 5, 3400, 22, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"DnHatP", 2, 3000, 22, 70, 12000, 10, 0, 0, 5, 0, 0, false},
    {"DnHatO", 5, 2000, 260, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"DnCrash", 5, 4200, 700, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"DnRide", 10, 520, 800, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"DnP1", 2, 1700, 30, 70, 12000, 10, 20, 2, 5, 0, 0, false},
    {"DnP2", 3, 2400, 90, 70, 12000, 80, 70, 2, 5, 0, 0, false},
    {"DnP3", 1, 380, 140, 70, 9000, 50, 20, 2, 5, 0, 0, false},
    {"DbKick", 0, 38, 1700, 70, 450, 170, 35, 2, 5, 0, 0, false},
    {"DbRim", 7, 620, 160, 70, 7000, 25, 30, 2, 5, 0, 0, false},
    {"DbSnare", 7, 210, 340, 70, 6000, 50, 35, 2, 5, 0, 0, false},
    {"DbClap", 5, 110, 320, 70, 1800, 15, 0, 0, 5, 0, 0, false},
    {"DbESnare", 11, 180, 380, 70, 2800, 70, 35, 2, 5, 0, 0, false},
    {"DbTomL", 11, 51, 1120, 70, 1350, 98, 45, 2, 5, 0, 0, false},
    {"DbTomM", 11, 85, 800, 70, 1800, 70, 45, 2, 5, 0, 0, false},
    {"DbTomH", 11, 136, 600, 70, 2340, 50, 45, 2, 5, 0, 0, false},
    {"DbHatC", 5, 700, 70, 70, 4200, 20, 0, 0, 5, 0, 0, false},
    {"DbHatP", 5, 1100, 55, 70, 6000, 20, 0, 0, 5, 0, 0, false},
    {"DbHatO", 5, 800, 700, 70, 5200, 20, 0, 0, 5, 0, 0, false},
    {"DbCrash", 5, 1800, 2300, 70, 5000, 20, 0, 0, 5, 0, 0, false},
    {"DbRide", 7, 330, 1700, 70, 8000, 100, 0, 0, 5, 0, 0, false},
    {"DbP1", 11, 140, 450, 70, 2600, 70, 30, 2, 5, 0, 0, false},
    {"DbP2", 7, 700, 600, 70, 6000, 90, 60, 2, 5, 0, 0, false},
    {"DbP3", 2, 520, 120, 70, 4200, 20, 0, 0, 5, 0, 0, false},
    {"HsKick", 0, 58, 380, 70, 6000, 60, 70, 2, 5, 0, 0, false},
    {"HsRim", 1, 520, 45, 70, 10000, 25, 20, 2, 5, 0, 0, false},
    {"HsSnare", 4, 200, 320, 70, 7000, 30, 30, 2, 5, 0, 0, false},
    {"HsClap", 5, 170, 260, 70, 7500, 20, 0, 0, 5, 0, 0, false},
    {"HsESnare", 4, 330, 90, 70, 8000, 20, 20, 2, 5, 0, 0, false},
    {"HsTomL", 1, 80.6, 448, 70, 4125, 112, 40, 2, 5, 0, 0, false},
    {"HsTomM", 1, 130, 320, 70, 5500, 80, 40, 2, 5, 0, 0, false},
    {"HsTomH", 1, 195, 240, 70, 7150, 56, 40, 2, 5, 0, 0, false},
    {"HsHatC", 10, 230, 80, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"HsHatP", 10, 330, 60, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"HsHatO", 10, 190, 480, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"HsCrash", 5, 2800, 2200, 70, 9500, 20, 0, 0, 5, 0, 0, false},
    {"HsRide", 10, 270, 1200, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"HsP1", 5, 2000, 110, 70, 10000, 20, 0, 0, 5, 0, 0, false},
    {"HsP2", 10, 700, 300, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"HsP3", 1, 190, 260, 70, 6500, 70, 35, 2, 5, 0, 0, false},
    {"TcKick", 0, 54, 420, 70, 7000, 45, 70, 2, 5, 0, 0, false},
    {"TcRim", 2, 700, 45, 70, 12000, 10, 35, 2, 5, 0, 0, false},
    {"TcSnare", 6, 200, 200, 70, 9000, 40, 35, 2, 5, 0, 0, false},
    {"TcClap", 5, 150, 100, 70, 9500, 20, 0, 0, 5, 0, 0, false},
    {"TcESnare", 1, 380, 110, 70, 11000, 40, 25, 2, 5, 0, 0, false},
    {"TcTomL", 6, 74.4, 420, 70, 4500, 112, 40, 2, 5, 0, 0, false},
    {"TcTomM", 6, 120, 300, 70, 6000, 80, 40, 2, 5, 0, 0, false},
    {"TcTomH", 6, 186, 225, 70, 7800, 56, 40, 2, 5, 0, 0, false},
    {"TcHatC", 10, 300, 40, 70, 11000, 20, 0, 0, 5, 0, 0, false},
    {"TcHatP", 10, 420, 30, 70, 10000, 20, 0, 0, 5, 0, 0, false},
    {"TcHatO", 10, 260, 220, 70, 11000, 20, 0, 0, 5, 0, 0, false},
    {"TcCrash", 5, 3600, 1500, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"TcRide", 6, 640, 1000, 70, 9000, 60, 0, 0, 5, 0, 0, false},
    {"TcP1", 2, 1100, 60, 70, 12000, 10, 30, 2, 5, 0, 0, false},
    {"TcP2", 6, 1500, 120, 70, 10000, 60, 40, 2, 5, 0, 0, false},
    {"TcP3", 1, 260, 160, 70, 8000, 40, 20, 2, 5, 0, 0, false},
    {"MnKick", 0, 52, 330, 70, 5000, 45, 75, 2, 5, 0, 0, false},
    {"MnRim", 2, 1500, 25, 70, 12000, 8, 15, 2, 5, 0, 0, false},
    {"MnSnare", 2, 900, 110, 70, 6000, 12, 20, 2, 5, 0, 0, false},
    {"MnClap", 5, 260, 90, 70, 3800, 20, 0, 0, 5, 0, 0, false},
    {"MnESnare", 11, 330, 180, 70, 7500, 60, 25, 2, 5, 0, 0, false},
    {"MnTomL", 11, 161.2, 364, 70, 3750, 84, 20, 2, 5, 0, 0, false},
    {"MnTomM", 11, 260, 260, 70, 5000, 60, 20, 2, 5, 0, 0, false},
    {"MnTomH", 11, 390, 195, 70, 6500, 50, 20, 2, 5, 0, 0, false},
    {"MnHatC", 10, 360, 24, 70, 9000, 20, 0, 0, 5, 0, 0, false},
    {"MnHatP", 10, 520, 28, 70, 8000, 20, 0, 0, 5, 0, 0, false},
    {"MnHatO", 10, 330, 170, 70, 10000, 20, 0, 0, 5, 0, 0, false},
    {"MnCrash", 11, 260, 2400, 70, 5000, 100, 0, 0, 5, 0, 0, false},
    {"MnRide", 11, 520, 1300, 70, 8000, 100, 0, 0, 5, 0, 0, false},
    {"MnP1", 2, 3400, 12, 70, 12000, 10, 0, 0, 5, 0, 0, false},
    {"MnP2", 11, 700, 300, 70, 6000, 100, 0, 0, 5, 0, 0, false},
    {"MnP3", 11, 300, 120, 70, 4000, 60, 10, 2, 5, 0, 0, false},
    {"InKick", 9, 44, 620, 70, 5200, 110, 65, 2, 5, 0, 0, false},
    {"InRim", 7, 880, 100, 70, 10000, 20, 35, 2, 5, 0, 0, false},
    {"InSnare", 9, 190, 260, 70, 11000, 40, 40, 2, 5, 0, 0, false},
    {"InClap", 10, 170, 170, 70, 9500, 30, 0, 0, 5, 0, 0, false},
    {"InESnare", 7, 150, 480, 70, 6500, 50, 40, 2, 5, 0, 0, false},
    {"InTomL", 10, 55.2, 1330, 70, 6375, 84, 25, 2, 5, 0, 0, false},
    {"InTomM", 10, 85, 950, 70, 8500, 60, 25, 2, 5, 0, 0, false},
    {"InTomH", 10, 140.2, 712, 70, 11050, 50, 25, 2, 5, 0, 0, false},
    {"InHatC", 10, 240, 90, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"InHatP", 10, 480, 60, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"InHatO", 10, 200, 520, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"InCrash", 10, 160, 2100, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"InRide", 10, 300, 1800, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"InP1", 10, 140, 300, 70, 12000, 20, 0, 0, 5, 0, 0, false},
    {"InP2", 7, 520, 420, 70, 9000, 40, 20, 2, 5, 0, 0, false},
    {"InP3", 5, 600, 500, 70, 9000, 20, 0, 0, 5, 0, 0, false},
    {"GlKick", 8, 56, 260, 70, 5500, 140, 80, 2, 6, 6, 2, false},
    {"GlRim", 8, 900, 60, 70, 9000, 40, 40, 1, 12, 5, 1, false},
    {"GlSnare", 6, 260, 150, 70, 10000, 50, 50, 2, 9, 6, 2, false},
    {"GlClap", 10, 210, 120, 70, 11000, 30, 0, 0, 14, 4, 1, false},
    {"GlESnare", 3, 380, 130, 70, 10000, 120, 90, 2, 10, 5, 2, false},
    {"GlBlip", 6, 420, 260, 70, 9000, 200, 85, 1, 12, 5, 1, false},
    {"GlBloop", 6, 90, 380, 70, 5000, 150, 70, 2, 8, 4, 2, false},
    {"GlChirp", 6, 700, 180, 70, 12000, 90, 90, 1, 18, 3, 1, false},
    {"GlHatC", 3, 3000, 30, 70, 12000, 60, 70, 2, 18, 3, 1, false},
    {"GlHatP", 1, 1700, 45, 70, 12000, 40, 0, 0, 16, 3, 1, false},
    {"GlHatO", 3, 1500, 200, 70, 12000, 80, 90, 2, 11, 5, 2, false},
    {"GlCrash", 8, 120, 900, 70, 9000, 900, 90, 2, 8, 6, 2, false},
    {"GlRide", 11, 410, 700, 70, 9500, 100, 0, 0, 6, 4, 2, false},
    {"GlP1", 6, 1200, 70, 70, 10000, 50, 30, 2, 15, 4, 1, false},
    {"GlP2", 8, 700, 130, 70, 9000, 120, 90, 2, 9, 5, 2, false},
    {"GlP3", 3, 2000, 60, 70, 12000, 90, 80, 2, 20, 3, 1, false},
};

// ---- built-in kits: 16 patches (one per pad) + FX settings + delay/reverb sends
struct KitFx
{
    bool sync; float time, fb; bool ping; float ret;          // echo (time = knob position 0..100)
    float rTime, rSize, rDamp, rBal;                           // reverb
    float cut, res, sat; int type;                             // filter (type 4 = comb)
    int retrig; float shuf, crush, comp;                       // glitch (retrig: 0 Off, 1..15 = 1/4. .. 1/64T)
    float damp = -30.0f;                                       // echo damp (-100 LP .. +100 HP)
};
// ---- V2.1 factory presets: 20 kits grouped by style (hip-hop, trip-hop, lo-fi, dub, techno, minimal, trance, glitch, experimental).
// The 16 pads follow the General MIDI drum map (pad 1 = note 36):
//   1 Kick | 2 Side Stick | 3 Snare | 4 Hand Clap | 5 Electric Snare | 6 Low Floor Tom | 7 Closed Hat | 8 High Floor Tom
//   9 Pedal Hat | 10 Low Tom | 11 Open Hat | 12 Low-Mid Tom | 13 Hi-Mid Tom | 14 Crash | 15 High Tom | 16 Ride
// A style names 11 sounds (the six toms are one patch tuned up the scale, the pedal hat is a longer closed hat). Closed, pedal and open hat
// share choke group 1. Medium-low mix level and a soft top end on purpose: low voice levels and a low-pass on the master section.
enum Role { rKick = 0, rRim, rSnare, rClap, rESnare, rTomL, rTomM, rTomH, rHatC, rHatP, rHatO, rCrash, rRide, rP1, rP2, rP3, kNumRoles };
constexpr int kRoleOfPad[16] = {rKick, rRim, rSnare, rClap, rESnare, rTomL, rHatC, rP1, rHatP, rTomM, rHatO, rP2, rTomH, rCrash, rP3, rRide};
constexpr float kPadPan[16]   = {0, -10, 0, 6, 0, -30, 26, -16, 26, 0, 32, 16, 26, -36, 36, 38};
constexpr unsigned mK = 1u, mRim = 2u, mSn = 0x14u, mCl = 0x8u, mTom = 0x1220u, mHC = 0x40u, mHP = 0x100u, mHO = 0x400u, mCr = 0x2000u, mRd = 0x8000u;
struct Style { const char* name; const char* v[kNumRoles]; unsigned dlyMask, revMask; float dly, rev; KitFx fx; };
const Style kStyles[] = {
    {"Hip-Hop",    {"PunchKick","Rim","Snare2","Clap","Snare","LowTom","LowTom","LowTom","HatClosed","HatClosed","HatOpen","Crash","Cowbell","Rim","Rim","Rim"},
        mRim | mCl | mHO, mSn | mCl | mTom | mCr, 14, 16, {true, 40, 30, true, 100, 1.6f, 40, -40, 45, 10000, 0, 15, 1, 0, 0, 0, 25, -40.0f}},
    {"Electro",{"ElKick","ElRim","ElSnare","ElClap","ElESnare","ElTomL","ElTomM","ElTomH","ElHatC","ElHatP","ElHatO","ElCrash","ElRide","ElP1","ElP2","ElP3"},
        mRim | mCl | mHO | mTom, mSn | mCl | mTom | mCr, 14, 16, {true, 50, 35, true, 100, 1.8f, 40, -30, 45, 12000, 0, 20, 1, 0, 0, 20, 30, -35.0f}},
    {"Lo-Fi",   {"LfKick","LfRim","LfSnare","LfClap","LfESnare","LfTomL","LfTomM","LfTomH","LfHatC","LfHatP","LfHatO","LfCrash","LfRide","LfP1","LfP2","LfP3"},
        mRim | mCl | mHO, mSn | mCl | mTom | mCr, 14, 20, {true, 40, 35, false, 100, 1.8f, 40, -50, 45, 5500, 0, 25, 1, 0, 0, 18, 30, -50.0f}},
    {"DnB",         {"DnKick","DnRim","DnSnare","DnClap","DnESnare","DnTomL","DnTomM","DnTomH","DnHatC","DnHatP","DnHatO","DnCrash","DnRide","DnP1","DnP2","DnP3"},
        mRim | mCl | mHO, mSn | mCl | mCr, 12, 14, {true, 40, 28, true, 100, 1.2f, 35, -35, 40, 12000, 0, 10, 1, 0, 0, 0, 30, -30.0f}},
    {"Dub", {"DbKick","DbRim","DbSnare","DbClap","DbESnare","DbTomL","DbTomM","DbTomH","DbHatC","DbHatP","DbHatO","DbCrash","DbRide","DbP1","DbP2","DbP3"},
        mRim | mSn | mCl | mHO | mTom, mSn | mCl | mTom | mRd, 20, 20, {true, 60, 68, true, 100, 3.2f, 60, -55, 45, 9000, 0, 10, 1, 0, 0, 0, 15, -55.0f}},
    {"House",       {"HsKick","HsRim","HsSnare","HsClap","HsESnare","HsTomL","HsTomM","HsTomH","HsHatC","HsHatP","HsHatO","HsCrash","HsRide","HsP1","HsP2","HsP3"},
        mCl | mHO | mRim, mCl | mSn | mCr, 14, 16, {true, 47, 35, true, 100, 1.8f, 45, -30, 45, 11000, 0, 10, 1, 0, 0, 0, 30, -35.0f}},
    {"Tech",   {"TcKick","TcRim","TcSnare","TcClap","TcESnare","TcTomL","TcTomM","TcTomH","TcHatC","TcHatP","TcHatO","TcCrash","TcRide","TcP1","TcP2","TcP3"},
        mCl | mRim | mHO, mCl | mSn | mCr, 12, 14, {true, 40, 30, true, 100, 1.4f, 35, -20, 35, 14000, 0, 0, 1, 0, 0, 0, 30, -25.0f}},
    {"Minimal",{"MnKick","MnRim","MnSnare","MnClap","MnESnare","MnTomL","MnTomM","MnTomH","MnHatC","MnHatP","MnHatO","MnCrash","MnRide","MnP1","MnP2","MnP3"},
        mRim | mCl | mHC | mRd, mSn | mCl | mTom | mCr, 12, 14, {true, 40, 30, true, 100, 1.2f, 30, -30, 40, 12000, 0, 0, 1, 0, 0, 0, 10, -30.0f}},
    {"Industrial",  {"InKick","InRim","InSnare","InClap","InESnare","InTomL","InTomM","InTomH","InHatC","InHatP","InHatO","InCrash","InRide","InP1","InP2","InP3"},
        mRim | mCl | mHO | mRd, mSn | mCl | mTom | mCr, 14, 18, {true, 40, 45, true, 100, 2.4f, 50, -30, 45, 9000, 20, 30, 1, 0, 0, 20, 35, -30.0f}},
    {"Glitch",{"GlKick","GlRim","GlSnare","GlClap","GlESnare","GlBlip","GlBloop","GlChirp","GlHatC","GlHatP","GlHatO","GlCrash","GlRide","GlP1","GlP2","GlP3"},
        mRim | mSn | mCl | mHC | mHO | mTom | mRd, mSn | mCl | mTom, 14, 18, {true, 40, 32, true, 100, 1.8f, 45, -30, 35, 9000, 0, 5, 1, 55, 18, 8, 25, -35.0f}},
};
constexpr int kNumStyles = (int)(sizeof(kStyles) / sizeof(kStyles[0]));      // 10 genre kits; the 10 category presets (kCats) follow

// 2.4: Hip-Hop factory kit and the KICK / SNARE / CLAP / LASER sound starters, taken from the user's kit (pads 1, 3, 2 and 12)
constexpr int kHipHopN = 306;
const float kHipHopKit[kHipHopN] = {
  0.0f, 61.4173241f, 64.8818893f, 3.937006f, 1.0f, 100.0f, 20000.0f, 0.0f, 0.0f, 0.0f,
  0.0f, 0.0f, 0.0f, 0.0f, 1.07200003f, 0.0f, 12.8000021f, 0.0f, 11.0f, 55.0000038f,
  0.0f, 299.999969f, 2999.99976f, 50.0f, 60.0000038f, 5.0f, 0.0f, 3.0f, 0.0f, 0.0f,
  64.1437531f, 0.125002861f, 0.0f, 0.0f, 0.0f, 1.0f, 44.4649048f, 29.6875f, 484.600922f, 1653.48511f,
  534.046143f, 67.4999924f, 31.4241409f, 33.0124969f, 3.0f, 0.0f, 0.0f, 89.84375f, -19.9999981f, 0.0f,
  15.781251f, 1.0f, 6.0f, 81.3822021f, 0.0f, 372.312286f, 662.638428f, 394.012848f, 84.375f, 38.0387917f,
  42.6999969f, 2.0f, 0.0f, 3.90625f, 54.9875031f, -12.0f, 0.0f, 44.8000031f, 0.0f, 6.0f,
  1000.00098f, 0.0f, 820.990356f, 12000.0f, 100.0f, 0.0f, 3.00580454f, 93.75f, 3.0f, 0.0f,
  19.53125f, 34.9000015f, 63.8000031f, 0.0f, 59.8999977f, 0.0f, 8.0f, 41.2237206f, 0.0f, 814.732056f,
  12000.0f, 98.6864243f, -7.8125f, 35.7965927f, 21.1000004f, 4.0f, 0.0f, 0.0f, 81.9625015f, -8.39999962f,
  0.0f, 25.8999996f, 0.0f, 5.0f, 84.6293335f, 18.75f, 442.833527f, 430.031769f, 125.521957f, 6.20000362f,
  35.1742973f, 69.1999969f, 3.0f, 0.0f, 0.0f, 48.6589546f, -36.4375f, 2.34375f, 43.75f, 0.0f,
  6.0f, 632.391907f, 0.0f, 272.741211f, 12000.0f, 100.0f, 0.0f, 4.99999952f, 0.0f, 0.0f,
  0.0f, 0.0f, 33.0339546f, 3.60000134f, 0.0f, 0.0f, 0.0f, 1.0f, 1000.00098f, 0.0f,
  572.483826f, 5317.65771f, 994.078735f, -37.1999969f, 11.3636246f, 61.1187515f, 5.0f, 0.0f, 0.0f, 45.6999969f,
  12.3749971f, 0.0f, 0.0f, 1.0f, 1.0f, 354.238556f, 0.0f, 1299.99988f, 12000.0f, 100.0f,
  0.0f, 5.0f, 0.0f, 3.0f, 0.0f, 0.0f, 20.7000008f, -48.2000008f, 0.0f, 73.7999954f,
  0.0f, 4.0f, 166.646088f, 0.0f, 237.240433f, 12000.0f, 100.0f, 0.0f, 5.0f, 0.0f,
  3.0f, 0.0f, 0.0f, 27.8124981f, 56.5624962f, 0.0f, 0.0f, 0.0f, 6.0f, 632.391907f,
  0.0f, 640.483887f, 12000.0f, 100.0f, 0.0f, 4.99999952f, 0.0f, 0.0f, 0.0f, 0.0f,
  33.5999985f, 8.00000381f, 0.0f, 0.0f, 0.0f, 10.0f, 176.468491f, 0.0f, 852.288086f, 4371.23291f,
  726.785461f, 76.0f, 15.3490801f, 8.39999962f, 3.0f, 0.0f, 0.0f, 22.1875019f, -15.625f, 0.0f,
  0.0f, 0.0f, 7.0f, 338.158936f, 0.0f, 290.948486f, 2182.69336f, 237.93811f, 13.1999969f, 78.9956512f,
  39.2838135f, 4.0f, 0.0f, 0.0f, 22.9687519f, -100.0f, 0.0f, 0.0f, 0.0f, 1.0f,
  2517.5918f, 0.0f, 1425.61084f, 12000.0f, 1580.56531f, 100.0f, 35.7965927f, 71.1000061f, 4.0f, 0.0f,
  0.0f, 46.40625f, 60.4375f, 86.71875f, 15.625f, 0.0f, 1.0f, 1018.21588f, 0.0f, 369.159943f,
  5317.65771f, 146.796722f, -9.39999199f, 13.6783037f, 33.0f, 5.0f, 0.0f, 0.0f, 24.5312519f, 20.0000038f,
  0.0f, 0.0f, 1.0f, 1.0f, 1000.00098f, 0.0f, 820.990356f, 12000.0f, 100.0f, 0.0f,
  9.34650135f, 23.5f, 3.0f, 0.0f, 19.53125f, 23.1750011f, 27.9999962f, 0.0f, 0.0f, 0.0f,
  0.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 1.0f, 0.0f, 0.0f, 0.0f,
  1.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f};
// {Mode (param index), Tune, Fine, Decay, Width, SwpSpd, SwpRng, LfoSpd, LfoDep, LfoShp, S/H, Fade, LfoSync}
const float kStarterRaw[8][13] = {
  {11.0f, 55.0f, 0.0f, 300.0f, 3000.0f, 50.0f, 60.0f, 5.0f, 0.0f, 3.0f, 0.0f, 0.0f, 0.0f},
  {6.0f, 81.3822f, 0.0f, 372.312f, 662.638f, 394.013f, 84.375f, 38.0388f, 42.7f, 2.0f, 0.0f, 3.90625f, 0.0f},
  {1.0f, 44.4649f, 29.6875f, 484.601f, 1653.49f, 534.046f, 67.5f, 31.4241f, 33.0125f, 3.0f, 0.0f, 0.0f, 1.0f},
  {0,0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0},
  {0,0,0,0,0,0,0,0,0,0,0,0,0},
  {10.0f, 176.468f, 0.0f, 852.288f, 4371.23f, 726.785f, 76.0f, 15.3491f, 8.4f, 3.0f, 0.0f, 0.0f, 0.0f}
};
constexpr bool kStarterHas[8] = {true, true, true, false, false, false, false, true};
// Voice levels of the factory presets, matched per GM pad (kick -6 dBFS, snares/toms -8, rim/ride -10, hats -12 single-hit peak) with the preset's own effects
const unsigned char kStyleLevels[kNumStyles][16] = {
    {100,100,79,100,52,53,49,100,31,40,42,44,43,91,100,36},
    {25,17,21,28,22,17,15,17,14,22,13,21,19,13,17,12},
    {23,14,19,57,66,15,27,27,20,18,18,11,15,19,11,11},
    {28,15,22,34,20,18,18,13,11,21,16,36,18,17,12,18},
    {44,27,33,100,26,21,50,16,39,24,30,27,21,32,17,19},
    {45,16,22,33,24,18,27,20,22,21,18,22,18,16,12,19},
    {34,19,34,41,27,25,29,16,28,30,24,18,25,18,15,15},
    {121,32,44,53,27,27,26,28,121,31,28,19,24,16,23,18},
    {21,11,17,31,14,28,16,16,13,26,13,8,16,11,12,12},
    {90,100,64,100,73,68,77,41,63,95,44,79,52,37,100,22},
};
inline const VoicePatch& patchByName(const char* n)
{
    for (const VoicePatch& p : kPatches) if (std::strcmp(p.name, n) == 0) return p;
    return kPatches[0];
}


// ---- 2.4: the ten "sound category" factory presets (F11..F20). Bank A: 16 variations of the category on the 16 pads, each at its own pitch.
// Banks B..F (chromatic layering): voices 1-3 belong to bank B, 4-6 to C, 7-9 to D, 10-12 to E and 13-16 to F. Pad 1 of the bank plays the note
// written in the table; the other pads go up in semitones. Voices of a bank sound together (layers or chords).
struct CatVoice { const char* patch; int note; float decay; int lvl; int pan; int dly; int rev; };      // note = MIDI note of the voice pitch (0: keep the patch tune), decay 0 = patch
struct CatPreset { const char* name; unsigned susMask; int glide[5]; KitFx fx; float lvlScale; CatVoice v[16]; };
constexpr int kCatBank[16] = {0,0,0, 1,1,1, 2,2,2, 3,3,3, 4,4,4,4};
const CatPreset kCats[] = {
 {"Bass", 0x0A, {0,60,0,80,0}, {true,47,25,false,100, 1.0f,30,-40,20, 9000,0,10,1, 0,0,0,20,-40.0f}, 1.0f, {
   {"Bass",28,0,55,0,0,0},{"PMBass",28,0,58,-8,0,0},{"FoldBass",28,0,56,8,0,0},
   {"SyncBass",33,0,50,0,0,0},{"KSBass",33,0,42,-10,0,0},{"WobbleBass",33,0,53,10,0,0},
   {"Bass",40,450,56,0,5,0},{"PMBass",40,380,57,-12,5,0},{"FoldBass",40,320,58,12,5,0},
   {"SubDrone",24,2600,55,0,0,0},{"Bass",24,1800,55,0,0,0},{"Kick808",24,1500,55,0,0,0},
   {"Industrial",36,0,45,-15,5,5},{"SyncBass",36,600,44,15,5,5},{"RingTom",36,500,47,-5,0,0},{"BsRubber",36,420,54,5,0,0}}},
 {"Leads", 0x17, {70,70,40,0,90}, {true,47,40,true,100, 2.0f,45,-30,25, 11000,0,5,1, 0,0,0,15,-35.0f}, 0.95f, {
   {"SawLead",60,0,63,-10,12,8},{"SyncLead",60,0,59,10,12,8},{"PulseLead",60,0,64,0,12,8},
   {"PMLead",60,0,66,-6,12,8},{"FoldLead",60,0,67,6,12,8},{"SawLead",72,0,65,0,12,8},
   {"SyncLead",48,0,59,-8,12,8},{"PulseLead",48,0,63,8,12,8},{"PMLead",48,0,67,0,12,8},
   {"LdKSPl",60,1200,64,-10,15,10},{"LdFPluck",60,900,62,10,15,10},{"LdPMBell",72,1000,62,0,15,15},
   {"SawLead",72,0,56,-12,12,8},{"SyncLead",72,500,53,12,12,8},{"LdBlip",84,150,59,0,18,10},{"LdPew",72,250,59,0,18,10}}},
 {"Bells", 0, {0,0,0,0,0}, {true,53,45,true,100, 3.4f,65,-40,40, 11000,0,0,1, 0,0,0,10,-45.0f}, 0.85f, {
   {"Bell",72,1500,75,-10,10,20},{"PMBell",72,1500,78,10,10,20},{"RingBell",72,1500,76,0,10,20},
   {"PMBell",84,1800,75,-12,12,25},{"Bell",84,1200,74,12,12,25},{"KSTube",79,1600,73,0,12,25},
   {"RingBell",60,2000,74,-8,10,25},{"KSTube",60,2200,67,8,10,25},{"BlMarimba",72,700,81,0,8,15},
   {"BlHarp",67,2200,75,-10,10,25},{"BlMarimba",60,900,76,10,8,20},{"Cowbell",79,400,78,0,8,15},
   {"Metal",76,900,69,-14,12,25},{"RingRim",84,300,75,14,12,20},{"BlKSPl",84,500,74,0,12,20},{"PMBell",91,1000,73,0,15,25}}},
 {"Stabs", 0, {0,0,0,0,0}, {true,47,30,true,100, 1.8f,40,-30,25, 2600,10,0,1, 0,0,0,25,-30.0f}, 1.0f, {
   {"StSaw",60,505,50,-12,10,10},{"StSaw",63,505,54,0,10,10},{"StSaw",67,505,52,12,10,10},
   {"StPMLead",60,459,49,-12,10,10},{"StPMLead",64,459,52,0,10,10},{"StPMLead",71,459,51,12,10,10},
   {"StFold",55,575,49,-12,10,10},{"StFold",62,575,53,0,10,10},{"StFold",67,575,52,12,10,10},
   {"StSyncLead",48,413,47,-6,10,8},{"StPulse",48,413,54,6,10,8},{"StSyncBass",36,459,62,0,0,0},
   {"StKSPl",60,690,44,-10,10,12},{"StMarimba",63,690,51,10,10,12},{"StPMBell",67,919,56,-5,12,15},{"StRingBell",72,690,54,5,12,15}}},
 {"Bleeps", 0, {0,0,0,0,0}, {true,40,40,true,100, 1.4f,35,-30,25, 12000,0,0,1, 0,0,0,10,-30.0f}, 0.92f, {
   {"Bleeps",72,120,71,-20,18,8},{"Blip",79,80,74,20,18,8},{"Bleeps",84,60,75,0,18,8},
   {"Blip",60,60,82,-10,15,8},{"Bleeps",60,200,72,10,15,8},{"TickHi",91,40,74,0,10,5},
   {"BpPMZap",72,80,75,-16,18,8},{"BpPew",79,100,73,16,18,8},{"Blip",96,50,77,0,12,5},
   {"Bleeps",48,300,73,0,15,10},{"Blip",48,150,82,-10,15,10},{"BpKSPl",72,200,71,10,15,10},
   {"Tick",84,60,64,-12,10,5},{"TickHi",96,40,64,12,10,5},{"Bleeps",91,90,67,0,18,8},{"Blip",67,70,74,0,15,8}}},
 {"Zaps", 0, {0,0,0,0,0}, {true,47,35,true,100, 1.6f,40,-30,25, 12000,0,5,1, 0,0,0,10,-30.0f}, 1.0f, {
   {"Zap",84,0,83,-14,12,10},{"ZapDown",84,0,80,14,12,10},{"PMZap",84,0,65,0,12,10},
   {"RingZap",72,0,78,-12,12,10},{"Pew",79,0,75,12,12,10},{"SyncRise",60,1000,63,0,8,12},
   {"ZapDown",96,120,100,-16,12,8},{"Zap",96,90,100,16,12,8},{"Pew",100,100,99,0,12,8},
   {"Zap",60,300,66,-10,12,12},{"PMZap",60,350,64,10,12,12},{"RingZap",60,300,72,0,12,12},
   {"Rise",60,1400,59,0,8,15},{"SyncSnap",55,150,55,-10,8,10},{"Zap",48,400,57,10,10,12},{"Pew",55,300,60,0,12,12}}},
 {"Laser", 0, {0,0,0,0,0}, {true,53,40,true,100, 2.4f,50,-35,30, 12000,0,0,1, 0,0,0,10,-35.0f}, 0.92f, {
   {"Laser",72,0,72,-12,12,12},{"Laser2",72,0,74,12,12,12},{"SyncLaser",72,0,77,0,12,12},
   {"Laser",84,200,77,-12,12,12},{"Laser2",84,250,72,12,12,12},{"SyncLaser",84,300,78,0,12,12},
   {"Laser",60,600,75,-10,12,15},{"Laser2",60,700,73,10,12,15},{"SyncLaser",60,800,75,0,12,15},
   {"Laser",48,500,72,-8,12,15},{"SyncLaser",48,900,68,8,12,15},{"Laser2",48,1000,75,0,12,15},
   {"LsPew",91,0,80,-14,15,12},{"LsPMZap",91,400,68,14,15,12},{"Laser",96,150,67,-4,15,12},{"Laser2",96,140,67,4,15,12}}},
 {"Strings", 0x1F, {0,0,0,0,0}, {true,53,30,false,100, 3.6f,70,-45,40, 8000,0,0,1, 0,0,0,5,-45.0f}, 0.85f, {
   {"SawStr",57,0,70,-14,5,20},{"PMStr",57,0,76,0,5,20},{"SyncStr",57,0,66,14,5,20},
   {"SawStr",45,0,70,-14,5,20},{"KSString",45,0,53,0,5,20},{"FoldStr",45,0,73,14,5,20},
   {"KSString",69,0,54,-14,5,22},{"PMStr",69,0,76,0,5,22},{"SawStr",69,0,70,14,5,22},
   {"SyncStr",60,0,67,-10,5,22},{"FoldStr",60,0,78,10,5,22},{"KSString",60,2000,54,0,5,22},
   {"KSString",52,0,47,-16,5,20},{"KSString",64,0,50,0,5,20},{"KSString",76,0,63,16,5,20},{"SawStr",64,0,66,0,5,20}}},
 {"Boings", 0, {0,0,0,0,0}, {true,47,35,true,100, 1.8f,40,-35,25, 12000,0,0,1, 0,0,0,15,-35.0f}, 1.0f, {
   {"Boing",48,0,68,-12,12,10},{"RubberTom",48,0,66,0,12,10},{"Boing2",48,0,66,12,12,10},
   {"Boing",60,0,65,-12,12,10},{"RubberTom",60,0,64,0,12,10},{"Boing2",60,0,72,12,12,10},
   {"Boing",72,0,66,-12,12,10},{"RubberTom",72,0,67,0,12,10},{"Boing2",72,0,66,12,12,10},
   {"RubberTom",36,600,67,0,8,10},{"TomElec",36,500,63,-10,8,10},{"Boing",36,800,69,10,8,10},
   {"Boing",84,200,59,-14,12,10},{"Boing2",84,250,61,14,12,10},{"TomElec",72,250,81,0,12,10},{"RubberTom",84,220,58,0,12,10}}},
 {"Plucks", 0, {0,0,0,0,0}, {true,47,30,true,100, 1.8f,40,-35,30, 12000,0,0,1, 0,0,0,15,-35.0f}, 1.0f, {
   {"KSPluck",60,0,48,-10,10,10},{"KSMarimba",60,0,58,0,10,10},{"FoldPluck",60,0,66,10,10,10},
   {"KSHarp",72,1600,51,-10,10,15},{"KSPluck",72,0,48,10,10,15},{"PlPMBell",72,600,72,0,10,15},
   {"KSPluck",48,600,46,-8,8,8},{"PlKSBass",48,600,48,0,5,5},{"FoldPluck",48,0,65,8,8,8},
   {"KSMarimba",72,500,62,-10,10,10},{"PlKSTube",60,800,50,10,10,12},{"KSPluck",84,300,48,0,10,10},
   {"FoldPluck",84,250,67,-14,10,10},{"KSPluck",36,700,38,14,5,5},{"KSHarp",55,1400,46,0,8,12},{"KSMarimba",48,700,54,0,8,8}}},
};
constexpr int kNumCats = (int)(sizeof(kCats) / sizeof(kCats[0]));
// scale of the chromatic layers of every category preset: one scale per bank (B..F), the same for every sound of the bank (0 chromatic, 1 major, 2 minor, 3 blues, 4 pentatonic, 5 locrian, 6 mixolydian, 7 lydian, 8 phrygian, 9 dorian)
constexpr unsigned char kCatScale[10][5] = {
    {2, 3, 9, 8, 0},    // Bass
    {1, 4, 9, 7, 2},    // Leads
    {4, 7, 1, 6, 0},    // Bells
    {2, 9, 3, 8, 6},    // Stabs
    {4, 0, 3, 5, 7},    // Bleeps
    {0, 5, 8, 3, 2},    // Zaps
    {7, 1, 0, 4, 9},    // Laser
    {2, 1, 9, 7, 8},    // Strings
    {6, 4, 3, 0, 1},    // Boings
    {1, 4, 2, 6, 9}};   // Plucks
// relative velocity (%) of the chromatic layers of the category presets, per bank B..F: between 50 % (soft, dull sounds) and 15 % (aggressive sounds rich in upper harmonics); it falls with the bank because the higher banks are transposed up
constexpr unsigned char kCatChrVel[10][5] = {
    {40, 35, 30, 25, 20},   // Bass
    {35, 30, 25, 22, 18},   // Leads
    {50, 45, 40, 35, 30},   // Bells
    {30, 25, 22, 20, 15},   // Stabs
    {25, 22, 20, 18, 15},   // Bleeps
    {20, 18, 15, 15, 15},   // Zaps
    {22, 20, 18, 15, 15},   // Laser
    {50, 45, 40, 35, 30},   // Strings
    {35, 30, 28, 25, 20},   // Boings
    {45, 40, 35, 30, 25}};  // Plucks
inline float noteHz(int n) { return 440.0f * std::exp2((float)(n - 69) / 12.0f); }

[[maybe_unused]] constexpr int kNumPatches = (int)(sizeof(kPatches) / sizeof(kPatches[0]));

} // namespace syn
using namespace syn;

class Syncutor : public mpc::Plugin
{
public:
    enum Global { kMaster = 0, kBaseNote, kEchoSync, kEchoTime, kEchoFb, kEchoDamp, kEchoPing, kEchoRet,
                  kFiltCut, kFiltRes, kFiltSat, kFiltType, kGlRetrig, kGlShuf, kGlCrush, kGlComp, kRevTime, kRevSize, kRevDamp, kRevBal, kNumGlobal };
    enum VoiceParam { kMode = 0, kTune, kFine, kDecay, kWidth, kSwpSpd, kSwpRng,
                      kLfoSpd, kLfoDep, kLfoShp, kSnH, kFade, kLevel, kRandom, kPan, kMute, kSolo, kSend, kRevSend, kMeter, kLfoSync, kPerVoice };
    // presets block, after the 16 voices: Sel (momentary, the cell that was touched), Cur (cell last loaded, display only),
    // Save (arm), and 16 "slot used" flags
    static constexpr int kNPresetCells = 44, kNFactory = 20, kNUser = 24, kNUserOld = 16, kNUserBanks = 4, kNUserTot = kNUser * kNUserBanks;
    static int presetBase() { return kNumGlobal + kVoices * kPerVoice; }
    static int kPresetSel() { return presetBase(); }
    static int kPresetCur() { return presetBase() + 1; }
    static int kPresetSave() { return presetBase() + 2; }
    static int kUserUsed(int slot) { return slot < kNUserOld ? presetBase() + 3 + slot : kMorphTime() + 1 + (slot - kNUserOld); }
    // V2.1: choke group per voice (Off / 1 / 2), appended AFTER the presets block so that all older parameter numbers stay valid
    static int kChokeBase() { return presetBase() + 3 + kNUserOld; }
    static int kChoke(int voice) { return kChokeBase() + voice; }
    // V2.1: MORPHING TIME (bars) and the "slot used" flags of user slots 17..24, appended after the choke groups
    static int kMorphTime() { return kChokeBase() + kVoices; }
    static int kParamTotal() { return kMorphTime() + 1 + (kNUser - kNUserOld); }
    // V2.1 C: MACROS. 17 destinations (voice 1..16, FX) x 4 macros. A macro moves EVERY parameter of its destination that has a range (MIN != MAX):
    // per parameter MIN / MAX / OFFSET. MacSel + MacSelM pick the destination and the macro shown in the edit panel; the Row parameters
    // (min/max/offset of each of the up to 16 parameters) are an edit buffer for that pair (the real data live in macRow_, saved with the project);
    // MacKnob mirrors the 4 macro positions of the selected destination (screen + Q-Links); the 68 macro values are real parameters (MIDI learn).
    static constexpr int kNMacroDest = 17, kNMacro = 4, kMacRows = 16;
    static int kMacBase() { return kParamTotal(); }
    static int kMacSel() { return kMacBase(); }
    static int kMacSelM() { return kMacBase() + 1; }
    static int kMacKnob(int m) { return kMacBase() + 2 + m; }
    static int kMacRow(int r, int k) { return kMacBase() + 6 + r * 3 + k; }       // k: 0 min, 1 max, 2 offset
    static int kMacInfo(int r) { return kMacBase() + 54 + r; }                     // row label (parameter name) + "active" flag
    static int kMacVal(int dest, int m) { return kMacBase() + 70 + dest * kNMacro + m; }
    static int kMacTotal() { return kMacVal(kNMacroDest - 1, kNMacro - 1) + 1; }
    // V2.1 C: SELECTOR + a single VOICE page. kSelVoice = the voice shown/edited in the VOICE page (set by the SELECTOR pads, or by the last pad played when
    // AutoSelect is on); kVb(w) (w = 0..20 the voice parameters, 21 = choke) are an edit buffer that mirrors that voice in both directions;
    // kPadNote(v) are display-only note labels of the 16 pads.
    static int kSelBase() { return kMacTotal(); }
    static int kSelVoice() { return kSelBase(); }
    static int kAutoSel() { return kSelBase() + 1; }
    static constexpr int kNVb = 22;
    static int kVb(int w) { return kSelBase() + 2 + w; }
    static int kPadNote(int v) { return kSelBase() + 2 + kNVb + v; }
    // 2.1.1: SELECTOR page actions (momentary buttons that pop back to 0): COPY, PASTE, SOUNDSTARTER (0 = none, 1..10) and RANDOM of the selected voice
    static int kCopy() { return kPadNote(kVoices - 1) + 1; }
    static int kPaste() { return kCopy() + 1; }
    static int kStarter() { return kCopy() + 2; }
    static int kSelRandom() { return kCopy() + 3; }
    static int kProgIn() { return kSelRandom() + 1; }          // 2.1.2: recall a kit with a CC (value 0..43 = the same numbers as Program Change)
    // 2.1.2 CHROMATICS: banks B..H (b = 0..6) x 16 voices: an on/off switch and a root note (the note at which the voice sounds as edited)
    static constexpr int kNBanksChr = 7;
    static int kChrBase() { return kProgIn() + 1; }
    static int kChrOn(int b, int v) { return kChrBase() + (b * kVoices + v) * 2; }
    static int kChrRoot(int b, int v) { return kChrOn(b, v) + 1; }
    // 2.1.2 B: velocity per bank/voice (% 0..200), the bank / voice shown on the CHROMATIC LAYERING page, mirrors for the page (switches of the 16 voices
    // of the shown bank, the root and velocity faders of the shown voice), pad-hit lights of the 7 banks, and the MACROS page selector (parameter + 3 faders)
    static int kChrVelBase() { return kChrBase() + kNBanksChr * kVoices * 2; }
    static int kChrVel(int b, int v) { return kChrVelBase() + b * kVoices + v; }
    static int kChrBank() { return kChrVelBase() + kNBanksChr * kVoices; }
    static int kChrSelV() { return kChrBank() + 1; }
    static int kChrMirOn(int v) { return kChrBank() + 2 + v; }
    static int kChrFadRoot() { return kChrBank() + 18; }
    static int kChrFadVel() { return kChrBank() + 19; }
    static int kChrHit(int b) { return kChrBank() + 20 + b; }
    static int kMacParSel() { return kChrBank() + 27; }
    static int kMacFad(int k) { return kChrBank() + 28 + k; }
    // 2.3: SUSTAIN switch per bank / voice, its mirror for the page, and one light per pad of each bank icon
    static int kChrSusBase() { return kChrBank() + 31; }
    static int kChrSus(int b, int v) { return kChrSusBase() + b * kVoices + v; }
    static int kChrFadSus() { return kChrSusBase() + kNBanksChr * kVoices; }
    static int kChrPadHit(int b, int p) { return kChrFadSus() + 1 + b * kVoices + p; }
    // 2.4: ASSIGN buttons of the MACROS page (current value of the voice -> MIN / MAX), glide time per bank / voice and its mirror for the page
    static int kNew24() { return kChrPadHit(kNBanksChr - 1, kVoices - 1) + 1; }
    static int kMacAssign(int k) { return kNew24() + k; }                              // 0 = MIN, 1 = MAX (momentary)
    static int kChrGlide(int b, int v) { return kNew24() + 2 + b * kVoices + v; }      // glide time in ms (0 = Off), only used for voices with SUSTAIN on
    static int kChrFadGlide() { return kNew24() + 2 + kNBanksChr * kVoices; }
    static int kUserBank() { return kChrFadGlide() + 1; }      // 2.4: USER bank shown on the PRESETS page (A..D, 24 slots each = 96 user presets)
    static int kPresetNext() { return kUserBank() + 1; }       // 2.4: two MIDI-learnable buttons that step through ALL presets (factory F1..F20, then user A1..D24; empty slots are skipped)
    static int kPresetPrev() { return kUserBank() + 2; }
    static int kCcPrev() { return kUserBank() + 3; }           // 2.4: the CC numbers that step presets (0 = off); the MPC keeps some CCs for itself
    static int kCcNext() { return kUserBank() + 4; }
    static int kCcProg() { return kUserBank() + 5; }
    static int kChrScale(int b, int v) { return kUserBank() + 6 + b * kVoices + v; }      // 2.5: scale mode of every bank / voice (0 = chromatic ... 9 = dorian)
    static int kChrFadScale() { return kUserBank() + 6 + kNBanksChr * kVoices; }         // 2.5: mirror shown on the CHROMATIC LAYERING page
    static int kSelTotal() { return kChrFadScale() + 1; }
    // MIDI learn / automation list: ONLY these parameters are offered to the host (everything else is touch / Q-Link / internal)
    static bool autoOK(int i)
    {
        if (i < kNumGlobal) return i != kBaseNote && i != kEchoPing && i != kEchoRet;
        if (i < presetBase())
        {
            const int w = (i - kNumGlobal) % kPerVoice;
            return w == kSnH || w == kLfoSync || w == kLevel || w == kPan || w == kMute || w == kSolo || w == kSend || w == kRevSend;
        }
        if (i == kMorphTime()) return true;
        if (i >= kMacVal(0, 0) && i < kMacVal(kVoices, 0)) return true;     // the 4 macros of each of the 16 voices
        if (i == kProgIn() || i == kPresetNext() || i == kPresetPrev()) return true;
        return false;
    }
    void addP(mpc::Param p) { p.automatable = p.automatable && autoOK(numParams()); addParam(p); }

    static int P(int voice, int which) { return kNumGlobal + voice * kPerVoice + which; }

    // macro targets: index 0 = Off. Mixer values (Level, Pan, Delay/Reverb send, Mute, Solo) are not targets: they are MIDI-controllable directly.
    static constexpr int kNVoiceTargets = 15, kNFxTargets = 17;
    static const char* voiceTargetName(int t) { static const char* n[kNVoiceTargets] = {"Off","Tune","Fine","Decay","Width","SwpSpd","SwpRng","LfoSpd","LfoDep","LfoShp","S/H","ShDelay","Output","Mode","Choke"}; return n[t < 0 ? 0 : (t >= kNVoiceTargets ? 0 : t)]; }
    static const char* fxTargetName(int t) { static const char* n[kNFxTargets] = {"Off","EchoSync","EchoTime","EchoFdbk","EchoDamp","FiltCut","FiltRes","FiltSat","FiltType","TStretch","Shuffler","SRReduce","Compressor","RevTime","RevSize","RevDamp","RevBal"}; return n[t < 0 ? 0 : (t >= kNFxTargets ? 0 : t)]; }
    // 2.1.1: S/H on/off and the choke group are no longer macro targets (they are set on the VOICE page / MIDI-learned); FX is no longer a macro destination.
    // The row numbers stay as they were (saved projects keep their rows), the skin simply does not show the hidden ones.
    static bool macRowHidden(int dest, int r) { return dest >= kVoices || r == 9 || r == 13; }
    // a row's value as a parameter value. OSC MODE runs A..L (the choice list itself runs L..A), LFO WAVE has no Off any more (1..6)
    float macPlain(int ti, float nn) const
    {
        if (ti >= kNumGlobal && ti < presetBase())
        {
            const int w = (ti - kNumGlobal) % kPerVoice;
            if (w == kMode) return param(ti).toPlain(1.0f - nn);
            if (w == kLfoShp) return (float)(1 + (int)std::lround(5.0f * nn));
        }
        return param(ti).toPlain(nn);
    }
    static int macroTargetParam(int dest, int t)       // parameter number of a target, -1 = Off / invalid
    {
        if (t <= 0) return -1;
        if (dest < kVoices)
        {
            static const int w[kNVoiceTargets] = {-1, kTune, kFine, kDecay, kWidth, kSwpSpd, kSwpRng, kLfoSpd, kLfoDep, kLfoShp, kSnH, kFade, kLevel, kMode, -2};
            if (t >= kNVoiceTargets) return -1;
            return w[t] == -2 ? kChoke(dest) : P(dest, w[t]);
        }
        static const int g[kNFxTargets] = {-1, kEchoSync, kEchoTime, kEchoFb, kEchoDamp, kFiltCut, kFiltRes, kFiltSat, kFiltType, kGlRetrig, kGlShuf, kGlCrush, kGlComp, kRevTime, kRevSize, kRevDamp, kRevBal};
        return t < kNFxTargets ? g[t] : -1;
    }

    // Echo time knob: 0..100. Sync off: 8 ms .. 1600 ms (log). Sync on: 8 steps sorted by length.
    static constexpr int kNDiv = 16;
    static float echoMs(float p) { return 8.0f * std::pow(200.0f, std::min(100.0f, std::max(0.0f, p)) * 0.01f); }
    static int echoDivIndex(float p) { return std::min(kNDiv - 1, std::max(0, (int)std::lround(p * 0.01f * (float)(kNDiv - 1)))); }
    static constexpr const char* kDivNames[kNDiv] = {"1/32", "1/16T", "1/32.", "1/16", "1/8T", "1/16.", "1/8", "1/4T",
                                                     "1/8.", "1/4", "1/2T", "1/4.", "1/2", "1/1T", "1/2.", "1/1"};
    static constexpr float kDivBeats[kNDiv] = {0.125f, 1.0f / 6.0f, 0.1875f, 0.25f, 1.0f / 3.0f, 0.375f, 0.5f, 2.0f / 3.0f,
                                               0.75f, 1.0f, 4.0f / 3.0f, 1.5f, 2.0f, 8.0f / 3.0f, 3.0f, 4.0f};

    // LFO speed in sync mode: 24 steps from 1/1. (slowest) to 1/128T (fastest): 1/1 .. 1/128, each regular / dotted / triplet
    static constexpr int kNLfoDiv = 24;
    static constexpr const char* kLfoDivNames[kNLfoDiv] = {"1/1.", "1/1", "1/2.", "1/1T", "1/2", "1/4.", "1/2T", "1/4", "1/8.", "1/4T", "1/8", "1/16.",
                                                           "1/8T", "1/16", "1/32.", "1/16T", "1/32", "1/64.", "1/32T", "1/64", "1/128.", "1/64T", "1/128", "1/128T"};
    static constexpr float kLfoDivBeats[kNLfoDiv] = {6.0f, 4.0f, 3.0f, 8.0f / 3.0f, 2.0f, 1.5f, 4.0f / 3.0f, 1.0f, 0.75f, 2.0f / 3.0f, 0.5f, 0.375f,
                                                     1.0f / 3.0f, 0.25f, 0.1875f, 1.0f / 6.0f, 0.125f, 0.09375f, 1.0f / 12.0f, 0.0625f, 0.046875f, 1.0f / 24.0f, 0.03125f, 1.0f / 48.0f};
    static int lfoDivIndex(float norm) { return std::min(kNLfoDiv - 1, std::max(0, (int)std::lround(norm * (float)(kNLfoDiv - 1)))); }
    // Retrigger: Off + 15 slice lengths, slow to fast (regular / dotted / triplet)
    static constexpr int kNRetrig = 16;
    static constexpr const char* kRetNames[kNRetrig] = {"Off", "1/4.", "1/4", "1/8.", "1/4T", "1/8", "1/16.", "1/8T", "1/16", "1/32.", "1/16T", "1/32", "1/64.", "1/32T", "1/64", "1/64T"};
    static constexpr float kRetBeats[kNRetrig] = {0.0f, 1.5f, 1.0f, 0.75f, 2.0f / 3.0f, 0.5f, 0.375f, 1.0f / 3.0f, 0.25f, 0.1875f, 1.0f / 6.0f, 0.125f, 0.09375f, 1.0f / 12.0f, 0.0625f, 1.0f / 24.0f};

    static mpc::PluginInfo makeInfo()
    {
        mpc::PluginInfo i;
        i.name = "Syncutor SY-16";
        i.vendor = "DUCKTILAR";
        i.uniqueId = MPC_FOURCC('D', 'S', '1', '6');   // == "uid" in plugin.json
        i.version = 1000;
        i.isInstrument = true;
        i.numInputs = 0;
        i.numOutputs = 2;
        return i;
    }

    Syncutor() : mpc::Plugin(makeInfo())
    {
        using namespace mpc;
        // ---- globals (index 0 = Master: the host nudges param 0 on prepare, harmless here)
        addP(floatParam("master", "Master", -40.0f, 6.0f, -6.0f, "dB", 1));
        addP(intParam("base_note", "BaseNote", 0, 111, 36));
        addP(boolParam("echo_sync", "EchoSync", true));
        // one knob for both modes: Sync off = 8 ms .. 1600 ms (log); Sync on = 16 note values 1/32 .. 1/1 (regular, triplet, dotted)
        addP(floatParam("echo_time", "EchoTime", 0.0f, 100.0f, 40.0f, "", 0));
        addP(floatParam("echo_fb", "EchoFdbk", 0.0f, 102.0f, 40.0f, "%", 0));   // 2.1.1: up to 103 %: self-oscillation (kept in check by a soft clipper in the loop)
        addP(floatParam("echo_damp", "EchoDamp", -100.0f, 100.0f, -30.0f, "%", 0));   // feedback damping: - low-pass, + high-pass
        addP(boolParam("echo_ping", "PingPong", true));                              // hidden: ping-pong is always on
        addP(floatParam("echo_ret", "EchoRet", 0.0f, 100.0f, 100.0f, "%", 0));   // hidden return level (100%)
        // master section: filter -> reverb -> master -> limiter
        addP(logParam("filt_cut", "FiltCut", 20.0f, 20000.0f, 20000.0f, "Hz", 0));
        addP(floatParam("filt_res", "FiltRes", 0.0f, 100.0f, 0.0f, "%", 0));
        addP(floatParam("filt_sat", "FiltSat", 0.0f, 100.0f, 0.0f, "%", 0));
        addP(choiceParam("filt_type", "FiltType", {"LP24", "LP12", "Notch", "HP12", "HP24", "Comb"}, 0));
        addP(floatParam("gl_tstretch", "TStretch", 0.0f, 100.0f, 0.0f, "%", 0));
        addP(floatParam("gl_shuf", "Shuffler", 0.0f, 100.0f, 0.0f, "%", 0));
        addP(floatParam("gl_crush", "SRReduce", 0.0f, 100.0f, 0.0f, "%", 0));
        addP(floatParam("gl_comp", "Compressor", 0.0f, 100.0f, 0.0f, "%", 0));
        addP(floatParam("rev_time", "RevTime", 0.5f, 7.0f, 2.0f, "s", 1));
        addP(floatParam("rev_size", "RevSize", 0.0f, 100.0f, 50.0f, "%", 0));
        addP(floatParam("rev_damp", "RevDamp", -100.0f, 100.0f, 0.0f, "%", 0));
        addP(floatParam("rev_bal", "RevBal", 0.0f, 100.0f, 50.0f, "%", 0));   // 0 early reflections .. 100 tail

        // ---- 16 voices
        for (int v = 0; v < kVoices; ++v)
        {
            char id[32], nm[32];
            const int n = v + 1;
            auto I = [&](const char* s) { std::snprintf(id, sizeof(id), "v%d_%s", n, s); return (const char*)id; };
            auto N = [&](const char* s) { std::snprintf(nm, sizeof(nm), "CH%d %s", n, s); return (const char*)nm; };
            addP(choiceParam(I("mode"), N("Mode"), {"L", "K", "J", "I", "H", "G", "F", "E", "D", "C", "B", "A"}, 11));
            addP(logParam(I("tune"), N("Tune"), 30.0f, 2800.0f, 120.0f, "Hz", 0));
            addP(floatParam(I("fine"), N("Fine"), -100.0f, 100.0f, 0.0f, "ct", 0));
            addP(logParam(I("decay"), N("Decay"), 100.0f, 3000.0f, 250.0f, "ms", 0));
            addP(logParam(I("width"), N("Width"), 100.0f, 12000.0f, 6000.0f, "Hz", 0));
            addP(logParam(I("swpspd"), N("SwpSpd"), 50.0f, 2700.0f, 150.0f, "ms", 0));
            addP(floatParam(I("swprng"), N("SwpRng"), -100.0f, 100.0f, 0.0f, "%", 0));
            addP(logParam(I("lfospd"), N("LfoSpd"), 0.6f, 90.0f, 5.0f, "Hz", 1));
            addP(floatParam(I("lfodep"), N("LfoDep"), 0.0f, 100.0f, 0.0f, "%", 0));
            addP(choiceParam(I("lfoshp"), N("LfoShp"), {"Tri", "Tri", "Square", "Sine", "SawUp", "SawDn", "Noise"}, 3));      // 2.1.1: "Off" is gone (the LFO is always on, Sine by default); index 0 is kept only so old projects load, it behaves as Tri (the knob's first position)
            addP(boolParam(I("snh"), N("SnH"), false));
            addP(floatParam(I("fade"), N("ShDelay"), 0.0f, 500.0f, 0.0f, "ms", 0));   // S/H: delay before the modulation appears (0..1500 ms = half of the longest Decay), followed by a fade-in of up to 450 ms
            addP(floatParam(I("level"), N("Level"), 0.0f, 100.0f, 80.0f, "%", 0));
            { Param rd = boolParam(I("random"), N("Random"), false); rd.automatable = false; addP(rd); }   // touch only: no MIDI learn / Q-Link
            addP(floatParam(I("pan"), N("Pan"), -100.0f, 100.0f, 0.0f, "%", 0));
            addP(boolParam(I("mute"), N("Mute"), false));
            addP(boolParam(I("solo"), N("Solo"), false));
            addP(floatParam(I("send"), N("Delay"), 0.0f, 100.0f, 0.0f, "%", 0));
            addP(floatParam(I("rsend"), N("Reverb"), 0.0f, 100.0f, 0.0f, "%", 0));
            { Param m = floatParam(I("meter"), N("Meter"), 0.0f, 1.0f, 0.0f, "", 2); m.automatable = false; addP(m); }
            addP(boolParam(I("lfosync"), N("LfoSync"), false));      // touch-only: LFO speed follows the tempo
        }
        // ---- presets block
        {
            std::vector<std::string> cells; cells.push_back("-");
            for (int i = 0; i < kNFactory; ++i) { char b[8]; std::snprintf(b, sizeof b, "F%d", i + 1); cells.push_back(b); }
            for (int i = 0; i < kNUser; ++i) { char b[8]; std::snprintf(b, sizeof b, "U%d", i + 1); cells.push_back(b); }
            Param sel = choiceParam("preset_sel", "PresetSel", cells, 0); sel.automatable = false; addP(sel);
            Param cur = choiceParam("preset_cur", "PresetCur", cells, 0); cur.automatable = false; addP(cur);
            Param sv = boolParam("preset_save", "PresetSave", false); sv.automatable = false; addP(sv);
            for (int i = 0; i < kNUserOld; ++i)
            {
                char id[24], nm[24]; std::snprintf(id, sizeof id, "user_used%d", i + 1); std::snprintf(nm, sizeof nm, "User%dUsed", i + 1);
                Param u = boolParam(id, nm, false); u.automatable = false; addP(u);
            }
        }
        for (int v = 0; v < kVoices; ++v)      // choke group: not automatable from the page (touch only), part of a kit
        {
            char id[24], nm[24]; std::snprintf(id, sizeof id, "v%d_choke", v + 1); std::snprintf(nm, sizeof nm, "CH%d Choke", v + 1);
            addP(choiceParam(id, nm, {"Off", "1", "2"}, 0));
        }
        { Param m = floatParam("morph_time", "MorphTime", 0.0f, 8.0f, 0.0f, "bars", 2); m.skew = 0.6f; addP(m); }   // 0..8 bars, finer at the short end
        for (int i = kNUserOld; i < kNUser; ++i)
        {
            char id[24], nm[24]; std::snprintf(id, sizeof id, "user_used%d", i + 1); std::snprintf(nm, sizeof nm, "User%dUsed", i + 1);
            Param u = boolParam(id, nm, false); u.automatable = false; addP(u);
        }
        {   // ---- macros
            std::vector<std::string> dests;
            for (int d = 0; d < kVoices; ++d) { char b[12]; std::snprintf(b, sizeof b, "V%d", d + 1); dests.push_back(b); }
            dests.push_back("FX");
            Param sel = choiceParam("mac_sel", "MacSel", dests, 0); sel.automatable = false; addP(sel);
            Param selm = choiceParam("mac_selm", "MacSelM", std::vector<std::string>{"M1", "M2", "M3", "M4"}, 0); selm.automatable = false; addP(selm);
            for (int m = 0; m < kNMacro; ++m) { char id[24], nm[24]; std::snprintf(id, sizeof id, "mac_knob%d", m + 1); std::snprintf(nm, sizeof nm, "Selected Macro%d", m + 1);
                addP(floatParam(id, nm, 0.0f, 100.0f, 0.0f, "%", 0)); }
            for (int r = 0; r < kMacRows; ++r)
            {
                static const char* kn[3] = {"Min", "Max", "Offset"};
                for (int k = 0; k < 3; ++k)
                {
                    char id[24], nm[28]; std::snprintf(id, sizeof id, "mac_r%d%c", r + 1, "abc"[k]); std::snprintf(nm, sizeof nm, "MacRow%d%s", r + 1, kn[k]);
                    Param t = k == 2 ? floatParam(id, nm, -100.0f, 100.0f, 0.0f, "%", 0) : floatParam(id, nm, 0.0f, 100.0f, (k == 1 && (r == 5 || r == 7)) ? 100.0f : ((k == 0 && r == 5) ? 50.0f : 0.0f), "%", 0);   // voice 1 macro 1 = SwpRng (Off..100) + LfoDep by default (the panel must show what macDefaults() sets)
                    t.automatable = false; addP(t);
                }
            }
            for (int r = 0; r < kMacRows; ++r) { char id[24], nm[24]; std::snprintf(id, sizeof id, "mac_info%d", r + 1); std::snprintf(nm, sizeof nm, "MacRow%dName", r + 1);
                Param t = floatParam(id, nm, 0.0f, 1.0f, (r == 5 || r == 7) ? 1.0f : 0.0f, "", 0); t.automatable = false; addP(t); }
            for (int d = 0; d < kNMacroDest; ++d)
                for (int m = 0; m < kNMacro; ++m)
                {
                    char id[24], nm[32];
                    if (d < kVoices) { std::snprintf(id, sizeof id, "v%d_macro%d", d + 1, m + 1); std::snprintf(nm, sizeof nm, "CH%d Macro%d", d + 1, m + 1); }
                    else { std::snprintf(id, sizeof id, "fx_macro%d", m + 1); std::snprintf(nm, sizeof nm, "FX Macro%d", m + 1); }
                    addP(floatParam(id, nm, 0.0f, 100.0f, 0.0f, "%", 0));
                }
            macDefaults();
        }
        {   // ---- selector / voice edit buffer
            std::vector<std::string> vn; for (int v = 0; v < kVoices; ++v) { char b[12]; std::snprintf(b, sizeof b, "CH%d", v + 1); vn.push_back(b); }
            Param sv = choiceParam("sel_voice", "SelVoice", vn, 0); sv.automatable = false; addP(sv);
            Param au = boolParam("auto_sel", "AutoSelect", true); au.automatable = false; addP(au);
            for (int w = 0; w < kNVb; ++w)
            {
                Param q = param(w < kPerVoice ? P(0, w) : kChoke(0));
                q.id = "vb_" + q.id; q.name = std::string("Sel ") + q.name; if (q.name.size() > 14) q.name.resize(14);
                if (w == kMeter || w == kRandom || w == kMute || w == kSolo) q.automatable = false;
                addP(q);
            }
            for (int v = 0; v < kVoices; ++v) { char id[24], nm[24]; std::snprintf(id, sizeof id, "pad_note%d", v + 1); std::snprintf(nm, sizeof nm, "Pad%dNote", v + 1);
                Param t = floatParam(id, nm, 0.0f, 127.0f, 36.0f + (float)v, "", 0); t.automatable = false; addP(t); }
        }
        {   // ---- 2.1.1: selector actions
            Param c = boolParam("sel_copy", "SelCopy", false); c.automatable = false; addP(c);
            Param p = boolParam("sel_paste", "SelPaste", false); p.automatable = false; addP(p);
            Param st = choiceParam("sel_starter", "SoundStarter", std::vector<std::string>{"-", "KICK", "SNARE", "CLAP", "HAT", "BASS", "TOM", "RIDE", "LASER"}, 0); st.automatable = false; addP(st);
            Param rd = boolParam("sel_random", "SelRandom", false); rd.automatable = false; addP(rd);
            addP(intParam("prog_in", "ProgIn", 0, 127, 127));
            for (int b = 0; b < kNBanksChr; ++b)
                for (int v = 0; v < kVoices; ++v)
                {
                    char id[32], nm[32];
                    std::snprintf(id, sizeof id, "chr%c_on_%d", 'b' + b, v + 1); std::snprintf(nm, sizeof nm, "Chr%c V%d", 'B' + b, v + 1);
                    addP(boolParam(id, nm, false));
                    std::snprintf(id, sizeof id, "chr%c_root_%d", 'b' + b, v + 1); std::snprintf(nm, sizeof nm, "Chr%c V%d Root", 'B' + b, v + 1);
                    addP(intParam(id, nm, 0, 127, std::min(127, 36 + 16 * (b + 1))));
                }       // idle value 127 = nothing; 0..19 factory F1..F20, 20..43 user U1..U24
        }
        {   // ---- 2.1.2 B: chromatic velocity, bank/voice shown, mirrors, pad lights, macro selector
            for (int b = 0; b < kNBanksChr; ++b)
                for (int v = 0; v < kVoices; ++v)
                {
                    char id[32], nm[32];
                    std::snprintf(id, sizeof id, "chr%c_vel_%d", 'b' + b, v + 1); std::snprintf(nm, sizeof nm, "Chr%c V%d Vel", 'B' + b, v + 1);
                    addP(intParam(id, nm, 0, 130, 100));
                }
            addP(choiceParam("chr_bank", "ChrBank", std::vector<std::string>{"B", "C", "D", "E", "F"}, 0));
            { std::vector<std::string> vn; for (int v = 0; v < kVoices; ++v) { char bb[12]; std::snprintf(bb, sizeof bb, "V%d", v + 1); vn.push_back(bb); }
              addP(choiceParam("chr_selv", "ChrVoice", vn, 0)); }
            for (int v = 0; v < kVoices; ++v) { char id[32], nm[32]; std::snprintf(id, sizeof id, "chr_mon_%d", v + 1); std::snprintf(nm, sizeof nm, "ChrShow V%d", v + 1); addP(boolParam(id, nm, false)); }
            addP(intParam("chr_fad_root", "ChrFadRoot", 0, 127, 52));
            addP(intParam("chr_fad_vel", "ChrFadVel", 0, 130, 100));
            for (int b = 0; b < kNBanksChr; ++b) { char id[32], nm[32]; std::snprintf(id, sizeof id, "chr_hit_%d", b + 1); std::snprintf(nm, sizeof nm, "ChrHit%c", 'B' + b); addP(floatParam(id, nm, 0.0f, 1.0f, 0.0f, "", 0)); }
            addP(intParam("mac_parsel", "MacParam", 0, kMacRows - 1, 0));
            for (int k = 0; k < 3; ++k) { static const char* kn[3] = {"Min", "Max", "Offset"}; char id[24], nm[28]; std::snprintf(id, sizeof id, "mac_fad%d", k + 1); std::snprintf(nm, sizeof nm, "MacFader%s", kn[k]);
                addP(k == 2 ? floatParam(id, nm, -100.0f, 100.0f, 0.0f, "%", 0) : floatParam(id, nm, 0.0f, 100.0f, (k == 1) ? 100.0f : 0.0f, "%", 0)); }
        }
        {   // ---- 2.3: sustain switches, sustain mirror, pad lights
            for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v)
            { char id[32], nm[32]; std::snprintf(id, sizeof id, "chr%c_sus_%d", 'b' + b, v + 1); std::snprintf(nm, sizeof nm, "Chr%c V%d Sus", 'B' + b, v + 1); addP(boolParam(id, nm, false)); }
            addP(boolParam("chr_fad_sus", "ChrFadSus", false));
            for (int b = 0; b < kNBanksChr; ++b) for (int p = 0; p < kVoices; ++p)
            { char id[32], nm[32]; std::snprintf(id, sizeof id, "chr%c_pad_%d", 'b' + b, p + 1); std::snprintf(nm, sizeof nm, "Chr%c Pad%d", 'B' + b, p + 1); addP(floatParam(id, nm, 0.0f, 1.0f, 0.0f, "", 0)); }
        }
        {   // ---- 2.4
            addP(boolParam("mac_assign_min", "MacAssignMin", false)); addP(boolParam("mac_assign_max", "MacAssignMax", false));
            for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v)
            { char id[32], nm[32]; std::snprintf(id, sizeof id, "chr%c_gl_%d", 'b' + b, v + 1); std::snprintf(nm, sizeof nm, "Chr%c V%d Glide", 'B' + b, v + 1);
              Param g = floatParam(id, nm, 0.0f, 1000.0f, 0.0f, "ms", 0); g.skew = 0.5f; addP(g); }
            { Param g = floatParam("chr_fad_glide", "ChrFadGlide", 0.0f, 1000.0f, 0.0f, "ms", 0); g.skew = 0.5f; addP(g); }
            { Param ub = choiceParam("user_bank", "UserBank", std::vector<std::string>{"A", "B", "C", "D"}, 0); ub.automatable = false; addP(ub); }
            addP(boolParam("preset_next", "PresetNext", false)); addP(boolParam("preset_prev", "PresetPrev", false));
            addP(intParam("cc_prev", "CCPrev", 0, 127, 116)); addP(intParam("cc_next", "CCNext", 0, 127, 117)); addP(intParam("cc_prog", "CCProg", 0, 127, 118));
        }
        {   // ---- 2.5: SCALE of the chromatic layers
            for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v)
            { char id[32], nm[32]; std::snprintf(id, sizeof id, "chr%c_sc_%d", 'b' + b, v + 1); std::snprintf(nm, sizeof nm, "Chr%c V%d Scale", 'B' + b, v + 1); addP(intParam(id, nm, 0, 9, 0)); }
            addP(intParam("chr_fad_scale", "ChrFadScale", 0, 9, 0));
        }
        if (numParams() != kSelTotal()) mpc::log("Syncutor: parameter count mismatch");

        // ---- built-in programs (the 20 style presets; the host's program list and MIDI Program Change use the same numbers)
        std::vector<float> init((size_t)numParams());
        for (int i = 0; i < numParams(); ++i) init[(size_t)i] = param(i).def;
        for (int k = 0; k < kNumStyles; ++k)
        {
            const Style& st = kStyles[k];
            std::vector<float> vals = init;
            vals[kEchoSync] = st.fx.sync ? 1.0f : 0.0f; vals[kEchoTime] = st.fx.time; vals[kEchoFb] = st.fx.fb; vals[kEchoDamp] = st.fx.damp;
            vals[kEchoPing] = st.fx.ping ? 1.0f : 0.0f; vals[kEchoRet] = st.fx.ret;
            vals[kRevTime] = st.fx.rTime; vals[kRevSize] = st.fx.rSize; vals[kRevDamp] = st.fx.rDamp; vals[kRevBal] = st.fx.rBal;
            vals[kFiltCut] = st.fx.cut; vals[kFiltRes] = st.fx.res; vals[kFiltSat] = st.fx.sat; vals[kFiltType] = (float)st.fx.type;
            vals[kGlRetrig] = (float)st.fx.retrig; vals[kGlShuf] = st.fx.shuf; vals[kGlCrush] = st.fx.crush; vals[kGlComp] = st.fx.comp;
            for (int v = 0; v < kVoices; ++v)
            {
                const int role = kRoleOfPad[v];
                const VoicePatch& pt = patchByName(st.v[role]);
                fillPatch(vals, v, pt);
                if (role == rHatP) vals[(size_t)P(v, kDecay)] = std::min(3000.0f, std::max(100.0f, vals[(size_t)P(v, kDecay)] * 1.6f));   // pedal hat: a little longer than the closed one
                if (role == rHatC || role == rHatP || role == rHatO) vals[(size_t)kChoke(v)] = 1.0f;                                    // GM hats choke each other
                vals[(size_t)P(v, kLevel)] = legacyLevel(10.0f * std::sqrt((float)kStyleLevels[k][v]));   // Level is a square law: the table keeps the old linear balance
                vals[(size_t)P(v, kPan)] = kPadPan[v];
                vals[(size_t)P(v, kSend)] = (st.dlyMask >> v) & 1u ? std::round(10.0f * std::sqrt(st.dly)) : 0.0f;
                vals[(size_t)P(v, kRevSend)] = (st.revMask >> v) & 1u ? std::round(10.0f * std::sqrt(st.rev)) : 0.0f;
            }
            if (k == 0 && countKitParams() == kHipHopN)      // F1 Hip-Hop: the kit the user made (all kit parameters)
            { int q = 0; for (int i = 0; i < numParams(); ++i) if (isKitParam(i)) vals[(size_t)i] = kHipHopKit[q++];
              for (int v = 1; v < kVoices; ++v) vals[(size_t)P(v, kLevel)] = legacyLevel(vals[(size_t)P(v, kLevel)]);
              vals[(size_t)P(0, kLevel)] = legacyLevel(10.0f * std::sqrt((float)kStyleLevels[0][0])); }   // a punchy kick for the user's kit
            vals.resize((size_t)kMacBase());      // programs never touch the macro parameters (assignments belong to the project)
            addProgram(st.name, vals);
        }
        for (int k = 0; k < kNumCats; ++k)      // 2.4: F11..F20, the sound categories (bank A: 16 variations; banks B..F: chromatic layers)
        {
            const CatPreset& cp = kCats[k];
            std::vector<float> vals = init;
            vals[kEchoSync] = cp.fx.sync ? 1.0f : 0.0f; vals[kEchoTime] = cp.fx.time; vals[kEchoFb] = cp.fx.fb; vals[kEchoDamp] = cp.fx.damp;
            vals[kEchoPing] = cp.fx.ping ? 1.0f : 0.0f; vals[kEchoRet] = cp.fx.ret;
            vals[kRevTime] = cp.fx.rTime; vals[kRevSize] = cp.fx.rSize; vals[kRevDamp] = cp.fx.rDamp; vals[kRevBal] = cp.fx.rBal;
            vals[kFiltCut] = cp.fx.cut; vals[kFiltRes] = cp.fx.res; vals[kFiltSat] = cp.fx.sat; vals[kFiltType] = (float)cp.fx.type;
            vals[kGlRetrig] = (float)cp.fx.retrig; vals[kGlShuf] = cp.fx.shuf; vals[kGlCrush] = cp.fx.crush; vals[kGlComp] = cp.fx.comp;
            std::vector<float> ex((size_t)kNExtra, 0.0f);
            {   // chromatic setup: default root = pad 1 of the bank, velocity 100 %
                size_t q = (size_t)(kNMacroDest * kNMacro * kMacRows * 3 + kNMacroDest * kNMacro);
                for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v) { ex[q++] = 0; ex[q++] = (float)std::min(127, 36 + 16 * (b + 1)); ex[q++] = 100.0f; ex[q++] = 0; }
            }
            for (int v = 0; v < kVoices; ++v)
            {
                const CatVoice& cv = cp.v[v];
                VoicePatch pt = patchByName(cv.patch);
                if (cv.note > 0) pt.tune = noteHz(cv.note);
                if (cv.decay > 0) pt.decay = cv.decay;
                fillPatch(vals, v, pt);
                vals[(size_t)P(v, kLevel)] = legacyLevel(cv.lvl * cp.lvlScale);
                vals[(size_t)P(v, kPan)] = (float)cv.pan;
                vals[(size_t)P(v, kSend)] = (float)cv.dly; vals[(size_t)P(v, kRevSend)] = (float)cv.rev;
                const int b = kCatBank[v];
                const size_t q0 = (size_t)(kNMacroDest * kNMacro * kMacRows * 3 + kNMacroDest * kNMacro) + (size_t)((b * kVoices + v) * 4);
                ex[q0] = 1.0f;                                              // this voice plays in its bank
                ex[q0 + 2] = (float)kCatChrVel[k][b];                       // softer layers: 15..50 % relative velocity
                if ((cp.susMask >> b) & 1u) ex[q0 + 3] = 1.0f;              // sustain
                ex[(size_t)kNExtraV23 + (size_t)(b * kVoices + v)] = (cp.susMask >> b) & 1u ? (float)cp.glide[b] : 0.0f;
            }
            for (int bk = 0; bk < 5; ++bk) for (int v = 0; v < kVoices; ++v) ex[(size_t)kNExtraV24 + (size_t)(bk * kVoices + v)] = (float)kCatScale[k][bk];      // every sound of a bank shares its scale
            for (int bk = 0; bk < 5; ++bk) for (int v = 0; v < kVoices; ++v) ex[(size_t)(kNMacroDest * kNMacro * kMacRows * 3 + kNMacroDest * kNMacro) + (size_t)((bk * kVoices + v) * 4) + 2] = (float)kCatChrVel[k][bk];      // and its layer velocity
            vals.resize((size_t)kMacBase());
            addProgram(cp.name, vals);
            facExtra_[kNumStyles + k] = std::move(ex);
        }
        for (int k = 0; k < kNumStyles; ++k)    // genre presets: no chromatic layer
        {
            std::vector<float> ex((size_t)kNExtra, 0.0f);
            size_t q = (size_t)(kNMacroDest * kNMacro * kMacRows * 3 + kNMacroDest * kNMacro);
            for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v) { ex[q++] = 0; ex[q++] = (float)std::min(127, 36 + 16 * (b + 1)); ex[q++] = 100.0f; ex[q++] = 0; }
            facExtra_[k] = std::move(ex);
        }
        if ((int)programs_.size() != kNFactory) mpc::log("Syncutor: expected %d factory programs, have %d", kNFactory, (int)programs_.size());
        for (int b = 0; b < kNUserBanks; ++b) for (int u = 0; u < kNUser; ++u)      // 2.4: the host's program list also shows the 96 user presets (they load from the slot files; the list entries carry no values)
        { char nm[24]; std::snprintf(nm, sizeof nm, "User %c%02d", 'A' + b, u + 1); addProgram(nm, std::vector<float>()); }

        kitCount_ = countKitParams();
        extraPending_.reserve((size_t)kNExtra); extraWork_.reserve((size_t)kNExtra);
        for (auto& a : macDirty_) a.store(0);
        for (auto& a : macNotify_) a.store(0);
        morphSkipClear();
        morphReqTo_.reserve((size_t)numParams()); reqCopy_.reserve((size_t)numParams()); pcTarget_.reserve((size_t)numParams());
        morphFrom_.reserve((size_t)numParams()); morphLast_.reserve((size_t)numParams()); morphTo_.reserve((size_t)numParams()); morphIdx_.reserve((size_t)numParams());
        scanUserSlots();
        for (int v = 0; v < kVoices; ++v) { pendingReset_[v].store(0); }
        for (int v = 0; v < kSlots; ++v) voices_[v].rng =2463534242u + 2654435761u * (uint32_t)(v + 1);
        rng_ = 0x9E3779B9u;
    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        sr_ = (float)sampleRate;
        progGuard_ = (int)(2.0 * sampleRate);       // the host selects program 0 / the saved program while loading: only follow it, never apply it
        maxDelay_ = (int)(6.2f * sr_);
        delayL_.init(maxDelay_ + 8);
        delayR_.init(maxDelay_ + 8);
        gMaster_ = std::pow(10.0f, get(kMaster) / 20.0f);
        dlSmooth_ = 0.25f * sr_;
        rev_.init(sr_);
        lim_.init(sr_);
        filt_.clear(); filt2_.clear();
        comb_.init(); gater_.clear(); reverser_.init(); stretch_.init(); tsL_.assign((size_t)std::max(8192, maxBlockSize), 0.0f); tsR_.assign((size_t)std::max(8192, maxBlockSize), 0.0f); shuf_.init(); gran_.init(); grL_.assign((size_t)std::max(8192, maxBlockSize), 0.0f); grR_.assign((size_t)std::max(8192, maxBlockSize), 0.0f); dryL_.assign((size_t)std::max(8192, maxBlockSize), 0.0f); dryR_.assign((size_t)std::max(8192, maxBlockSize), 0.0f); crush_.clear(); comp_.clear();
        for (auto& v : voices_) v.smC = 1.0f - std::exp(-1.0f / (0.012f * sr_));
        morphFrom_.assign((size_t)numParams(), 0.0f); morphTo_.assign((size_t)numParams(), 0.0f); morphLast_.assign((size_t)numParams(), 0.0f);
        morphIdx_.reserve((size_t)numParams()); pcTarget_.assign((size_t)numParams(), 0.0f); reqCopy_.assign((size_t)numParams(), 0.0f);
    }

    void reset() override
    {
        for (auto& v : voices_) v.active = false;
        morphing_.store(false);
        for (int i = 0; i < kNMacroDest * kNMacro; ++i) { macDirty_[i].store(0); macAge_[i] = 0; }     // a program / state change resets all parameters: never let that move a macro target
        if (delayL_.n > 0) { delayL_.clear(); delayR_.clear(); }
        lpL_ = lpR_ = 0.0f;
        filt_.clear(); filt2_.clear(); rev_.clear(); lim_.clear(); revActive_ = false; revHold_ = 0; hpL_ = hpR_ = 0.0f;
        comb_.clear(); gater_.clear(); reverser_.clear(); stretch_.clear(); shuf_.clear(); gran_.clear(); crush_.clear(); comp_.clear();
        for (int v = 0; v < kVoices; ++v) { randHold_[v] = 0; meter_[v] = 0.0f; meterSeg_[v] = 0; set(P(v, kMeter), 0.0f); for (int k = 0; k < kSlotsPer; ++k) voices_[v + kVoices * k].peak = 0.0f; }
        gMaster_ = std::pow(10.0f, get(kMaster) / 20.0f);
    }

    // Momentary switches: Random and Trig act when set, then return to 0 on the next
    // audio block so that restoring a saved state never re-triggers them.
    void parameterChanged(int index, float plain) override
    {
        if (index == kMorphTime())      // magnets: 1/4, 1/2 and whole bars pull the fader in, anything in between is still possible
        {
            static const float mag[] = {0.0f, 0.25f, 0.5f, 1.0f, 2.0f, 3.0f, 4.0f, 5.0f, 6.0f, 7.0f, 8.0f};
            const mpc::Param& pr = param(index);
            const float nv = pr.toNormalised(plain);
            for (float m : mag)
                if (std::fabs(nv - pr.toNormalised(m)) < 0.014f) { if (std::fabs(plain - m) > 1.0e-4f) { set(index, m); qn(index, 3); } break; }
            return;
        }
        if (index == kPresetSel()) { const int c = (int)std::lround(plain); if (c >= 1 && c <= kNPresetCells) presetTouched(c); return; }
        if (index == kBaseNote) padNotesRefresh();
        if (index >= kSelBase()) { selParamChanged(index, plain); return; }
        if (index >= kMacBase()) { macroParamChanged(index, plain); return; }
        if (index >= kChokeBase() && index < kChokeBase() + kVoices) { vbMirror(kNVb - 1, index - kChokeBase(), plain); return; }
        if (index == kEchoSync) { syncDirty_.fetch_or(1u << 16); return; }
        if ((index == kRevDamp || index == kEchoDamp) && plain != 0.0f && std::fabs(plain) < 3.0f) { set(index, 0.0f); qn(index, 3); return; }   // 2.4: magnet at 50 % of the knob (filters off)
        if (index < kNumGlobal || index >= presetBase()) return;
        const int v = (index - kNumGlobal) / kPerVoice;
        const int which = (index - kNumGlobal) % kPerVoice;
        if (v < 0 || v >= kVoices) return;
        if (which == kSwpRng && plain != 0.0f && std::fabs(plain) < 4.0f) { set(index, 0.0f); qn(index, 3); return; }        // magnet: close to Off it snaps to Off
        if (which == kFine && plain != 0.0f && std::fabs(plain) < 4.0f) { set(index, 0.0f); qn(index, 3); return; }          // 2.4: magnet at 0 ct
        vbMirror(which, v, plain);
        if (which == kLfoSync) syncDirty_.fetch_or(1u << v);
        if (which == kMode) { qn(P(v, kFade), 3); if (v == selVoiceNow()) qn(kVb(kFade), 3); }       // the fade-in text depends on the mode (F: max 400 ms)
        if (which == kRandom && plain >= 0.5f)
        {
            randomizeVoice(v);          // never touches Level, Pan, Mute, Solo, Send or Fine
            pendingReset_[v].fetch_or(1);   // back to Off on the next audio block
        }
    }

    void process(mpc::ProcessContext& ctx) override
    {
        mpc::ScopedDenormalsOff denormalsOff;
        const int n = std::min(ctx.numFrames, kMaxBlock);
        float* L = ctx.outputs[0];
        float* R = ctx.numOutputs > 1 ? ctx.outputs[1] : ctx.outputs[0];
        for (int i = 0; i < n; ++i) sendL_[i] = sendR_[i] = revL_[i] = revR_[i] = 0.0f;

        baseNote_ = getInt(kBaseNote);
        {   // 2.4: preset stepping buttons and the host's program number (the MPC's own preset selector) reach every factory and user preset
            const int sr = stepReq_.exchange(0);
            if (sr != 0) { const int t = stepTarget(sr); if (t >= 0) progInReq_.store(t); }
            const int cp = currentProgram();
            if (progGuard_ > 0) { progGuard_ -= n; lastProg_.store(cp); }
            else if (cp != lastProg_.load()) { lastProg_.store(cp); progInReq_.store(cp); }
        }
        { const int pr = progInReq_.exchange(-1); if (pr >= 0) { recallProgram(pr); set(kProgIn(), 127.0f); } }       // back to the idle value so a saved project never recalls anything by itself
        ppqOk_ = ctx.transport.playing && ctx.transport.ppqValid; ppq_ = ctx.transport.ppqPos;
        bpm_ = (ctx.transport.tempoValid && ctx.transport.bpm > 20.0) ? (float)ctx.transport.bpm : 120.0f;
        if (extraReq_.exchange(false)) applyExtrasPending();
        morphStep(n, ctx.transport);
        macroStep();
        for (int b = 0; b < kNBanksChr; ++b)
        {
            if (const uint32_t a = chrPadArm_[b]) { chrPadArm_[b] = 0; for (int q = 0; q < kVoices; ++q) if (a & (1u << q)) { chrPadHold_[b][q] = (int)(0.11f * sr_); if (get(kChrPadHit(b, q)) < 0.5f) { set(kChrPadHit(b, q), 1.0f); qn(kChrPadHit(b, q), 3); } } }
            for (int q = 0; q < kVoices; ++q) if (chrPadHold_[b][q] > 0 && (chrPadHold_[b][q] -= n) <= 0) { chrPadHold_[b][q] = 0; set(kChrPadHit(b, q), 0.0f); qn(kChrPadHit(b, q), 3); }
        }
        // Host notifications are never sent from here directly: every source only raises a flag (qn) and flushNotify() sends a few per block
        // (urgent ones first). The audio thread therefore never spends more than a handful of host calls in one block.
        if (presetNotify_.exchange(false))
        {
            for (int i = 0; i < numParams(); ++i) if (isKitParam(i) || (i >= presetBase() && i < kChrBase())) qn(i, 1);          // slow sweep of the kit and the pages (the 500 chromatic switches have no control on screen)
            for (int i = kChrBank(); i < kChrSusBase(); ++i) qn(i, 1); qn(kChrFadSus(), 1);                                                // the mirrors shown on the chromatic / macro pages
            for (int i = 0; i < kNumGlobal; ++i) qn(i, 2);                                                   // what the Q-Links of the visible pages control goes first
            for (int w = 0; w < kNVb; ++w) qn(kVb(w), 2);
            for (int m = 0; m < kNMacro; ++m) qn(kMacKnob(m), 2);
            qn(kSelVoice(), 2); qn(kMorphTime(), 2); qn(kUserBank(), 2);
        }
        if (const uint32_t d = syncDirty_.exchange(0))     // the speed / time knobs change their text when SYNC is toggled
        {
            for (int v = 0; v < kVoices; ++v) if (d & (1u << v)) qn(P(v, kLfoSpd), 3);
            if (d & (1u << 16)) qn(kEchoTime, 3);
        }
        if (presetSelArm_.exchange(0)) selHold_ = (int)(0.12f * sr_);
        else if (selHold_ > 0)
        {
            selHold_ -= n;
            if (selHold_ <= 0) { selHold_ = 0; set(kPresetSel(), 0.0f); qn(kPresetSel(), 3); }
        }
        if (const uint32_t a = pulseArm_.exchange(0)) for (int b = 0; b < 6; ++b) if (a & (1u << b)) pulseHold_[b] = (int)(0.15f * sr_);
        for (int b = 0; b < 6; ++b)          // the selector's momentary buttons (and the two ASSIGN buttons of MACROS) pop back to idle
            if (pulseHold_[b] > 0 && (pulseHold_[b] -= n) <= 0)
            { pulseHold_[b] = 0; const int idx = b == 0 ? kCopy() : (b == 1 ? kPaste() : (b == 2 ? kStarter() : (b == 3 ? kSelRandom() : kMacAssign(b - 4)))); set(idx, 0.0f); qn(idx, 3); }
        anySolo_ = false;
        for (int v = 0; v < kVoices; ++v) if (getBool(P(v, kSolo))) { anySolo_ = true; break; }

        // Random: the new values are pushed to the host (so the screen follows), the button stays
        // lit for ~150 ms and then returns to Off (also reported to the host).
        for (int v = 0; v < kVoices; ++v)
        {
            const uint8_t m = pendingReset_[v].exchange(0);
            if (m & 1)
            {
                randHold_[v] = (int)(0.15f * sr_);
                static const int kRandomized[] = {kMode, kTune, kDecay, kWidth, kSwpSpd, kSwpRng, kLfoShp, kLfoSpd, kLfoDep, kSnH};
                for (int w : kRandomized) qn(P(v, w), 3);
            }
            else if (randHold_[v] > 0)
            {
                randHold_[v] -= n;
                if (randHold_[v] <= 0)
                {
                    randHold_[v] = 0;
                    set(P(v, kRandom), 0.0f);
                    qn(P(v, kRandom), 3);
                }
            }
        }
        refN_ = n;
        for (int sl = 0; sl < kSlots; ++sl) if (voices_[sl].active) refresh(sl);

        int pos = 0;
        for (int e = 0; e < ctx.numMidiEvents; ++e)
        {
            const mpc::MidiEvent& ev = ctx.midi[e];
            const int off = std::min(ev.sampleOffset, n);
            if (off > pos) { render(L, R, pos, off); pos = off; }
            handleMidi(ev);
        }
        render(L, R, pos, n);

        updateMeters(n);
        flushNotify();

        processEcho(L, R, n, ctx.transport);

        if (R != L)
        {   // idle: nothing sounds, no tail is left -> skip the whole effect chain (it is cleared once, so it wakes up clean)
            float pk = 0.0f;
            for (int i = 0; i < n; ++i) pk = std::max(pk, std::max(std::max(std::fabs(L[i]), std::fabs(R[i])), std::fabs(revL_[i]) + std::fabs(revR_[i])));
            if (pk > 1.0e-7f || revHold_ > 0 || echoAwake_) fxHold_ = (int)(3.0f * sr_); else if (fxHold_ > 0) fxHold_ -= n;
            if (fxHold_ <= 0)
            {
                if (!fxAsleep_)
                {
                    filt_.clear(); filt2_.clear(); comb_.clear(); gater_.clear(); reverser_.clear(); stretch_.clear(); shuf_.clear(); gran_.clear(); crush_.clear(); comp_.clear(); lim_.clear();
                    hpL_ = hpR_ = 0.0f; fxAsleep_ = true;
                }
                return;
            }
            fxAsleep_ = false;
        }
        masterSection(L, R, n, bpm_);
    }

    // 12-segment level meters per voice (peak with ~250 ms fall), published as read-only parameters
    // ---- host notifications: flag now (any thread), send later, a few per block, most urgent first -------------------------------------
    void qn(int i, uint8_t lvl) { if (i < 0 || i >= kMaxParams) return; qDirty_.store(true, std::memory_order_relaxed); uint8_t c = macNotify_[i].load(); while (c < lvl && !macNotify_[i].compare_exchange_weak(c, lvl)) {} }
    void flushNotify()
    {
        if (!qDirty_.exchange(false, std::memory_order_relaxed)) return;      // 2.3.2 (CPU): nothing was flagged since the last call -> no scan of the 1175 flags
        int budget = 14, low = 6;                          // at most 14 host calls per block; the slow ones (meters, preset sweep, morph) at most 6
        const int T = std::min(kMaxParams, numParams());
        for (int lvl = 3; lvl >= 1 && budget > 0; --lvl)
            for (int k = 0; k < T && budget > 0; ++k)
            {
                if (lvl == 1 && low <= 0) break;
                const int i = (macCursor_ + k) % T;
                uint8_t c = macNotify_[i].load();
                if (c == (uint8_t)lvl && macNotify_[i].compare_exchange_strong(c, 0)) { notifyHostParameterChanged(i); --budget; if (lvl == 1) --low; }
            }
        macCursor_ = (macCursor_ + 11) % std::max(1, T);
        if (budget <= 0 || low <= 0) qDirty_.store(true, std::memory_order_relaxed);        // more flags may be waiting: come back next block
    }
    void updateMeters(int n)
    {
        const float fall = std::exp(-(float)n / (0.25f * sr_));
        for (int v = 0; v < kVoices; ++v)
        {
            float pk = 0.0f;
            for (int k = 0; k < kSlotsPer; ++k) { Voice& xs = voices_[v + kVoices * k]; pk = std::max(pk, xs.peak); xs.peak = 0.0f; }
            meter_[v] = std::max(pk, meter_[v] * fall);
            int seg = 0;
            if (meter_[v] > 0.0f)
            {
                const float db = 20.0f * std::log10(meter_[v]);
                seg = std::min(12, std::max(0, (int)std::floor((db + 48.0f) * 0.25f) + 1));
                if (db < -48.0f) seg = 0;
            }
            if (seg != meterSeg_[v])
            {
                meterSeg_[v] = seg;
                set(P(v, kMeter), (float)seg / 12.0f);        // the value is always current; the host is told at most ~50 times a second (below)
                meterDirty_ |= 1u << v;
            }
        }
        if (++meterTick_ >= 6)
        {
            meterTick_ = 0;
            for (int v = 0; v < kVoices; ++v) if (meterDirty_ & (1u << v)) { qn(P(v, kMeter), 1); if (v == selVoiceNow()) qn(kVb(kMeter), 1); }
            meterDirty_ = 0;
        }
    }

    // ---- presets: 30 factory kits (the programs) + 16 user slots stored in the plugin state ------------------------
    // Everything except Master, BaseNote, Mute, Solo, Random and the meters belongs to a kit.
    static bool isKitParam(int i)
    {
        if (i >= kChokeBase()) return i < kChokeBase() + kVoices;     // choke groups belong to a kit; MorphTime and the extra slot flags do not
        if (i == kMaster || i == kBaseNote || i >= presetBase()) return false;
        if (i < kNumGlobal) return true;
        const int w = (i - kNumGlobal) % kPerVoice;
        return !(w == kMeter || w == kRandom || w == kMute || w == kSolo);
    }
    int countKitParams() const { int c = 0; for (int i = 0; i < numParams(); ++i) if (isKitParam(i)) ++c; return c; }
    // 2.1.2 B: a user preset also holds the macro assignments (min/max/offset of every row), the macro positions and the whole CHROMATIC LAYERING setup.
    // They follow the kit values in the slot: [kit values][extras]. Older slots (kit values only) still load and leave macros / chromatic as they are.
    static constexpr int kNExtraV212 = 3668;      // slots written by 2.1.2 (no sustain): they load without the extras
    static constexpr int kNExtraV23 = kNMacroDest * kNMacro * kMacRows * 3 + kNMacroDest * kNMacro + kNBanksChr * kVoices * 4;      // slots written by 2.3.x (no glide)
    static constexpr int kNExtraV24 = kNExtraV23 + kNBanksChr * kVoices;     // slots written by 2.4 (glide, no scale)
    static constexpr int kNExtra = kNExtraV24 + kNBanksChr * kVoices;        // 2.5: + the scale mode of every bank / voice
    bool slotOk(int s) const { return (int)slots_[s].size() == kitCount_ || (int)slots_[s].size() == kitCount_ + kNExtra; }
    bool slotFull(int s) const { return (int)slots_[s].size() == kitCount_ + kNExtra; }
    void collectExtras(std::vector<float>& o) const
    {
        for (int d = 0; d < kNMacroDest; ++d) for (int m = 0; m < kNMacro; ++m) for (int r = 0; r < kMacRows; ++r)
        { const MacroRow& w = macRow_[d][m][r]; o.push_back(w.mn); o.push_back(w.mx); o.push_back(w.off); }
        for (int d = 0; d < kNMacroDest; ++d) for (int m = 0; m < kNMacro; ++m) o.push_back(get(kMacVal(d, m)));
        for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v) { o.push_back(get(kChrOn(b, v))); o.push_back(get(kChrRoot(b, v))); o.push_back(get(kChrVel(b, v))); o.push_back(get(kChrSus(b, v))); }
        for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v) o.push_back(get(kChrGlide(b, v)));
        for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v) o.push_back(get(kChrScale(b, v)));
    }
    void queueExtrasLocked(int slot)      // slotMx_ is held by the caller
    {
        std::lock_guard<std::mutex> lk(extraMx_);
        extraPending_.assign(slots_[slot].begin() + kitCount_, slots_[slot].end());
        extraReq_.store(true);
    }
    void queueFactoryExtras(int idx)      // slotMx_ is held by the caller; factory presets only carry the chromatic setup
    {
        if (idx < 0 || idx >= kNFactory || (int)facExtra_[idx].size() != kNExtra) return;
        std::lock_guard<std::mutex> lk(extraMx_);
        extraPending_ = facExtra_[idx];
        extraChrOnly_.store(true);
        extraReq_.store(true);
    }
    void applyExtrasPending()             // audio thread: the macro rows / chromatic setup of the preset that was just loaded
    {
        bool chrOnly = false;
        { std::lock_guard<std::mutex> lk(extraMx_); extraWork_.swap(extraPending_); chrOnly = extraChrOnly_.exchange(false); }
        if ((int)extraWork_.size() != kNExtra) return;
        size_t k = 0;
        macLoading_ = true; chrLoading_ = true;
        if (chrOnly) k = (size_t)(kNMacroDest * kNMacro * kMacRows * 3 + kNMacroDest * kNMacro);        // factory presets leave the macros of the project alone
        else
        {
        for (int d = 0; d < kNMacroDest; ++d) for (int m = 0; m < kNMacro; ++m) for (int r = 0; r < kMacRows; ++r)
        { MacroRow& w = macRow_[d][m][r]; w.mn = extraWork_[k++]; w.mx = extraWork_[k++]; w.off = extraWork_[k++]; }
        for (int d = 0; d < kNMacroDest; ++d) for (int m = 0; m < kNMacro; ++m) set(kMacVal(d, m), extraWork_[k++]);
        }
        for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v) { set(kChrOn(b, v), extraWork_[k++]); set(kChrRoot(b, v), extraWork_[k++]); set(kChrVel(b, v), extraWork_[k++]); set(kChrSus(b, v), extraWork_[k++]); }
        for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v) set(kChrGlide(b, v), extraWork_[k++]);
        for (int b = 0; b < kNBanksChr; ++b) for (int v = 0; v < kVoices; ++v) set(kChrScale(b, v), extraWork_[k++]);
        macLoading_ = false; chrLoading_ = false;
        macLoadBuffer(); chrRefresh(); macOutUpdateAll();
        for (int i = 0; i < kNMacroDest * kNMacro; ++i) { macDirty_[i].store(0); macAge_[i] = 0; }     // the loaded sound already contains what the macros did
        presetNotify_.store(true);
    }

    // ---- user kits as files: <plugin folder>/UserPresets/user_01.syk .. user_16.syk (shared by every project that uses the plugin)
    static void anchor() {}
    static std::string presetDir()
    {
        if (const char* e = std::getenv("SYNCUTOR_PRESET_DIR")) return e;
#ifdef _WIN32       // native test build on a PC: DLL path
        HMODULE hm = nullptr; char buf[1024] = {0};
        if (!GetModuleHandleExA(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS | GET_MODULE_HANDLE_EX_FLAG_UNCHANGED_REFCOUNT, (LPCSTR)&anchor, &hm) || !GetModuleFileNameA(hm, buf, sizeof buf)) return "";
        std::string so = buf; for (char& ch : so) if (ch == '\\') ch = '/';
#else
        Dl_info di;
        if (!dladdr((void*)&anchor, &di) || !di.dli_fname) return "";
        std::string so = di.dli_fname;                                   // .../<plugin folder>/VST/syncutor-sy-16-arm32.so
#endif
        size_t a = so.rfind('/'); if (a == std::string::npos) return "";
        std::string vst = so.substr(0, a);
        size_t b = vst.rfind('/'); if (b == std::string::npos) return "";
        return vst.substr(0, b) + "/UserPresets";
    }
    static std::string slotFile(int slot) { char b[32]; std::snprintf(b, sizeof b, "/user_%02d.syk", slot + 1); return presetDir() + b; }
    bool readSlotFile(int slot)
    {
        const std::string dir = presetDir(); if (dir.empty()) return false;
        FILE* f = std::fopen(slotFile(slot).c_str(), "rb"); if (!f) return false;
        uint32_t hdr[2] = {0, 0};
        // 'SKY1'. Kits saved by V2.0 have 16 values fewer (no choke groups): they load with the choke groups Off
        bool ok = std::fread(hdr, 4, 2, f) == 2 && ((hdr[0] == 0x31594B53u && ((int)hdr[1] == kitCount_ || (int)hdr[1] == kitCount_ - kVoices)) || (hdr[0] == 0x32594B53u && ((int)hdr[1] == kitCount_ + kNExtra || (int)hdr[1] == kitCount_ + kNExtraV212 || (int)hdr[1] == kitCount_ + kNExtraV23 || (int)hdr[1] == kitCount_ + kNExtraV24)));
        std::vector<float> v;
        if (ok) { v.resize(hdr[1]); ok = std::fread(v.data(), 4, v.size(), f) == v.size(); }
        std::fclose(f);
        if (ok && (int)v.size() < kitCount_) v.resize((size_t)kitCount_, 0.0f);
        if (ok && (int)v.size() == kitCount_ + kNExtraV212) v.resize((size_t)kitCount_);       // 2.1.2 slot: kit values only
        if (ok && ((int)v.size() == kitCount_ + kNExtraV23 || (int)v.size() == kitCount_ + kNExtraV24)) v.resize((size_t)(kitCount_ + kNExtra), 0.0f);      // 2.3.x slot: glide Off; 2.4 slot: scale chromatic
        if (ok) slots_[slot] = std::move(v);
        return ok;
    }
    bool writeSlotFile(int slot)
    {
        const std::string dir = presetDir(); if (dir.empty()) return false;
#ifdef _WIN32
        _mkdir(dir.c_str());
#else
        ::mkdir(dir.c_str(), 0777);
#endif
        FILE* f = std::fopen(slotFile(slot).c_str(), "wb"); if (!f) return false;
        const uint32_t hdr[2] = {(int)slots_[slot].size() == kitCount_ + kNExtra ? 0x32594B53u : 0x31594B53u, (uint32_t)slots_[slot].size()};
        bool ok = std::fwrite(hdr, 4, 2, f) == 2 && std::fwrite(slots_[slot].data(), 4, slots_[slot].size(), f) == slots_[slot].size();
        std::fclose(f);
        return ok;
    }
    int userBankNow() const { return std::min(kNUserBanks - 1, std::max(0, getInt(kUserBank()))); }
    int userSlot(int u) const { return userBankNow() * kNUser + u; }        // u = 0..23 (the cell touched on the page)
    void refreshUsed()          // the 24 "slot used" lights show the bank that is on the page
    {
        const int b = userBankNow();
        for (int u = 0; u < kNUser; ++u) { set(kUserUsed(u), slotOk(b * kNUser + u) ? 1.0f : 0.0f); qn(kUserUsed(u), 3); }
        const int c = curCell_;
        set(kPresetCur(), (float)((c > kNFactory && curBank_ != b) ? 0 : c)); qn(kPresetCur(), 3);       // the loaded user preset is only lit in its own bank
    }
    void scanUserSlots()        // UI thread only (never from process)
    {
        std::lock_guard<std::mutex> lk(slotMx_);
        for (int s = 0; s < kNUserTot; ++s) readSlotFile(s);
        refreshUsed();
        presetNotify_.store(true);
    }

    // Fills `out` (size numParams) with the kit values of a preset cell: factory cells from the built-in programs, user cells from the
    // slots kept in memory (they are read from disk on start-up and when saved, so this never touches the file system).
    // Cells that are empty or do not exist return false. Parameters that are not part of a kit keep their current value in `out`.
    bool buildTarget(int cell, std::vector<float>& out, bool lock)
    {
        std::unique_lock<std::mutex> lk(slotMx_, std::defer_lock);
        if (lock) lk.lock(); else if (!lk.try_lock()) return false;
        out.resize((size_t)numParams());
        if (cell <= kNFactory)
        {
            if ((size_t)(cell - 1) >= programs_.size()) return false;
            const std::vector<float>& pv = programs_[(size_t)(cell - 1)].plainValues;
            for (int i = 0; i < numParams(); ++i) out[(size_t)i] = (isKitParam(i) && i < (int)pv.size()) ? pv[(size_t)i] : get(i);
            return true;
        }
        const int slot = userSlot(cell - kNFactory - 1);
        if (cell - kNFactory - 1 < 0 || slot < 0 || slot >= kNUserTot || !slotOk(slot)) return false;
        int k = 0;
        for (int i = 0; i < numParams(); ++i) out[(size_t)i] = isKitParam(i) ? slots_[slot][(size_t)k++] : get(i);
        return true;
    }

    // ---- morphing: the kit values glide from the current ones to the target over MORPHING TIME (bars of the host tempo).
    // Continuous values are interpolated (in the knob's own scale, so Hz and ms glide evenly), switches and choices flip at the midpoint.
    // Audio thread only (except the request queue below).
    void beginMorph(const std::vector<float>& tgt, float bars)
    {
        morphSkipClear();
        if (bars < 0.02f)
        {
            for (int i = 0; i < numParams(); ++i) if (isKitParam(i) && get(i) != tgt[(size_t)i]) { set(i, tgt[(size_t)i]); noteDiscrete(i); }
            morphing_.store(false);
            presetNotify_.store(true);
            return;
        }
        morphIdx_.clear();
        morphFrom_.resize((size_t)numParams()); morphTo_.resize((size_t)numParams()); morphLast_.resize((size_t)numParams());
        for (int i = 0; i < numParams(); ++i)
        {
            morphFrom_[(size_t)i] = get(i); morphLast_[(size_t)i] = morphFrom_[(size_t)i]; morphTo_[(size_t)i] = tgt[(size_t)i];
            if (isKitParam(i) && morphFrom_[(size_t)i] != morphTo_[(size_t)i]) morphIdx_.push_back(i);
        }
        morphFrac_ = 0.0; morphBars_ = bars; morphCursor_ = 0;
        morphing_.store(true);
    }
    void morphSkipClear() { for (int i = 0; i < kMaxParams; ++i) morphSkip_[i].store(0); }
    void noteDiscrete(int i)     // text of the sync-dependent knobs changes when a SYNC switch flips
    {
        if (i == kEchoSync) syncDirty_.fetch_or(1u << 16);
        else if (i >= kNumGlobal && i < presetBase() && (i - kNumGlobal) % kPerVoice == kLfoSync) syncDirty_.fetch_or(1u << ((i - kNumGlobal) / kPerVoice));
    }
    void morphStep(int n, const mpc::Transport& tr)
    {
        if (morphReq_.exchange(false))
        {
            std::unique_lock<std::mutex> lk(morphMx_, std::try_to_lock);
            if (lk.owns_lock()) { reqCopy_ = morphReqTo_; const float b = morphReqBars_; lk.unlock(); beginMorph(reqCopy_, b); }
            else morphReq_.store(true);                                   // try again next block
        }
        if (!morphing_.load()) return;
        morphBars_ = get(kMorphTime());                                   // the time can be changed while a morph is running
        if (morphBars_ < 0.02f) morphFrac_ = 1.0;
        const float beatsPerBar = 4.0f * (float)std::max(1, tr.timeSigNumerator) / (float)std::max(1, tr.timeSigDenominator);
        const double dur = (double)morphBars_ * (double)beatsPerBar * 60.0 / (double)bpm_ * (double)sr_;
        morphFrac_ += (double)n / std::max(1.0, dur);
        const bool done = morphFrac_ >= 1.0;
        const float t = done ? 1.0f : (float)morphFrac_;
        for (int i : morphIdx_)
        {
            if (morphSkip_[i].load()) continue;
            if (get(i) != morphLast_[(size_t)i]) { morphSkip_[i].store(1); continue; }        // a knob moved by hand (or by the host) is left alone by the morph
            const float f = morphFrom_[(size_t)i], g = morphTo_[(size_t)i];
            const mpc::Param& pr = param(i);
            float v;
            if (pr.kind == mpc::Param::Kind::Float && !done) { const float nf = pr.toNormalised(f), nt = pr.toNormalised(g); v = pr.toPlain(nf + (nt - nf) * t); }
            else v = (t < 0.5f) ? f : g;
            if (done) v = g;
            if (v != get(i)) { set(i, v); noteDiscrete(i); }
            morphLast_[(size_t)i] = get(i);
        }
        if (done) { morphing_.store(false); presetNotify_.store(true); return; }
        int budget = 8;                                                   // keep the screen following, a few parameters per block (sent by flushNotify)
        const int cnt = (int)morphIdx_.size();
        while (budget-- > 0 && cnt > 0) { qn(morphIdx_[(size_t)(morphCursor_ % cnt)], 1); ++morphCursor_; }
    }

    // runs on the host/UI thread when a cell of the preset page is touched
    void presetTouched(int cell)
    {
        presetSelArm_.store(1);
        std::lock_guard<std::mutex> lk(slotMx_);
        if (cell <= kNFactory)
        {
            if (getBool(kPresetSave())) set(kPresetSave(), 0.0f);          // saving is only possible into user slots
        }
        else
        {
            const int slot = userSlot(cell - kNFactory - 1);
            if (getBool(kPresetSave()))
            {
                std::vector<float>& sv = slots_[slot]; sv.clear();
                for (int i = 0; i < numParams(); ++i) if (isKitParam(i)) sv.push_back(get(i));
                collectExtras(sv);
                writeSlotFile(slot);
                set(kUserUsed(cell - kNFactory - 1), 1.0f); set(kPresetSave(), 0.0f);
                curCell_ = cell; curBank_ = userBankNow();
                set(kPresetCur(), (float)cell);
                presetNotify_.store(true);
                return;
            }
            if (!readSlotFile(slot) && !slotOk(slot)) return;     // empty slot: nothing to load
            lastProg_.store(kNFactory + slot); currentProgram_ = kNFactory + slot;
        }
        std::vector<float> tgt;
        tgt.resize((size_t)numParams());
        if (cell <= kNFactory)
        {
            if ((size_t)(cell - 1) >= programs_.size()) return;
            const std::vector<float>& pv = programs_[(size_t)(cell - 1)].plainValues;
            for (int i = 0; i < numParams(); ++i) tgt[(size_t)i] = (isKitParam(i) && i < (int)pv.size()) ? pv[(size_t)i] : get(i);
            lastProg_.store(cell - 1); currentProgram_ = cell - 1;
            queueFactoryExtras(cell - 1);
        }
        else
        {
            const int slot = userSlot(cell - kNFactory - 1);
            int k = 0;
            for (int i = 0; i < numParams(); ++i) tgt[(size_t)i] = isKitParam(i) ? slots_[slot][(size_t)k++] : get(i);
            if (slotFull(slot)) queueExtrasLocked(slot);
        }
        const float bars = get(kMorphTime());
        if (bars < 0.02f && !morphing_.load())
        {
            for (int i = 0; i < numParams(); ++i) if (isKitParam(i)) { set(i, tgt[(size_t)i]); noteDiscrete(i); }
            presetNotify_.store(true);
        }
        else
        {
            { std::lock_guard<std::mutex> ml(morphMx_); morphReqTo_ = std::move(tgt); morphReqBars_ = bars; }
            morphReq_.store(true);
        }
        curCell_ = cell; curBank_ = userBankNow(); if (cell <= kNFactory || !slotFull(userSlot(cell - kNFactory - 1))) macRebaseReq_.store(true);
        set(kPresetCur(), (float)cell);
        presetNotify_.store(true);
    }

    void saveExtraState(std::vector<uint8_t>& out) override
    {
        std::lock_guard<std::mutex> lk(slotMx_);
        auto putU32 = [&out](uint32_t v) { for (int i = 0; i < 4; ++i) out.push_back((uint8_t)(v >> (8 * i))); };
        putU32(0x3354494Bu);                                    // 'KIT3': 96 slots (4 banks x 24); each slot holds the kit values and the macro / chromatic extras
        putU32((uint32_t)kitCount_); putU32((uint32_t)kNExtra);
        uint32_t mask[3] = {0, 0, 0}, fmask[3] = {0, 0, 0};
        for (int s = 0; s < kNUserTot; ++s) { if (slotOk(s)) mask[s >> 5] |= 1u << (s & 31); if (slotFull(s)) fmask[s >> 5] |= 1u << (s & 31); }
        for (int i = 0; i < 3; ++i) putU32(mask[i]);
        for (int i = 0; i < 3; ++i) putU32(fmask[i]);
        for (int s = 0; s < kNUserTot; ++s)
            if (mask[s >> 5] & (1u << (s & 31)))
                for (float f : slots_[s]) { uint32_t b; std::memcpy(&b, &f, 4); putU32(b); }
        putU32(0x3443414Du);                                    // 'MAC4' (2.4: voice macros default to SwpRng+LfoDep / SwpSpd / LfoSpd / Decay): per destination x macro x parameter row: min, max, offset
        for (int d = 0; d < kNMacroDest; ++d)
            for (int m = 0; m < kNMacro; ++m)
                for (int r = 0; r < kMacRows; ++r)
                { uint32_t b; std::memcpy(&b, &macRow_[d][m][r].mn, 4); putU32(b); std::memcpy(&b, &macRow_[d][m][r].mx, 4); putU32(b); std::memcpy(&b, &macRow_[d][m][r].off, 4); putU32(b); }
    }

    void loadExtraState(const uint8_t* d, size_t n) override
    {
        progGuard_ = (int)(2.0 * std::max(8000.0f, sr_));
        std::lock_guard<std::mutex> lk(slotMx_);
        size_t pos = 0;
        auto getU32 = [&](uint32_t& v) { if (pos + 4 > n) return false; v = 0; for (int i = 0; i < 4; ++i) v |= (uint32_t)d[pos + (size_t)i] << (8 * i); pos += 4; return true; };
        uint32_t magic = 0, cnt = 0, mask = 0, ecnt = 0, fmask = 0, maskH[3] = {0, 0, 0}, fmaskH[3] = {0, 0, 0};
        for (auto& sl : slots_) sl.clear();
        const bool okMagic = getU32(magic) && (magic == 0x3154494Bu || magic == 0x3254494Bu || magic == 0x3354494Bu);
        const bool v3 = magic == 0x3354494Bu;
        const bool v2 = magic == 0x3254494Bu || v3;
        if (!okMagic || !getU32(cnt) || (v2 ? (int)cnt != kitCount_ : ((int)cnt != kitCount_ && (int)cnt != kitCount_ - kVoices))
            || (v2 && (!getU32(ecnt) || ((int)ecnt != kNExtra && (int)ecnt != kNExtraV212 && (int)ecnt != kNExtraV23 && (int)ecnt != kNExtraV24))) ) { macDefaults(); macAfterLoad(); return; }
        if (v3) { for (int i = 0; i < 3; ++i) if (!getU32(maskH[i])) { macDefaults(); macAfterLoad(); return; } for (int i = 0; i < 3; ++i) if (!getU32(fmaskH[i])) { macDefaults(); macAfterLoad(); return; } }
        else { if (!getU32(mask) || (v2 && !getU32(fmask))) { macDefaults(); macAfterLoad(); return; } maskH[0] = mask; fmaskH[0] = fmask; }
        for (int s = 0; s < kNUserTot; ++s)
        {
            if (!(maskH[s >> 5] & (1u << (s & 31)))) continue;
            const uint32_t len = cnt + ((v2 && (fmaskH[s >> 5] & (1u << (s & 31)))) ? ecnt : 0u);
            std::vector<float> v; v.reserve(len);
            for (uint32_t k = 0; k < len; ++k) { uint32_t b; if (!getU32(b)) { v.clear(); break; } float f; std::memcpy(&f, &b, 4); v.push_back(f); }
            if (v.size() == len) { if ((int)len < kitCount_) v.resize((size_t)kitCount_, 0.0f); if ((int)ecnt == kNExtraV212 && (int)v.size() > kitCount_) v.resize((size_t)kitCount_); if (((int)ecnt == kNExtraV23 || (int)ecnt == kNExtraV24) && (int)v.size() == kitCount_ + (int)ecnt) v.resize((size_t)(kitCount_ + kNExtra), 0.0f); slots_[s] = std::move(v); }      // V2.0 kits: choke groups Off
        }
        for (int s = 0; s < kNUserTot; ++s) readSlotFile(s);
        refreshUsed();
        presetNotify_.store(true);
        uint32_t mm = 0;
        macDefaults();
        if (getU32(mm) && (mm == 0x3343414Du || mm == 0x3443414Du))
        {
            for (int d = 0; d < kNMacroDest; ++d)
                for (int m = 0; m < kNMacro; ++m)
                    for (int r = 0; r < kMacRows; ++r)
                    {
                        uint32_t a = 0, b = 0, o = 0; if (!getU32(a) || !getU32(b) || !getU32(o)) { macDefaults(); d = kNMacroDest; break; }
                        std::memcpy(&macRow_[d][m][r].mn, &a, 4); std::memcpy(&macRow_[d][m][r].mx, &b, 4); std::memcpy(&macRow_[d][m][r].off, &o, 4);
                    }
        }
        else if (mm == 0x3143414Du || mm == 0x3243414Du)       // draft chunks (one target per macro): the target becomes the one active row
            for (int d = 0; d < kNMacroDest; ++d)
                for (int m = 0; m < kNMacro; ++m)
                {
                    uint32_t t = 0, a = 0, b = 0, o = 0; if (!getU32(t) || !getU32(a) || !getU32(b) || (mm == 0x3243414Du && !getU32(o))) { macDefaults(); d = kNMacroDest; break; }
                    for (int r = 0; r < kMacRows; ++r) macRow_[d][m][r] = MacroRow{};
                    if (t >= 1 && (int)t - 1 < nMacRows(d)) { MacroRow& w = macRow_[d][m][t - 1]; std::memcpy(&w.mn, &a, 4); std::memcpy(&w.mx, &b, 4); if (mm == 0x3243414Du) std::memcpy(&w.off, &o, 4); }
                }
        if (mm != 0x3443414Du)      // projects saved before 2.4: the voice macros (Tune, Width...) become the new defaults, the FX macros stay
        {
            std::vector<MacroRow> fx;
            for (int d = kVoices; d < kNMacroDest; ++d) for (int m = 0; m < kNMacro; ++m) for (int r = 0; r < kMacRows; ++r) fx.push_back(macRow_[d][m][r]);
            macDefaults();
            size_t q = 0;
            for (int d = kVoices; d < kNMacroDest; ++d) for (int m = 0; m < kNMacro; ++m) for (int r = 0; r < kMacRows; ++r) macRow_[d][m][r] = fx[q++];
        }
        macAfterLoad();
    }

    // ---- selector / voice buffer ----------------------------------------------------------------------------------------
    int selVoiceNow() { return std::min(kVoices - 1, std::max(0, getInt(kSelVoice()))); }
    void vbLoad()               // the VOICE page shows the selected voice
    {
        vbLoading_ = true;
        const int v = selVoiceNow();
        for (int w = 0; w < kNVb; ++w) { set(kVb(w), w < kPerVoice ? get(P(v, w)) : get(kChoke(v))); qn(kVb(w), 3); }
        vbLoading_ = false;
        qn(kSelVoice(), 3);
    }
    void vbMirror(int w, int voice, float plain)      // a real voice parameter changed: follow it in the buffer if it is the selected voice
    {
        if (vbLoading_ || voice != selVoiceNow()) return;
        vbLoading_ = true; set(kVb(w), plain); vbLoading_ = false; qn(kVb(w), w == kMeter ? 1 : 3);
    }
    void selParamChanged(int index, float plain)
    {
        if (index == kPresetNext() || index == kPresetPrev())
        { if (plain > 0.5f) { stepReq_.store(index == kPresetNext() ? 1 : -1); set(index, 0.0f); qn(index, 3); } return; }
        if (index == kUserBank()) { refreshUsed(); presetNotify_.store(true); return; }
        if (index >= kChrBase()) { chrMacParamChanged(index, plain); return; }
        if (index == kSelVoice()) { if (!vbLoading_) vbLoad(); return; }
        if (index == kProgIn()) { const int n = (int)std::lround(plain); if (n >= 0 && n < kNFactory + kNUserTot) progInReq_.store(n); return; }
        if (index == kCopy() || index == kPaste() || index == kStarter() || index == kSelRandom()) { selAction(index, plain); return; }
        if (index == kBaseNote) return;
        if (index >= kVb(0) && index < kVb(0) + kNVb)
        {
            if (vbLoading_) return;
            const int w = index - kVb(0), v = selVoiceNow();
            if (w == kSwpRng && plain != 0.0f && std::fabs(plain) < 4.0f) { vbLoading_ = true; set(index, 0.0f); vbLoading_ = false; qn(index, 3); set(P(v, kSwpRng), 0.0f); return; }
            if (w == kFine && plain != 0.0f && std::fabs(plain) < 4.0f) { vbLoading_ = true; set(index, 0.0f); vbLoading_ = false; qn(index, 3); set(P(v, kFine), 0.0f); return; }
            if (w == kRandom) { set(P(v, kRandom), plain); return; }     // RANDOM: not under vbLoading_, so every value it changes is mirrored back to the VOICE page
            vbLoading_ = true; set(w < kPerVoice ? P(v, w) : kChoke(v), plain); vbLoading_ = false;
            return;
        }
    }
    // ---- 2.1.2 B: CHROMATIC LAYERING page mirrors and the MACROS page faders
    int chrBankNow() { return std::min(kNBanksChr - 1, std::max(0, getInt(kChrBank()))); }
    int chrVoiceNow() { return std::min(kVoices - 1, std::max(0, getInt(kChrSelV()))); }
    void chrRefresh()           // the page shows bank X, voice Y: copy the real values into the mirrors
    {
        chrLoading_ = true;
        const int b = chrBankNow(), v = chrVoiceNow();
        for (int i = 0; i < kVoices; ++i) { set(kChrMirOn(i), get(kChrOn(b, i))); qn(kChrMirOn(i), 3); }
        set(kChrFadRoot(), get(kChrRoot(b, v))); set(kChrFadVel(), get(kChrVel(b, v))); set(kChrFadSus(), get(kChrSus(b, v))); qn(kChrFadSus(), 3); set(kChrFadGlide(), get(kChrGlide(b, v))); qn(kChrFadGlide(), 3); set(kChrFadScale(), get(kChrScale(b, v))); qn(kChrFadScale(), 3);
        qn(kChrFadRoot(), 3); qn(kChrFadVel(), 3); qn(kChrBank(), 3); qn(kChrSelV(), 3);
        chrLoading_ = false;
    }
    void macFadRefresh()
    {
        const bool was = macLoading_;
        macLoading_ = true;
        const int r = std::min(kMacRows - 1, std::max(0, getInt(kMacParSel())));
        for (int k = 0; k < 3; ++k) { set(kMacFad(k), get(kMacRow(r, k))); qn(kMacFad(k), 3); }
        qn(kMacParSel(), 3);
        macLoading_ = was;
    }
    void chrMacParamChanged(int index, float plain)
    {
        if (index == kMacAssign(0) || index == kMacAssign(1)) { if (plain >= 0.5f) { macAssign(index - kMacAssign(0)); pulseArm_.fetch_or(16u << (index - kMacAssign(0))); } return; }
        if (index >= kMacParSel() && index < kMacFad(0) + 3)
        {
            if (macLoading_) return;
            if (index == kMacParSel()) { macFadRefresh(); return; }
            const int k = index - kMacFad(0), r = std::min(kMacRows - 1, std::max(0, getInt(kMacParSel())));
            macLoading_ = true; set(kMacRow(r, k), plain); macLoading_ = false;
            macroParamChanged(kMacRow(r, k), plain);                              // stores it in the rows, magnets, "assigned" light
            macLoading_ = true; set(kMacFad(k), get(kMacRow(r, k))); macLoading_ = false; qn(kMacFad(k), 3);
            return;
        }
        if (chrLoading_) return;
        if (index == kChrBank() || index == kChrSelV()) { chrRefresh(); return; }
        if (index >= kChrMirOn(0) && index < kChrMirOn(0) + kVoices) {
            const int bb = chrBankNow(), vv = index - kChrMirOn(0);
            const bool wasOn = getBool(kChrOn(bb, vv));
            chrLoading_ = true; set(kChrOn(bb, vv), plain); chrLoading_ = false;
            if (plain >= 0.5f && !wasOn) { stackTune(bb, vv); chrRefresh(); }          // 2.4: STACK switched on -> tune the voice to the tempered scale
            return;
        }
        if (index == kChrFadRoot()) { chrLoading_ = true; set(kChrRoot(chrBankNow(), chrVoiceNow()), plain); chrLoading_ = false; return; }
        if (index == kChrFadVel())
        {
            float pl = plain;
            chrLoading_ = true;
            if (pl >= 96.0f && pl <= 104.0f && pl != 100.0f) { pl = 100.0f; set(kChrFadVel(), pl); qn(kChrFadVel(), 3); }       // magnet at 100 %
            set(kChrVel(chrBankNow(), chrVoiceNow()), pl); chrLoading_ = false; return;
        }
        if (index == kChrFadSus()) { chrLoading_ = true; set(kChrSus(chrBankNow(), chrVoiceNow()), plain); chrLoading_ = false; return; }
        if (index == kChrFadScale()) { chrLoading_ = true; set(kChrScale(chrBankNow(), chrVoiceNow()), plain); chrLoading_ = false; return; }
        if (index == kChrFadGlide()) { chrLoading_ = true; set(kChrGlide(chrBankNow(), chrVoiceNow()), plain); chrLoading_ = false; return; }
        if (index >= kChrPadHit(0, 0) && index <= kChrPadHit(kNBanksChr - 1, kVoices - 1)) return;
        if (index >= kChrGlide(0, 0) && index < kChrFadGlide()) { /* handled below: follows the shown one */ }
        if (index >= kChrHit(0) && index < kChrHit(0) + kNBanksChr) return;
        // a real chromatic parameter changed (project / preset load, automation): follow it if it is the one shown
        const int b = chrBankNow(), v = chrVoiceNow();
        chrLoading_ = true;
        if (index >= kChrBase() && index < kChrVelBase() && ((index - kChrBase()) & 1) == 0)
        { const int bb = (index - kChrBase()) / 2 / kVoices, i = (index - kChrBase()) / 2 % kVoices; if (bb == b) { set(kChrMirOn(i), plain); qn(kChrMirOn(i), 3); } }
        if (index == kChrRoot(b, v)) { set(kChrFadRoot(), plain); qn(kChrFadRoot(), 3); }
        if (index == kChrVel(b, v)) { set(kChrFadVel(), plain); qn(kChrFadVel(), 3); }
        if (index == kChrSus(b, v)) { set(kChrFadSus(), plain); qn(kChrFadSus(), 3); }
        if (index == kChrGlide(b, v)) { set(kChrFadGlide(), plain); qn(kChrFadGlide(), 3); }
        if (index == kChrScale(b, v)) { set(kChrFadScale(), plain); qn(kChrFadScale(), 3); }
        chrLoading_ = false;
    }
    // ---- 2.1.1 selector actions (UI thread): COPY / PASTE the sound of a voice, SOUNDSTARTER, RANDOM of the selected voice
    static constexpr int kNSound = 13;
    static const int* soundParams() { static const int w[kNSound] = {kMode, kTune, kFine, kDecay, kWidth, kSwpSpd, kSwpRng, kLfoSpd, kLfoDep, kLfoShp, kSnH, kFade, kLfoSync}; return w; }
    void selAction(int index, float plain)
    {
        if (vbLoading_) return;
        const int v = selVoiceNow();
        if (index == kStarter())
        {
            const int c = (int)std::lround(plain);
            if (c < 1 || c > 8) return;
            static const char* nm[8] = {"Kick", "Snare", "Clap", "Hat", "Bass", "Tom", "MetalRide", "Laser"};
            if (kStarterHas[c - 1])      // KICK / SNARE / CLAP / LASER come from the Hip-Hop kit (all 13 sound parameters)
            {
                for (int k = 0; k < kNSound; ++k) set(P(v, soundParams()[k]), kStarterRaw[c - 1][k]);
                pulseArm_.fetch_or(4u);
                return;
            }
            std::vector<float> vals((size_t)numParams(), 0.0f);
            fillPatch(vals, v, patchByName(nm[c - 1]));
            for (int w : {kMode, kTune, kDecay, kWidth, kSwpSpd, kSwpRng, kLfoSpd, kLfoDep, kLfoShp, kSnH, kFade}) set(P(v, w), vals[(size_t)P(v, w)]);
            set(P(v, kFine), 0.0f); set(P(v, kLfoSync), 0.0f);
            pulseArm_.fetch_or(4u);
            return;
        }
        if (plain < 0.5f) return;
        if (index == kCopy()) { for (int k = 0; k < kNSound; ++k) clip_[k] = get(P(v, soundParams()[k])); clipValid_ = true; pulseArm_.fetch_or(1u); }
        else if (index == kPaste()) { if (clipValid_) for (int k = 0; k < kNSound; ++k) set(P(v, soundParams()[k]), clip_[k]); pulseArm_.fetch_or(2u); }
        else { set(P(v, kRandom), 1.0f); pulseArm_.fetch_or(8u); }          // the same as the RANDOM button of that voice
    }
    void padNotesRefresh() { for (int v = 0; v < kVoices; ++v) { vbLoading_ = true; set(kPadNote(v), (float)(getInt(kBaseNote) + v)); vbLoading_ = false; qn(kPadNote(v), 3); } }

    // ---- macros ---------------------------------------------------------------------------------------------------------
    struct MacroRow { float mn = 0.0f, mx = 0.0f, off = 0.0f; };      // a row is active (the macro moves that parameter) when mn != mx
    static int nMacRows(int dest) { return dest < kVoices ? kNVoiceTargets - 1 : kNFxTargets - 1; }
    static const char* macRowName(int dest, int r) { return r >= nMacRows(dest) ? "" : (dest < kVoices ? voiceTargetName(r + 1) : fxTargetName(r + 1)); }
    void macDefaults()
    {
        static const int vt[4] = {6, 5, 7, 3};          // voices (2.4): M1 SwpRng (+ LfoDep), M2 SwpSpd, M3 LfoSpd, M4 Decay
        static const int ft[4] = {5, 3, 16, 11};        // FX: FiltCut, EchoFdbk, RevBal, SRReduce
        for (int d = 0; d < kNMacroDest; ++d) for (int m = 0; m < kNMacro; ++m)
        {
            for (int r = 0; r < kMacRows; ++r) macRow_[d][m][r] = MacroRow{};
            { MacroRow& dr = macRow_[d][m][(d < kVoices ? vt[m] : ft[m]) - 1]; dr.mx = 100.0f; if (d < kVoices && m == 0) dr.mn = 50.0f; }      // SwpRng: from Off (50 % of its bipolar range) up
            if (d < kVoices && m == 0) macRow_[d][m][8 - 1].mx = 100.0f;       // M1 also moves LFO Depth
        }
    }
    int macSelDest() { return std::min(kVoices - 1, std::max(0, getInt(kMacSel()))); }
    int macSelMacro() { return std::min(kNMacro - 1, std::max(0, getInt(kMacSelM()))); }
    void macLoadBuffer()        // the edit panel shows the rows of the selected destination and macro, and that destination's 4 macro positions
    {
        macLoading_ = true;
        const int sel = macSelDest(), sm = macSelMacro();
        for (int r = 0; r < kMacRows; ++r)
        {
            const MacroRow& w = macRow_[sel][sm][r];
            set(kMacRow(r, 0), w.mn); set(kMacRow(r, 1), w.mx); set(kMacRow(r, 2), w.off);
            set(kMacInfo(r), (r < nMacRows(sel) && w.mn != w.mx && !macRowHidden(sel, r)) ? 1.0f : 0.0f);
            for (int k = 0; k < 3; ++k) qn(kMacRow(r, k), 3);
            qn(kMacInfo(r), 3);
        }
        for (int m = 0; m < kNMacro; ++m) { set(kMacKnob(m), get(kMacVal(sel, m))); qn(kMacKnob(m), 3); }
        qn(kMacSelM(), 3);
        macLoading_ = false;
        macFadRefresh();
    }
    void macAfterLoad()         // after a project state was loaded: show the selected destination, and forget macro moves made while loading
    {
        macLoadBuffer(); vbLoad(); padNotesRefresh(); chrRefresh();
        for (int i = 0; i < kNMacroDest * kNMacro; ++i) { macDirty_[i].store(0); macAge_[i] = 0; }
        macOutUpdateAll();
    }
    void macroParamChanged(int index, float plain)
    {
        if (macLoading_) return;
        if (index == kMacSel() || index == kMacSelM()) { macLoadBuffer(); return; }
        const int sel = macSelDest(), sm = macSelMacro();
        if (index >= kMacKnob(0) && index < kMacKnob(0) + kNMacro)          // a macro knob of the selected destination: moves it and selects that macro
        {
            const int m = index - kMacKnob(0);
            if (plain == get(kMacVal(sel, m))) return;                      // not a real move (state load, mirror refresh): changes nothing
            macLoading_ = true; set(kMacVal(sel, m), plain); macLoading_ = false;
            macDirty_[sel * kNMacro + m].store(1);
            if (m != sm) { macLoading_ = true; set(kMacSelM(), (float)m); macLoading_ = false; macLoadBuffer(); }
            return;
        }
        if (index >= kMacRow(0, 0) && index < kMacInfo(0))
        {
            const int k = index - kMacRow(0, 0), r = k / 3;
            MacroRow& w = macRow_[sel][sm][r];
            if ((r == 5 || r == 1) && k % 3 != 2 && std::fabs(plain - 50.0f) < 2.5f && plain != 50.0f)       // SwpRng / Fine limits: magnet at 0 (50 % of the bipolar range)
            { macLoading_ = true; set(index, 50.0f); macLoading_ = false; qn(index, 3); return macroParamChanged(index, 50.0f); }
            (k % 3 == 0 ? w.mn : (k % 3 == 1 ? w.mx : w.off)) = plain;
            macLoading_ = true; set(kMacInfo(r), (r < nMacRows(sel) && w.mn != w.mx && !macRowHidden(sel, r)) ? 1.0f : 0.0f); macLoading_ = false; qn(kMacInfo(r), 3);
            if (r == 11) macOutUpdate(sel);
            return;
        }
        if (index >= kMacInfo(0) && index < kMacVal(0, 0)) return;
        if (index >= kMacVal(0, 0))
        {
            const int i = index - kMacVal(0, 0);
            macDirty_[i].store(1);                                          // applied by the audio thread two blocks later (see macroStep)
            if (i / kNMacro == sel) { macLoading_ = true; set(kMacKnob(i % kNMacro), plain); macLoading_ = false; qn(kMacKnob(i % kNMacro), 3); }
        }
    }
    // A macro position becomes the value of each of its active parameters: value = min + (max - min) * macro (with the offset), all in % of the
    // parameter's own range ("absolute" macro). Moves are applied two blocks after they happen, so the macro values restored while a project
    // loads never overwrite the loaded sound.
    // 2.4: macro OUTPUT. The macro does not move the MIX fader: it is a second gain stage (squared, like the fader) that sits on top of it, so the fader
    // (and its MIDI / automation) keeps its meaning. Product of every active OUTPUT row of the 4 macros of the voice.
    void macOutUpdate(int d)
    {
        if (d < 0 || d >= kVoices) return;
        float g = 1.0f;
        for (int m = 0; m < kNMacro; ++m)
        {
            const MacroRow& c = macRow_[d][m][11];
            if (c.mn == c.mx) continue;
            const float x = get(kMacVal(d, m)) * 0.01f, o = c.off * 0.01f;
            const float xs = o > 0.0f ? (x - o) / std::max(0.01f, 1.0f - o) : (o < 0.0f ? x / std::max(0.01f, 1.0f + o) : x);
            const float nn = std::min(1.0f, std::max(0.0f, (c.mn + (c.mx - c.mn) * std::min(1.0f, std::max(0.0f, xs))) * 0.01f));
            g *= nn * nn;
        }
        macOut_[d] = g;
    }
    void macOutUpdateAll() { for (int d = 0; d < kVoices; ++d) macOutUpdate(d); }
    // 2.4: ASSIGN buttons of the MACROS page: take the CURRENT value of the shown parameter (read from the voice) and put it into MIN or MAX of the macro
    void macAssign(int k)
    {
        const int sel = macSelDest();
        if (sel >= kVoices) return;
        const int r = std::min(kMacRows - 1, std::max(0, getInt(kMacParSel())));
        const int ti = macroTargetParam(sel, r + 1);
        if (ti < 0) return;
        const int w = (ti - kNumGlobal) % kPerVoice;
        float nn;
        if (w == kLevel) nn = 1.0f;                                        // OUTPUT: the macro works as an attenuator of the fader, the "current" value is 100 %
        else if (w == kMode) nn = 1.0f - param(ti).toNormalised(get(ti));
        else if (w == kLfoShp) nn = (get(ti) - 1.0f) / 5.0f;
        else nn = param(ti).toNormalised(get(ti));
        nn = std::min(1.0f, std::max(0.0f, nn));
        set(kMacFad(k), nn * 100.0f); qn(kMacFad(k), 3);                   // the same path as moving the fader by hand
    }
    // 2.4: STACK on a voice: Tune moves to the nearest note of the equal-tempered scale (A = 440 Hz), Fine = 0, and that note becomes the ROOT NOTE of the bank
    void stackTune(int b, int v)
    {
        const float hz = get(P(v, kTune)) * std::exp2(get(P(v, kFine)) * (1.0f / 1200.0f));
        int n = (int)std::lround(69.0f + 12.0f * std::log2(std::max(1.0f, hz) / 440.0f));
        float f = 440.0f * std::exp2((float)(n - 69) * (1.0f / 12.0f));
        if (f < 30.0f) { n += 12 * (int)std::ceil(std::log2(30.0f / f) - 1.0e-4f); f = 440.0f * std::exp2((float)(n - 69) * (1.0f / 12.0f)); }
        if (f > 2800.0f) { n -= 12 * (int)std::ceil(std::log2(f / 2800.0f) - 1.0e-4f); f = 440.0f * std::exp2((float)(n - 69) * (1.0f / 12.0f)); }
        set(P(v, kTune), f); qn(P(v, kTune), 3); set(P(v, kFine), 0.0f); qn(P(v, kFine), 3);
        chrLoading_ = true; set(kChrRoot(b, v), (float)std::min(127, std::max(0, n))); chrLoading_ = false;
    }
    float macNormOf(int ti) const       // inverse of macPlain: the 0..1 position of a parameter's current value
    {
        const float v = get(ti);
        if (ti >= kNumGlobal && ti < presetBase())
        {
            const int w = (ti - kNumGlobal) % kPerVoice;
            if (w == kMode) return 1.0f - param(ti).toNormalised(v);
            if (w == kLfoShp) return std::min(1.0f, std::max(0.0f, (v - 1.0f) / 5.0f));
        }
        return param(ti).toNormalised(v);
    }
    // 2.4: after a preset is applied every macro range starts at the voice's own value (macro at 0 = the preset's sound)
    void macRebase()
    {
        for (int d = 0; d < kVoices; ++d)
        {
            for (int m = 0; m < kNMacro; ++m)
            {
                for (int r = 0; r < nMacRows(d); ++r)
                {
                    MacroRow& c = macRow_[d][m][r];
                    if (c.mn == c.mx || macRowHidden(d, r)) continue;
                    const int ti = macroTargetParam(d, r + 1);
                    if (ti < 0 || ti == P(d, kLevel)) continue;
                    float mn = std::round(macNormOf(ti) * 200.0f) * 0.5f;           // % with 0.5 steps
                    if (std::fabs(mn - c.mx) < 1.0f) mn = c.mx >= 1.0f ? c.mx - 1.0f : c.mx + 1.0f;
                    c.mn = mn; c.off = 0.0f;
                }
                macLoading_ = true; set(kMacVal(d, m), 0.0f); macLoading_ = false;
                macDirty_[d * kNMacro + m].store(0); macAge_[d * kNMacro + m] = 0;
            }
        }
        macLoading_ = true; macLoadBuffer(); vbLoad(); macLoading_ = false;
        macOutUpdateAll();
    }
    void macroStep()
    {
        if (macRebaseReq_.load() && !morphing_.load() && !morphReq_.load()) { macRebaseReq_.store(false); macRebase(); }
        for (int i = 0; i < kNMacroDest * kNMacro; ++i)
        {
            if (!macDirty_[i].load()) continue;
            if (++macAge_[i] < 2) continue;
            macDirty_[i].store(0); macAge_[i] = 0;
            const int d = i / kNMacro, m = i % kNMacro;
            if (d >= kVoices) continue;                                   // 2.1.1: no FX macros
            const float x = get(kMacVal(d, m)) * 0.01f;
            for (int r = 0; r < nMacRows(d); ++r)
            {
                const MacroRow& c = macRow_[d][m][r];
                if (c.mn == c.mx || macRowHidden(d, r)) continue;
                const int ti = macroTargetParam(d, r + 1);
                if (ti < 0 || ti == P(d, kLevel)) continue;        // 2.4: OUTPUT is not written into Level: it is a gain on top of the mixer fader (macOutUpdate)
                // OFFSET (bipolar): + holds the minimum until the macro has travelled that far (the minimum arrives later), - reaches the maximum early
                const float o = c.off * 0.01f;
                const float xs = o > 0.0f ? (x - o) / std::max(0.01f, 1.0f - o) : (o < 0.0f ? x / std::max(0.01f, 1.0f + o) : x);
                const float nn = std::min(1.0f, std::max(0.0f, (c.mn + (c.mx - c.mn) * std::min(1.0f, std::max(0.0f, xs))) * 0.01f));
                const float plain = macPlain(ti, nn);
                if (plain != get(ti)) { set(ti, plain); qn(ti, 3); }
            }
            macOutUpdate(d);
        }
    }

    // value text with units (the host does not append the unit label)
    bool formatValue(int index, float v, std::string& out) override
    {
        char b[32];
        b[0] = 0;
        auto hz = [&](float f) { if (f >= 1000.0f) std::snprintf(b, sizeof b, "%.1f kHz", f * 0.001f); else std::snprintf(b, sizeof b, "%.0f Hz", f); };
        auto pct = [&](float x) { std::snprintf(b, sizeof b, "%.0f%%", x); };
        if (index == kCcPrev() || index == kCcNext() || index == kCcProg()) { if (v < 0.5f) std::snprintf(b, sizeof b, "Off"); else std::snprintf(b, sizeof b, "%d", (int)std::lround(v)); out = b; return true; }
        if (index == kMorphTime()) { if (v < 0.02f) std::snprintf(b, sizeof b, "Off"); else if (std::fabs(v - 0.25f) < 0.005f) std::snprintf(b, sizeof b, "1/4 bar"); else if (std::fabs(v - 0.5f) < 0.005f) std::snprintf(b, sizeof b, "1/2 bar"); else if (std::fabs(v - 1.0f) < 0.005f) std::snprintf(b, sizeof b, "1 bar"); else std::snprintf(b, sizeof b, "%.2f bars", v); out = b; return true; }
        if (index >= kSelBase())
        {
            if (index == kSelVoice()) { std::snprintf(b, sizeof b, "VOICE %d", (int)std::lround(v) + 1); out = b; return true; }
            if (index == kChrFadGlide() || (index >= kChrGlide(0, 0) && index < kChrFadGlide())) { if (v < 1.0f) std::snprintf(b, sizeof b, "Off"); else std::snprintf(b, sizeof b, "%.0f ms", v); out = b; return true; }
            if (index == kChrFadScale() || (index >= kChrScale(0, 0) && index < kChrFadScale())) { static const char* sn[10] = {"CHROMATIC", "MAJOR", "MINOR", "BLUES", "PENTATONIC", "LOCRIAN", "MIXOLYDIAN", "LYDIAN", "PHRYGIAN", "DORIAN"}; out = sn[std::min(9, std::max(0, (int)std::lround(v)))]; return true; }
            if (index == kChrBank()) { std::snprintf(b, sizeof b, "BANK %c", 'B' + (int)std::lround(v)); out = b; return true; }
            if (index == kChrSelV()) { std::snprintf(b, sizeof b, "VOICE %d", (int)std::lround(v) + 1); out = b; return true; }
            if (index == kChrFadRoot()) { static const char* nc[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"}; const int n = (int)std::lround(v); std::snprintf(b, sizeof b, "%s%d  (%d)", nc[((n % 12) + 12) % 12], n / 12 - 2, n); out = b; return true; }
            if (index == kChrFadVel() || (index >= kChrVelBase() && index < kChrBank())) { std::snprintf(b, sizeof b, "%d%%", (int)std::lround(v)); out = b; return true; }
            if (index >= kMacFad(0) && index < kMacFad(0) + 3) return formatValue(kMacRow(std::min(kMacRows - 1, std::max(0, getInt(kMacParSel()))), index - kMacFad(0)), v, out);
            if (index >= kChrBase() && index < kChrVelBase() && ((index - kChrBase()) & 1) == 0) return false;
            if (index >= kChrBase() && index < kChrVelBase())
            {
                static const char* nc[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
                const int n = (int)std::lround(v); std::snprintf(b, sizeof b, "%s%d", nc[((n % 12) + 12) % 12], n / 12 - 2); out = b; return true;
            }
            if (index >= kPadNote(0))
            {
                static const char* nn[12] = {"C", "C#", "D", "D#", "E", "F", "F#", "G", "G#", "A", "A#", "B"};
                const int n = (int)std::lround(v); std::snprintf(b, sizeof b, "%d  %s%d", n, nn[((n % 12) + 12) % 12], n / 12 - 2); out = b; return true;
            }
            if (index >= kVb(0) && index < kVb(0) + kNVb)
            {
                const int w = index - kVb(0);
                return formatValue(w < kPerVoice ? P(selVoiceNow(), w) : kChoke(selVoiceNow()), v, out);
            }
            return false;
        }
        if (index >= kMacBase())
        {
            const int sel = macSelDest();
            if (index == kMacSel()) { if (sel < kVoices) std::snprintf(b, sizeof b, "VOICE %d", sel + 1); else std::snprintf(b, sizeof b, "FX"); out = b; return true; }
            if (index == kMacSelM()) { std::snprintf(b, sizeof b, "MACRO %d", (int)std::lround(v) + 1); out = b; return true; }
            if (index >= kMacRow(0, 0) && index < kMacInfo(0))
            {
                const int k = index - kMacRow(0, 0), r = k / 3;
                if (k % 3 == 2) { if (std::fabs(v) < 0.5f) std::snprintf(b, sizeof b, "0"); else std::snprintf(b, sizeof b, "%+.0f%%", v); out = b; return true; }
                const int ti = r < nMacRows(sel) ? macroTargetParam(sel, r + 1) : -1;      // the limit is shown in the units of the parameter ("80 Hz", "On", "HP12")
                if (ti < 0) { out = ""; return true; }
                const float plain = macPlain(ti, std::min(1.0f, std::max(0.0f, v * 0.01f)));
                std::string t; if (!formatValue(ti, plain, t)) t = param(ti).display(plain);
                out = t; return true;
            }
            if (index >= kMacInfo(0) && index < kMacVal(0, 0)) { out = macRowName(sel, index - kMacInfo(0)); return true; }
            std::snprintf(b, sizeof b, "%.0f%%", v); out = b; return true;
        }
        if (index >= presetBase()) return false;
        const int w = index < kNumGlobal ? index : 1000 + (index - kNumGlobal) % kPerVoice;
        switch (w)
        {
            case kMaster:   std::snprintf(b, sizeof b, "%.1f dB", v); break;
            case kBaseNote: std::snprintf(b, sizeof b, "%d", (int)std::lround(v)); break;
            case kEchoTime:
                if (getBool(kEchoSync)) std::snprintf(b, sizeof b, "%s", kDivNames[echoDivIndex(v)]);
                else std::snprintf(b, sizeof b, "%.0f ms", echoMs(v));
                break;
            case kGlRetrig: case kGlShuf: case kGlCrush: case kGlComp: pct(v); break;
            case kEchoFb: case kEchoRet: case kFiltRes: case kFiltSat: case kRevSize: case kRevBal: pct(v); break;
            case kFiltCut: hz(v); break;
            case kEchoDamp:
                if (std::fabs(v) < 0.5f) std::snprintf(b, sizeof b, "Off");
                else std::snprintf(b, sizeof b, "%s %.0f%%", v < 0.0f ? "LP" : "HP", std::fabs(v));
                break;
            case kRevTime:  std::snprintf(b, sizeof b, "%.1f s", v); break;
            case kRevDamp:
                if (std::fabs(v) < 0.5f) std::snprintf(b, sizeof b, "Off");
                else std::snprintf(b, sizeof b, "%s %.0f%%", v < 0.0f ? "LP" : "HP", std::fabs(v));
                break;
            case 1000 + kTune: case 1000 + kWidth: hz(v); break;
            case 1000 + kFine:   std::snprintf(b, sizeof b, "%+.0f ct", v); break;
            case 1000 + kDecay: case 1000 + kSwpSpd: std::snprintf(b, sizeof b, "%.0f ms", v); break;
            case 1000 + kSwpRng:
                if (std::fabs(v) < 0.5f) std::snprintf(b, sizeof b, "Off");
                else std::snprintf(b, sizeof b, "%s %.0f%%", v > 0.0f ? "Up" : "Dn", std::fabs(v));
                break;
            case 1000 + kLfoSpd:
            {
                const int vv = (index - kNumGlobal) / kPerVoice;
                if (getBool(P(vv, kLfoSync))) std::snprintf(b, sizeof b, "%s", kLfoDivNames[lfoDivIndex(param(index).toNormalised(v))]);
                else std::snprintf(b, sizeof b, "%.1f Hz", v);
                break;
            }
            case 1000 + kLfoDep: case 1000 + kSend: case 1000 + kRevSend: pct(v); break;
            case 1000 + kLevel:      // 2.4: OUTPUT in dB (square-law fader: gain = (v/100)^2)
                if (v < 0.5f) std::snprintf(b, sizeof b, "-inf dB");
                else { const float db = 40.0f * std::log10(v * 0.01f); std::snprintf(b, sizeof b, std::fabs(db) < 0.05f ? "0 dB" : "%.1f dB", db); }
                break;
            case 1000 + kFade: { const int vv = (index - kNumGlobal) / kPerVoice; std::snprintf(b, sizeof b, "%.0f ms", getInt(P(vv, kMode)) == 6 ? v * (50.0f / 500.0f) : v); break; }      // mode F: the whole fade-in is at most 50 ms
            case 1000 + kPan:
                if (v < -0.5f) std::snprintf(b, sizeof b, "L%.0f", -v);
                else if (v > 0.5f) std::snprintf(b, sizeof b, "R%.0f", v);
                else std::snprintf(b, sizeof b, "C");
                break;
            default: return false;
        }
        out = b;
        return true;
    }

private:
    // ----- one voice ---------------------------------------------------------
    struct Voice
    {
        bool active = false;
        bool sus = false, held = false; int note = -1;                  // 2.3: sustain mode of a chromatic note: the envelope holds while the pad is down, DECAY is then the release
        uint32_t born = 0; int chroma = 0; float pitchMul = 1.0f, glideTo = 1.0f, glideTau = 0.0f;       // 2.1.2: age (for stealing), chromatic bank (0 = none) and its pitch ratio
        int mode = 0;
        uint32_t rng = 1;
        float ph1 = 0, ph2 = 0, lfoPh = 0;
        float amp = 0, ampCoef = 0, atk = 0, atkInc = 0;
        float pitchEnv = 0, pitchCoef = 0, sweepOct = 0;
        float baseHz = 120, lfoHz = 5, lfoDepth = 0, shSemi = 0, shPh = 0;
        bool  snhOn = false;
        int   lfoShape = 0;
        float lfoRnd = 0, lastOut = 0, dcOff = 0, dcCoef = 0.99f, peak = 0;
        float filtG = 1, f1 = 0, f2 = 0;
        float velGain = 1;
        // mixer gains: targets are set per block, the smoothed values (12 ms) are used per sample -> no zipper noise
        float tLvl = 0.8f, tGl = 0.707f, tGr = 0.707f, tSend = 0, tRev = 0, tMute = 1.0f;
        float sLvl = 0.8f, sGl = 0.707f, sGr = 0.707f, sSend = 0, sRev = 0, sMute = 1.0f, smC = 0.002f;
        float shGain = 1.0f, shInc = 0.0f;      // S/H modulation fade-in
        float shDelayS = 0.0f;                  // samples left before the S/H modulation starts
        float octLast = 1.0e9f, baseLast = -1.0f, fCache = 100.0f;   // cached oscillator frequency (see process)
        float fadeG = 1.0f, fadeInc = 0.0f;     // F: volume fade-in
        // V2 oscillators
        float mph[6] = {0, 0, 0, 0, 0, 0};      // K: six metal oscillators
        float pmY = 0, incS = 0, hpLp = 0, hpLp2 = 0, hpG = 0.5f;
        float ksDc = 0;                                  // L: DC blocker inside the loop (a sweep leaves a DC piece that otherwise rings for the whole decay)
        float ksA = 0.9f, ksK = -0.001f, ksLp = 0;   // L: loop low-pass coefficient, loop gain exponent per sample of delay
        int   ksW = 0;
        float ks[4096] = {};
        float nzS = 0, wT = 0.5f;               // E: low-passed noise state; G: modulator shape from Width (0 sine .. 0.5 triangle .. 1 pulse)
        bool  choking = false; float chokeG = 1.0f, chokeCoef = 1.0f;   // choke group: fast fade-out when another voice of the group starts

        float noise()
        {
            rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
            return (float)(rng >> 8) * (1.0f / 8388608.0f) - 1.0f;
        }

        float process(float invSr)
        {
            // LFO (modulates pitch)
            float lfo = 0.0f;
            switch (lfoDepth != 0.0f ? lfoShape : 0)      // 2.3.2 (CPU): with depth 0 the LFO value is never used, so its sine / triangle is not computed (the phase and the noise value still run)   // 0 off, 1 triangle, 2 square, 3 sine, 4 saw up, 5 saw down
            {
                case 1: lfo = 4.0f * std::fabs(lfoPh - 0.5f) - 1.0f; break;
                case 2: lfo = lfoPh < 0.5f ? 1.0f : -1.0f; break;
                case 3: lfo = std::sin(kTwoPi * lfoPh); break;
                case 4: lfo = 2.0f * lfoPh - 1.0f; break;
                case 5: lfo = 1.0f - 2.0f * lfoPh; break;
                case 6: lfo = lfoRnd; break;            // noise: new random value every LFO cycle
                default: break;
            }
            lfoPh += lfoHz * invSr; if (lfoPh >= 1.0f) { lfoPh -= 1.0f; lfoRnd = noise(); }
            // Sample & hold: samples continuously at the LFO speed, even with the LFO wave Off
            shPh += lfoHz * invSr;
            if (shPh >= 1.0f) { shPh -= 1.0f; shSemi = noise() * 7.0f; }

            // S/H modulation: silent during the delay, then it fades in
            if (shDelayS > 0.0f) shDelayS -= 1.0f;
            else if (shGain < 1.0f) { shGain += shInc; if (shGain > 1.0f) shGain = 1.0f; }
            const float sweepTerm = sweepOct * pitchEnv;
            const float octBase = ((snhOn ? shSemi * shGain : 0.0f) + lfo * lfoDepth * 12.0f) * (1.0f / 12.0f);
            const float octTot = octBase + (mode == 8 ? 0.0f : sweepTerm);              // I: the sweep only moves the slave oscillator
            if (std::fabs(octTot - octLast) > 2.0e-5f || baseHz != baseLast)            // exp2 only while the pitch really moves (not once the sweep has settled)
            { octLast = octTot; baseLast = baseHz; fCache = std::min(std::max(baseHz * fastExp2(octTot), 5.0f), 0.45f / invSr); }
            const float f = fCache;
            const float inc = f * invSr;

            float env = amp * (atk < 1.0f ? atk : 1.0f);
            if (mode == 5) env *= 1.0f - lfoDepth * 0.5f * (1.0f + lfo);                           // F: the LFO modulates the amplitude
            if (mode == 5)
            {   // F: Fade In (0..1500 ms) is a volume fade-in of the voice; the S/H switch steps the level randomly
                if (fadeG < 1.0f) { fadeG += fadeInc; if (fadeG > 1.0f) fadeG = 1.0f; env *= fadeG; }
                if (snhOn) env *= 1.0f - 0.85f * (0.5f + 0.5f * shSemi * (1.0f / 7.0f));
            }
            float y = 0.0f;
            switch (mode)
            {
                case 0: // A: single oscillator
                    y = sin01(ph1) * 1.4f; y = softClip(y);
                    break;
                case 1: // B: FM
                {
                    const float m = sin01(ph2);
                    y = sin01(wrap01(ph1 + (0.4f + 2.5f * amp) * m * 0.5f));
                    ph2 = wrap01(ph2 + inc * 1.414f);
                    break;
                }
                case 2: // C: two oscillators mixed
                    y = 0.6f * sin01(ph1) + 0.5f * sin01(ph2);
                    ph2 = wrap01(ph2 + inc * 1.498f);
                    break;
                case 3: // D: two oscillators, second one follows the envelope
                    y = 0.6f * sin01(ph1) + 0.5f * amp * sin01(ph2);
                    ph2 = wrap01(ph2 + inc * 2.0f);
                    break;
                case 4: // E: FM whose modulator is a PULSE wave; Width sets its duty cycle (5% .. 50%) instead of the low-pass
                {
                    const float duty = 0.05f + 0.45f * wT;
                    const float raw = (ph2 < duty ? 1.0f : -1.0f) - (2.0f * duty - 1.0f);        // no DC offset
                    nzS += 0.5f * (raw - nzS);                                                    // slightly rounded edges (less aliasing)
                    y = 0.85f * sin01(wrap01(ph1 + (0.08f + 0.9f * amp) * 0.5f * nzS));
                    ph2 = wrap01(ph2 + inc * 1.414f);
                    break;
                }
                case 6: // G: phase modulation with feedback on the modulator (DX style), the modulator runs one octave below the carrier;
                {       // Width (instead of the low-pass) chooses the modulator wave: sine -> triangle -> pulse. Index and feedback follow the decay, velocity opens it up
                    const float idx = (0.12f + 0.75f * amp) * (0.4f + 0.6f * velGain);
                    const float fbk = (0.06f + 0.28f * amp) * (0.5f + 0.5f * velGain);
                    const float pp = wrap01(ph2 + fbk * pmY);
                    const float sn = sin01(pp), tr = 4.0f * std::fabs(pp - 0.5f) - 1.0f, pl = softClip(sn * 5.0f);
                    const float m = wT < 0.5f ? sn + (tr - sn) * (wT * 2.0f) : tr + (pl - tr) * ((wT - 0.5f) * 2.0f);
                    pmY = m;
                    y = softClip(1.15f * sin01(wrap01(ph1 + idx * m)));
                    ph2 = wrap01(ph2 + inc * 0.5f);
                    break;
                }
                case 7: // H: ring modulation fading into AM; the modulator wave morphs sine -> triangle -> square-ish with velocity
                {
                    const float c = sin01(ph1);
                    const float s = sin01(ph2);
                    const float t = 4.0f * std::fabs(ph2 - 0.5f) - 1.0f;
                    const float q = softClip(s * 5.0f);
                    const float vv = velGain * 2.0f;
                    const float mod = vv < 1.0f ? s + (t - s) * vv : t + (q - t) * (vv - 1.0f);
                    const float rm = 0.35f + 0.65f * amp;
                    y = 1.1f * (c * mod * rm + c * (0.5f + 0.5f * mod) * (1.0f - rm));
                    ph2 = wrap01(ph2 + inc * 2.7566f);
                    break;
                }
                case 8: // I: hard sync. Master = sine (keeps the body), slave = saw reset by the master; Sweep moves only the slave
                {
                    incS = std::min(0.45f, inc * 2.5f * fastExp2(sweepTerm));
                    y = 0.66f * sin01(ph1) + (0.30f + 0.25f * velGain) * amp * amp * (2.0f * ph2 - 1.0f);
                    break;
                }
                case 9: // J: wavefolder; fold depth follows the decay envelope, velocity morphs sine -> triangle
                {
                    const float tmix = std::min(1.0f, std::max(0.0f, (velGain - 0.5f) * 2.0f));
                    const float sn = sin01(ph1), tr = 4.0f * std::fabs(ph1 - 0.5f) - 1.0f;
                    const float g = 0.8f + (1.0f + 6.5f * amp) * (0.35f + 0.65f * velGain);
                    const float xx = (sn + (tr - sn) * tmix) * g;
                    const float z = 0.25f * xx + 0.25f;
                    y = 0.9f * (4.0f * std::fabs(z - std::floor(z + 0.5f)) - 1.0f);
                    break;
                }
                case 10: // K: six detuned square oscillators in 808 ratios, high-passed, plus a little noise
                {
                    static const float kR[6] = {1.0f, 1.4834f, 1.7999f, 2.5461f, 2.6310f, 3.8975f};
                    float sum = 0.0f;
                    for (int k = 0; k < 6; ++k)
                    {
                        sum += mph[k] < 0.5f ? 1.0f : -1.0f;
                        mph[k] += std::min(0.45f, inc * kR[k]); if (mph[k] >= 1.0f) mph[k] -= 1.0f;
                    }
                    hpLp += hpG * (sum - hpLp); hpLp2 += hpG * ((sum - hpLp) - hpLp2);
                    y = 0.7f * (sum - hpLp - hpLp2) + 0.08f * amp * noise();
                    break;
                }
                case 11: // L: Karplus-Strong string/tube: noise burst written at trigger, short delay line with loop low-pass
                {
                    float D = 1.0f / inc - (1.0f - ksA) / ksA;
                    D = std::min(4000.0f, std::max(2.0f, D));
                    float rp = (float)ksW - D; if (rp < 0.0f) rp += 4096.0f;
                    int i0 = (int)rp; const float fr = rp - (float)i0;
                    const int i1 = (i0 + 1) & 4095; i0 &= 4095;
                    const float r = ks[i0] * (1.0f - fr) + ks[i1] * fr;
                    ksLp += ksA * (r - ksLp);
                    float o = ksLp * std::exp(ksK * D);
                    ksDc += 0.0015f * (o - ksDc); o -= ksDc;
                    ks[ksW] = o; ksW = (ksW + 1) & 4095;
                    y = 1.5f * o;
                    env = std::min(1.0f, amp * 6.0f) * (atk < 1.0f ? atk : 1.0f);     // the string decays by itself
                    break;
                }
                default: // F: white noise; Width = low-pass (the Sweep moves it), the LFO and the S/H modulate the amplitude (see above)
                    y = noise() * 0.8f;
                    break;
            }
            {
                const float p1n = ph1 + inc;
                if (mode == 8)
                {
                    ph2 += incS; if (ph2 >= 1.0f) ph2 -= 1.0f;
                    if (p1n >= 1.0f) ph2 = (p1n - 1.0f) / inc * incS;      // sync: the slave restarts with the master
                }
                ph1 = p1n >= 1.0f ? p1n - 1.0f : p1n;
            }

            // two cascaded one-pole low-pass filters ("Width")
            float fg = filtG;
            if (mode == 5) fg = std::min(0.95f, filtG * fastExp2(std::min(5.0f, std::max(-5.0f, sweepTerm))));      // F: the Sweep moves the Width low-pass
            else if (mode == 6 || mode == 4) fg = 1.0f;                                                               // G, E: Width chooses the modulator wave instead
            f1 += fg * (y - f1);
            f2 += fg * (f1 - f2);

            pitchEnv *= pitchCoef;
            if (!(sus && held)) amp *= ampCoef;
            if (atk < 1.0f) atk += atkInc;
            if (amp < 0.0001f) active = false;
            sLvl += (tLvl - sLvl) * smC; sGl += (tGl - sGl) * smC; sGr += (tGr - sGr) * smC;
            sSend += (tSend - sSend) * smC; sRev += (tRev - sRev) * smC; sMute += (tMute - sMute) * smC;
            if (tMute == 0.0f && sMute < 0.0005f) active = false;
            if (choking) { chokeG *= chokeCoef; if (chokeG < 0.0005f) active = false; }
            float out = f2 * env * velGain * sLvl * sMute * chokeG;
            out += dcOff; dcOff *= dcCoef;             // de-click: decaying offset left over from a retriggered voice
            lastOut = out;
            return out;
        }
    };

    // ----- helpers ---------------------------------------------------------------
    float rnd()
    {
        rng_ ^= rng_ << 13; rng_ ^= rng_ >> 17; rng_ ^= rng_ << 5;
        return (float)(rng_ >> 8) * (1.0f / 16777216.0f);
    }

    static void fillPatch(std::vector<float>& vals, int v, const VoicePatch& p)
    {
        vals[(size_t)P(v, kMode)] = (float)(11 - p.mode);   vals[(size_t)P(v, kTune)] = std::min(std::max(p.tune, 30.0f), 2800.0f);
        vals[(size_t)P(v, kDecay)] = std::min(std::max(p.decay, 100.0f), 3000.0f);
        vals[(size_t)P(v, kWidth)] = p.width;        vals[(size_t)P(v, kSwpSpd)] = std::min(std::max(p.swpSpd, 50.0f), 2700.0f);
        vals[(size_t)P(v, kSwpRng)] = p.dir == 2 ? p.swpRng : (p.dir == 1 ? -p.swpRng : 0.0f);   // bipolar: + pitch falls (patch 'Down'), - pitch rises (patch 'Up'), 0 Off
        vals[(size_t)P(v, kLfoSpd)] = p.lfoSpd;      vals[(size_t)P(v, kLfoDep)] = p.lfoShp == 0 ? 0.0f : std::min(100.0f, 10.0f * std::sqrt(p.lfoDep));   // LfoDep is a square law: same depth as the old linear value
        vals[(size_t)P(v, kLfoShp)] = (float)(p.lfoShp == 0 ? 3 : (p.lfoShp == 1 ? 2 : 1));   // patch: 0 Off, 1 Square, 2 Tri -> 0 Off, 2 Square, 1 Tri
        vals[(size_t)P(v, kSnH)] = p.sh ? 1.0f : 0.0f;
        vals[(size_t)P(v, kFade)] = p.sh ? 300.0f : 0.0f;       // S/H delay (ms)
    }

    void randomizeVoice(int v)   // musical ranges; Level, Pan, Mute, Solo, Send and Fine are left alone
    {
        const bool useLfo = rnd() >= 0.6f; const int shape = useLfo ? 1 + std::min(5, (int)(rnd() * 6.0f)) : 3;   // 1..6 tri/square/sine/saw up/saw down/noise; no LFO = Sine at depth 0
        set(P(v, kMode), (float)std::min(11, (int)(rnd() * 12.0f)));
        set(P(v, kTune), 40.0f * std::pow(30.0f, rnd()));   // 40 Hz - 1.2 kHz
        set(P(v, kDecay), 100.0f * std::pow(30.0f, rnd()));
        set(P(v, kWidth), 800.0f * std::pow(15.0f, rnd()));
        set(P(v, kSwpSpd), 50.0f * std::pow(54.0f, rnd()));
        { const int d = std::min(2, (int)(rnd() * 3.0f)); set(P(v, kSwpRng), d == 0 ? 0.0f : (d == 1 ? 1.0f : -1.0f) * 90.0f * rnd()); }
        set(P(v, kLfoShp), (float)shape);
        set(P(v, kLfoSpd), 0.6f * std::pow(150.0f, rnd()));
        set(P(v, kLfoDep), useLfo ? 40.0f * rnd() : 0.0f);
        set(P(v, kSnH), rnd() < 0.15f ? 1.0f : 0.0f);
    }

    // Per-block values that follow the knobs while a voice sounds.
    void refresh(int sl)
    {
        const int v = sl % kVoices;
        Voice& x = voices_[sl];
        x.tMute = audible(v) ? 1.0f : 0.0f;
        if (x.glideTau > 0.0f)      // 2.4: glide (legato notes of a SUSTAIN voice): the pitch ratio moves exponentially towards the new note
        {
            const float c = 1.0f - std::exp(-(float)refN_ / (x.glideTau * sr_));
            x.pitchMul *= std::pow(x.glideTo / x.pitchMul, c);
            if (std::fabs(x.glideTo / x.pitchMul - 1.0f) < 2.0e-4f) { x.pitchMul = x.glideTo; x.glideTau = 0.0f; }
        }
        x.baseHz = get(P(v, kTune)) * std::exp2(get(P(v, kFine)) * (1.0f / 1200.0f)) * x.pitchMul;
        const float fc = get(P(v, kWidth));
        x.filtG = 1.0f - std::exp(-kTwoPi * fc / sr_);
        x.lfoHz = getBool(P(v, kLfoSync)) ? bpm_ * (1.0f / 60.0f) / kLfoDivBeats[lfoDivIndex(getNormalised(P(v, kLfoSpd)))] : get(P(v, kLfoSpd));
        {   // Karplus-Strong loop: brightness from Width, string decay from Decay
            const float t = std::min(1.0f, std::max(0.0f, std::log2(fc / 100.0f) * (1.0f / 6.9069f)));
            x.wT = t;
            x.ksA = 0.2f + 0.8f * t;
            x.ksK = -6.9078f / (1.5f * 0.001f * get(P(v, kDecay)) * sr_);
        }
        { const float ld = get(P(v, kLfoDep)) * 0.01f; x.lfoDepth = ld * ld; }      // 2.4: exponential (square) curve: finer control at low depths
        x.lfoShape = getInt(P(v, kLfoShp)); if (x.lfoShape == 0) x.lfoShape = 1;   // 1 Tri, 2 Square, 3 Sine, 4 SawUp, 5 SawDn, 6 Noise (0 = old "Off": Tri, same as the first knob position)
        x.snhOn = getBool(P(v, kSnH));
        { const float lv = get(P(v, kLevel)) * 0.01f; x.tLvl = lvlGainOf(lv) * macOut_[v]; }              // 2.4: square-law fader
        const float pan = get(P(v, kPan)) * 0.01f;
        const float a = (pan + 1.0f) * kPi * 0.25f;
        x.tGl = std::cos(a); x.tGr = std::sin(a);
        { const float sv = get(P(v, kSend)) * 0.01f; x.tSend = sv * sv; }
        { const float rv = get(P(v, kRevSend)) * 0.01f; x.tRev = rv * rv; }
    }

    float decayCoef(float ms) const { return std::exp(-6.9078f / (0.001f * ms * sr_)); }

    // Mute and Solo accumulate: muted voices are silent; if any voice has Solo on,
    // only the voices with Solo on are heard (several can be soloed at once).
    bool audible(int v) const
    {
        return !getBool(P(v, kMute)) && (!anySolo_ || getBool(P(v, kSolo)));
    }

    int allocSlot(int v)            // a free slot of the voice, otherwise the oldest one (it is restarted without a click, like a retrigger)
    {
        int best = v; uint32_t old = 0xFFFFFFFFu;
        for (int k = 0; k < kSlotsPer; ++k)
        {
            const int sl = v + kVoices * k;
            if (!voices_[sl].active) return sl;
            if (voices_[sl].born < old) { old = voices_[sl].born; best = sl; }
        }
        return best;
    }
    void trigger(int v, int vel, float pitchMul = 1.0f, int chroma = 0, int note = -1, bool sus = false)
    {
        if (!audible(v)) return;
        if (chroma > 0)             // chromatic banks are monophonic per voice: the previous chromatic note of this voice is cut (5 ms)
            for (int k = 0; k < kSlotsPer; ++k)
            { Voice& o = voices_[v + kVoices * k]; if (o.active && o.chroma > 0 && !o.choking) { o.choking = true; o.chokeCoef = std::exp(-6.9078f / (0.005f * sr_)); } }
        const int sl = allocSlot(v);
        Voice& x = voices_[sl];
        x.pitchMul = pitchMul; x.glideTo = pitchMul; x.glideTau = 0.0f; x.chroma = chroma; x.born = ++bornCtr_; x.note = note; x.sus = sus; x.held = sus;
        {   // choke groups: a new note silences the other voices of its group (5 ms fade, no click)
            const int grp = getInt(kChoke(v));
            if (grp > 0)
                for (int s2 = 0; s2 < kSlots; ++s2)
                {
                    const int u = s2 % kVoices;
                    if (u != v && voices_[s2].active && !voices_[s2].choking && getInt(kChoke(u)) == grp)
                    { voices_[s2].choking = true; voices_[s2].chokeCoef = std::exp(-6.9078f / (0.005f * sr_)); }
                }
        }
        {   // global limit: at most kMaxActive voices sound at once (CPU safety): the oldest one fades out in 5 ms
            int na = 0, oldest = -1; uint32_t ob = 0xFFFFFFFFu;
            for (int s2 = 0; s2 < kSlots; ++s2)
                if (voices_[s2].active && !voices_[s2].choking && s2 != sl) { ++na; if (voices_[s2].born < ob) { ob = voices_[s2].born; oldest = s2; } }
            if (na >= kMaxActive && oldest >= 0) { voices_[oldest].choking = true; voices_[oldest].chokeCoef = std::exp(-6.9078f / (0.005f * sr_)); }
        }
        x.choking = false; x.chokeG = 1.0f;
        refresh(sl);
        x.mode = 11 - getInt(P(v, kMode));         // parameter index 0..11 = L..A
        const float velF = std::pow((float)vel / 127.0f, 0.7f);       // 2.4: soft velocity curve
        const float rng = get(P(v, kSwpRng));             // bipolar: + (UP, slider top) pitch starts high and falls, - starts low and rises, ~0 Off
        const float sgn = rng > 0.5f ? 1.0f : (rng < -0.5f ? -1.0f : 0.0f);
        (void)sgn;
        x.sweepOct = (x.mode == 3) ? rng * 0.04f * (0.15f + 0.85f * velF)      // D: progressive like the others, but its depth follows the trigger strength
                   : (x.mode == 11) ? rng * 0.02f                              // L: a string only glides cleanly over about +-2 octaves
                                    : rng * 0.04f;
        x.pitchEnv = 1.0f;
        x.pitchCoef = decayCoef(get(P(v, kSwpSpd)));
        x.amp = 1.0f;
        x.ampCoef = decayCoef(get(P(v, kDecay)));
        x.atk = 0.0f; x.atkInc = 1.0f / (0.0005f * sr_);
        x.velGain = velF;                                  // full velocity sensitivity
        // retrigger without clicks: carry the old output over as a short decaying offset,
        // and start every oscillator at phase 0 (zero crossing)
        if (!x.active) { x.sLvl = x.tLvl; x.sGl = x.tGl; x.sGr = x.tGr; x.sSend = x.tSend; x.sRev = x.tRev; x.sMute = 1.0f; }
        x.dcOff = x.active ? x.lastOut : 0.0f;
        x.dcCoef = std::exp(-6.9078f / (0.002f * sr_));
        x.lfoRnd = x.noise();
        x.ph1 = 0.0f; x.ph2 = 0.0f; x.lfoPh = 0.0f;
        {   // S/H: modulation starts after Delay ms (0..1500) and then fades in over min(450, 30% of the delay) ms
            const float dly = std::min(500.0f, std::max(0.0f, get(P(v, kFade))));
            const float fadeMs = std::min(150.0f, dly * 0.3f);
            x.shDelayS = dly * 0.001f * sr_;
            x.shGain = 0.0f; x.shInc = 1.0f / std::max(1.0f, fadeMs * 0.001f * sr_);
            const float fms = dly * (50.0f / 500.0f);       // 2.4: mode F: the volume fade-in (delay included) is at most 50 ms
            x.fadeG = fms < 1.0f ? 1.0f : 0.0f; x.fadeInc = 1.0f / std::max(1.0f, fms * 0.001f * sr_);
        }
        x.nzS = 0.0f;
        x.pmY = 0.0f; x.incS = 0.0f; x.hpLp = x.hpLp2 = 0.0f;
        for (int k = 0; k < 6; ++k) x.mph[k] = 0.17f * (float)k;
        x.hpG = 1.0f - std::exp(-kTwoPi * std::min(9500.0f, 2600.0f + 2.5f * x.baseHz) / sr_);
        if (x.mode == 11)       // Karplus-Strong exciter: a noise burst one period long (the lowest pitch of a sweep), brighter with velocity
        {
            std::fill(x.ks, x.ks + 4096, 0.0f);
            const float f0 = std::max(5.0f, x.baseHz * std::exp2(std::min(0.0f, x.sweepOct)));
            const int len = std::min(4000, std::max(8, (int)(sr_ / f0)));
            const float bright = 0.25f + 0.75f * velF;
            float lp = 0.0f;
            uint32_t seed = 0x1234567u;          // fixed excitation: every hit of a voice is the same, so the Sweep changes the sound progressively instead of re-rolling a random pluck
            for (int k = 0; k < len; ++k) { seed = seed * 1664525u + 1013904223u; const float nz = (float)(int32_t)seed * (1.0f / 2147483648.0f); lp += bright * (nz - lp); x.ks[k] = lp; }
            {   // 2.4: the burst is a random noise piece, so its energy (and the level of the note) varied from hit to hit and with the sweep.
                // Remove its DC and normalise the part that the string really uses at the start (one period of the starting pitch)
                float mean = 0.0f; for (int k = 0; k < len; ++k) mean += x.ks[k];
                mean /= (float)len;
                for (int k = 0; k < len; ++k) x.ks[k] -= mean;
                const int use = std::min(len, std::max(8, (int)(sr_ / (x.baseHz * std::exp2(std::max(0.0f, x.sweepOct))))));
                float e = 0.0f; for (int k = len - use; k < len; ++k) e += x.ks[k] * x.ks[k];
                const float have = std::sqrt(e / (float)use) + 1.0e-9f;
                const float want = 0.577f * std::sqrt(bright / (2.0f - bright));
                const float g = 1.8f * want / have;
                for (int k = 0; k < len; ++k) x.ks[k] *= g;
            }
            x.ksW = len & 4095; x.ksLp = 0.0f; x.ksDc = 0.0f;
        }
        x.f1 = x.f2 = 0.0f;
        // S&H clock (shPh/shSemi) free-runs: it is not reset on trigger
        x.active = true;
    }

    void handleMidi(const mpc::MidiEvent& ev)
    {
        if (ev.isNoteOn())
        {
            const int nt = ev.note(), v = nt - baseNote_;
            if (v >= kVoices) { chromaticNote(nt, v, ev.velocity()); }
            else if (v >= 0) { trigger(v, ev.velocity()); autoSelectVoice(v); }
        }
        else if (ev.isNoteOff())
        {
            const int nt = ev.note();
            for (auto& x : voices_) if (x.sus && x.held && x.note == nt) x.held = false;
        }
        else if (ev.isAllNotesOff())
        {
            for (auto& x : voices_) x.active = false;
        }
        else if (ev.isProgramChange()) recallProgram((int)(ev.data[1] & 0x7F));
        else if (ev.isController())      // 2.4: fixed CCs for controllers whose Program Change the MPC keeps for itself (sequence / track change)
        {
            const int cc = ev.data[1] & 0x7F, val = ev.data[2] & 0x7F;
            const int cp = getInt(kCcPrev()), cn = getInt(kCcNext()), cg = getInt(kCcProg());
            if (cp > 0 && cc == cp && val >= 64) stepReq_.store(-1);                 // previous preset (factory + user)
            else if (cn > 0 && cc == cn && val >= 64) stepReq_.store(1);             // next preset
            else if (cg > 0 && cc == cg && val < kNFactory + kNUserTot) progInReq_.store(val);   // preset number 0..115
        }
    }
    void autoSelectVoice(int v)     // 2.4: AUTOSELECT makes SELECTOR / VOICE / MIX, MACROS and CHROMATIC LAYERING all follow the last voice played (any bank)
    {
        if (!getBool(kAutoSel()) || v < 0 || v >= kVoices) return;
        if (v != selVoiceNow()) set(kSelVoice(), (float)v);
        if (v != macSelDest()) { set(kMacSel(), (float)v); qn(kMacSel(), 3); }
        if (v != chrVoiceNow()) { set(kChrSelV(), (float)v); qn(kChrSelV(), 3); }
    }
    // 2.5: SCALE of a chromatic layer. Mode 0 = chromatic (every pad is one semitone). In the other modes the pads walk through the degrees of the scale
    // (root, 2nd, 3rd ... then the octave above), so every pad plays a note of the mode. d = pads away from the root note (can be negative).
    static int scaleSemis(int mode, int d)
    {
        static const int iv[10][12] = {
            {0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11},   // 0 chromatic
            {0, 2, 4, 5, 7, 9, 11},                   // 1 major (= ionian)
            {0, 2, 3, 5, 7, 8, 10},                   // 2 minor (= aeolian)
            {0, 3, 5, 6, 7, 10},                      // 3 blues
            {0, 2, 4, 7, 9},                          // 4 pentatonic (major)
            {0, 1, 3, 5, 6, 8, 10},                   // 5 locrian
            {0, 2, 4, 5, 7, 9, 10},                   // 6 mixolydian
            {0, 2, 4, 6, 7, 9, 11},                   // 7 lydian
            {0, 1, 3, 5, 7, 8, 10},                   // 8 phrygian
            {0, 2, 3, 5, 7, 9, 10}};                  // 9 dorian
        static const int cnt[10] = {12, 7, 7, 6, 5, 7, 7, 7, 7, 7};
        if (mode <= 0 || mode > 9) return d;
        const int n = cnt[mode];
        const int oct = d >= 0 ? d / n : -((-d + n - 1) / n);
        return oct * 12 + iv[mode][d - oct * n];
    }
    void chromaticNote(int nt, int rel, int vel)       // banks B..H: every voice that is switched on in that bank plays the note chromatically; none on = silence
    {
        const int b = rel / kVoices - 1;
        if (b < 0 || b >= kNBanksChr) return;
        chrPadArm_[b] |= 1u << (rel % kVoices);                 // that pad of the bank icon lights up (a note arrived, even if no voice is on)
        int lastV = -1;
        for (int v = 0; v < kVoices; ++v)
            if (getBool(kChrOn(b, v)))
            {
                const int pc = getInt(kChrVel(b, v));
                if (pc <= 0) continue;
                const int vv = std::min(127, std::max(1, (vel * pc + 50) / 100));
                const float pm = std::exp2((float)scaleSemis(getInt(kChrScale(b, v)), nt - getInt(kChrRoot(b, v))) * (1.0f / 12.0f));
                const bool sus = getBool(kChrSus(b, v)); const float gl = get(kChrGlide(b, v));
                if (sus && gl >= 1.0f)       // 2.4: glide: a note played while the previous note of this voice is still held does not restart the sound, the pitch slides
                {
                    bool legato = false;
                    for (int k = 0; k < kSlotsPer && !legato; ++k)
                    { Voice& o = voices_[v + kVoices * k]; if (o.active && o.chroma == b + 1 && o.sus && o.held && !o.choking) { o.glideTo = pm; o.glideTau = gl * 0.001f * (1.0f / 3.0f); o.note = nt; o.born = ++bornCtr_; legato = true; } }
                    if (legato) { lastV = v; continue; }
                }
                trigger(v, vv, pm, b + 1, nt, sus);
                lastV = v;
            }
        if (lastV >= 0) autoSelectVoice(lastV);
    }
    int curProgIdx() const { const int c = curCell_; return c <= 0 ? -1 : (c <= kNFactory ? c - 1 : kNFactory + curBank_ * kNUser + (c - kNFactory - 1)); }
    int stepTarget(int dir)        // next / previous preset that exists (factory always, user only if the slot is used); wraps around; -1 = none
    {
        const int tot = kNFactory + kNUserTot;
        int i = curProgIdx(); if (i < 0) i = dir > 0 ? -1 : 0;
        for (int k = 0; k < tot; ++k)
        {
            i = ((i + dir) % tot + tot) % tot;
            if (i < kNFactory || slotOk(i - kNFactory)) return i;
        }
        return -1;
    }
    void recallProgram(int pc)     // Program Change 0..19 = factory F1..F20, 20..43 = user U1..U24 (audio thread)
    {
        const int oldBank = userBankNow();
        if (pc >= kNFactory && pc < kNFactory + kNUserTot) set(kUserBank(), (float)((pc - kNFactory) / kNUser));     // 2.4: 20..115 = user presets of banks A..D
        const int cell = pc < kNFactory ? pc + 1 : kNFactory + 1 + (pc - kNFactory) % kNUser;
        const bool okPc = pc >= 0 && pc < kNFactory + kNUserTot && buildTarget(cell, pcTarget_, false);
        if (!okPc && userBankNow() != oldBank) set(kUserBank(), (float)oldBank);       // empty slot: nothing changes
        else if (userBankNow() != oldBank) qn(kUserBank(), 3);
        if (okPc)
        {
            beginMorph(pcTarget_, get(kMorphTime()));
            { std::unique_lock<std::mutex> lk(slotMx_, std::try_to_lock); if (lk.owns_lock()) { if (cell > kNFactory) { if (slotFull(userSlot(cell - kNFactory - 1))) queueExtrasLocked(userSlot(cell - kNFactory - 1)); } else queueFactoryExtras(cell - 1); } }
            curCell_ = cell; curBank_ = userBankNow();
            currentProgram_ = pc; lastProg_.store(pc); if (cell <= kNFactory || !slotFull(userSlot(cell - kNFactory - 1))) macRebaseReq_.store(true);
            set(kPresetCur(), (float)cell);
            presetNotify_.store(true);
        }
    }

    void render(float* L, float* R, int from, int to)
    {
        const float invSr = 1.0f / sr_;
        for (int sl = 0; sl < kSlots; ++sl)
        {
            Voice& x = voices_[sl];
            if (!x.active) continue;
            for (int i = from; i < to && x.active; ++i)
            {
                const float y = x.process(invSr);
                const float ay = std::fabs(y); if (ay > x.peak) x.peak = ay;
                const float yl = y * x.sGl;
                L[i] += yl;
                const float yr = y * x.sGr;
                if (R != L) R[i] += yr;
                if (x.sSend > 1.0e-7f || x.tSend > 1.0e-7f) { sendL_[i] += yl * x.sSend; sendR_[i] += yr * x.sSend; }     // 2.3.2 (CPU): no send / reverb math for voices that send nothing
                if (x.sRev > 1.0e-7f || x.tRev > 1.0e-7f) { revL_[i] += yl * x.sRev; revR_[i] += yr * x.sRev; }
            }
        }
    }

    void processEcho(float* L, float* R, int n, const mpc::Transport& tr)
    {
        const float ret = get(kEchoRet) * 0.01f;
        if (ret <= 0.0f || delayL_.n == 0) return;
        float sec;
        if (getBool(kEchoSync))
        {
            const double bpm = (tr.tempoValid && tr.bpm > 20.0) ? tr.bpm : 120.0;
            sec = kDivBeats[echoDivIndex(get(kEchoTime))] * 60.0f / (float)bpm;
        }
        else sec = echoMs(get(kEchoTime)) * 0.001f;
        const float target = std::min(std::max(sec * sr_, 32.0f), (float)(maxDelay_ - 4));
        const float fb = get(kEchoFb) * 0.01f;          // 2.1.1: 103 % at the top; the soft clipper below keeps the loop bounded
        {   // sleep: nothing is being sent and the repeats have died away (silent for longer than one delay time) -> skip the loop
            float se = 0.0f; for (int i = 0; i < n; ++i) se = std::max(se, std::fabs(sendL_[i]) + std::fabs(sendR_[i]));
            if (se > 1.0e-7f) echoQuiet_ = 0;
            else if (echoQuiet_ > (int)((sec + 0.25f) * sr_))
            {
                if (echoAwake_) { delayL_.clear(); delayR_.clear(); lpL_ = lpR_ = hpL_ = hpR_ = 0.0f; echoAwake_ = false; }
                return;
            }
            echoAwake_ = true;
        }
        float eOut = 0.0f;
        // Damp (same idea as the reverb's): negative = low-pass (repeats get darker), positive = high-pass (repeats get thinner)
        const float dv = get(kEchoDamp) * 0.01f;
        const bool useE = std::fabs(dv) > 0.005f;       // 2.3: state variable filter (12 dB/oct) with resonance 40 % at both ends of the knob, 0 % in the middle
        float eG = 0.0f, eK = 1.4142f, eA1 = 0.0f, eA2 = 0.0f, eA3 = 0.0f;
        if (useE)
        {
            const float fcE = dv < 0.0f ? 6000.0f * std::pow(380.0f / 6000.0f, -dv) : 380.0f * std::pow(6000.0f / 380.0f, dv);       // 2.3.1: LP 14 kHz .. 300 Hz, HP 300 Hz .. 14 kHz
            eG = std::tan(3.14159265f * std::min(fcE, 0.45f * sr_) / sr_);
            eK = 1.4142f * std::pow(0.045f, 0.1f * std::fabs(dv));             // resonance 10 % at the ends of the knob
            eA1 = 1.0f / (1.0f + eG * (eG + eK)); eA2 = eG * eA1; eA3 = eG * eA2;
        }

        for (int i = 0; i < n; ++i)
        {
            dlSmooth_ += (target - dlSmooth_) * 0.0008f;
            const float yl = delayL_.read(dlSmooth_);
            const float yr = delayR_.read(dlSmooth_);
            float fl = yl, fr = yr;
            if (useE)
            {
                const float a3 = yl - hpL_, a1 = eA1 * lpL_ + eA2 * a3, a2 = hpL_ + eA2 * lpL_ + eA3 * a3;
                const float b3 = yr - hpR_, b1 = eA1 * lpR_ + eA2 * b3, b2 = hpR_ + eA2 * lpR_ + eA3 * b3;
                lpL_ = 2.0f * a1 - lpL_; hpL_ = 2.0f * a2 - hpL_; lpR_ = 2.0f * b1 - lpR_; hpR_ = 2.0f * b2 - hpR_;
                fl = dv < 0.0f ? a2 : yl - eK * a1 - a2; fr = dv < 0.0f ? b2 : yr - eK * b1 - b2;
            }
            const float inL = sendL_[i], inR = sendR_[i];
            delayL_.write(0.5f * (inL + inR) + softClip(fr * fb));      // ping-pong is always on; the clipper makes feedback >= 100 % a bounded, self-oscillating tail
            delayR_.write(softClip(fl * fb));
            L[i] += yl * ret;
            if (R != L) R[i] += yr * ret;
            eOut = std::max(eOut, std::fabs(yl) + std::fabs(yr));
        }
        if (eOut < 1.0e-5f) echoQuiet_ += n; else echoQuiet_ = 0;
    }

    // delay and reverb returns are summed into the mix -> filter -> glitch (retrigger, shuffler, sample-rate reducer) -> compressor -> master -> fixed limiter
    void masterSection(float* L, float* R, int n, float bpm)
    {
        if (R == L)    // mono host buffer: just master + hard ceiling
        {
            const float g = std::pow(10.0f, get(kMaster) / 20.0f) * Limiter::kPre;
            for (int i = 0; i < n; ++i) L[i] = std::min(std::max(L[i] * g, -Limiter::kCeil), Limiter::kCeil);
            return;
        }
        // 0) reverb: per-voice sends are summed, reverberated (wet only) and added to the mix
        {
            float e = 0.0f;
            for (int i = 0; i < n; ++i) e += std::fabs(revL_[i]) + std::fabs(revR_[i]);
            const float rt = get(kRevTime);
            if (e > 1.0e-7f && revHold_ <= 0) rev_.snap(get(kRevSize) * 0.01f);
            if (e > 1.0e-7f) revHold_ = (int)((rt + 0.9f + 0.03f + 0.15f * get(kRevSize) * 0.01f) * sr_);      // + the early-reflection delay
            else if (revHold_ > 0) revHold_ -= n;
            if (revHold_ > 0)
            {
                revActive_ = true;
                rev_.processBlock(revL_, revR_, n, rt, get(kRevSize) * 0.01f, get(kRevDamp) * 0.01f, get(kRevBal) * 0.01f);
                for (int i = 0; i < n; ++i) { L[i] += revL_[i]; R[i] += revR_[i]; }
            }
            else if (revActive_) { rev_.clear(); revActive_ = false; revHold_ = 0; }
        }
        // 1) multimode resonant filter with saturation. types: 0 LP24, 1 LP12, 2 Notch, 3 HP12, 4 HP24, 5 Comb
        {
            const int type = getInt(kFiltType);
            const float cutT = get(kFiltCut), res = get(kFiltRes) * 0.01f, sat = get(kFiltSat) * 0.01f;
            const float lt = std::log2(cutT);
            if (type != lastType_) { comb_.clear(); filt_.clear(); filt2_.clear(); lastType_ = type; }
            if (type <= 1 && cutT >= 19900.0f && sat < 0.005f) { filt_.clear(); filt2_.clear(); lfc_ = lt; }
            else
            {
                static const int kSvf[5] = {0, 0, 3, 2, 2};
                const int svf = kSvf[std::min(4, type)];
                const bool two = (type == 0 || type == 4);
                const float pre = 1.0f + sat * 6.943f;        // 2.4: up to +18 dB of drive (was 28)
                const float post = 1.0f / std::pow(pre, 0.55f);
                const float k = 1.4142f * std::pow(0.045f, res);
                const bool useSat = sat >= 0.005f;
                const float cfb = 0.3f + 0.67f * res, cnorm = std::sqrt(1.0f - cfb * cfb);
                for (int i = 0; i < n; ++i)
                {
                    lfc_ += (lt - lfc_) * 0.004f;
                    if (std::fabs(lfc_ - cLfc_) > 1.0e-5f || res != cRes_)       // the coefficients only change while the cutoff moves
                    {
                        const float fc0 = std::min(std::exp2(lfc_), 0.45f * sr_);
                        cG_ = std::tan(kPi * fc0 / sr_);
                        cA1_ = 1.0f / (1.0f + cG_ * (cG_ + k)); cA2_ = cG_ * cA1_; cA3_ = cG_ * cA2_;
                        const float kb0 = 1.4142f; cB1_ = 1.0f / (1.0f + cG_ * (cG_ + kb0)); cB2_ = cG_ * cB1_; cB3_ = cG_ * cB2_;
                        cLfc_ = lfc_; cRes_ = res;
                    }
                    float xl = L[i], xr = R[i];
                    if (useSat) { xl = softClip(xl * pre) * post; xr = softClip(xr * pre) * post; }
                    if (type == 5)
                    {
                        const float fc = std::min(std::exp2(cLfc_), 0.45f * sr_);
                        const float dly = std::min(8000.0f, std::max(2.5f, sr_ / fc));
                        L[i] = comb_.tick(0, xl, dly, cfb, cnorm);
                        R[i] = comb_.tick(1, xr, dly, cfb, cnorm);
                        continue;
                    }
                    const float a1 = cA1_, a2 = cA2_, a3 = cA3_;
                    float yl = filt_.tick(0, xl, a1, a2, a3, k, svf), yr = filt_.tick(1, xr, a1, a2, a3, k, svf);
                    if (two)    // 24 dB/oct: a second, non-resonant 12 dB stage
                    {
                        const float kb = 1.4142f, b1 = cB1_, b2 = cB2_, b3 = cB3_;
                        yl = filt2_.tick(0, yl, b1, b2, b3, kb, svf); yr = filt2_.tick(1, yr, b1, b2, b3, kb, svf);
                    }
                    L[i] = yl; R[i] = yr;
                }
            }
        }
        // 2) glitch: time-stretch + gater, shuffler, sample-rate reducer
        {
            const float beatS = 60.0f / bpm * sr_;
            const float ts = get(kGlRetrig) * 0.01f;
            if (ts > 0.001f)
            {
                if (!stretch_.active) { stretch_.active = true; stretch_.hop = 0; stretch_.on[0] = stretch_.on[1] = false; stretch_.rp = (double)stretch_.wa - 300.0; }
                stretch_.process(L, R, tsL_.data() + 0, tsR_.data() + 0, n, ts, std::min(100000.0f, std::max(4410.0f, beatS)));
                // tsL_/tsR_ hold the stretched signal; L/R still hold the dry one
                const float wet = 0.55f * std::min(1.0f, ts / 0.25f);            // 2.4: the effect grows continuously up to 55 % at a quarter of the knob
                const float* sl = tsL_.data(); const float* sr = tsR_.data();
                std::copy(L, L + n, dryL_.begin()); std::copy(R, R + n, dryR_.begin());      // dry copy for the granulator
                // 2.3.1: 50..80 % granular scatter (windowed grains), from 80 % the sound is also gated: 1/8 .. 1/64 (regular and triplet), slow to fast
                static const float kGateB[8] = {0.5f, 1.0f / 3.0f, 0.25f, 1.0f / 6.0f, 0.125f, 1.0f / 12.0f, 0.0625f, 1.0f / 24.0f};
                if (ts > 0.5f)
                {
                    const float tz = std::min(1.0f, (ts - 0.5f) / 0.3f);
                    gran_.process(dryL_.data(), dryR_.data(), grL_.data(), grR_.data(), n, tz, beatS, sr_, true, ppq_, ppqOk_);
                    const float gm = std::min(1.0f, (ts - 0.5f) / 0.10f);
                    for (int i = 0; i < n; ++i) { L[i] = L[i] * (1.0f - wet) + (sl[i] * (1.0f - gm) + grL_[(size_t)i] * gm) * wet; R[i] = R[i] * (1.0f - wet) + (sr[i] * (1.0f - gm) + grR_[(size_t)i] * gm) * wet; }
                }
                else
                {
                    gran_.process(dryL_.data(), dryR_.data(), grL_.data(), grR_.data(), n, 0.0f, beatS, sr_, false, ppq_, ppqOk_);
                    for (int i = 0; i < n; ++i) { L[i] = L[i] * (1.0f - wet) + sl[i] * wet; R[i] = R[i] * (1.0f - wet) + sr[i] * wet; }
                }
                {   // 2.4: 80..100 %: reverse slices of one bar down to an 1/8 note
                    static const double kRevB[4] = {4.0, 2.0, 1.0, 0.5};          // 1 bar, 1/2 bar, 1/4, 1/8 note (2.4: longer reverses)
                    const int ri = std::min(3, (int)(std::max(0.0f, ts - 0.8f) / 0.2f * 4.0f));
                    reverser_.process(L, R, n, kRevB[ri], beatS, ppq_, ppqOk_, ts >= 0.8f ? 1.0f : 0.0f, sr_);
                }
            }
            else
            {
                if (stretch_.active) { stretch_.active = false; }
                stretch_.process(L, R, tsL_.data(), tsR_.data(), n, 0.0f, 4410.0f);        // keep recording
                std::copy(L, L + n, dryL_.begin()); std::copy(R, R + n, dryR_.begin());
                gran_.process(dryL_.data(), dryR_.data(), grL_.data(), grR_.data(), n, 0.0f, beatS, sr_, false, ppq_, ppqOk_);
                reverser_.process(L, R, n, 1.0, beatS, ppq_, ppqOk_, 0.0f, sr_);
            }
            shuf_.process(L, R, n, get(kGlShuf) * 0.01f, beatS, ppq_, ppqOk_);
            const float cr = get(kGlCrush) * 0.01f;
            if (cr > 0.005f)
            {
                crush_.process(L, R, n, sr_ * std::pow(2000.0f / sr_, cr), sr_, 0.0f, bpm, 0.0, 0.9f * std::min(1.0f, std::max(0.0f, (cr - 0.33f) / 0.67f)));      // V2.1: down to 2 kHz at 100% (was 300 Hz), no gate
            }
            else crush_.clear();
        }
        // 3) compressor with make-up: the last effect before the limiter
        {
            const float cp = get(kGlComp) * 0.01f;
            if (cp > 0.005f) comp_.process(L, R, n, cp, sr_); else comp_.clear();
        }
        // 4) master gain and limiter (+5 dB, ceiling -0.2 dBFS; no controls)
        const float target = std::pow(10.0f, get(kMaster) / 20.0f);
        for (int i = 0; i < n; ++i)
        {
            gMaster_ += (target - gMaster_) * 0.002f;
            float l = L[i] * gMaster_, r = R[i] * gMaster_;
            lim_.tick(l, r);
            L[i] = l; R[i] = r;
        }
    }

    StereoSVF filt_, filt2_;
    StereoComb comb_;
    Retrigger retrig_;
    Gater     gater_;
    Reverser  reverser_;
    Stretcher stretch_;
    std::vector<float> tsL_, tsR_;
    double ppq_ = 0.0; bool ppqOk_ = false;
    Shuffler  shuf_;
    Granulator gran_; std::vector<float> grL_, grR_, dryL_, dryR_;
    Crusher   crush_;
    GlitchComp comp_;
    int       lastType_ = 0;
    float     hpL_ = 0.0f, hpR_ = 0.0f, bpm_ = 120.0f;
    // presets
    std::mutex slotMx_;
    std::vector<float> slots_[kNUserTot];
    static constexpr int kMaxParams = 1536;
    std::atomic<int> progInReq_{-1};
    std::atomic<bool> macRebaseReq_{false};   // a preset was applied: macro ranges start from the voices' values
    std::atomic<int> stepReq_{0};          // +1 / -1 from the PRESET NEXT / PREV buttons
    std::atomic<int> lastProg_{0};         // last host program number seen (the host's own preset selector)
    int progGuard_ = 0;                    // frames after a load / prepare during which the host's program number is only followed, never applied
    int curCell_ = 0, curBank_ = 0;       // preset cell loaded last (1..44) and the user bank it came from
    MacroRow macRow_[kNMacroDest][kNMacro][kMacRows];
    std::atomic<uint8_t> macDirty_[kNMacroDest * kNMacro], macNotify_[kMaxParams];
    std::atomic<bool> qDirty_{false};
    uint8_t macAge_[kNMacroDest * kNMacro] = {0};
    bool macLoading_ = false, vbLoading_ = false, chrLoading_ = false;
    uint32_t chrPadArm_[kNBanksChr] = {0, 0, 0, 0, 0, 0, 0}; int chrPadHold_[kNBanksChr][kVoices] = {};
    std::vector<float> facExtra_[20];
    std::atomic<bool> extraChrOnly_{false};
    std::atomic<bool> extraReq_{false}; std::vector<float> extraPending_, extraWork_; std::mutex extraMx_;
    int macCursor_ = 0, meterTick_ = 0; uint32_t meterDirty_ = 0;
    int refN_ = 128; float macOut_[16] = {1,1,1,1,1,1,1,1,1,1,1,1,1,1,1,1};
    std::atomic<uint32_t> pulseArm_{0}; int pulseHold_[6] = {0, 0, 0, 0, 0, 0};
    float clip_[13] = {0}; bool clipValid_ = false;
    std::atomic<bool> morphing_{false}, morphReq_{false};
    std::atomic<uint8_t> morphSkip_[kMaxParams];
    std::mutex morphMx_;
    std::vector<float> morphReqTo_, reqCopy_, pcTarget_, morphFrom_, morphTo_, morphLast_;
    std::vector<int> morphIdx_;
    float morphReqBars_ = 0.0f, morphBars_ = 0.0f;
    double morphFrac_ = 0.0;
    int morphCursor_ = 0;
    int kitCount_ = 0;
    std::atomic<bool> presetNotify_{false};
    std::atomic<int>  presetSelArm_{0};
    int notifyCursor_ = -1, selHold_ = 0;
    std::atomic<uint32_t> syncDirty_{0};
    Reverb    rev_;
    Limiter   lim_;
    float     lfc_ = 14.3f;
    bool      revActive_ = false;
    int       randHold_[kVoices] = {};
    float     meter_[kVoices] = {};
    int       meterSeg_[kVoices] = {};

    float sr_ = 44100.0f;
    int   maxDelay_ = 0;
    int   baseNote_ = 36;
    uint32_t rng_ = 1;
    float gMaster_ = 0.7f, dlSmooth_ = 11025.0f, lpL_ = 0.0f, lpR_ = 0.0f;
    static constexpr int kSlotsPer = 5, kSlots = kVoices * kSlotsPer, kMaxActive = 40;      // 80 slots (5 overlapping hits per voice); at most 40 sound at once
    Voice voices_[kSlots];
    uint32_t bornCtr_ = 0;
    std::atomic<uint8_t> pendingReset_[kVoices];   // bit 0: Random
    bool anySolo_ = false;
    DelayLine delayL_, delayR_;
    float sendL_[kMaxBlock], sendR_[kMaxBlock], revL_[kMaxBlock], revR_[kMaxBlock];
    int revHold_ = 0;
    int echoQuiet_ = 1 << 30; bool echoAwake_ = false;      // echo: samples of silence so far
    int fxHold_ = 0; bool fxAsleep_ = true;                 // master chain: samples to keep running after the last sound; asleep = chain cleared and skipped
    float cLfc_ = -100.0f, cRes_ = -1.0f, cG_ = 0, cA1_ = 0, cA2_ = 0, cA3_ = 0, cB1_ = 0, cB2_ = 0, cB3_ = 0;   // cached filter coefficients
};

MPC_PLUGIN_ENTRY(Syncutor)
