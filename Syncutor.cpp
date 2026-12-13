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

inline float softClip(float x)
{
    if (x > 3.0f) x = 3.0f; else if (x < -3.0f) x = -3.0f;
    return x * (27.0f + x * x) / (27.0f + 9.0f * x * x);
}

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
        erA.init((int)(0.15f * sr) + 16); erB.init((int)(0.15f * sr) + 16);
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
        dmp[0][0] = dmp[0][1] = dmp[1][0] = dmp[1][1] = 0.0f;
    }
    static inline float allpass(DelayLine& d, int len, float x)
    {
        const float del = d.b[(size_t)((d.w - len + d.n) % d.n)];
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
        const float dampA = 1.0f - std::exp(-kTwoPi * 7500.0f / sr);
        const float tailG = std::min(1.0f, 2.0f * balance);
        const float erG = 0.6f * std::min(1.0f, 2.0f * (1.0f - balance));
        bool useDamp = std::fabs(damp) > 0.005f;
        float dA = 0.0f;
        if (useDamp)
        {
            const float fc = damp < 0.0f ? 18000.0f * std::pow(400.0f / 18000.0f, -damp)
                                         : 20.0f * std::pow(3000.0f / 20.0f, damp);
            dA = 1.0f - std::exp(-kTwoPi * std::min(fc, 0.45f * sr) / sr);
        }
        for (int i = 0; i < n; ++i)
        {
            sizeS += (sizeT - sizeS) * 0.0005f;
            float dl = L[i], dr = R[i];
            const float inL = dl, inR = dr;
            // early reflections from the raw input
            erA.write(inL); erB.write(inR);
            float eL = 0.0f, eR = 0.0f;
            for (int t = 0; t < kTaps; ++t)
            {
                const float dL = kErL[t] * sizeS * sr, dR = kErR[t] * sizeS * sr;
                eL += kErG[t] * ((t & 1) ? erB.read(dL) : erA.read(dL));
                eR += kErG[t] * ((t & 1) ? erA.read(dR) : erB.read(dR));
            }
            for (int k = 0; k < 4; ++k) { dl = allpass(apL[k], apLen[k], dl); dr = allpass(apR[k], apLen[k] + 11, dr); }
            float x[N]; float sum = 0.0f;
            for (int j = 0; j < N; ++j)
            {
                ph[j] += (0.07f + 0.013f * (float)j) / sr; if (ph[j] >= 1.0f) ph[j] -= 1.0f;
                const float len = kBase[j] * sizeS * sr + 5.0f * sin01(ph[j]);
                const float g = std::pow(10.0f, -3.0f * len / (std::max(0.3f, rt60) * sr));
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
                    dmp[c][0] += dA * (v - dmp[c][0]);
                    if (damp < 0.0f) { dmp[c][1] += dA * (dmp[c][0] - dmp[c][1]); v = dmp[c][1]; }
                    else { const float h = v - dmp[c][0]; dmp[c][1] += dA * (h - dmp[c][1]); v = h - dmp[c][1]; }
                    *w[c] = v;
                }
            }
            L[i] = eL * erG + wl * tailG;
            R[i] = eR * erG + wr * tailG;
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
        const double r = std::exp(-2.3 * (double)amount);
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

// Shuffler: amount 0..50%  -> at every 1/16 slice, with probability = amount*2 the output plays audio from 1..7 slices ago.
//           amount 51..100% -> the last chunk of audio is played BACKWARDS (reverse); the chunk length changes with the knob
//                              (1/4 note at 51% down to 1/32 at 100%) and varies randomly from cycle to cycle.
// The effect is mixed from 65% dry / 35% wet (just above 0%) to 15% dry / 85% wet (100%).
struct Shuffler
{
    static constexpr int kMax = 1 << 18;
    std::vector<float> bl, br;
    int w = 0; float cnt = 0.0f, curLen = 1.0f; float curD = 0.0f, prevD = 0.0f; int fade = 64; uint32_t rng = 12345u;
    int revStart = 0; bool lastRev = false;
    void init() { bl.assign((size_t)kMax, 0.0f); br.assign((size_t)kMax, 0.0f); clear(); }
    void clear() { std::fill(bl.begin(), bl.end(), 0.0f); std::fill(br.begin(), br.end(), 0.0f); w = 0; cnt = 0; curLen = 1.0f; curD = prevD = 0; fade = 64; revStart = 0; lastRev = false; }
    float rnd() { rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5; return (float)(rng >> 8) * (1.0f / 16777216.0f); }
    inline void tap(float d, float inL, float inR, float& l, float& r) const
    {
        if (d < 1.0f) { l = inL; r = inR; return; }
        int k = w - (int)d; if (k < 0) k += kMax;
        l = bl[(size_t)k]; r = br[(size_t)k];
    }
    void process(float* L, float* R, int n, float amount, float beatSamples)
    {
        if (bl.empty()) return;
        if (amount <= 0.001f)    // off: only keep recording so that it can start with history
        {
            for (int i = 0; i < n; ++i) { bl[(size_t)w] = L[i]; br[(size_t)w] = R[i]; if (++w >= kMax) w = 0; }
            curD = prevD = 0.0f; fade = 64; cnt = 0.0f; curLen = 1.0f;
            return;
        }
        const bool reverse = amount >= 0.505f;
        const float prob = std::min(1.0f, amount * 2.0f);
        const float sliceSamples = 0.25f * beatSamples;
        const int maxBack = (int)std::min(7.0f, (float)(kMax - 8) / std::max(1.0f, sliceSamples));
        // reverse chunk length: 1 beat (1/4) at 51% -> 1/8 beat (1/32) at 100%
        const float rr = std::min(1.0f, std::max(0.0f, (amount - 0.51f) / 0.49f));
        const float revBase = beatSamples * std::pow(0.125f, rr);
        const float wet = (0.35f + 0.5f * amount) * std::min(1.0f, amount / 0.03f), dry = 1.0f - wet;
        if (reverse != lastRev) { lastRev = reverse; cnt = curLen; }      // switch mode at the next sample
        for (int i = 0; i < n; ++i)
        {
            const float inL = L[i], inR = R[i];
            cnt += 1.0f;
            if (cnt >= curLen)
            {
                cnt -= curLen; if (cnt < 0.0f || cnt >= 1.0e6f) cnt = 0.0f;
                prevD = curD;
                if (reverse)
                {
                    static const float kMul[4] = {1.0f, 0.5f, 0.75f, 1.5f};      // chunk length varies from cycle to cycle
                    float len = revBase * kMul[std::min(3, (int)(rnd() * 4.0f))];
                    curLen = std::min((float)(kMax / 2 - 8), std::max(256.0f, len));
                    revStart = w;               // chunk that just finished = [w - len, w)
                }
                else
                {
                    curLen = std::max(64.0f, sliceSamples);
                    curD = (rnd() < prob && maxBack > 0) ? sliceSamples * (float)(1 + std::min(maxBack - 1, (int)(rnd() * (float)maxBack))) : 0.0f;
                }
                fade = 0;
            }
            float al, ar;
            if (reverse)
            {
                int k = revStart - 1 - (int)cnt; while (k < 0) k += kMax;
                float g = 1.0f;
                const float xf = 64.0f;
                if (cnt < xf) g = cnt / xf; else if (cnt > curLen - xf) g = std::max(0.0f, (curLen - cnt) / xf);
                al = bl[(size_t)k] * g; ar = br[(size_t)k] * g;
            }
            else if (fade < 64)
            {
                float bl_, br_;
                const float f = (float)fade / 64.0f; ++fade;
                tap(prevD, inL, inR, al, ar); tap(curD, inL, inR, bl_, br_);
                al = al * (1.0f - f) + bl_ * f; ar = ar * (1.0f - f) + br_ * f;
            }
            else tap(curD, inL, inR, al, ar);
            L[i] = inL * dry + wet * al; R[i] = inR * dry + wet * ar;
            bl[(size_t)w] = inL; br[(size_t)w] = inR;
            if (++w >= kMax) w = 0;
        }
    }
};

// Sample-rate reducer, 300 Hz at full (sample & hold at a lowered rate, no anti-aliasing: that is the effect).
struct Crusher
{
    float ph = 0, hl = 0, hr = 0, gg = 1.0f; double gph = 0.0;
    void clear() { ph = hl = hr = 0; gg = 1.0f; gph = 0.0; }
    // gateBeats > 0: rhythmic gate (50% duty) of that length in beats; gph0 = position in that grid (0..1) at the start of the block
    void process(float* L, float* R, int n, float rate, float sr, float gateBeats, float bpm, double gph0)
    {
        const float inc = rate / sr;
        const bool gate = gateBeats > 0.0f;
        const double ginc = gate ? (double)bpm / 60.0 / (double)sr / (double)gateBeats : 0.0;
        if (gate) gph = gph0;
        const float gc = 1.0f - std::exp(-1.0f / (0.002f * sr));
        for (int i = 0; i < n; ++i)
        {
            ph += inc;
            if (ph >= 1.0f) { ph -= 1.0f; hl = L[i]; hr = R[i]; }
            float yl = hl, yr = hr;
            gg += ((gate ? (gph < 0.5 ? 1.0f : 0.0f) : 1.0f) - gg) * gc;
            if (gate) { gph += ginc; if (gph >= 1.0) gph -= 1.0; }
            L[i] = yl * gg; R[i] = yr * gg;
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
    static constexpr float kPre = 1.77827941f;       // +5 dB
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
struct Kit { const char* name; int ids[16]; unsigned dlyMask, revMask; float dly, rev; KitFx fx; };
constexpr KitFx kFxInit = {true, 40, 40, true, 100, 2.0f, 50, 0, 50, 20000, 0, 0, 0, 0, 0, 0, 0, -30.0f};
const Kit kKits[] = {
    {"808 Deep",     {35,12,2,7,18,19,22,23, 21,36,24,34,28,27,10,29}, 0x0C98u, 0x0090u, 11, 20,
        {true, 40, 35, true, 100, 2.6f, 60, -30, 40, 20000, 0, 10, 0, 0, 0, 0, 15}},
    {"Techno",       {13,14,16,7,18,19,15,22, 23,24,20,29,26,25,33,34}, 0x0CE0u, 0x00C0u, 15, 15,
        {true, 40, 45, true, 100, 1.8f, 45, 0, 40, 20000, 0, 0, 0, 0, 0, 0, 20}},
    {"Percussion Lab",{21,36,22,23,24,15,20,3, 10,31,25,33,5,19,18,29}, 0xFF00u, 0x8F00u, 9, 25,
        {false, 62, 30, false, 100, 2.2f, 65, 0, 50, 20000, 0, 0, 0, 0, 0, 0, 0}},
    {"Bass & Drones",{28,27,35,12,28,27,0,1, 31,30,10,38,29,34,19,11}, 0xF000u, 0xFF00u, 12, 30,
        {true, 40, 40, true, 100, 3.5f, 70, -20, 40, 6000, 20, 20, 1, 0, 0, 0, 25}},
    {"FM Metal",     {29,17,10,24,38,9,31,30, 4,5,2,16,13,22,23,34}, 0xFFF0u, 0xF0F0u, 10, 22,
        {true, 40, 40, true, 100, 2.5f, 55, 30, 55, 20000, 30, 25, 2, 0, 0, 0, 20}},
    {"Sci-Fi FX",    {26,32,30,25,31,38,9,8, 27,28,29,10,19,34,11,33}, 0xFFFFu, 0xFFFFu, 14, 35,
        {true, 55, 55, true, 100, 4.2f, 85, -50, 60, 20000, 0, 0, 0, 0, 0, 0, 0}},
    {"Minimal Clicks",{14,15,33,3,18,3,15,33, 18,3,25,31,15,33,18,25}, 0x0000u, 0xAAAAu, 0, 12,
        {true, 40, 30, true, 100, 1.2f, 30, 0, 30, 20000, 0, 0, 0, 0, 0, 0, 0}},
    {"Dub Echo",     {1,35,2,7,18,19,22,24, 36,27,28,10,5,21,26,25}, 0xFFFFu, 0x0F0Fu, 22, 20,
        {true, 40, 68, true, 100, 2.8f, 60, -60, 40, 20000, 0, 0, 0, 0, 0, 0, 0}},
    {"Glitch Kit",   {13,16,18,15,17,33,25,31, 3,7,36,26,32,34,29,38}, 0x0F0Fu, 0x00F0u, 12, 18,
        {true, 40, 40, true, 100, 2.0f, 50, 0, 50, 20000, 0, 0, 0, 0, 35, 30, 30}},
    {"Lo-Fi Crush",  {0,2,4,5,6,7,8,3, 10,11,1,9,12,15,18,24}, 0x00F0u, 0x3000u, 10, 20,
        {true, 40, 35, false, 100, 2.0f, 40, -40, 50, 6000, 10, 25, 1, 0, 0, 55, 40}},
    {"Comb Metal",   {29,24,10,38,9,31,17,22, 23,34,30,26,32,5,19,8}, 0xFF00u, 0x0FF0u, 11, 25,
        {true, 40, 40, true, 100, 3.0f, 60, 0, 50, 800, 60, 20, 5, 0, 0, 0, 25}},
};
constexpr int kNumKits = (int)(sizeof(kKits) / sizeof(kKits[0]));
// ---- V2 kits: voices are named patches (resolved at start-up)
struct KitN { const char* name; const char* v[16]; unsigned dlyMask, revMask; float dly, rev; KitFx fx; };
const KitN kKitsN[] = {
    {"PM Drums",   {"PMKick","PMBass","PMSnare","RingRim","MetalHatC","MetalHatO","RubberTom","PMZap","PMBell","FoldTom","PMSnare","RingTom","MetalCrash","PMKick","Blip","Rise"},
        0xC280u, 0x0250u, 12, 20, {true, 40, 38, true, 100, 2.0f, 50, 0, 45, 20000, 0, 0, 0, 0, 0, 0, 15, -35.0f}},
    {"Rubber Toms",{"RubberTom","PMKick","Snare2","RingRim","HatClosed","HatOpen","RingTom","KSDrum","FoldTom","KSTabla","Conga","Bongo","PMBell","SubKick","PMZap","MetalClap"},
        0x4F40u, 0x2D00u, 14, 22, {true, 47, 42, true, 100, 2.4f, 60, -20, 50, 20000, 0, 10, 0, 0, 0, 0, 20, -40.0f}},
    {"Ring Bells", {"Kick","RingBell","RingRim","RingBell","MetalHatC","MetalHatO","RingTom","PMBell","RingZap","Industrial","KSTube","KSMarimba","MetalRide","RingBell","Cowbell","KSHarp"},
        0xFFAAu, 0xFE02u, 14, 28, {true, 53, 45, true, 100, 3.2f, 65, -10, 55, 20000, 0, 0, 0, 0, 0, 0, 10, -45.0f}},
    {"Industrial", {"FoldKick","Industrial","FoldSnare","RingRim","MetalHatC","MetalClang","FoldTom","SyncSnap","RingZap","MetalClang","SyncKick","Industrial","MetalCrash","FoldBass","Noise","SyncRise"},
        0x5A00u, 0x2A04u, 12, 18, {true, 33, 50, true, 100, 1.8f, 45, 20, 35, 120, 10, 45, 3, 0, 0, 25, 35, -20.0f}},
    {"Sync Lasers",{"SyncKick","SyncSnap","SyncLaser","SyncRise","SyncBass","SyncLaser","Laser","Laser2","Zap","ZapDown","Pew","Blip","SyncLaser","RingZap","PMZap","TomElec"},
        0xFFFCu, 0xFF00u, 14, 24, {true, 47, 55, true, 100, 2.8f, 60, -30, 50, 20000, 0, 0, 0, 0, 0, 0, 10, -40.0f}},
    {"Fold Kicks", {"FoldKick","FoldKick","FoldSnare","FoldPluck","MetalHatC","MetalHatO","FoldTom","FoldBass","Kick808","DeepKick","PunchKick","ClickKick","MetalCrash","FoldTom","FoldPluck","SubDrone"},
        0x8888u, 0x0A0Au, 10, 18, {true, 40, 35, true, 100, 1.6f, 40, 0, 40, 20000, 0, 20, 0, 0, 0, 0, 30, -30.0f}},
    {"Metal 808",  {"Kick808","SubKick","Snare","MetalClap","MetalHatC","MetalHatO","LowTom","MetalCrash","MetalRide","Cowbell","HiTom","Conga","MetalClang","MetalHatC","MetalHatO","Shaker"},
        0x0A80u, 0x0180u, 12, 20, {true, 40, 35, true, 100, 2.2f, 55, 10, 45, 20000, 0, 10, 0, 0, 0, 0, 20, -35.0f}},
    {"Karplus Lab",{"KSBass","KSDrum","KSTabla","KSPluck","KSString","KSMarimba","KSTube","KSHarp","KSDrum","KSMarimba","KSTube","KSTabla","KSBass","KSHarp","KSPluck","KSString"},
        0xF0F0u, 0xFFFFu, 12, 26, {true, 53, 45, true, 100, 3.0f, 65, 0, 55, 20000, 0, 0, 0, 0, 0, 0, 10, -45.0f}},
    {"Marimba Garden",{"KSMarimba","KSMarimba","KSPluck","KSHarp","KSTube","KSString","KSMarimba","KSTabla","Bongo","Conga","Shaker","MetalHatC","KSHarp","KSTube","Bell","PMBell"},
        0x3F3Fu, 0xC0C0u, 12, 24, {true, 47, 40, true, 100, 2.6f, 60, -25, 60, 20000, 0, 0, 0, 0, 0, 0, 10, -50.0f}},
    {"Cyber Dub",  {"SyncBass","PMBass","RingRim","Tick","MetalHatC","MetalHatO","SyncKick","Bleeps","WobbleBass","KSBass","PMZap","RingBell","SubDrone","Rise","Laser","FoldBass"},
        0xFFFFu, 0x4F4Fu, 20, 18, {true, 47, 70, true, 100, 3.0f, 60, -55, 45, 20000, 0, 0, 0, 0, 0, 0, 0, -55.0f}},
    {"Hard Techno",{"FoldKick","PunchKick","Clap","RingRim","MetalHatC","MetalHatO","FoldTom","Industrial","SyncSnap","MetalCrash","RingZap","Zap","SyncRise","MetalClang","Tick","Crash"},
        0x0B00u, 0x0400u, 10, 14, {true, 40, 38, true, 100, 1.5f, 40, 0, 35, 9000, 20, 30, 1, 0, 0, 0, 35, -30.0f}},
    {"Acid Fold",  {"FoldKick","FoldBass","FoldSnare","SyncSnap","MetalHatC","MetalHatO","FoldPluck","Bleeps","FoldBass","WobbleBass","SyncBass","FoldPluck","Rise","FoldTom","PMZap","Blip"},
        0x0A80u, 0x0300u, 12, 16, {true, 40, 45, true, 100, 1.8f, 45, 0, 40, 3500, 55, 30, 0, 0, 0, 0, 25, -35.0f}},
    {"Glass Rain", {"PMBell","RingBell","KSHarp","KSTube","KSMarimba","PMBell","Bell","KSPluck","RingBell","KSHarp","KSString","MetalRide","PMBell","KSMarimba","Blip","Bleeps"},
        0xFFFFu, 0xFFFFu, 16, 34, {true, 53, 55, true, 100, 4.6f, 85, -40, 70, 20000, 0, 0, 0, 0, 0, 0, 0, -50.0f}},
    {"Dirty Club", {"FoldKick","PMKick","Snare2","Clap","MetalHatC","MetalHatO","RubberTom","MetalClap","SyncSnap","Industrial","RingRim","FoldPluck","MetalCrash","SyncRise","Pew","SubDrone"},
        0x2600u, 0x0A00u, 12, 16, {true, 40, 40, true, 100, 1.8f, 45, 10, 40, 14000, 15, 35, 0, 0, 0, 20, 40, -30.0f}},
    {"Alien Perc", {"RingTom","KSTabla","SyncSnap","PMZap","KSPluck","RingZap","Industrial","MetalClang","Pew","SyncLaser","KSTube","FoldPluck","RingBell","Bleeps","Laser2","Rise"},
        0xFFFFu, 0xAAAAu, 14, 26, {true, 53, 50, true, 100, 3.4f, 75, -35, 55, 900, 55, 15, 5, 45, 60, 0, 20, -40.0f}},
    {"Everything", {"PMKick","SyncSnap","FoldSnare","RingRim","MetalHatC","MetalHatO","KSDrum","KSMarimba","RingBell","SyncLaser","FoldPluck","KSString","MetalCrash","RubberTom","PMZap","SubDrone"},
        0x7C40u, 0x3240u, 12, 22, {true, 40, 42, true, 100, 2.6f, 55, -10, 50, 20000, 0, 10, 0, 0, 55, 0, 20, -35.0f}},
};
constexpr int kNumKitsN = (int)(sizeof(kKitsN) / sizeof(kKitsN[0]));
inline const VoicePatch& patchByName(const char* n)
{
    for (const VoicePatch& p : kPatches) if (std::strcmp(p.name, n) == 0) return p;
    return kPatches[0];
}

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
    static constexpr int kNPresetCells = 46, kNFactory = 30, kNUser = 16;
    static int presetBase() { return kNumGlobal + kVoices * kPerVoice; }
    static int kPresetSel() { return presetBase(); }
    static int kPresetCur() { return presetBase() + 1; }
    static int kPresetSave() { return presetBase() + 2; }
    static int kUserUsed(int slot) { return presetBase() + 3 + slot; }

    static int P(int voice, int which) { return kNumGlobal + voice * kPerVoice + which; }

    // Echo time knob: 0..100. Sync off: 8 ms .. 1600 ms (log). Sync on: 8 steps sorted by length.
    static constexpr int kNDiv = 16;
    static float echoMs(float p) { return 8.0f * std::pow(200.0f, std::min(100.0f, std::max(0.0f, p)) * 0.01f); }
    static int echoDivIndex(float p) { return std::min(kNDiv - 1, std::max(0, (int)std::lround(p * 0.01f * (float)(kNDiv - 1)))); }
    static constexpr const char* kDivNames[kNDiv] = {"1/32", "1/16T", "1/32.", "1/16", "1/8T", "1/16.", "1/8", "1/4T",
                                                     "1/8.", "1/4", "1/2T", "1/4.", "1/2", "1/1T", "1/2.", "1/1"};
    static constexpr float kDivBeats[kNDiv] = {0.125f, 1.0f / 6.0f, 0.1875f, 0.25f, 1.0f / 3.0f, 0.375f, 0.5f, 2.0f / 3.0f,
                                               0.75f, 1.0f, 4.0f / 3.0f, 1.5f, 2.0f, 8.0f / 3.0f, 3.0f, 4.0f};

    // LFO speed in sync mode: 25 steps from 8/1 (slowest) to 1/32 (fastest), regular / triplet / dotted
    static constexpr int kNLfoDiv = 25;
    static constexpr const char* kLfoDivNames[kNLfoDiv] = {"8/1", "4/1.", "8/1T", "4/1", "2/1.", "4/1T", "2/1", "1/1.", "2/1T", "1/1", "1/2.", "1/1T", "1/2",
                                                           "1/4.", "1/2T", "1/4", "1/8.", "1/4T", "1/8", "1/16.", "1/8T", "1/16", "1/32.", "1/16T", "1/32"};
    static constexpr float kLfoDivBeats[kNLfoDiv] = {32.0f, 24.0f, 64.0f / 3.0f, 16.0f, 12.0f, 32.0f / 3.0f, 8.0f, 6.0f, 16.0f / 3.0f, 4.0f, 3.0f, 8.0f / 3.0f, 2.0f,
                                                     1.5f, 4.0f / 3.0f, 1.0f, 0.75f, 2.0f / 3.0f, 0.5f, 0.375f, 1.0f / 3.0f, 0.25f, 0.1875f, 1.0f / 6.0f, 0.125f};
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
        addParam(floatParam("master", "Master", -40.0f, 6.0f, -3.0f, "dB", 1));
        addParam(intParam("base_note", "BaseNote", 0, 111, 36));
        addParam(boolParam("echo_sync", "EchoSync", true));
        // one knob for both modes: Sync off = 8 ms .. 1600 ms (log); Sync on = 16 note values 1/32 .. 1/1 (regular, triplet, dotted)
        addParam(floatParam("echo_time", "EchoTime", 0.0f, 100.0f, 40.0f, "", 0));
        addParam(floatParam("echo_fb", "EchoFdbk", 0.0f, 100.0f, 40.0f, "%", 0));
        addParam(floatParam("echo_damp", "EchoDamp", -100.0f, 100.0f, -30.0f, "%", 0));   // feedback damping: - low-pass, + high-pass
        addParam(boolParam("echo_ping", "PingPong", true));                              // hidden: ping-pong is always on
        addParam(floatParam("echo_ret", "EchoRet", 0.0f, 100.0f, 100.0f, "%", 0));   // hidden return level (100%)
        // master section: filter -> reverb -> master -> limiter
        addParam(logParam("filt_cut", "FiltCut", 20.0f, 20000.0f, 20000.0f, "Hz", 0));
        addParam(floatParam("filt_res", "FiltRes", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("filt_sat", "FiltSat", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(choiceParam("filt_type", "FiltType", {"LP24", "LP12", "Notch", "HP12", "HP24", "Comb"}, 0));
        addParam(floatParam("gl_tstretch", "TStretch", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("gl_shuf", "Shuffler", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("gl_crush", "SRReduce", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("gl_comp", "Compressor", 0.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("rev_time", "RevTime", 0.5f, 5.0f, 2.0f, "s", 1));
        addParam(floatParam("rev_size", "RevSize", 0.0f, 100.0f, 50.0f, "%", 0));
        addParam(floatParam("rev_damp", "RevDamp", -100.0f, 100.0f, 0.0f, "%", 0));
        addParam(floatParam("rev_bal", "RevBal", 0.0f, 100.0f, 50.0f, "%", 0));   // 0 early reflections .. 100 tail

        // ---- 16 voices
        for (int v = 0; v < kVoices; ++v)
        {
            char id[32], nm[32];
            const int n = v + 1;
            auto I = [&](const char* s) { std::snprintf(id, sizeof(id), "v%d_%s", n, s); return (const char*)id; };
            auto N = [&](const char* s) { std::snprintf(nm, sizeof(nm), "CH%d %s", n, s); return (const char*)nm; };
            addParam(choiceParam(I("mode"), N("Mode"), {"L", "K", "J", "I", "H", "G", "F", "E", "D", "C", "B", "A"}, 11));
            addParam(logParam(I("tune"), N("Tune"), 30.0f, 2800.0f, 120.0f, "Hz", 0));
            addParam(floatParam(I("fine"), N("Fine"), -100.0f, 100.0f, 0.0f, "ct", 0));
            addParam(logParam(I("decay"), N("Decay"), 100.0f, 2800.0f, 250.0f, "ms", 0));
            addParam(logParam(I("width"), N("Width"), 100.0f, 12000.0f, 6000.0f, "Hz", 0));
            addParam(logParam(I("swpspd"), N("SwpSpd"), 100.0f, 2450.0f, 150.0f, "ms", 0));
            addParam(floatParam(I("swprng"), N("SwpRng"), -100.0f, 100.0f, 50.0f, "%", 0));
            addParam(logParam(I("lfospd"), N("LfoSpd"), 0.4f, 65.0f, 5.0f, "Hz", 1));
            addParam(floatParam(I("lfodep"), N("LfoDep"), 0.0f, 100.0f, 0.0f, "%", 0));
            addParam(choiceParam(I("lfoshp"), N("LfoShp"), {"Off", "Tri", "Square", "Sine", "SawUp", "SawDn", "Noise"}, 0));
            addParam(boolParam(I("snh"), N("SnH"), false));
            addParam(floatParam(I("fade"), N("ShDelay"), 0.0f, 1400.0f, 0.0f, "ms", 0));   // S/H: delay before the modulation appears (0..1400 ms = half of the longest Decay), followed by a fade-in of up to 450 ms
            addParam(floatParam(I("level"), N("Level"), 0.0f, 100.0f, 80.0f, "%", 0));
            addParam(boolParam(I("random"), N("Random"), false));
            addParam(floatParam(I("pan"), N("Pan"), -100.0f, 100.0f, 0.0f, "%", 0));
            addParam(boolParam(I("mute"), N("Mute"), false));
            addParam(boolParam(I("solo"), N("Solo"), false));
            addParam(floatParam(I("send"), N("Delay"), 0.0f, 100.0f, 0.0f, "%", 0));
            addParam(floatParam(I("rsend"), N("Reverb"), 0.0f, 100.0f, 0.0f, "%", 0));
            { Param m = floatParam(I("meter"), N("Meter"), 0.0f, 1.0f, 0.0f, "", 2); m.automatable = false; addParam(m); }
            addParam(boolParam(I("lfosync"), N("LfoSync"), false));      // touch-only: LFO speed follows the tempo
        }
        // ---- presets block
        {
            std::vector<std::string> cells; cells.push_back("-");
            for (int i = 0; i < kNFactory; ++i) { char b[8]; std::snprintf(b, sizeof b, "F%d", i + 1); cells.push_back(b); }
            for (int i = 0; i < kNUser; ++i) { char b[8]; std::snprintf(b, sizeof b, "U%d", i + 1); cells.push_back(b); }
            Param sel = choiceParam("preset_sel", "PresetSel", cells, 0); sel.automatable = false; addParam(sel);
            Param cur = choiceParam("preset_cur", "PresetCur", cells, 0); cur.automatable = false; addParam(cur);
            Param sv = boolParam("preset_save", "PresetSave", false); sv.automatable = false; addParam(sv);
            for (int i = 0; i < kNUser; ++i)
            {
                char id[24], nm[24]; std::snprintf(id, sizeof id, "user_used%d", i + 1); std::snprintf(nm, sizeof nm, "User%dUsed", i + 1);
                Param u = boolParam(id, nm, false); u.automatable = false; addParam(u);
            }
        }
        if (numParams() != presetBase() + 3 + kNUser) mpc::log("Syncutor: parameter count mismatch");

        // ---- built-in programs (kit presets)
        std::vector<float> init((size_t)numParams());
        for (int i = 0; i < numParams(); ++i) init[(size_t)i] = param(i).def;
        addProgram("Init", init);

        auto applyFx = [&](std::vector<float>& vals, const KitFx& f)
        {
            vals[kEchoSync] = f.sync ? 1.0f : 0.0f; vals[kEchoTime] = f.time; vals[kEchoFb] = f.fb; vals[kEchoDamp] = f.damp;
            vals[kEchoPing] = f.ping ? 1.0f : 0.0f; vals[kEchoRet] = f.ret;
            vals[kRevTime] = f.rTime; vals[kRevSize] = f.rSize; vals[kRevDamp] = f.rDamp; vals[kRevBal] = f.rBal;
            vals[kFiltCut] = f.cut; vals[kFiltRes] = f.res; vals[kFiltSat] = f.sat; vals[kFiltType] = (float)f.type;
            vals[kGlRetrig] = (float)f.retrig; vals[kGlShuf] = f.shuf; vals[kGlCrush] = f.crush; vals[kGlComp] = f.comp;
        };
        // two classic kits (patch ids) ...
        static const int kitA[kVoices] = {0, 2, 3, 7, 4, 5, 6, 6, 1, 8, 9, 10, 11, 3, 8, 10};
        static const int kitB[kVoices] = {1, 7, 2, 3, 4, 5, 6, 9, 0, 10, 8, 11, 4, 2, 6, 9};
        const char* classicNames[2] = {"Analog Kit", "Electro Kit"};
        const int* classic[2] = {kitA, kitB};
        for (int k = 0; k < 2; ++k)
        {
            std::vector<float> vals = init;
            for (int v = 0; v < kVoices; ++v)
            {
                fillPatch(vals, v, kPatches[classic[k][v]]);
                vals[(size_t)P(v, kPan)] = ((float)(v % 8) - 3.5f) * 8.0f;
                vals[(size_t)P(v, kSend)] = (classic[k][v] == 7 || classic[k][v] == 5) ? 12.0f : 0.0f;
                vals[(size_t)P(v, kRevSend)] = (classic[k][v] == 7 || classic[k][v] == 2) ? 15.0f : 0.0f;
            }
            vals[(size_t)P(7, kTune)] *= 1.5f;
            addProgram(classicNames[k], vals);
        }
        // ... and the new ones
        for (int k = 0; k < kNumKits; ++k)
        {
            const Kit& kit = kKits[k];
            std::vector<float> vals = init;
            applyFx(vals, kit.fx);
            for (int v = 0; v < kVoices; ++v)
            {
                fillPatch(vals, v, kPatches[kit.ids[v]]);
                vals[(size_t)P(v, kPan)] = ((float)(v % 8) - 3.5f) * 8.0f;
                vals[(size_t)P(v, kSend)] = (kit.dlyMask >> v) & 1u ? kit.dly : 0.0f;
                vals[(size_t)P(v, kRevSend)] = (kit.revMask >> v) & 1u ? kit.rev : 0.0f;
            }
            addProgram(kit.name, vals);
        }
        for (int k = 0; k < kNumKitsN; ++k)
        {
            const KitN& kit = kKitsN[k];
            std::vector<float> vals = init;
            applyFx(vals, kit.fx);
            for (int v = 0; v < kVoices; ++v)
            {
                fillPatch(vals, v, patchByName(kit.v[v]));
                vals[(size_t)P(v, kPan)] = ((float)(v % 8) - 3.5f) * 8.0f;
                vals[(size_t)P(v, kSend)] = (kit.dlyMask >> v) & 1u ? kit.dly : 0.0f;
                vals[(size_t)P(v, kRevSend)] = (kit.revMask >> v) & 1u ? kit.rev : 0.0f;
            }
            addProgram(kit.name, vals);
        }
        if ((int)programs_.size() != kNFactory) mpc::log("Syncutor: expected %d factory programs, have %d", kNFactory, (int)programs_.size());

        kitCount_ = countKitParams();
        scanUserSlots();
        for (int v = 0; v < kVoices; ++v) { pendingReset_[v].store(0); }
        for (int v = 0; v < kVoices; ++v) voices_[v].rng =2463534242u + 2654435761u * (uint32_t)(v + 1);
        rng_ = 0x9E3779B9u;
    }

    void prepare(double sampleRate, int maxBlockSize) override
    {
        sr_ = (float)sampleRate;
        maxDelay_ = (int)(6.2f * sr_);
        delayL_.init(maxDelay_ + 8);
        delayR_.init(maxDelay_ + 8);
        gMaster_ = std::pow(10.0f, get(kMaster) / 20.0f);
        dlSmooth_ = 0.25f * sr_;
        rev_.init(sr_);
        lim_.init(sr_);
        filt_.clear(); filt2_.clear();
        comb_.init(); retrig_.init(); stretch_.init(); tsL_.assign((size_t)std::max(8192, maxBlockSize), 0.0f); tsR_.assign((size_t)std::max(8192, maxBlockSize), 0.0f); shuf_.init(); crush_.clear(); comp_.clear();
        for (auto& v : voices_) v.smC = 1.0f - std::exp(-1.0f / (0.012f * sr_));
    }

    void reset() override
    {
        for (auto& v : voices_) v.active = false;
        if (delayL_.n > 0) { delayL_.clear(); delayR_.clear(); }
        lpL_ = lpR_ = 0.0f;
        filt_.clear(); filt2_.clear(); rev_.clear(); lim_.clear(); revActive_ = false; hpL_ = hpR_ = 0.0f;
        comb_.clear(); retrig_.clear(); stretch_.clear(); shuf_.clear(); crush_.clear(); comp_.clear();
        for (int v = 0; v < kVoices; ++v) { randHold_[v] = 0; meter_[v] = 0.0f; meterSeg_[v] = 0; set(P(v, kMeter), 0.0f); voices_[v].peak = 0.0f; }
        gMaster_ = std::pow(10.0f, get(kMaster) / 20.0f);
    }

    // Momentary switches: Random and Trig act when set, then return to 0 on the next
    // audio block so that restoring a saved state never re-triggers them.
    void parameterChanged(int index, float plain) override
    {
        if (index == kPresetSel()) { const int c = (int)std::lround(plain); if (c >= 1 && c <= kNPresetCells) presetTouched(c); return; }
        if (index == kEchoSync) { syncDirty_.fetch_or(1u << 16); return; }
        if (index < kNumGlobal || index >= presetBase()) return;
        const int v = (index - kNumGlobal) / kPerVoice;
        const int which = (index - kNumGlobal) % kPerVoice;
        if (v < 0 || v >= kVoices) return;
        if (which == kLfoSync) syncDirty_.fetch_or(1u << v);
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
        ppqOk_ = ctx.transport.playing && ctx.transport.ppqValid; ppq_ = ctx.transport.ppqPos;
        bpm_ = (ctx.transport.tempoValid && ctx.transport.bpm > 20.0) ? (float)ctx.transport.bpm : 120.0f;
        // presets: tell the host about the new values a few at a time, and let the touched cell pop back after ~120 ms
        if (presetNotify_.exchange(false)) notifyCursor_ = 0;
        if (notifyCursor_ >= 0)
        {
            int budget = 48;
            while (notifyCursor_ < numParams() && budget > 0)
            {
                const int i = notifyCursor_++;
                if (isKitParam(i) || i >= presetBase()) { notifyHostParameterChanged(i); --budget; }
            }
            if (notifyCursor_ >= numParams()) notifyCursor_ = -1;
        }
        if (const uint32_t d = syncDirty_.exchange(0))     // the speed / time knobs change their text when SYNC is toggled
        {
            for (int v = 0; v < kVoices; ++v) if (d & (1u << v)) notifyHostParameterChanged(P(v, kLfoSpd));
            if (d & (1u << 16)) notifyHostParameterChanged(kEchoTime);
        }
        if (presetSelArm_.exchange(0)) selHold_ = (int)(0.12f * sr_);
        else if (selHold_ > 0)
        {
            selHold_ -= n;
            if (selHold_ <= 0) { selHold_ = 0; set(kPresetSel(), 0.0f); notifyHostParameterChanged(kPresetSel()); }
        }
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
                for (int w : kRandomized) notifyHostParameterChanged(P(v, w));
            }
            else if (randHold_[v] > 0)
            {
                randHold_[v] -= n;
                if (randHold_[v] <= 0)
                {
                    randHold_[v] = 0;
                    set(P(v, kRandom), 0.0f);
                    notifyHostParameterChanged(P(v, kRandom));
                }
            }
        }
        for (int v = 0; v < kVoices; ++v) if (voices_[v].active) refresh(v);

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

        processEcho(L, R, n, ctx.transport);

        masterSection(L, R, n, bpm_);
    }

    // 12-segment level meters per voice (peak with ~250 ms fall), published as read-only parameters
    void updateMeters(int n)
    {
        const float fall = std::exp(-(float)n / (0.25f * sr_));
        for (int v = 0; v < kVoices; ++v)
        {
            Voice& x = voices_[v];
            meter_[v] = std::max(x.peak, meter_[v] * fall);
            x.peak = 0.0f;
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
                set(P(v, kMeter), (float)seg / 12.0f);
                notifyHostParameterChanged(P(v, kMeter));
            }
        }
    }

    // ---- presets: 30 factory kits (the programs) + 16 user slots stored in the plugin state ------------------------
    // Everything except Master, BaseNote, Mute, Solo, Random and the meters belongs to a kit.
    static bool isKitParam(int i)
    {
        if (i == kMaster || i == kBaseNote || i >= presetBase()) return false;
        if (i < kNumGlobal) return true;
        const int w = (i - kNumGlobal) % kPerVoice;
        return !(w == kMeter || w == kRandom || w == kMute || w == kSolo);
    }
    int countKitParams() const { int c = 0; for (int i = 0; i < numParams(); ++i) if (isKitParam(i)) ++c; return c; }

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
        bool ok = std::fread(hdr, 4, 2, f) == 2 && hdr[0] == 0x31594B53u && (int)hdr[1] == kitCount_;     // 'SKY1'
        std::vector<float> v;
        if (ok) { v.resize(hdr[1]); ok = std::fread(v.data(), 4, v.size(), f) == v.size(); }
        std::fclose(f);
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
        const uint32_t hdr[2] = {0x31594B53u, (uint32_t)slots_[slot].size()};
        bool ok = std::fwrite(hdr, 4, 2, f) == 2 && std::fwrite(slots_[slot].data(), 4, slots_[slot].size(), f) == slots_[slot].size();
        std::fclose(f);
        return ok;
    }
    void scanUserSlots()        // UI thread only (never from process)
    {
        std::lock_guard<std::mutex> lk(slotMx_);
        for (int s = 0; s < kNUser; ++s) { readSlotFile(s); set(kUserUsed(s), (int)slots_[s].size() == kitCount_ ? 1.0f : 0.0f); }
        presetNotify_.store(true);
    }

    // runs on the host/UI thread when a cell of the preset page is touched
    void presetTouched(int cell)
    {
        presetSelArm_.store(1);
        std::lock_guard<std::mutex> lk(slotMx_);
        if (cell <= kNFactory)
        {
            if (getBool(kPresetSave())) set(kPresetSave(), 0.0f);          // saving is only possible into user slots
            if ((size_t)(cell - 1) < programs_.size())
            {
                const std::vector<float>& pv = programs_[(size_t)(cell - 1)].plainValues;
                for (int i = 0; i < numParams() && i < (int)pv.size(); ++i) if (isKitParam(i)) set(i, pv[(size_t)i]);
                currentProgram_ = cell - 1;
            }
        }
        else
        {
            const int slot = cell - kNFactory - 1;
            if (getBool(kPresetSave()))
            {
                std::vector<float>& sv = slots_[slot]; sv.clear();
                for (int i = 0; i < numParams(); ++i) if (isKitParam(i)) sv.push_back(get(i));
                writeSlotFile(slot);
                set(kUserUsed(slot), 1.0f); set(kPresetSave(), 0.0f);
            }
            else if (readSlotFile(slot) || (int)slots_[slot].size() == kitCount_)
            {
                int k = 0;
                for (int i = 0; i < numParams(); ++i) if (isKitParam(i)) set(i, slots_[slot][(size_t)k++]);
            }
            else return;                                                   // empty slot: nothing to load
        }
        set(kPresetCur(), (float)cell);
        presetNotify_.store(true);
    }

    void saveExtraState(std::vector<uint8_t>& out) override
    {
        std::lock_guard<std::mutex> lk(slotMx_);
        auto putU32 = [&out](uint32_t v) { for (int i = 0; i < 4; ++i) out.push_back((uint8_t)(v >> (8 * i))); };
        putU32(0x3154494Bu);                                    // 'KIT1'
        putU32((uint32_t)kitCount_);
        uint32_t mask = 0;
        for (int s = 0; s < kNUser; ++s) if ((int)slots_[s].size() == kitCount_) mask |= 1u << s;
        putU32(mask);
        for (int s = 0; s < kNUser; ++s)
            if (mask & (1u << s))
                for (float f : slots_[s]) { uint32_t b; std::memcpy(&b, &f, 4); putU32(b); }
    }

    void loadExtraState(const uint8_t* d, size_t n) override
    {
        std::lock_guard<std::mutex> lk(slotMx_);
        size_t pos = 0;
        auto getU32 = [&](uint32_t& v) { if (pos + 4 > n) return false; v = 0; for (int i = 0; i < 4; ++i) v |= (uint32_t)d[pos + (size_t)i] << (8 * i); pos += 4; return true; };
        uint32_t magic = 0, cnt = 0, mask = 0;
        for (auto& sl : slots_) sl.clear();
        if (!getU32(magic) || magic != 0x3154494Bu || !getU32(cnt) || (int)cnt != kitCount_ || !getU32(mask)) return;
        for (int s = 0; s < kNUser; ++s)
        {
            if (!(mask & (1u << s))) continue;
            std::vector<float> v; v.reserve(cnt);
            for (uint32_t k = 0; k < cnt; ++k) { uint32_t b; if (!getU32(b)) { v.clear(); break; } float f; std::memcpy(&f, &b, 4); v.push_back(f); }
            if (v.size() == cnt) slots_[s] = std::move(v);
        }
        for (int s = 0; s < kNUser; ++s) { readSlotFile(s); set(kUserUsed(s), (int)slots_[s].size() == kitCount_ ? 1.0f : 0.0f); }
        presetNotify_.store(true);
    }

    // value text with units (the host does not append the unit label)
    bool formatValue(int index, float v, std::string& out) override
    {
        char b[32];
        b[0] = 0;
        auto hz = [&](float f) { if (f >= 1000.0f) std::snprintf(b, sizeof b, "%.1f kHz", f * 0.001f); else std::snprintf(b, sizeof b, "%.0f Hz", f); };
        auto pct = [&](float x) { std::snprintf(b, sizeof b, "%.0f%%", x); };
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
            case 1000 + kLfoDep: case 1000 + kLevel: case 1000 + kSend: case 1000 + kRevSend: pct(v); break;
            case 1000 + kFade: std::snprintf(b, sizeof b, "%.0f ms", v); break;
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
        // V2 oscillators
        float mph[6] = {0, 0, 0, 0, 0, 0};      // K: six metal oscillators
        float pmY = 0, incS = 0, hpLp = 0, hpLp2 = 0, hpG = 0.5f;
        float ksA = 0.9f, ksK = -0.001f, ksLp = 0;   // L: loop low-pass coefficient, loop gain exponent per sample of delay
        int   ksW = 0;
        float ks[4096] = {};

        float noise()
        {
            rng ^= rng << 13; rng ^= rng >> 17; rng ^= rng << 5;
            return (float)(rng >> 8) * (1.0f / 8388608.0f) - 1.0f;
        }

        float process(float invSr)
        {
            // LFO (modulates pitch)
            float lfo = 0.0f;
            switch (lfoShape)   // 0 off, 1 triangle, 2 square, 3 sine, 4 saw up, 5 saw down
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
            float f = baseHz * std::exp2(octBase + (mode == 8 ? 0.0f : sweepTerm));    // I: the sweep only moves the slave oscillator
            f = std::min(std::max(f, 5.0f), 0.45f / invSr);
            const float inc = f * invSr;

            float env = amp * (atk < 1.0f ? atk : 1.0f);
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
                case 4: // E: FM + white noise
                {
                    const float m = sin01(ph2);
                    y = 0.7f * sin01(wrap01(ph1 + (0.4f + 2.5f * amp) * m * 0.5f)) + 0.5f * noise() * amp;
                    ph2 = wrap01(ph2 + inc * 1.414f);
                    break;
                }
                case 6: // G: phase modulation with feedback on the modulator (DX style); index and feedback follow the decay, velocity opens it up
                {
                    const float idx = (0.12f + 0.75f * amp) * (0.4f + 0.6f * velGain);
                    const float fbk = (0.06f + 0.28f * amp) * (0.5f + 0.5f * velGain);
                    const float m = sin01(wrap01(ph2 + fbk * pmY));
                    pmY = m;
                    y = softClip(1.15f * sin01(wrap01(ph1 + idx * m)));
                    ph2 = wrap01(ph2 + inc);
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
                    incS = std::min(0.45f, inc * 2.5f * std::exp2(sweepTerm));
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
                    y = 0.55f * (sum - hpLp - hpLp2) + 0.45f * amp * noise();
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
                    const float o = ksLp * std::exp(ksK * D);
                    ks[ksW] = o; ksW = (ksW + 1) & 4095;
                    y = 1.5f * o;
                    env = std::min(1.0f, amp * 6.0f) * (atk < 1.0f ? atk : 1.0f);     // the string decays by itself
                    break;
                }
                default: // F: white noise only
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
            f1 += filtG * (y - f1);
            f2 += filtG * (f1 - f2);

            pitchEnv *= pitchCoef;
            amp *= ampCoef;
            if (atk < 1.0f) atk += atkInc;
            if (amp < 0.0001f) active = false;
            sLvl += (tLvl - sLvl) * smC; sGl += (tGl - sGl) * smC; sGr += (tGr - sGr) * smC;
            sSend += (tSend - sSend) * smC; sRev += (tRev - sRev) * smC; sMute += (tMute - sMute) * smC;
            if (tMute == 0.0f && sMute < 0.0005f) active = false;
            float out = f2 * env * velGain * sLvl * sMute;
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
        vals[(size_t)P(v, kDecay)] = std::min(std::max(p.decay, 100.0f), 2800.0f);
        vals[(size_t)P(v, kWidth)] = p.width;        vals[(size_t)P(v, kSwpSpd)] = std::min(std::max(p.swpSpd, 100.0f), 2450.0f);
        vals[(size_t)P(v, kSwpRng)] = p.dir == 2 ? p.swpRng : (p.dir == 1 ? -p.swpRng : 0.0f);   // bipolar: + pitch falls (patch 'Down'), - pitch rises (patch 'Up'), 0 Off
        vals[(size_t)P(v, kLfoSpd)] = p.lfoSpd;      vals[(size_t)P(v, kLfoDep)] = p.lfoDep;
        vals[(size_t)P(v, kLfoShp)] = (float)(p.lfoShp == 0 ? 0 : (p.lfoShp == 1 ? 2 : 1));   // patch: 0 Off, 1 Square, 2 Tri -> 0 Off, 2 Square, 1 Tri
        vals[(size_t)P(v, kSnH)] = p.sh ? 1.0f : 0.0f;
        vals[(size_t)P(v, kFade)] = p.sh ? 300.0f : 0.0f;       // S/H delay (ms)
    }

    void randomizeVoice(int v)   // musical ranges; Level, Pan, Mute, Solo, Send and Fine are left alone
    {
        const int shape = rnd() < 0.6f ? 0 : 1 + std::min(5, (int)(rnd() * 6.0f));   // 0 off, 1..6 tri/square/sine/saw up/saw down/noise
        set(P(v, kMode), (float)std::min(11, (int)(rnd() * 12.0f)));
        set(P(v, kTune), 40.0f * std::pow(30.0f, rnd()));   // 40 Hz - 1.2 kHz
        set(P(v, kDecay), 100.0f * std::pow(28.0f, rnd()));
        set(P(v, kWidth), 800.0f * std::pow(15.0f, rnd()));
        set(P(v, kSwpSpd), 100.0f * std::pow(24.5f, rnd()));
        { const int d = std::min(2, (int)(rnd() * 3.0f)); set(P(v, kSwpRng), d == 0 ? 0.0f : (d == 1 ? 1.0f : -1.0f) * 90.0f * rnd()); }
        set(P(v, kLfoShp), (float)shape);
        set(P(v, kLfoSpd), 0.4f * std::pow(162.5f, rnd()));
        set(P(v, kLfoDep), shape ? 40.0f * rnd() : 0.0f);
        set(P(v, kSnH), rnd() < 0.15f ? 1.0f : 0.0f);
    }

    // Per-block values that follow the knobs while a voice sounds.
    void refresh(int v)
    {
        Voice& x = voices_[v];
        x.tMute = audible(v) ? 1.0f : 0.0f;
        x.baseHz = get(P(v, kTune)) * std::exp2(get(P(v, kFine)) * (1.0f / 1200.0f));
        const float fc = get(P(v, kWidth));
        x.filtG = 1.0f - std::exp(-kTwoPi * fc / sr_);
        x.lfoHz = getBool(P(v, kLfoSync)) ? bpm_ * (1.0f / 60.0f) / kLfoDivBeats[lfoDivIndex(getNormalised(P(v, kLfoSpd)))] : get(P(v, kLfoSpd));
        {   // Karplus-Strong loop: brightness from Width, string decay from Decay
            const float t = std::min(1.0f, std::max(0.0f, std::log2(fc / 100.0f) * (1.0f / 6.9069f)));
            x.ksA = 0.2f + 0.8f * t;
            x.ksK = -6.9078f / (1.5f * 0.001f * get(P(v, kDecay)) * sr_);
        }
        x.lfoDepth = get(P(v, kLfoDep)) * 0.01f;
        x.lfoShape = getInt(P(v, kLfoShp));   // 0 Off, 1 Tri, 2 Square, 3 Sine, 4 SawUp, 5 SawDn
        x.snhOn = getBool(P(v, kSnH));
        x.tLvl = get(P(v, kLevel)) * 0.01f;
        const float pan = get(P(v, kPan)) * 0.01f;
        const float a = (pan + 1.0f) * kPi * 0.25f;
        x.tGl = std::cos(a); x.tGr = std::sin(a);
        x.tSend = get(P(v, kSend)) * 0.01f;
        x.tRev = get(P(v, kRevSend)) * 0.01f;
    }

    float decayCoef(float ms) const { return std::exp(-6.9078f / (0.001f * ms * sr_)); }

    // Mute and Solo accumulate: muted voices are silent; if any voice has Solo on,
    // only the voices with Solo on are heard (several can be soloed at once).
    bool audible(int v) const
    {
        return !getBool(P(v, kMute)) && (!anySolo_ || getBool(P(v, kSolo)));
    }

    void trigger(int v, int vel)
    {
        if (!audible(v)) return;
        Voice& x = voices_[v];
        refresh(v);
        x.mode = 11 - getInt(P(v, kMode));         // parameter index 0..11 = L..A
        const float velF = (float)vel / 127.0f;
        const float rng = get(P(v, kSwpRng));             // bipolar: + (UP, slider top) pitch starts high and falls, - starts low and rises, ~0 Off
        const float sgn = rng > 0.5f ? 1.0f : (rng < -0.5f ? -1.0f : 0.0f);
        x.sweepOct = (x.mode == 3) ? sgn * (0.2f + 3.3f * velF)     // D: sweep follows trigger strength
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
        {   // S/H: modulation starts after Delay ms (0..1400) and then fades in over min(450, 30% of the delay) ms
            const float dly = std::min(1400.0f, std::max(0.0f, get(P(v, kFade))));
            const float fadeMs = std::min(450.0f, dly * 0.3f);
            x.shDelayS = dly * 0.001f * sr_;
            x.shGain = 0.0f; x.shInc = 1.0f / std::max(1.0f, fadeMs * 0.001f * sr_);
        }
        x.pmY = 0.0f; x.incS = 0.0f; x.hpLp = x.hpLp2 = 0.0f;
        for (int k = 0; k < 6; ++k) x.mph[k] = 0.17f * (float)k;
        x.hpG = 1.0f - std::exp(-kTwoPi * std::min(9500.0f, 4500.0f + 3.5f * x.baseHz) / sr_);
        if (x.mode == 11)       // Karplus-Strong exciter: a noise burst one period long (the lowest pitch of a sweep), brighter with velocity
        {
            std::fill(x.ks, x.ks + 4096, 0.0f);
            const float f0 = std::max(5.0f, x.baseHz * std::exp2(std::min(0.0f, x.sweepOct)));
            const int len = std::min(4000, std::max(8, (int)(sr_ / f0)));
            const float bright = 0.25f + 0.75f * velF;
            float lp = 0.0f;
            for (int k = 0; k < len; ++k) { lp += bright * (x.noise() - lp); x.ks[k] = lp * 1.8f; }
            x.ksW = len & 4095; x.ksLp = 0.0f;
        }
        x.f1 = x.f2 = 0.0f;
        // S&H clock (shPh/shSemi) free-runs: it is not reset on trigger
        x.active = true;
    }

    void handleMidi(const mpc::MidiEvent& ev)
    {
        if (ev.isNoteOn())
        {
            const int v = ev.note() - baseNote_;
            if (v >= 0 && v < kVoices) trigger(v, ev.velocity());
        }
        else if (ev.isAllNotesOff())
        {
            for (auto& x : voices_) x.active = false;
        }
    }

    void render(float* L, float* R, int from, int to)
    {
        const float invSr = 1.0f / sr_;
        for (int v = 0; v < kVoices; ++v)
        {
            Voice& x = voices_[v];
            if (!x.active) continue;
            for (int i = from; i < to && x.active; ++i)
            {
                const float y = x.process(invSr);
                const float ay = std::fabs(y); if (ay > x.peak) x.peak = ay;
                L[i] += y * x.sGl;
                if (R != L) R[i] += y * x.sGr;
                sendL_[i] += y * x.sGl * x.sSend;
                sendR_[i] += y * x.sGr * x.sSend;
                revL_[i] += y * x.sGl * x.sRev;
                revR_[i] += y * x.sGr * x.sRev;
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
        const float fb = get(kEchoFb) * 0.01f * 0.95f;
        // Damp (same idea as the reverb's): negative = low-pass (repeats get darker), positive = high-pass (repeats get thinner)
        const float dv = get(kEchoDamp) * 0.01f;
        const float gLP = dv < -0.005f ? 1.0f - std::exp(-kTwoPi * 16000.0f * std::pow(0.03f, -dv) / sr_) : 1.0f;     // 16 kHz .. 480 Hz
        const float gHP = dv > 0.005f ? 1.0f - std::exp(-kTwoPi * 40.0f * std::pow(37.5f, dv) / sr_) : 0.0f;          // 40 Hz .. 1.5 kHz

        for (int i = 0; i < n; ++i)
        {
            dlSmooth_ += (target - dlSmooth_) * 0.0008f;
            const float yl = delayL_.read(dlSmooth_);
            const float yr = delayR_.read(dlSmooth_);
            lpL_ += gLP * (yl - lpL_);
            lpR_ += gLP * (yr - lpR_);
            hpL_ += gHP * (lpL_ - hpL_);
            hpR_ += gHP * (lpR_ - hpR_);
            const float fl = lpL_ - hpL_, fr = lpR_ - hpR_;
            const float inL = sendL_[i], inR = sendR_[i];
            delayL_.write(0.5f * (inL + inR) + fr * fb);      // ping-pong is always on
            delayR_.write(fl * fb);
            L[i] += yl * ret;
            if (R != L) R[i] += yr * ret;
        }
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
            if (e > 1.0e-7f) revHold_ = (int)((rt + 0.7f) * sr_);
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
                const float pre = 1.0f + sat * 24.0f;        // up to +28 dB of drive
                const float post = 1.0f / std::pow(pre, 0.55f);
                const float k = 1.4142f * std::pow(0.045f, res);
                const bool useSat = sat >= 0.005f;
                const float cfb = 0.3f + 0.67f * res, cnorm = std::sqrt(1.0f - cfb * cfb);
                for (int i = 0; i < n; ++i)
                {
                    lfc_ += (lt - lfc_) * 0.004f;
                    const float fc = std::min(std::exp2(lfc_), 0.45f * sr_);
                    float xl = L[i], xr = R[i];
                    if (useSat) { xl = softClip(xl * pre) * post; xr = softClip(xr * pre) * post; }
                    if (type == 5)
                    {
                        const float dly = std::min(8000.0f, std::max(2.5f, sr_ / fc));
                        L[i] = comb_.tick(0, xl, dly, cfb, cnorm);
                        R[i] = comb_.tick(1, xr, dly, cfb, cnorm);
                        continue;
                    }
                    const float g = std::tan(kPi * fc / sr_);
                    const float a1 = 1.0f / (1.0f + g * (g + k)), a2 = g * a1, a3 = g * a2;
                    float yl = filt_.tick(0, xl, a1, a2, a3, k, svf), yr = filt_.tick(1, xr, a1, a2, a3, k, svf);
                    if (two)    // 24 dB/oct: a second, non-resonant 12 dB stage
                    {
                        const float kb = 1.4142f, b1 = 1.0f / (1.0f + g * (g + kb)), b2 = g * b1, b3 = g * b2;
                        yl = filt2_.tick(0, yl, b1, b2, b3, kb, svf); yr = filt2_.tick(1, yr, b1, b2, b3, kb, svf);
                    }
                    L[i] = yl; R[i] = yr;
                }
            }
        }
        // 2) glitch: time-stretch + stutter, shuffler, sample-rate reducer + gate
        {
            const float beatS = 60.0f / bpm * sr_;
            const float ts = get(kGlRetrig) * 0.01f;
            if (ts > 0.001f)
            {
                if (!stretch_.active) { stretch_.active = true; stretch_.hop = 0; stretch_.on[0] = stretch_.on[1] = false; stretch_.rp = (double)stretch_.wa - 300.0; }
                stretch_.process(L, R, tsL_.data() + 0, tsR_.data() + 0, n, ts, std::min(100000.0f, std::max(4410.0f, beatS)));
                // stutter from 50% up: slice 1/4. (slow) .. 1/64T (fast), taken from the stretched signal
                int div = 0;
                if (ts >= 0.5f) div = 1 + std::min(kNRetrig - 2, (int)((ts - 0.5f) * 2.0f * (float)(kNRetrig - 1)));
                retrig_.wetTarget = 1.0f; retrig_.refresh = (int)beatS;      // beat repeat: a fresh slice is grabbed every beat
                float* sl = tsL_.data(); float* sr = tsR_.data();
                // tsL_/tsR_ hold the DRY copy in L/R and the stretched signal here: swap roles for the stutter
                retrig_.process(sl, sr, n, div, kRetBeats[div] * beatS);
                const float wet = (0.35f + 0.5f * ts) * std::min(1.0f, ts / 0.03f);
                for (int i = 0; i < n; ++i) { L[i] = L[i] * (1.0f - wet) + sl[i] * wet; R[i] = R[i] * (1.0f - wet) + sr[i] * wet; }
            }
            else
            {
                if (stretch_.active) { stretch_.active = false; }
                stretch_.process(L, R, tsL_.data(), tsR_.data(), n, 0.0f, 4410.0f);        // keep recording
                retrig_.refresh = 0; retrig_.process(L, R, n, 0, beatS);
            }
            shuf_.process(L, R, n, get(kGlShuf) * 0.01f, beatS);
            const float cr = get(kGlCrush) * 0.01f;
            if (cr > 0.005f)
            {
                // from 50% up the reducer also gates the sound: 1/8 .. 1/32 (regular, dotted, triplet)
                static const float kGate[7] = {0.5f, 0.375f, 1.0f / 3.0f, 0.25f, 0.1875f, 1.0f / 6.0f, 0.125f};
                float gb = 0.0f;
                if (cr >= 0.5f) gb = kGate[std::min(6, (int)((cr - 0.5f) * 2.0f * 7.0f))];
                const double g0 = ppqOk_ && gb > 0.0f ? std::fmod(ppq_ / (double)gb, 1.0) : 0.0;
                if (ppqOk_ || gb <= 0.0f) crush_.process(L, R, n, sr_ * std::pow(300.0f / sr_, cr), sr_, gb, bpm, g0);
                else crush_.process(L, R, n, sr_ * std::pow(300.0f / sr_, cr), sr_, gb, bpm, crush_.gph);   // transport stopped: free-running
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
    Stretcher stretch_;
    std::vector<float> tsL_, tsR_;
    double ppq_ = 0.0; bool ppqOk_ = false;
    Shuffler  shuf_;
    Crusher   crush_;
    GlitchComp comp_;
    int       lastType_ = 0;
    float     hpL_ = 0.0f, hpR_ = 0.0f, bpm_ = 120.0f;
    // presets
    std::mutex slotMx_;
    std::vector<float> slots_[kNUser];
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
    Voice voices_[kVoices];
    std::atomic<uint8_t> pendingReset_[kVoices];   // bit 0: Random
    bool anySolo_ = false;
    DelayLine delayL_, delayR_;
    float sendL_[kMaxBlock], sendR_[kMaxBlock], revL_[kMaxBlock], revR_[kMaxBlock];
    int revHold_ = 0;
};

MPC_PLUGIN_ENTRY(Syncutor)
