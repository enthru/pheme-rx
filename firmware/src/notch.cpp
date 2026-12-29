#include "notch.h"
#include "dsp.h"
#include <math.h>
#include <string.h>
#include <algorithm>

#ifdef ARDUINO
#include <esp_attr.h>
#define HOT IRAM_ATTR
#else
#define HOT
#endif

static const float FS = 48000.0f, FS_DEC = 12000.0f;
static const float BIN = FS_DEC / 512;              // 23.4 Hz
static const float NOTCH_BW = 25.0f;                // -3 dB width, Hz
static const float R = 1.0f - 3.14159265f * NOTCH_BW / FS;
static const float MATCH_HZ = 15.0f;                // a peak continues a track within this
static const int   STEADY_FRAMES = 20;              // ~0.85 s

void AutoNotch::begin()
{
    for (int i = 0; i < N; i++) {
        float x = 2 * 3.14159265f * i / N;
        win_[i] = 0.35875f - 0.48829f * cosf(x) + 0.14128f * cosf(2 * x) - 0.01168f * cosf(3 * x);
    }
    setEnabled(false);
}

void AutoNotch::setEnabled(bool on)
{
    if (on == on_) return;
    on_ = on;
    memset(tr_, 0, sizeof(tr_));
    memset(nt_, 0, sizeof(nt_));
    acc_ = 0; acc_n_ = 0; buf_n_ = 0;
}

void AutoNotch::setBandHz(float hz) { band_hz_ = std::min(hz, 5500.0f); }

int AutoNotch::active() const
{
    int k = 0;
    for (const Notch &n : nt_) k += n.on;
    return k;
}

float AutoNotch::freq(int i) const
{
    if (i < 0 || i >= MAX_NOTCH || !nt_[i].on) return 0;
    return acosf(nt_[i].c) * FS / (2 * 3.14159265f);
}

void AutoNotch::analyse()
{
    for (int i = 0; i < N; i++) {
        fft_[2 * i] = buf_[i] * win_[i];
        fft_[2 * i + 1] = 0;
    }
    fft_complex(fft_, N);
    const int kmin = 7, kmax = std::min(N / 2 - 6, (int)(band_hz_ / BIN));
    if (kmax <= kmin + 8) return;
    for (int k = kmin - 5; k <= kmax + 5; k++) {
        float p = fft_[2 * k] * fft_[2 * k] + fft_[2 * k + 1] * fft_[2 * k + 1];
        pdb_[k] = 10 * log10f(p + 1e-20f);
    }
    float tmp[N / 2];
    int m = kmax - kmin + 1;
    memcpy(tmp, &pdb_[kmin], m * sizeof(float));
    std::nth_element(tmp, tmp + m / 2, tmp + m);
    float med = tmp[m / 2];

    // peaks: local maxima, 15 dB over the median, narrow (a line, not a hump)
    struct Peak { float f, db; };
    Peak pk[MAX_TRACK];
    int np = 0;
    for (int k = kmin; k <= kmax; k++) {
        float b = pdb_[k];
        if (b < med + 15 || b <= pdb_[k - 1] || b < pdb_[k + 1]) continue;
        // narrow on at least one side (a speech harmonic may sit next to it on the other)
        if (b - pdb_[k - 3] < 8 && b - pdb_[k + 3] < 8) continue;
        float a = pdb_[k - 1], c = pdb_[k + 1];
        float den = a - 2 * b + c;
        float d = den < 0 ? 0.5f * (a - c) / den : 0;
        Peak p = {(k + d) * BIN, b};
        if (np < MAX_TRACK) pk[np++] = p;
        else {   // keep the strongest
            int w = 0;
            for (int i = 1; i < np; i++) if (pk[i].db < pk[w].db) w = i;
            if (p.db > pk[w].db) pk[w] = p;
        }
    }

    // match peaks to tracks, closest pairs first (a strong speech harmonic next to a
    // tone must not take over the tone's track)
    bool hit[MAX_TRACK] = {}, used_pk[MAX_TRACK] = {};
    for (;;) {
        int bp = -1, bt = -1;
        float bd = MATCH_HZ;
        for (int i = 0; i < np; i++) {
            if (used_pk[i]) continue;
            for (int t = 0; t < MAX_TRACK; t++) {
                if (!tr_[t].used || hit[t]) continue;
                float d = fabsf(tr_[t].f - pk[i].f);
                if (d < bd) { bd = d; bp = i; bt = t; }
            }
        }
        if (bp < 0) break;
        Track &t = tr_[bt];
        hit[bt] = used_pk[bp] = true;
        bool steady = bd < 5 && fabsf(pk[bp].db - t.db) < 8;
        t.steady = steady ? t.steady + 1 : std::max(0, t.steady - 4);
        t.f += (pk[bp].f - t.f) * 0.3f;
        t.db += (pk[bp].db - t.db) * 0.3f;
        t.age++;
        t.miss = 0;
    }
    // new tracks for the rest, strongest first
    std::sort(pk, pk + np, [](const Peak &x, const Peak &y) { return x.db > y.db; });
    for (int i = 0; i < np; i++) {
        bool taken = false;
        for (int t = 0; t < MAX_TRACK; t++) taken |= tr_[t].used && fabsf(tr_[t].f - pk[i].f) < MATCH_HZ;
        if (taken) continue;
        int slot = -1;
        for (int t = 0; t < MAX_TRACK && slot < 0; t++) if (!tr_[t].used) slot = t;
        if (slot < 0) break;
        tr_[slot] = {true, pk[i].f, pk[i].db, 1, 0, 0};
        hit[slot] = true;
    }
    for (int t = 0; t < MAX_TRACK; t++) {
        if (!tr_[t].used || hit[t]) continue;
        // a notched tone may hide under speech for a moment: more patience
        bool notched = false;
        for (const Notch &n : nt_) notched |= n.on && n.track == t;
        if (++tr_[t].miss > (notched ? 12 : 6)) tr_[t].used = false;
        tr_[t].steady = std::max(0, tr_[t].steady - 2);
    }

    // notches follow their tracks; steady tracks get a free notch
    for (int i = 0; i < MAX_NOTCH; i++) {
        Notch &n = nt_[i];
        if (!n.on) continue;
        if (n.track < 0 || !tr_[n.track].used) { n.track = -1; continue; }   // fades out
        n.c_t = cosf(2 * 3.14159265f * tr_[n.track].f / FS);
    }
    for (int t = 0; t < MAX_TRACK; t++) {
        if (!tr_[t].used || tr_[t].steady < STEADY_FRAMES) continue;
        bool taken = false;
        for (const Notch &n : nt_) taken |= n.on && n.track == t;
        if (taken) continue;
        for (Notch &n : nt_) {
            if (n.on) continue;
            float f = tr_[t].f;
            n = {};
            n.on = true;
            n.track = t;
            n.c = n.c_t = cosf(2 * 3.14159265f * f / FS);
            break;
        }
    }
}

HOT void AutoNotch::process(float *x, int n)
{
    if (!on_) return;
    // detection input: 4-sample average -> 12 kS/s
    for (int s = 0; s < n; s++) {
        acc_ += x[s];
        if (++acc_n_ == DEC) {
            buf_[buf_n_++] = acc_ * (1.0f / DEC);
            acc_ = 0; acc_n_ = 0;
            if (buf_n_ == N) { analyse(); buf_n_ = 0; }
        }
    }
    const float r2 = R * R, fade = 1.0f / 960;   // 20 ms
    for (Notch &nt : nt_) {
        if (!nt.on) continue;
        bool fading = nt.track < 0;
        // the frequency follows the track (sub-Hz accurate) smoothly, a step per block
        nt.c += (nt.c_t - nt.c) * 0.1f;
        const float c2 = 2 * nt.c, rc2 = 2 * R * nt.c;
        float y1 = nt.y1, y2 = nt.y2, mix = nt.mix;
        for (int s = 0; s < n; s++) {
            // zeros on the unit circle at +-w, poles just inside them
            float y = x[s] + rc2 * y1 - r2 * y2;
            float e = y - c2 * y1 + y2;
            y2 = y1;
            y1 = y;
            mix += fading ? -fade : fade;
            mix = mix < 0 ? 0 : mix > 1 ? 1 : mix;
            x[s] += (e - x[s]) * mix;
        }
        if (!(fabsf(y1) < 1e6f)) y1 = y2 = 0;   // never blow up
        nt.y1 = y1; nt.y2 = y2; nt.mix = mix;
        if (fading && mix <= 0) nt.on = false;
    }
}

#ifndef ARDUINO
#include <stdio.h>
void AutoNotch::dump() const
{
    for (const Track &t : tr_)
        if (t.used) printf("        track %.1f Hz %.1f dB age %d steady %d miss %d\n", t.f, t.db, t.age, t.steady, t.miss);
}
#else
void AutoNotch::dump() const {}
#endif
