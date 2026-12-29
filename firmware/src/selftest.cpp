#include "selftest.h"
#include <math.h>
#include <stdlib.h>
#include <string.h>
#ifdef ARDUINO
#include <esp_heap_caps.h>
#endif

// Data lines: a line that never toggled is unchecked (red); one that toggles but has
// not yet been seen differing from each neighbour (bit index +-1) may be shorted to it
// (yellow); otherwise OK (green). The higher lines need a large signal: D8..D10 only
// differ from each other once the codes leave mid-scale +-256.
//
// Tone: the strongest few peaks of a coarse DFT are candidates; each is refined and a
// sine (+DC) is fitted by least squares for the codes as captured and with each pair
// of nearby lines swapped back. A swapped pair shows as a large SINAD gain. The
// candidates matter: with a swapped pair the 2nd harmonic may beat the fundamental.

namespace selftest {

static Result s_res;
static bool s_toggled[12];
static bool s_differs[12];   // line b seen differing from line b + 1

static const int MAX_DIST = 4;   // swapped pairs are looked for up to 4 lines apart
static const int NCAND = 3;

void reset()
{
    memset(&s_res, 0, sizeof(s_res));
    memset(s_toggled, 0, sizeof(s_toggled));
    memset(s_differs, 0, sizeof(s_differs));
    s_res.swap_a = s_res.swap_b = -1;
}

const Result &result() { return s_res; }

static inline int swapBits(int c, int a, int b)
{
    if (a < 0) return c;
    int d = ((c >> a) ^ (c >> b)) & 1;
    return c ^ ((d << a) | (d << b));
}

// |DFT|^2 of x (mean removed) at w rad/sample (Goertzel, any w)
static float power(const float *x, int n, float w)
{
    float k = 2 * cosf(w), s1 = 0, s2 = 0;
    for (int i = 0; i < n; i++) {
        float s0 = x[i] + k * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    return s1 * s1 + s2 * s2 - k * s1 * s2;
}

struct Fit {
    float amp, sinad_db, resid;   // resid: mean square residual
};

// least-squares sine + DC at w for the codes with lines a, b swapped (a < 0: none)
static Fit fitSine(const uint16_t *codes, int n, float w, int a, int b)
{
    // Gram matrix and projections, basis cos, sin, 1 (recurrence, renormalised)
    // float sums over blocks of 256 samples, added up in double (double is slow on
    // the ESP32-S3: no FPU for it)
    double scc = 0, sss = 0, scs = 0, sc = 0, ss = 0, by_c = 0, by_s = 0, by = 0, e = 0;
    float c = 1, s = 0, cw = cosf(w), sw = sinf(w);
    for (int i0 = 0; i0 < n; i0 += 256) {
        float fcc = 0, fss = 0, fcs = 0, fc = 0, fs_ = 0, fyc = 0, fys = 0, fy = 0, fe = 0;
        int i1 = i0 + 256 < n ? i0 + 256 : n;
        for (int i = i0; i < i1; i++) {
            float y = (float)(swapBits(codes[i], a, b) - 2048);
            fcc += c * c; fss += s * s; fcs += c * s; fc += c; fs_ += s;
            fyc += y * c; fys += y * s; fy += y; fe += y * y;
            float t = c * cw - s * sw;
            s = s * cw + c * sw;
            c = t;
        }
        float m = 1.5f - 0.5f * (c * c + s * s);   // keep |(c, s)| = 1
        c *= m; s *= m;
        scc += fcc; sss += fss; scs += fcs; sc += fc; ss += fs_;
        by_c += fyc; by_s += fys; by += fy; e += fe;
    }
    // solve G k = b (3x3, Cramer)
    double g[3][3] = {{scc, scs, sc}, {scs, sss, ss}, {sc, ss, (double)n}};
    double v[3] = {by_c, by_s, by};
    auto det3 = [](double m[3][3]) {
        return m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1]) - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0]) +
               m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    };
    double d = det3(g), k[3];
    Fit f = {0, -99, 0};
    if (fabs(d) < 1e-9) return f;
    for (int j = 0; j < 3; j++) {
        double m[3][3];
        memcpy(m, g, sizeof(m));
        for (int r = 0; r < 3; r++) m[r][j] = v[r];
        k[j] = det3(m) / d;
    }
    double resid = e - (k[0] * v[0] + k[1] * v[1] + k[2] * v[2]);
    if (resid < 1e-6 * n) resid = 1e-6 * n;
    f.amp = (float)sqrt(k[0] * k[0] + k[1] * k[1]);
    f.resid = (float)(resid / n);
    f.sinad_db = 10 * log10f(f.amp * f.amp / 2 / f.resid);
    return f;
}

void feed(const uint16_t *codes, int n, double fs)
{
    if (n < 256) return;
    s_res.captures++;
    const float ka = s_res.captures == 1 ? 1.0f : 0.3f;   // smoothing of the averaged values

    // ---- data lines ----
    int tog = 0, diff = 0, lo = 4095, hi = 0;
    long sum = 0;
    for (int i = 0; i < n; i++) {
        int c = codes[i];
        if (i) tog |= c ^ codes[i - 1];
        diff |= (c ^ (c >> 1)) & 0x7FF;   // bit b: line b differs from line b + 1
        sum += c;
        if (c < lo) lo = c;
        if (c > hi) hi = c;
    }
    for (int b = 0; b < 12; b++) {
        if (tog & (1 << b)) s_toggled[b] = true;
        if (b < 11 && (diff & (1 << b))) s_differs[b] = true;
    }
    for (int b = 0; b < 12; b++) {
        bool ok = (b == 0 || s_differs[b - 1]) && (b == 11 || s_differs[b]);
        s_res.line[b] = !s_toggled[b] ? LINE_UNCHECKED : ok ? LINE_OK : LINE_ACTIVE;
    }

    s_res.clip = lo == 0 || hi == 4095;

    // ---- symmetry around the working point ----
    float mean = (float)sum / n;
    s_res.dc += ka * ((mean - 2048) - s_res.dc);
    s_res.peak_pos += ka * ((hi - mean) - s_res.peak_pos);
    s_res.peak_neg += ka * ((mean - lo) - s_res.peak_neg);
    float pm = (s_res.peak_pos + s_res.peak_neg) / 2;
    s_res.asym_pct = pm > 0 ? 100 * (s_res.peak_pos - s_res.peak_neg) / pm : 0;

    // ---- tone ----
    static float *x = nullptr;   // 16 KB: PSRAM on the ESP32 (internal RAM is scarce)
    if (!x) {
#ifdef ARDUINO
        x = (float *)heap_caps_malloc(4096 * sizeof(float), MALLOC_CAP_SPIRAM);
#else
        x = (float *)malloc(4096 * sizeof(float));
#endif
        if (!x) return;
    }
    int m = n > 4096 ? 4096 : n;
    double ac = 0;
    for (int i = 0; i < m; i++) {
        x[i] = codes[i] - mean;
        ac += (double)x[i] * x[i];
    }
    ac /= m;
    // coarse: 1024-sample DFT bins, the NCAND largest local maxima
    const int nc = m < 1024 ? m : 1024;
    float cand_w[NCAND] = {0}, cand_p[NCAND] = {0};
    float prev2 = 0, prev1 = 0;
    for (int k = 2; k <= nc / 2; k++) {
        float p = k < nc / 2 ? power(x, nc, 2 * (float)M_PI * k / nc) : 0;
        int kk = k - 1;   // prev1 is bin kk: a local maximum?
        if (kk >= 3 && prev1 > prev2 && prev1 >= p) {
            for (int j = 0; j < NCAND; j++) {
                if (prev1 > cand_p[j]) {
                    for (int q = NCAND - 1; q > j; q--) { cand_p[q] = cand_p[q - 1]; cand_w[q] = cand_w[q - 1]; }
                    cand_p[j] = prev1;
                    cand_w[j] = 2 * (float)M_PI * kk / nc;
                    break;
                }
            }
        }
        prev2 = prev1;
        prev1 = p;
    }
    // refine each candidate on the whole capture (golden section over +-1 coarse bin)
    for (int j = 0; j < NCAND; j++) {
        if (cand_p[j] <= 0) continue;
        float a = cand_w[j] - 2 * (float)M_PI / nc, b = cand_w[j] + 2 * (float)M_PI / nc;
        const float g = 0.618034f;
        float c1 = b - g * (b - a), c2 = a + g * (b - a);
        float p1 = power(x, m, c1), p2 = power(x, m, c2);
        for (int it = 0; it < 24; it++) {
            if (p1 > p2) { b = c2; c2 = c1; p2 = p1; c1 = b - g * (b - a); p1 = power(x, m, c1); }
            else         { a = c1; c1 = c2; p1 = p2; c2 = a + g * (b - a); p2 = power(x, m, c2); }
        }
        cand_w[j] = (a + b) / 2;
    }
    // fits: each candidate, as wired and with each nearby pair swapped
    Fit best_wired = {0, -99, 0}, best = {0, -99, 0};
    float best_w = 0, wired_w = 0;
    int ba = -1, bb = -1;
    for (int j = 0; j < NCAND; j++) {
        if (cand_p[j] <= 0) continue;
        Fit f = fitSine(codes, m, cand_w[j], -1, -1);
        if (f.sinad_db > best_wired.sinad_db) { best_wired = f; wired_w = cand_w[j]; }
        if (f.sinad_db > best.sinad_db) { best = f; best_w = cand_w[j]; ba = bb = -1; }
        for (int a = 0; a < 12; a++) {
            if (!(tog & (1 << a))) continue;
            for (int b = a + 1; b < 12 && b <= a + MAX_DIST; b++) {
                if (!(tog & (1 << b))) continue;
                Fit fs2 = fitSine(codes, m, cand_w[j], a, b);
                if (fs2.sinad_db > best.sinad_db) { best = fs2; best_w = cand_w[j]; ba = a; bb = b; }
            }
        }
    }
    // a tone: a sine of at least 4 LSB holding most of the AC power
    bool tone = best_wired.amp >= 4 && best_wired.amp * best_wired.amp / 2 > 0.5 * ac;
    bool swap = ba >= 0 && best.amp >= 4 && best.sinad_db - best_wired.sinad_db > 6;
    if (swap) {
        s_res.swap_a = (int8_t)ba;
        s_res.swap_b = (int8_t)bb;
        s_res.swap_gain_db = best.sinad_db - best_wired.sinad_db;
        // describe the tone as it would be with the lines right
        tone = true;
        best_wired = best;
        wired_w = best_w;
        ba = bb = -1;
    } else {
        s_res.swap_a = s_res.swap_b = -1;
        s_res.swap_gain_db = 0;
    }
    s_res.tone = tone;
    if (tone) {
        int sa = swap ? s_res.swap_a : -1, sb = swap ? s_res.swap_b : -1;
        if (swap)   // the harmonics of the corrected codes
            for (int i = 0; i < m; i++) x[i] = swapBits(codes[i], sa, sb) - 2048 - (mean - 2048);
        float w = wired_w;
        float a1 = best_wired.amp;
        float h2 = 2 * sqrtf(power(x, m, fmodf(2 * w, 2 * (float)M_PI))) / m;
        float h3 = 2 * sqrtf(power(x, m, fmodf(3 * w, 2 * (float)M_PI))) / m;
        float noise2 = best_wired.resid - (h2 * h2 + h3 * h3) / 2;
        s_res.tone_hz = w / (2 * M_PI) * fs;
        s_res.tone_dbfs = 20 * log10f(a1 / 2048);
        s_res.sinad_db += ka * (best_wired.sinad_db - s_res.sinad_db);
        s_res.h2_dbc += ka * (20 * log10f(h2 / a1 + 1e-9f) - s_res.h2_dbc);
        s_res.h3_dbc += ka * (20 * log10f(h3 / a1 + 1e-9f) - s_res.h3_dbc);
        s_res.noise_lsb += ka * (sqrtf(noise2 > 0 ? noise2 : 0) - s_res.noise_lsb);
    } else {
        s_res.noise_lsb += ka * ((float)sqrt(ac) - s_res.noise_lsb);
    }
}

}
