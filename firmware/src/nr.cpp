#include "nr.h"
#include "dsp.h"
#include <math.h>
#include <string.h>
#include <algorithm>

#ifdef ESP_PLATFORM
#include <esp_attr.h>
#include "dsps_fft2r.h"
#define HOT IRAM_ATTR
#else
#define HOT
#endif

static const float PI_F = 3.14159265f;

// ---------------- complex FFT, in place, interleaved ----------------
static HOT void cfft(float *d, int m, bool inverse)
{
    if (inverse)
        for (int i = 0; i < m; i++) d[2 * i + 1] = -d[2 * i + 1];
#ifdef ESP_PLATFORM
    dsps_fft2r_fc32(d, m);
    dsps_bit_rev_fc32(d, m);
#else
    fft_complex(d, m);
#endif
    if (inverse) {
        float k = 1.0f / m;
        for (int i = 0; i < m; i++) { d[2 * i] *= k; d[2 * i + 1] *= -k; }
    }
}

// ---------------- real FFT ----------------
void RealFft::begin()
{
#ifdef ESP_PLATFORM
    static bool init = false;   // twiddle table shared by all esp-dsp FFTs (up to 1024)
    if (!init) { dsps_fft2r_init_fc32(nullptr, 1024); init = true; }
#endif
    for (int k = 0; k <= M; k++) {
        tc_[k] = cosf(2 * PI_F * k / N);
        ts_[k] = -sinf(2 * PI_F * k / N);
    }
}

HOT void RealFft::forward(const float *x, float *X)
{
    memcpy(z_, x, sizeof(z_));   // z[n] = x[2n] + j x[2n+1]
    cfft(z_, M, false);
    for (int k = 0; k <= M; k++) {
        int a = k % M, b = (M - k) % M;
        float zr = z_[2 * a], zi = z_[2 * a + 1];
        float cr = z_[2 * b], ci = -z_[2 * b + 1];       // conj(Z[M-k])
        float er = 0.5f * (zr + cr), ei = 0.5f * (zi + ci);
        float dr = 0.5f * (zr - cr), di = 0.5f * (zi - ci);
        float orr = di, oi = -dr;                        // O = -j (Zk - Zc) / 2
        X[2 * k]     = er + tc_[k] * orr - ts_[k] * oi;  // + W^k O
        X[2 * k + 1] = ei + tc_[k] * oi + ts_[k] * orr;
    }
}

HOT void RealFft::inverse(const float *X, float *x)
{
    for (int k = 0; k < M; k++) {
        float xr = X[2 * k], xi = X[2 * k + 1];
        float cr = X[2 * (M - k)], ci = -X[2 * (M - k) + 1];   // conj(X[M-k])
        float er = 0.5f * (xr + cr), ei = 0.5f * (xi + ci);
        float dr = 0.5f * (xr - cr), di = 0.5f * (xi - ci);
        // O = D * W^-k
        float orr = dr * tc_[k] + di * ts_[k], oi = di * tc_[k] - dr * ts_[k];
        z_[2 * k]     = er - oi;   // Z = E + j O
        z_[2 * k + 1] = ei + orr;
    }
    cfft(z_, M, true);
    memcpy(x, z_, sizeof(z_));
}

// ---------------- spectral noise reduction ----------------
// Fast exp / log (relative error ~2e-5 / abs ~1e-4): libm's take ~280 cycles on the
// ESP32-S3, these ~25.
static inline float fexp(float x)
{
    if (x < -87) return 0;
    if (x > 88) x = 88;
    float t = x * 1.44269504f;                // 2^t
    float fi = floorf(t), f = t - fi;
    // 2^f on [0, 1), degree 5
    float p = 1 + f * (0.69314718f + f * (0.24022650f + f * (0.05550411f + f * (0.00961813f + f * 0.00133336f))));
    union { float f; int32_t i; } u = {p};
    u.i += (int32_t)fi << 23;
    return u.f;
}
static inline float flog(float x)
{
    union { float f; int32_t i; } u = {x};
    int e = ((u.i >> 23) & 255) - 127;
    u.i = (u.i & 0x007FFFFF) | 0x3F800000;     // m in [1, 2)
    float m = u.f;
    if (m > 1.41421356f) { m *= 0.5f; e++; }
    float z = (m - 1) / (m + 1), z2 = z * z;   // ln m = 2 atanh z
    float l = 2 * z * (1 + z2 * (0.33333333f + z2 * (0.2f + z2 * 0.14285714f)));
    return l + e * 0.69314718f;
}

// exponential integral E1(v), v > 0 (Abramowitz & Stegun 5.1.53 / 5.1.56)
static inline float expint1(float v)
{
    if (v < 1e-6f) v = 1e-6f;
    if (v < 1) {
        return -0.57721566f - flog(v) + v * (0.99999193f + v * (-0.24991055f + v * (0.05519968f +
               v * (-0.00976004f + v * 0.00107857f))));
    }
    if (v > 30) return 0;
    float n = v * v + 2.334733f * v + 0.250621f, d = v * (v * v + 3.330657f * v + 1.681534f);
    return fexp(-v) * n / d;
}

// Kaiser-windowed sinc, unity DC gain
static void kaiser_lowpass(float *h, int n, float cutoff, float beta)
{
    auto i0 = [](float x) {
        float sum = 1, term = 1, q = x * x / 4;
        for (int k = 1; k < 30; k++) { term *= q / (k * k); sum += term; }
        return sum;
    };
    float m = (n - 1) * 0.5f, sum = 0;
    for (int i = 0; i < n; i++) {
        float t = i - m, r = t / m;
        float sn = t == 0 ? 2 * cutoff : sinf(2 * PI_F * cutoff * t) / (PI_F * t);
        h[i] = sn * i0(beta * sqrtf(std::max(0.0f, 1 - r * r))) / i0(beta);
        sum += h[i];
    }
    for (int i = 0; i < n; i++) h[i] /= sum;
}

void SpectralNR::begin()
{
    fft_.begin();
    for (int i = 0; i < N; i++) win_[i] = 0.5f * (1 - cosf(2 * PI_F * i / N));   // periodic Hann
    // pass to 4.6 kHz, -60 dB from 6 kHz (the 12k Nyquist)
    kaiser_lowpass(h_, FT, 5300.0f / 48000.0f, 5.6f);
    for (int p = 0; p < R; p++)
        for (int j = 0; j < FT / R; j++) hp_[p][j] = R * h_[R * j + p];
    level_ = 0;
}

void SpectralNR::setLevel(int level)
{
    level = std::max(0, std::min(3, level));
    if (level && !level_) {
        memset(in_, 0, sizeof(in_));
        memset(acc_, 0, sizeof(acc_));
        memset(outq_, 0, sizeof(outq_));
        memset(dh_, 0, sizeof(dh_));
        memset(uh_, 0, sizeof(uh_));
        memset(yq_, 0, sizeof(yq_));
        fill_ = dpos_ = upos_ = phase_ = 0;
        primed_ = false;
    }
    level_ = level;
    // spectral floor and lowest a priori SNR: gentle / medium / strong
    static const float gmin_db[4] = {0, -10, -15, -20};
    static const float ximin_db[4] = {0, -15, -20, -25};
    gmin_ = powf(10, gmin_db[level] / 20);
    xi_min_ = powf(10, ximin_db[level] / 10);
}

void SpectralNR::setBandHz(float hz)
{
    kmax_ = std::min(K - 1, (int)ceilf(hz / (48000.0f / R / N)) + 2);
}

#ifdef ESP_PLATFORM
#include "dsps_dotprod.h"
#endif

HOT void SpectralNR::process(float *x, int n)
{
    if (!level_) return;
    for (int s = 0; s < n; s++) {
        // decimator history, written twice so the window is always contiguous
        dh_[dpos_] = dh_[dpos_ + FT] = x[s];
        if (++dpos_ == FT) dpos_ = 0;
        x[s] = yq_[phase_];
        if (++phase_ < R) continue;
        phase_ = 0;
        // one 12k sample: window = dh_[dpos_ .. dpos_ + FT), dpos_ is a multiple of R (4)
        float u;
#ifdef ESP_PLATFORM
        dsps_dotprod_f32_aes3(dh_ + dpos_, h_, &u, FT);
#else
        u = 0;
        for (int i = 0; i < FT; i++) u += dh_[dpos_ + i] * h_[i];
#endif
        float v = nrSample(u);
        // interpolator: R outputs from the 12k history
        const int L = FT / R;
        uh_[upos_] = uh_[upos_ + L] = v;
        if (++upos_ == L) upos_ = 0;
        const float *hist = uh_ + upos_ + L - 1;   // newest; hist[-j] = v[m - j]
        float y0 = 0, y1 = 0, y2 = 0, y3 = 0;     // the R = 4 phases, independent
        for (int j = 0; j < L; j++) {
            float v = hist[-j];
            y0 += hp_[0][j] * v; y1 += hp_[1][j] * v;
            y2 += hp_[2][j] * v; y3 += hp_[3][j] * v;
        }
        yq_[0] = y0; yq_[1] = y1; yq_[2] = y2; yq_[3] = y3;
    }
}

HOT float SpectralNR::nrSample(float u)
{
    in_[N - HOP + fill_] = u;
    float v = outq_[fill_];
    if (++fill_ == HOP) {
        frame();
        fill_ = 0;
    }
    return v;
}

HOT void SpectralNR::frame()
{
    // Noise tracker constants from Gerkmann & Hendriks (16 ms hop), rescaled to 5.33 ms
    static const float XI_H1 = 31.62f;                    // 15 dB: typical SNR when speech is present
    static const float C1 = XI_H1 / (1 + XI_H1), C2 = 1 + XI_H1;
    static const float PBAR_A = 0.965f, NOISE_A = 0.928f;
    static const float DD = 0.98f;                        // decision-directed smoothing

    for (int i = 0; i < N; i++) buf_[i] = in_[i] * win_[i];
    fft_.forward(buf_, X_);

    if (!primed_) {
        for (int k = 0; k < K; k++) {
            float p = X_[2 * k] * X_[2 * k] + X_[2 * k + 1] * X_[2 * k + 1];
            noise_[k] = p + 1e-14f;
            pbar_[k] = 0;
            prev_a2_[k] = p;
        }
        primed_ = true;
    }

    for (int k = 0; k <= kmax_; k++) {
        float p = X_[2 * k] * X_[2 * k] + X_[2 * k + 1] * X_[2 * k + 1];
        float nk = noise_[k];
        // speech presence probability (a posteriori), with stagnation guard
        float ph1 = 1.0f / (1.0f + C2 * fexp(-std::min(p / nk * C1, 60.0f)));
        pbar_[k] = PBAR_A * pbar_[k] + (1 - PBAR_A) * ph1;
        if (pbar_[k] > 0.99f) ph1 = std::min(ph1, 0.99f);
        float en = (1 - ph1) * p + ph1 * nk;
        nk = NOISE_A * nk + (1 - NOISE_A) * en + 1e-14f;
        noise_[k] = nk;
        // MMSE-LSA gain with decision-directed a priori SNR
        float inv_nk = 1.0f / nk;
        float gamma = std::min(p * inv_nk, 1000.0f);
        float xi = DD * prev_a2_[k] * inv_nk + (1 - DD) * std::max(gamma - 1, 0.0f);
        xi = std::max(xi, xi_min_);
        float r = xi / (1 + xi);
        float g = r * fexp(0.5f * expint1(r * gamma));
        g = std::min(g, 1.0f);
        prev_a2_[k] = g * g * p;
        g_[k] = std::max(g, gmin_);
        spp_[k] = ph1;
    }
    // musical noise: in noise-dominated bins smooth the gain across frequency
    float prev = g_[0];
    for (int k = 1; k < kmax_; k++) {
        float cur = g_[k];
        if (spp_[k] < 0.5f) g_[k] = 0.25f * prev + 0.5f * cur + 0.25f * g_[k + 1];
        prev = cur;
    }
    for (int k = 0; k <= kmax_; k++) {
        X_[2 * k] *= g_[k];
        X_[2 * k + 1] *= g_[k];
    }
    for (int k = kmax_ + 1; k < K; k++) {   // above the passband: already filtered out
        X_[2 * k] *= gmin_;
        X_[2 * k + 1] *= gmin_;
    }

    fft_.inverse(X_, buf_);
    const float scale = 1.0f / 1.5f;   // sum of Hann^2 at 75 % overlap
    for (int i = 0; i < N; i++) acc_[i] += buf_[i] * win_[i] * scale;
    memcpy(outq_, acc_, sizeof(outq_));
    memmove(acc_, acc_ + HOP, (N - HOP) * sizeof(float));
    memset(acc_ + N - HOP, 0, HOP * sizeof(float));
    memmove(in_, in_ + HOP, (N - HOP) * sizeof(float));
}

// ---------------- impulse noise blanker ----------------
static const uint32_t RMASK = ImpulseBlanker::RING - 1;
static const int GUARD_BEFORE = 2, GUARD_AFTER = 3, GAP_MAX = 12, HOLDOFF = 16;

void ImpulseBlanker::setLevel(int level)
{
    level = std::max(0, std::min(3, level));
    if (level && !level_) {
        memset(hr_, 0, sizeof(hr_));
        memset(hi_, 0, sizeof(hi_));
        holdoff_ = 0;
        t_ = 0;
        nblk_ = 0;
        emean_ = es_ = 0;
        hang_ = 0;
        in_gap_ = gap_closed_ = false;
        fitted_ = false;
    }
    level_ = level;
    // |e|^2 threshold over its mean: for Gaussian noise P(false hit) = e^-thr
    static const float thr[4] = {0, 24, 16, 11};
    thr_ = thr[level];
}

// (FPU latency bound: several independent accumulators, no ring wrap in the fast path)
inline void ImpulseBlanker::predict(uint32_t t, float &pr, float &pi) const
{
    float s0 = 0, s1 = 0, s2 = 0, s3 = 0;
    uint32_t j0 = (t - P) & RMASK;
    if (j0 + P <= (uint32_t)RING) {
        const float *xr = hr_ + j0, *xi = hi_ + j0;   // xr[P - k] = h[t - k]
        for (int k = 1; k <= P; k++) {
            float a = ar_[k], b = ai_[k], r = xr[P - k], i = xi[P - k];
            s0 += a * r; s1 -= b * i;
            s2 += a * i; s3 += b * r;
        }
    } else {
        for (int k = 1; k <= P; k++) {
            uint32_t j = (t - k) & RMASK;
            float a = ar_[k], b = ai_[k], r = hr_[j], i = hi_[j];
            s0 += a * r; s1 -= b * i;
            s2 += a * i; s3 += b * r;
        }
    }
    pr = -(s0 + s1);
    pi = -(s2 + s3);
}

// Autocorrelation of the 64 samples ending at o (already final: sent out), lags 0..P,
// into the next block slot.
HOT void ImpulseBlanker::blockCorr(uint32_t o)
{
    float *pr = bpr_[nblk_ % NBLK], *pi = bpi_[nblk_ % NBLK];
    // contiguous copy: P samples of history + the block (scalar code with independent
    // accumulators beats esp-dsp's SIMD dot product at these short lengths)
    float xr[P + BLK], xi[P + BLK];
    uint32_t first = o - BLK + 1 - P;
    for (int n = 0; n < P + BLK; n++) {
        uint32_t a = (first + n) & RMASK;
        xr[n] = hr_[a];
        xi[n] = hi_[a];
    }
    for (int m = 0; m <= P; m++) {
        float s0 = 0, s1 = 0, s2 = 0, s3 = 0;
        const float *ar = xr + P, *ai = xi + P, *br = xr + P - m, *bi = xi + P - m;
        for (int n = 0; n < BLK; n++) {
            s0 += ar[n] * br[n]; s1 += ai[n] * bi[n];
            s2 += ai[n] * br[n]; s3 -= ar[n] * bi[n];
        }
        pr[m] = s0 + s1;
        pi[m] = s2 + s3;
    }
    nblk_++;
}

HOT void ImpulseBlanker::fit()
{
    if (nblk_ < NBLK) return;
    static float lagw[P + 1];
    static bool lagw_ok = false;
    if (!lagw_ok) {
        // Gaussian lag window (~300 Hz): widens the spectral peaks so the model
        // tolerates drifting tones and stays well conditioned
        for (int m = 0; m <= P; m++) lagw[m] = expf(-0.5f * powf(2 * PI_F * 300.0f * m / 48000.0f, 2));
        lagw_ok = true;
    }
    float rr[P + 1], ri[P + 1];
    for (int m = 0; m <= P; m++) {
        float sr = 0, si = 0;
        for (int b = 0; b < NBLK; b++) { sr += bpr_[b][m]; si += bpi_[b][m]; }
        rr[m] = sr * lagw[m];
        ri[m] = si * lagw[m];
    }
    if (!(rr[0] > 1e-30f) || !std::isfinite(rr[0])) { fitted_ = false; return; }
    rr[0] *= 1.0f + 1e-3f;   // white-noise correction (-30 dB): keeps the matrix well conditioned
    // complex Levinson-Durbin
    float a_r[P + 1] = {1}, a_i[P + 1] = {0};
    float e = rr[0];
    for (int m = 1; m <= P; m++) {
        float accr = rr[m], acci = ri[m];
        for (int k = 1; k < m; k++) {
            accr += a_r[k] * rr[m - k] - a_i[k] * ri[m - k];
            acci += a_r[k] * ri[m - k] + a_i[k] * rr[m - k];
        }
        float ie = 1.0f / e, kr = -accr * ie, ki = -acci * ie, k2 = kr * kr + ki * ki;
        if (!(k2 < 0.99999f) || !(e > 0)) return;   // numerically unstable: keep the previous model
        float nr[P + 1], ni[P + 1];
        for (int k = 1; k < m; k++) {
            // a_k + kappa * conj(a_{m-k})
            float cr = a_r[m - k], ci = -a_i[m - k];
            nr[k] = a_r[k] + kr * cr - ki * ci;
            ni[k] = a_i[k] + kr * ci + ki * cr;
        }
        for (int k = 1; k < m; k++) { a_r[k] = nr[k]; a_i[k] = ni[k]; }
        a_r[m] = kr;
        a_i[m] = ki;
        e *= 1 - k2;
    }
    memcpy(ar_, a_r, sizeof(ar_));
    memcpy(ai_, a_i, sizeof(ai_));
    fitted_ = true;
}

HOT void ImpulseBlanker::startGap(uint32_t t)
{
    in_gap_ = true;
    gap_closed_ = false;
    gs_ = t - GUARD_BEFORE;
    // the guard samples before the hit: forward-predict them too (impulses spread over
    // a few samples after the FPGA's CIC)
    for (uint32_t j = gs_; j != t; j++) {
        float pr, pi;
        predict(j, pr, pi);
        hr_[j & RMASK] = pr;
        hi_[j & RMASK] = pi;
    }
}

HOT void ImpulseBlanker::repair(uint32_t gs, uint32_t ge)
{
    // backward prediction from the clean samples after the gap: x[n] = -sum conj(a_k) x[n+k]
    const int L = (int)(ge - gs);
    float br[64], bi[64];
    for (int j = L - 1; j >= 0; j--) {
        float sr = 0, si = 0;
        for (int k = 1; k <= P; k++) {
            float yr, yi;
            if (j + k >= L) {
                uint32_t idx = (gs + j + k) & RMASK;
                yr = hr_[idx];
                yi = hi_[idx];
            } else {
                yr = br[j + k];
                yi = bi[j + k];
            }
            sr += ar_[k] * yr + ai_[k] * yi;   // conj(a) * y
            si += ar_[k] * yi - ai_[k] * yr;
        }
        br[j] = -sr;
        bi[j] = -si;
    }
    // cross-fade the forward fill (already in h) into the backward one
    for (int j = 0; j < L; j++) {
        float w = (float)(j + 1) / (L + 1);
        uint32_t idx = (gs + j) & RMASK;
        hr_[idx] = (1 - w) * hr_[idx] + w * br[j];
        hi_[idx] = (1 - w) * hi_[idx] + w * bi[j];
    }
}

HOT void ImpulseBlanker::process(float *iq, int n)
{
    if (!level_) return;
    for (int s = 0; s < n; s++) {
        const uint32_t t = t_, idx = t & RMASK;
        float xr = iq[2 * s], xi = iq[2 * s + 1];
        float pr = 0, pi = 0;
        if (fitted_) predict(t, pr, pi);
        float er = xr - pr, ei = xi - pi, ep = er * er + ei * ei;
        if (!std::isfinite(ep)) {   // should not happen; start over rather than stay stuck
            int lvl = level_;
            setLevel(0);
            setLevel(lvl);
            continue;
        }
        // start of an impulse: far above the usual level AND a jump over the recent one;
        // inside an open gap it goes on while within 15 dB of the impulse's peak (after
        // that the error is the forward fill drifting off, not the impulse)
        bool above = fitted_ && emean_ > 0 && holdoff_ == 0 && ep > thr_ * emean_;
        bool open = in_gap_ && !gap_closed_;
        bool hit = above && (open ? ep > 0.03f * peak_ep_ : ep > 8 * es_);
        if (hit) peak_ep_ = open ? std::max(peak_ep_, ep) : ep;
        es_ += (ep - es_) * 0.125f;
        bool flag = hit;
        if (holdoff_ > 0) holdoff_--;
        if (hit) hang_ = GUARD_AFTER;
        else if (hang_ > 0) { hang_--; flag = true; }

        if (flag) {
            if (!in_gap_) {
                startGap(t);
                predict(t, pr, pi);
            } else if (gap_closed_) {
                gap_closed_ = false;   // a new impulse before the repair: one longer gap
            }
            hr_[idx] = pr;
            hi_[idx] = pi;
            clean_ = 0;
            blanked_++;
            if (t - gs_ + 1 >= (uint32_t)GAP_MAX) {
                // After the FPGA's CIC an impulse lasts ~5 samples: still "hitting" here
                // means the forward fill drifted off or the signal itself changed. Close
                // the gap (interpolated from both sides), ignore the next samples while
                // the history settles, and raise the threshold: a signal that really
                // changed keeps doing this until the threshold has followed it.
                gap_closed_ = true;
                ge_ = t + 1;
                clean_ = 0;
                hang_ = 0;
                holdoff_ = HOLDOFF;
                emean_ *= 2;
                aborts_++;
            }
        } else {
            hr_[idx] = xr;
            hi_[idx] = xi;
            // usual prediction error level, ~4 ms; outliers clipped
            if (emean_ <= 0) emean_ = ep;
            else emean_ += (std::min(ep, 4 * emean_) - emean_) * 0.005f;
            if (in_gap_) {
                if (!gap_closed_) { gap_closed_ = true; ge_ = t; }
                if (++clean_ >= P) {
                    repair(gs_, ge_);
                    in_gap_ = gap_closed_ = false;
                }
            }
        }
        uint32_t o = (t - DELAY) & RMASK;
        iq[2 * s] = hr_[o];
        iq[2 * s + 1] = hi_[o];
        t_ = t + 1;
        if (((o + 1) & (BLK - 1)) == 0) {   // another 64 final samples: refit
            blockCorr(o);
            fit();
        }
    }
}

