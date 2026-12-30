#include "dsp.h"
#include "config.h"
#include <math.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include <esp_attr.h>
#include <hal/cpu_hal.h>
#define HOT IRAM_ATTR
#define CCOUNT() cpu_hal_get_cycle_count()
#else
#define HOT
#define CCOUNT() 0u
#endif

#ifdef ESP_PLATFORM
#include "dsps_dotprod.h"
// a, b 16-byte aligned, n multiple of 4: 128-bit FPU loads, ~1.5 cycles per tap
static inline float dot_aligned(const float *a, const float *b, int n)
{
    float r;
    dsps_dotprod_f32_aes3(a, b, &r, n);
    return r;
}
#else
static inline float dot_aligned(const float *a, const float *b, int n)
{
    float r = 0;
    for (int i = 0; i < n; i++) r += a[i] * b[i];
    return r;
}
#endif

// Sliding-window dot product: history window starts at buf[pos] (any pos), taps
// in 4 shifted copies of `stride` floats each (see make_shifted).
static inline float window_dot(const float *buf, int pos, const float *taps4, int stride, int n)
{
    int ofs = pos & 3;
    int len = (n + ofs + 3) & ~3;
    return dot_aligned(buf + (pos - ofs), taps4 + ofs * stride, len);
}

// taps4[k * stride + k + i] = taps[i], zero elsewhere
static void make_shifted(float *taps4, int stride, const float *taps, int n)
{
    memset(taps4, 0, sizeof(float) * 4 * stride);
    for (int k = 0; k < 4; k++)
        for (int i = 0; i < n; i++) taps4[k * stride + k + i] = taps[i];
}

static const float TWO_PI = 6.283185307f;
static const float SAM_KF = 0.002f;     // SAM: FLL gain while out of lock
static const float AGC_TARGET = 0.3f;   // audio peak level the AGC aims for (full scale = 1)
// WFM audio from the FPGA (fpga::setWfm: full scale 2^23 -> 1) = phase step per 240 kS/s
// sample / pi, so 75 kHz deviation = 0.625; the magnitude: WFM_MAG_K (dsp.h)
static const float WFM_AUDIO_K = 120000.0f / 75000.0f;   // +-75 kHz deviation = +-1
static const float WFM_DEEMPH = 0.3408f;                 // 50 us at 48 kS/s: 1 - exp(-1 / 2.4)

uint32_t g_prof[5];   // cycles: noise reduction, blanker, blanker correction FIR, demod+agc, total

const char *modeName(Mode m)
{
    static const char *names[] = {"AM", "LSB", "USB", "CW", "NFM", "SAM", "WFM"};
    return m < MODE_COUNT ? names[m] : "?";
}

BwRange bandwidthRange(Mode m)
{
    switch (m) {
    case MODE_AM: case MODE_SAM: return {2000, 16000, 250, 0};
    case MODE_CW:  return {50, 2000, 50, 1000};
    case MODE_NFM: return {5000, 20000, 500, 0};
    case MODE_WFM: return {50000, 200000, 10000, 0};
    default:       return {300, 4000, 50, 1500};   // SSB
    }
}

const uint32_t *bandwidthPresets(Mode m)
{
    static const uint32_t am[]  = {6000, 9000, 12000, 16000, 4000, 0};
    static const uint32_t ssb[] = {2400, 2700, 3000, 1800, 0};
    static const uint32_t cw[]  = {500, 250, 1000, 0};
    static const uint32_t fm[]  = {12000, 16000, 8000, 0};
    static const uint32_t wfm[] = {180000, 150000, 120000, 0};
    switch (m) {
    case MODE_AM: case MODE_SAM: return am;
    case MODE_CW: return cw;
    case MODE_NFM: return fm;
    case MODE_WFM: return wfm;
    default: return ssb;
    }
}

// Modified Bessel function I0, for the Kaiser window.
static float bessel_i0(float x)
{
    float sum = 1, term = 1, q = x * x / 4;
    for (int k = 1; k < 25; k++) {
        term *= q / (k * k);
        sum += term;
        if (term < 1e-9f * sum) break;
    }
    return sum;
}

// Kaiser-windowed sinc low-pass, unity DC gain. cutoff relative to fs.
static void design_lowpass(float *h, int n, float cutoff, float beta)
{
    float m = (n - 1) * 0.5f, sum = 0, i0b = bessel_i0(beta);
    for (int i = 0; i < n; i++) {
        float t = i - m;
        float s = (t == 0) ? 2 * cutoff : sinf(TWO_PI * cutoff * t) / (M_PI * t);
        float r = t / m;
        float w = bessel_i0(beta * sqrtf(fmaxf(0, 1 - r * r))) / i0b;
        h[i] = s * w;
        sum += h[i];
    }
    for (int i = 0; i < n; i++) h[i] /= sum;
}

void Demod::begin()
{
    memset(ch_i_, 0, sizeof(ch_i_));
    memset(ch_q_, 0, sizeof(ch_q_));
    {
        // WFM audio: flat to 15 kHz, -62 dB at the 19 kHz pilot
        float h[WFM_TAPS];
        design_lowpass(h, WFM_TAPS, 17000.0f / AUDIO_FS, 6.0f);
        make_shifted(wfm_h4_, WFM_STRIDE, h, WFM_TAPS);   // symmetric: no reversal needed
        memset(wfm_x_, 0, sizeof(wfm_x_));
    }
    nr_.begin();
    notch_.begin();
    dirty_ = true;
}

void Demod::setNr(int level)
{
    if (level != nr_.level()) {
        memset(det_ring_, 0, sizeof(det_ring_));
        nr_.setLevel(level);
    }
}

void Demod::setNotch(bool on)
{
    notch_on_ = on;
    notch_.setEnabled(on && (mode_ == MODE_USB || mode_ == MODE_LSB || isAm(mode_)));
}

void Demod::setSquelch(int level)
{
    level = level < 0 ? 0 : level > 3 ? 3 : level;
    if (level != sq_level_) sq_hang_ = 0;
    sq_level_ = level;
}

// Squelch decision, every 10 ms.
//   NFM: power of the second difference of the discriminator output (a high-pass that
//   keeps the noise above the voice band); without a carrier it is large, a carrier
//   quiets it. Open below a threshold, close 3 dB above it, after a short hang.
//   Other modes: channel power (smoothed ~25 ms) against a noise floor that drops at
//   once to every minimum and rises slowly (3 dB/s while closed, 0.3 dB/s while open,
//   so a long transmission does not raise it). Open at floor + threshold, close 3 dB
//   lower after the hang (speech has gaps).
// open thresholds per level: NFM discriminator noise below (thresholds from the host
// test, 12 kHz channel: open at about 2.5 / 6 / 10 dB channel SNR, noise alone reads
// +4.7 dB); other modes channel power over the floor
static const float SQ_THR_NFM[4] = {0, 0.0f, -6.0f, -15.0f};
static const float SQ_THR[4] = {0, 6, 10, 15};

bool Demod::squelchWouldOpen(int level) const
{
    if (level < 1) level = 1;
    if (level > 3) level = 3;
    if (sq_p_ == SQ_NONE) return false;   // no block measured yet since the last change
    return mode_ == MODE_NFM ? sq_p_ < SQ_THR_NFM[level] : sq_metric_ > SQ_THR[level];
}

void Demod::squelchBlock()
{
    float p = 10 * log10f(sq_acc_ / sq_n_ + 1e-20f);
    sq_acc_ = 0;
    sq_n_ = 0;
    if (mode_ == MODE_NFM) {
        // thresholds from the host test (12 kHz channel): open at about 2.5 / 6 / 10 dB
        // channel SNR; noise alone reads +4.7 dB
        const float *thr = SQ_THR_NFM;
        sq_p_ = sq_p_ == SQ_NONE ? p : sq_p_ + (p - sq_p_) * 0.3f;
        sq_metric_ = sq_p_;
        if (!sq_level_) return;
        if (sq_p_ < thr[sq_level_]) { sq_open_ = true; sq_hang_ = 15; }        // 150 ms
        else if (sq_p_ > thr[sq_level_] + 3 && sq_open_ && --sq_hang_ <= 0) sq_open_ = false;
        return;
    }
    const float *thr = SQ_THR;
    sq_p_ = sq_p_ == SQ_NONE ? p : sq_p_ + (p - sq_p_) * 0.4f;
    if (sq_p_ < sq_floor_) sq_floor_ = sq_p_;
    // slow while a signal is there, whether or not the squelch is on (the scanner holds on it)
    else sq_floor_ += sq_open_ || sq_metric_ > SQ_THR[2] ? 0.003f : 0.03f;
    sq_metric_ = sq_p_ - sq_floor_;
    if (!sq_level_) return;
    int hang = isAm(mode_) ? 30 : 60;   // 300 / 600 ms
    if (sq_metric_ > thr[sq_level_]) { sq_open_ = true; sq_hang_ = hang; }
    else if (sq_metric_ < thr[sq_level_] - 3 && sq_open_ && --sq_hang_ <= 0) sq_open_ = false;
}

const char *agcName(Agc a)
{
    static const char *n[] = {"OFF", "FAST", "MED", "SLOW"};
    return a < AGC_COUNT ? n[a] : "?";
}

void Demod::setAgc(Agc mode, float max_gain_db)
{
    // hang time and peak decay (time constant) per speed
    // (40 dB recovery: FAST ~0.25 s, MED ~0.85 s, SLOW ~2.3 s)
    static const float hang_s[]  = {0, 0.02f, 0.15f, 0.5f};
    static const float decay_s[] = {1, 0.05f, 0.15f, 0.4f};
    agc_mode_ = mode < AGC_COUNT ? mode : AGC_MED;
    agc_max_ = powf(10, max_gain_db / 20);
    agc_hang_n_ = (int)(hang_s[agc_mode_] * AUDIO_FS);
    agc_decay_ = expf(-1.0f / (decay_s[agc_mode_] * AUDIO_FS));
}

void Demod::configure(Mode mode, float bandwidth_hz, float cw_pitch_hz, float shift_hz)
{
    if (mode != mode_ || bandwidth_hz != bw_ || cw_pitch_hz != pitch_ || shift_hz != shift_) dirty_ = true;
    if (mode != mode_ || bandwidth_hz != bw_) {
        // power-based modes keep their floor, moved by the bandwidth ratio (the scanner
        // switches modes between channels and must still see a signal at once);
        // NFM and WFM measure something else: relearn the floor
        bool power = mode != MODE_NFM && mode != MODE_WFM && mode_ != MODE_NFM && mode_ != MODE_WFM;
        if (power && bw_ > 0 && bandwidth_hz > 0 && sq_floor_ < 900) sq_floor_ += 10 * log10f(bandwidth_hz / bw_);
        else sq_floor_ = 999;
        sq_p_ = SQ_NONE;
        sq_open_ = false;
    }
    if (mode != mode_) {
        agc_peak_ = 1e-4f; fm_de_ = 0;
        sam_c_ = 1; sam_s_ = 0; sam_f_ = 0; sam_lock_ = 0; sam_mag_ = 1e-6f;
    }
    mode_ = mode;
    bw_ = bandwidth_hz;
    pitch_ = cw_pitch_hz;
    shift_ = shift_hz;
}

void Demod::designChannel()
{
    float lo, hi;
    switch (mode_) {
    case MODE_USB: lo = (bw_ >= 2400 ? 200 : 300); hi = lo + bw_; break;
    case MODE_LSB: hi = -(bw_ >= 2400 ? 200 : 300); lo = hi - bw_; break;
    case MODE_CW:  lo = pitch_ - bw_ / 2; hi = pitch_ + bw_ / 2; break;
    default:       lo = -bw_ / 2; hi = bw_ / 2; break;
    }
    lo += shift_;   // passband shift (SSB, CW)
    hi += shift_;
    float center = (lo + hi) / 2, half = (hi - lo) / 2;
    const float fs = channelFs(mode_);
    float proto[CH_TAPS];
    float m = (CH_TAPS - 1) * 0.5f;
    if (mode_ == MODE_WFM) {
        // 240 kS/s: the CIC droop is large at the band edge (sinc^5: -7 dB at 75 kHz,
        // -13 dB at 100 kHz), so the low-pass is designed with its inverse up to the edge
        // (frequency sampling of 1 / sinc^5, Kaiser window)
        // (symmetric: half the taps; cosines by rotation, ~1 ms instead of ~40 ms of
        // sinf/cosf, which would stall the channel reads past the FIFO's 43 ms)
        const int NS = 200;
        float band = half / fs, sum = 0, i0b = bessel_i0(6.0f), dn = band / NS;
        static float inv[NS];
        for (int j = 0; j < NS; j++) {
            float x = (float)M_PI * (j + 0.5f) * dn, s = sinf(x) / x;
            inv[j] = 1.0f / (s * s * s * s * s);
        }
        for (int k = 0; k <= CH_TAPS / 2; k++) {
            float t = k - m, acc = 0;
            float c = cosf(TWO_PI * 0.5f * dn * t), sn = sinf(TWO_PI * 0.5f * dn * t);
            float cd = cosf(TWO_PI * dn * t), sd = sinf(TWO_PI * dn * t);
            for (int j = 0; j < NS; j++) {
                acc += c * inv[j];
                float c2 = c * cd - sn * sd;
                sn = sn * cd + c * sd;
                c = c2;
            }
            float r = t / m;
            proto[k] = proto[CH_TAPS - 1 - k] = acc * bessel_i0(6.0f * sqrtf(fmaxf(0, 1 - r * r))) / i0b;
        }
        for (int k = 0; k < CH_TAPS; k++) sum += proto[k];
        for (int k = 0; k < CH_TAPS; k++) proto[k] *= 0.5f / sum;   // gain 0.5: see WFM_MAG_K
    } else {
        design_lowpass(proto, CH_TAPS, half / fs, 6.0f);
    }
    // h[k] multiplies x[n-k]: the prototype shifted to the passband centre
    float hr[CH_TAPS], hi_[CH_TAPS];
    for (int k = 0; k < CH_TAPS; k++) {
        float a = TWO_PI * center * (k - m) / fs;
        hr[k] = proto[k] * cosf(a);
        hi_[k] = proto[k] * sinf(a);
    }
    // CIC droop of the FPGA's channel decimator (sinc^5: -0.2 dB at 3 kHz, -2 dB at
    // 8 kHz) undone with [-c, 1 + 2c, -c], c = 5/24 (1 + c w^2 against 1 + 5/6 (pi f/fs)^2),
    // in the input's frequency frame; the two outermost products (Kaiser tails) dropped
    if (mode_ != MODE_WFM) {
        const float c = 5.0f / 24;
        float cr[CH_TAPS], ci[CH_TAPS];
        for (int k = 0; k < CH_TAPS; k++) {
            float r = (1 + 2 * c) * hr[k], i = (1 + 2 * c) * hi_[k];
            if (k > 0)           { r -= c * hr[k - 1]; i -= c * hi_[k - 1]; }
            if (k < CH_TAPS - 1) { r -= c * hr[k + 1]; i -= c * hi_[k + 1]; }
            cr[k] = r; ci[k] = i;
        }
        memcpy(hr, cr, sizeof(hr));
        memcpy(hi_, ci, sizeof(hi_));
    }
    // software copy: reversed, so that a plain dot product with the history (oldest
    // first) is the convolution
    float tr[CH_TAPS], ti[CH_TAPS];
    for (int k = 0; k < CH_TAPS; k++) {
        tr[CH_TAPS - 1 - k] = hr[k];
        ti[CH_TAPS - 1 - k] = hi_[k];
    }
    make_shifted(ch_hr4_, CH_STRIDE, tr, CH_TAPS);
    make_shifted(ch_hi4_, CH_STRIDE, ti, CH_TAPS);
    ch_real_ = (center == 0);
    // FPGA copy: Q1.15 scaled up by 2^shift so the largest tap is in [0.5, 1)
    {
        float mx = 0;
        for (int k = 0; k < CH_TAPS; k++) mx = fmaxf(mx, fmaxf(fabsf(hr[k]), fabsf(hi_[k])));
        int sh = 0;
        while (sh < 15 && mx * (float)(2 << sh) < 0.999f) sh++;
        float sc = (float)(1 << (15 + sh));
        for (int k = 0; k < CH_TAPS; k++) {
            fq_re_[k] = (int16_t)fmaxf(-32768, fminf(32767, roundf(hr[k] * sc)));
            fq_im_[k] = (int16_t)fmaxf(-32768, fminf(32767, roundf(hi_[k] * sc)));
        }
        fq_shift_ = sh;
        fq_new_ = true;
    }
    // highest audio frequency: above it the NR just attenuates
    float top = mode_ == MODE_CW ? hi : fmaxf(fabsf(lo), fabsf(hi));
    if (mode_ == MODE_NFM) top = 3500;
    nr_.setBandHz(top + 150);
    notch_.setBandHz(top);
    setNotch(notch_on_);
    // SAM carrier PLL: 2nd order, natural frequency 40 Hz, damping 0.707 (phase detector
    // gain 1 rad/rad). Holds through fades of the carrier; pulls in an offset of a few
    // hundred Hz within ~0.1 s. Frequency range limited to the middle of the channel.
    {
        float wn = TWO_PI * 40.0f / AUDIO_FS;
        sam_kp_ = 2 * 0.707f * wn;
        sam_ki_ = wn * wn;
        sam_fmax_ = TWO_PI * fminf(1000.0f, bw_ * 0.2f) / AUDIO_FS;
    }
    dirty_ = false;
}

bool Demod::takeFpgaTaps(int16_t re[CH_TAPS], int16_t im[CH_TAPS], int &shift)
{
    prepare();
    if (!fq_new_) return false;
    fq_new_ = false;
    fpgaTaps(re, im, shift);
    return true;
}

void Demod::fpgaTaps(int16_t re[CH_TAPS], int16_t im[CH_TAPS], int &shift) const
{
    memcpy(re, fq_re_, sizeof(fq_re_));
    memcpy(im, fq_im_, sizeof(fq_im_));
    shift = fq_shift_;
}

HOT void Demod::filterSoft(const float *x, float *y, int n)
{
    prepare();
    uint32_t c0 = CCOUNT();
    for (int s = 0; s < n; s++) {
        float di = x[2 * s], dq = x[2 * s + 1];
        ch_i_[ch_pos_] = ch_i_[ch_pos_ + CH_TAPS] = di;
        ch_q_[ch_pos_] = ch_q_[ch_pos_ + CH_TAPS] = dq;
        if (++ch_pos_ == CH_TAPS) ch_pos_ = 0;
        if (di != 0 || dq != 0) ch_nz_ = CH_TAPS;
        if (ch_nz_ == 0) { y[2 * s] = y[2 * s + 1] = 0; continue; }
        ch_nz_--;
        float a, b;
        if (ch_real_) {
            a = window_dot(ch_i_, ch_pos_, ch_hr4_, CH_STRIDE, CH_TAPS);
            b = window_dot(ch_q_, ch_pos_, ch_hr4_, CH_STRIDE, CH_TAPS);
        } else {
            a = window_dot(ch_i_, ch_pos_, ch_hr4_, CH_STRIDE, CH_TAPS) -
                window_dot(ch_q_, ch_pos_, ch_hi4_, CH_STRIDE, CH_TAPS);
            b = window_dot(ch_i_, ch_pos_, ch_hi4_, CH_STRIDE, CH_TAPS) +
                window_dot(ch_q_, ch_pos_, ch_hr4_, CH_STRIDE, CH_TAPS);
        }
        y[2 * s] = a;
        y[2 * s + 1] = b;
    }
    g_prof[2] += CCOUNT() - c0;
}

HOT int Demod::process(const float *filt, int n, int16_t *out, float volume, int16_t *rec)
{
    prepare();
    int produced = 0;
    if (n > MAX_N) {   // not expected (blocks are 64 frames): split
        produced = process(filt, MAX_N, out, volume, rec);
        return produced + process(filt + 2 * MAX_N, n - MAX_N, out + 2 * MAX_N, volume, rec ? rec + MAX_N : nullptr);
    }
    uint32_t c_start = CCOUNT(), c0, c1;
    bool use_agc = mode_ != MODE_NFM && mode_ != MODE_WFM;
    sam_inv_ = 1.0f / (sam_mag_ + 1e-12f);

    // ---- stage 1: demodulator, DC block (the channel filter ran in the FPGA) ----
    for (int s = 0; s < n; s++) {
        c0 = CCOUNT();
        // SSB/CW use the real part only
        float a = filt[2 * s], b = filt[2 * s + 1];

        // ---- demodulate ----
        float audio, det;
        switch (mode_) {
        case MODE_AM: {
            float env = sqrtf(a * a + b * b);
            am_dc_ += (env - am_dc_) * 0.0005f;
            audio = env - am_dc_;
            det = env;                   // carrier at AGC_TARGET: 100 % modulation peaks there too
            pow_acc_ += a * a + b * b;
            sq_acc_ += a * a + b * b;
            break;
        }
        case MODE_SAM: {
            // mix down with the PLL's NCO: the carrier lands on I, the error on Q
            float zi = a * sam_c_ + b * sam_s_;
            float zq = b * sam_c_ - a * sam_s_;
            // phase error ~ sin(err): Q normalized by the average carrier amplitude
            // (its reciprocal is taken once per block: no division per sample)
            float ai = fabsf(zi), aq = fabsf(zq);
            float mag = ai > aq ? ai + 0.4f * aq : aq + 0.4f * ai;   // |z| within ~8 %
            sam_mag_ += (mag - sam_mag_) * 0.002f;
            float err = zq * sam_inv_;
            if (err > 1) err = 1;
            if (err < -1) err = -1;
            // frequency-locked loop while out of lock: the phase step between two
            // samples pulls the NCO in quickly from a large offset
            float fe = (zq * sam_pi_ - zi * sam_pq_) * (sam_inv_ * sam_inv_);
            sam_pi_ = zi; sam_pq_ = zq;
            if (fe > 0.2f) fe = 0.2f;
            if (fe < -0.2f) fe = -0.2f;
            sam_f_ += sam_ki_ * err + (sam_lock_ < 0.5f ? SAM_KF * fe : 0.0f);
            if (sam_f_ > sam_fmax_) sam_f_ = sam_fmax_;
            if (sam_f_ < -sam_fmax_) sam_f_ = -sam_fmax_;
            float d = sam_f_ + sam_kp_ * err;      // phase step, |d| < ~0.15 rad
            // rotate the NCO by d (3rd order sin/cos) and renormalize to |1|
            float d2 = d * d, cd = 1 - 0.5f * d2, sd = d * (1 - d2 * (1.0f / 6));
            float c = sam_c_ * cd - sam_s_ * sd;
            float sn = sam_s_ * cd + sam_c_ * sd;
            float g = 1.5f - 0.5f * (c * c + sn * sn);
            sam_c_ = c * g;
            sam_s_ = sn * g;
            sam_lock_ += ((fabsf(err) < 0.5f ? 1.0f : 0.0f) - sam_lock_) * 0.0005f;   // ~40 ms
            // coherent detection: both sidebands add, no envelope distortion in fades
            am_dc_ += (zi - am_dc_) * 0.0005f;
            audio = zi - am_dc_;
            det = ai;                    // locked: the in-phase envelope
            float p = a * a + b * b;
            pow_acc_ += p;
            sq_acc_ += p;
            break;
        }
        case MODE_NFM: {
            float re = a * fm_pi_ + b * fm_pq_;
            float im = b * fm_pi_ - a * fm_pq_;
            fm_pi_ = a; fm_pq_ = b;
            float d = atan2f(im, re) * (AUDIO_FS / (TWO_PI * 5000.0f));   // +-5 kHz deviation = +-1
            float h = d - 2 * fm_d1_ + fm_d2_;                            // squelch noise high-pass
            fm_d2_ = fm_d1_;
            fm_d1_ = d;
            sq_acc_ += h * h;
            fm_de_ += (d - fm_de_) * 0.08f;                               // de-emphasis
            audio = fm_de_ * 0.3f;
            det = 0;
            pow_acc_ += a * a + b * b;
            break;
        }
        case MODE_WFM: {
            // demodulated in the FPGA: a = audio, b = carrier magnitude
            fm_de_ += (a * WFM_AUDIO_K - fm_de_) * WFM_DEEMPH;               // de-emphasis
            wfm_x_[wfm_pos_] = wfm_x_[wfm_pos_ + WFM_TAPS] = fm_de_;
            if (++wfm_pos_ == WFM_TAPS) wfm_pos_ = 0;
            audio = window_dot(wfm_x_, wfm_pos_, wfm_h4_, WFM_STRIDE, WFM_TAPS) * 0.3f;
            det = 0;
            float mg = b * WFM_MAG_K, p = mg * mg;
            pow_acc_ += p;
            sq_acc_ += p;
            break;
        }
        default:
            audio = a;
            det = fabsf(a);
            pow_acc_ += 2 * a * a;
            sq_acc_ += 2 * a * a;
            break;
        }
        pow_n_++;
        if (++sq_n_ == SQ_BLOCK) squelchBlock();

        // DC block (~20 Hz)
        float hp = audio - hp_x_ + 0.9974f * hp_y_;
        hp_x_ = audio;
        hp_y_ = hp;
        audio = hp;
        aud_[s] = audio;
        det_[s] = det;
        g_prof[3] += CCOUNT() - c0;
    }

    // ---- stage 2: auto notch, noise reduction ----
    c0 = CCOUNT();
    notch_.process(aud_, n);
    if (nr_.level() && mode_ != MODE_WFM) {   // WFM: broadcast audio, the NR would only smear it
        nr_.process(aud_, n);
        if (isAm(mode_)) {
            for (int s = 0; s < n; s++) {
                float d = det_ring_[det_pos_];
                det_ring_[det_pos_] = det_[s];
                if (++det_pos_ == SpectralNR::DELAY) det_pos_ = 0;
                det_[s] = d;
            }
        }
    }
    c1 = CCOUNT(); g_prof[0] += c1 - c0;

    // ---- stage 3: AGC, limiter, output ----
    for (int s = 0; s < n; s++) {
        c0 = CCOUNT();
        float audio = aud_[s];
        float det = isAm(mode_) ? det_[s] : fabsf(audio);

        // ---- AGC: peak detector with hang, look-ahead delay, smooth gain ----
        if (use_agc) {
            if (agc_mode_ == AGC_OFF) {
                agc_gain_ = agc_max_;
            } else {
                // AM: regulate on the carrier, not on the modulation
                if (det > agc_peak_)     { agc_peak_ = det; agc_hang_ = agc_hang_n_; }
                else if (agc_hang_ > 0)  agc_hang_--;
                else                     agc_peak_ *= agc_decay_;
                if (agc_peak_ < 1e-9f) agc_peak_ = 1e-9f;
                float target = AGC_TARGET / agc_peak_;
                if (target > agc_max_) target = agc_max_;
                // down: settle within the look-ahead; up: follows the peak decay
                agc_gain_ += (target - agc_gain_) * (target < agc_gain_ ? 0.06f : 0.004f);
            }
            float delayed = agc_buf_[agc_pos_];
            agc_buf_[agc_pos_] = audio;
            if (++agc_pos_ == AGC_LA) agc_pos_ = 0;
            audio = delayed * agc_gain_;
        } else {
            audio *= 2.0f;   // NFM, WFM: fixed gain
        }
        // soft limiter for whatever the AGC let through
        if (audio > 0.7f)       audio = 0.7f + 0.3f * tanhf((audio - 0.7f) / 0.3f);
        else if (audio < -0.7f) audio = -0.7f - 0.3f * tanhf((-audio - 0.7f) / 0.3f);

        // squelch: 5 ms fade
        sq_gain_ += ((sq_level_ == 0 || sq_open_ ? 1.0f : 0.0f) - sq_gain_) * (1.0f / 240);
        audio *= sq_gain_;

        if (rec) rec[produced] = (int16_t)(audio * 32767.0f);   // |audio| < 1 after the limiter
        float v = audio * volume * 32767.0f;
        if (v > 32767) v = 32767;
        if (v < -32767) v = -32767;
        out[2 * produced] = out[2 * produced + 1] = (int16_t)v;
        produced++;
        g_prof[3] += CCOUNT() - c0;
    }
    g_prof[4] += CCOUNT() - c_start;

    agc_db_ = 20 * log10f(agc_gain_ + 1e-12f);
    if (pow_n_ >= AUDIO_FS / 20) {
        float p = pow_acc_ / pow_n_;
        sig_db_ = 10 * log10f(p + 1e-20f);
        pow_acc_ = 0;
        pow_n_ = 0;
    }
    return produced;
}

float Demod::samOffsetHz() const
{
    return sam_f_ * (AUDIO_FS / TWO_PI);
}

void fft_complex(float *x, int n)
{
    // bit reversal
    for (int i = 1, j = 0; i < n; i++) {
        int bit = n >> 1;
        for (; j & bit; bit >>= 1) j ^= bit;
        j ^= bit;
        if (i < j) {
            float tr = x[2 * i], ti = x[2 * i + 1];
            x[2 * i] = x[2 * j]; x[2 * i + 1] = x[2 * j + 1];
            x[2 * j] = tr; x[2 * j + 1] = ti;
        }
    }
    for (int len = 2; len <= n; len <<= 1) {
        float ang = -TWO_PI / len;
        float wr = cosf(ang), wi = sinf(ang);
        for (int i = 0; i < n; i += len) {
            float cr = 1, ci = 0;
            for (int k = 0; k < len / 2; k++) {
                int a = i + k, b = i + k + len / 2;
                float tr = x[2 * b] * cr - x[2 * b + 1] * ci;
                float ti = x[2 * b] * ci + x[2 * b + 1] * cr;
                x[2 * b] = x[2 * a] - tr;
                x[2 * b + 1] = x[2 * a + 1] - ti;
                x[2 * a] += tr;
                x[2 * a + 1] += ti;
                float nr = cr * wr - ci * wi;
                ci = cr * wi + ci * wr;
                cr = nr;
            }
        }
    }
}
