#pragma once
// Noise reduction (audio) and impulse noise blanker (complex baseband), 48 kS/s.
#include <stdint.h>

// Real FFT of N = 256 points via a 128-point complex FFT (esp-dsp on the ESP32-S3).
class RealFft {
public:
    static const int N = 256, M = N / 2;
    void begin();
    // x: N real samples -> X: M + 1 complex bins (interleaved re, im)
    void forward(const float *x, float *X);
    // X: M + 1 complex bins (Hermitian spectrum) -> x: N real samples
    void inverse(const float *X, float *x);

private:
    alignas(16) float z_[2 * M];
    float tc_[M + 1], ts_[M + 1];   // e^(-j 2 pi k / N)
};

// Spectral noise reduction on real audio, 48 kS/s in and out, processed at 12 kS/s
// (all modes have their audio below 5 kHz):
//   48k -> 12k (FIR, 128 taps) -> STFT -> 12k -> 48k (polyphase FIR)
//   STFT 256 points (46.9 Hz bins), hop 64 (75 % overlap), Hann analysis and synthesis
//   noise PSD: speech-presence-probability tracking (Gerkmann & Hendriks 2012)
//   gain: MMSE log-spectral amplitude (Ephraim & Malah 1985), decision-directed a priori SNR
//   musical noise: spectral floor + smoothing across frequency in noise-dominated bins
// Delay DELAY samples at 48k (24 ms) while on.
class SpectralNR {
public:
    static const int R = 4, N = RealFft::N, HOP = N / 4, K = N / 2 + 1;
    static const int FT = 128;                 // resampling FIR taps (at 48k)
    static const int DELAY = R * N + FT;   // measured: STFT N at 12k + both FIRs
    void begin();
    void setLevel(int level);       // 0 = off (no delay), 1..3 = gentle..strong
    int  level() const { return level_; }
    void setBandHz(float hz);       // highest audio frequency worth processing
    void process(float *x, int n);  // in place, 48 kS/s

private:
    void frame();
    float nrSample(float u);        // one 12k sample through the STFT

    RealFft fft_;
    int   level_ = 0;
    float gmin_ = 0.18f, xi_min_ = 0.01f;
    int   kmax_ = K - 1;
    float win_[N];
    float in_[N], acc_[N], outq_[HOP];
    int   fill_ = 0;
    bool  primed_ = false;
    alignas(16) float buf_[N];
    alignas(16) float X_[2 * K];
    float noise_[K], pbar_[K], prev_a2_[K], g_[K], spp_[K];
    // resampling
    alignas(16) float h_[FT];              // low-pass, unity DC gain (time-reversed = same, symmetric)
    float hp_[R][FT / R];                  // polyphase branches for the interpolator, gain R
    alignas(16) float dh_[2 * FT];         // decimator history (written twice)
    int   dpos_ = 0, phase_ = 0;
    float uh_[2 * (FT / R)];               // interpolator history (12k)
    int   upos_ = 0;
    float yq_[R];                          // next R output samples
};

// Impulse noise blanker on the complex channel stream:
//   impulse = sample whose linear-prediction error (complex LPC, order 16, refitted
//   every 64 samples over the last 512 cleaned samples) jumps far above both its usual
//   and its recent level; steady or slowly changing signals are predictable and do
//   not trigger it.
//   repair: forward prediction while the impulse lasts, then backward prediction
//   from the samples after it, cross-faded (AR interpolation).
//   a "burst" longer than 12 samples is cut there; repeated ones (the signal really
//   changed) raise the threshold until it has followed the signal.
// Delay 64 samples (1.3 ms) while on.
class ImpulseBlanker {
public:
    static const int P = 16, RING = 1024, DELAY = 64, BLK = 64, NBLK = 8;   // LPC window 512
    void setLevel(int level);       // 0 = off (no delay), 1..3 = less..more sensitive
    int  level() const { return level_; }
    void process(float *iq, int n); // in place, interleaved I/Q
    uint32_t blanked() const { return blanked_; }   // samples repaired since start
    uint32_t aborts() const { return aborts_; }     // gaps cut at the maximum length

private:
    void fit();
    void blockCorr(uint32_t o);
    void startGap(uint32_t t);
    void repair(uint32_t gs, uint32_t ge);
    void predict(uint32_t t, float &pr, float &pi) const;

    int   level_ = 0;
    float thr_ = 10;
    float hr_[RING], hi_[RING];     // cleaned signal (forward-filled inside impulses)
    float ar_[P + 1], ai_[P + 1];   // e[n] = x[n] + sum a_k x[n-k]
    uint32_t t_ = 0;
    float bpr_[NBLK][P + 1], bpi_[NBLK][P + 1];   // autocorrelation of each final 64-sample block
    int   nblk_ = 0;
    float emean_ = 0, es_ = 0;
    int   hang_ = 0;
    bool  in_gap_ = false, gap_closed_ = false;
    uint32_t gs_ = 0, ge_ = 0;
    int   clean_ = 0, holdoff_ = 0;
    float peak_ep_ = 0;
    bool  fitted_ = false;
    uint32_t blanked_ = 0, aborts_ = 0;
};
