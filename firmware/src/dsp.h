#pragma once
#include <stdint.h>
#include "nr.h"
#include "notch.h"

// new modes go at the end: the mode is stored in NVS by number
enum Mode : uint8_t { MODE_AM = 0, MODE_LSB, MODE_USB, MODE_CW, MODE_NFM, MODE_SAM, MODE_WFM, MODE_COUNT };
// AM family: envelope or synchronous detector, AGC on the carrier
inline bool isAm(Mode m) { return m == MODE_AM || m == MODE_SAM; }
enum Agc : uint8_t { AGC_OFF = 0, AGC_FAST, AGC_MED, AGC_SLOW, AGC_COUNT };
const char *agcName(Agc a);

const char *modeName(Mode m);
// Bandwidth presets per mode (Hz), terminated by 0.
const uint32_t *bandwidthPresets(Mode m);
// Continuous width per mode: min, max, step (Hz); passband shift limit (0: no shift)
struct BwRange { uint32_t lo, hi, step; int shift_max; };
BwRange bandwidthRange(Mode m);
// Channel sample rate from the FPGA: 48 kS/s, WFM 240 kS/s (the channel FIR runs there;
// the FPGA demodulates and still delivers 48 kS/s)
inline float channelFs(Mode m) { return m == MODE_WFM ? 240000.0f : 48000.0f; }
// WFM carrier magnitude from the FPGA (fpga::setWfm: full scale 2^23 -> 1) -> channel
// amplitude in the usual scale: the CORDIC's gain 1.6468, its output halved, and the
// channel FIR's gain 0.5 in WFM (its taps peak above 1 at full gain: Q1.15 would clip)
const float WFM_MAG_K = 8.0f / 1.6468f;

// Receiver back end: 48 kS/s complex baseband (the FPGA's channel DDC, tuned
// frequency at 0 Hz; CW: carrier at +pitch) -> 48 kS/s audio out.
//   channel filter (in the FPGA, taps designed here) -> demodulator -> auto notch ->
//   noise reduction -> AGC -> squelch
// WFM: the FPGA filters at 240 kS/s and demodulates; the samples are {audio, carrier
// magnitude} (fpga::setWfm), here only de-emphasis, the 15 kHz low-pass and squelch.
class Demod {
public:
    static const int CH_TAPS = 127;
    void begin();
    void configure(Mode mode, float bandwidth_hz, float cw_pitch_hz, float shift_hz = 0);
    // design the channel filter now if the mode/bandwidth changed
    void prepare() { if (dirty_) designChannel(); }
    // after a redesign, once: the taps for the FPGA (h[k] multiplies x[n-k]),
    // Q1.15 << shift
    bool takeFpgaTaps(int16_t re[CH_TAPS], int16_t im[CH_TAPS], int &shift);
    void fpgaTaps(int16_t re[CH_TAPS], int16_t im[CH_TAPS], int &shift) const;
    // The same channel filter in software (float taps): host tests, and on the
    // device the blanker's correction (filter of "repaired - raw"), which is zero
    // almost always: output zero without computing while the last CH_TAPS inputs were.
    void filterSoft(const float *x, float *y, int n);
    // filt: n channel-filtered complex samples (interleaved). out: n stereo int16
    // frames. Returns n. rec (optional): n mono int16 samples before the volume
    // control, for recording
    int process(const float *filt, int n, int16_t *out, float volume, int16_t *rec = nullptr);
    // AGC: speed, and maximum gain in dB (with AGC_OFF: the fixed gain)
    void setAgc(Agc mode, float max_gain_db);
    float signalDb() const { return sig_db_; }   // channel power, dBFS
    float agcGainDb() const { return agc_db_; }  // gain currently applied
    void setNr(int level);                       // 0 = off, 1..3
    int  nr() const { return nr_.level(); }
    void setNotch(bool on);                      // SSB and AM only (CW would lose its tone)
    int  notches() const { return notch_.active(); }
    // Squelch 0 = off, 1..3 (opens on weaker .. only on stronger signals).
    //   NFM: noise squelch, the discriminator's noise above the voice band.
    //   other modes: channel power over a tracked noise floor.
    void setSquelch(int level);
    bool squelchOpen() const { return sq_level_ == 0 || sq_open_; }
    static constexpr float SQ_NONE = -999;
    float squelchMetric() const { return sq_metric_; }   // NFM: noise dB; else dB over the floor
    // would the squelch be open at this level (1..3) right now, whatever its own setting (the scanner)
    bool squelchWouldOpen(int level) const;
    // SAM: carrier PLL locked, and the carrier's offset from the tuned frequency (Hz)
    bool  samLocked() const { return sam_lock_ > 0.7f; }
    float samOffsetHz() const;

private:
    void designChannel();

    // Coefficients are kept in 4 copies shifted by 0..3 samples and zero padded, so
    // every dot product can run on 16-byte aligned data (esp-dsp aes3 kernel).
    static const int CH_STRIDE  = (CH_TAPS + 3 + 3) & ~3;

    Mode  mode_ = MODE_USB;
    float bw_ = 2400, pitch_ = 700, shift_ = 0;
    bool  dirty_ = true;

    // channel filter (complex taps)
    alignas(16) float ch_hr4_[4 * CH_STRIDE], ch_hi4_[4 * CH_STRIDE];   // time-reversed taps
    alignas(16) float ch_i_[2 * CH_TAPS + 4], ch_q_[2 * CH_TAPS + 4];
    int   ch_pos_ = 0, ch_nz_ = 0;
    bool  ch_real_ = true;      // taps are real (AM/NFM)
    int16_t fq_re_[CH_TAPS] = {}, fq_im_[CH_TAPS] = {};
    int   fq_shift_ = 0;
    bool  fq_new_ = false;

    // demod state
    float am_dc_ = 0, fm_pi_ = 1, fm_pq_ = 0, fm_de_ = 0, hp_x_ = 0, hp_y_ = 0;
    // SAM: carrier PLL (NCO phasor, frequency in rad/sample, lock indicator 0..1)
    float sam_c_ = 1, sam_s_ = 0, sam_f_ = 0, sam_fmax_ = 0, sam_lock_ = 0;
    float sam_kp_ = 0, sam_ki_ = 0, sam_mag_ = 1e-6f, sam_inv_ = 0, sam_pi_ = 0, sam_pq_ = 0;
    // AGC with look-ahead: the audio is delayed by AGC_LA samples so the gain is
    // already down when a loud peak reaches the output (no attack clicks).
    static const int AGC_LA = 96;            // 2 ms
    Agc   agc_mode_ = AGC_MED;
    float agc_max_ = 3162.0f;                // 70 dB
    float agc_decay_ = 0.9999f;              // peak decay per sample
    int   agc_hang_n_ = 0, agc_hang_ = 0;
    float agc_peak_ = 1e-4f, agc_gain_ = 1, agc_db_ = 0;
    float agc_buf_[AGC_LA] = {};
    int   agc_pos_ = 0;
    float pow_acc_ = 0; int pow_n_ = 0;
    float sig_db_ = -150;

    // noise reduction on the demodulated audio; the AGC detector of AM (the carrier)
    // is delayed to match
    SpectralNR nr_;
    AutoNotch notch_;
    bool notch_on_ = false;

    // squelch: evaluated every SQ_BLOCK samples
    static const int SQ_BLOCK = 480;         // 10 ms
    int   sq_level_ = 0;
    bool  sq_open_ = false;
    float sq_acc_ = 0; int sq_n_ = 0;
    float sq_p_ = SQ_NONE, sq_floor_ = 999, sq_metric_ = 0;   // SQ_NONE: nothing measured since a change
    int   sq_hang_ = 0;
    float sq_gain_ = 1;
    float fm_d1_ = 0, fm_d2_ = 0;            // discriminator history (noise high-pass)
    // WFM: 15 kHz audio low-pass (removes the 19 kHz pilot), history doubled for the
    // window dot product
    static const int WFM_TAPS = 47;
    static const int WFM_STRIDE = (WFM_TAPS + 3 + 3) & ~3;
    alignas(16) float wfm_h4_[4 * WFM_STRIDE];
    alignas(16) float wfm_x_[2 * WFM_TAPS + 4];
    int   wfm_pos_ = 0;
    void squelchBlock();
    static const int MAX_N = 256;
    float aud_[MAX_N], det_[MAX_N];
    float det_ring_[SpectralNR::DELAY] = {};
    int   det_pos_ = 0;
};

// In-place radix-2 complex FFT, n = power of two (interleaved re,im).
void fft_complex(float *data, int n);
