#pragma once
// Automatic notch for steady tones (heterodynes, carriers next to an SSB signal) in
// the demodulated audio, 48 kS/s.
//
// Detection: the audio, decimated to 12 kS/s, goes through a 512-point FFT (23 Hz bins,
// Blackman-Harris) 23 times a second. Spectral peaks well above the median level are
// tracked from frame to frame; a track becomes a tone only after ~0.9 s at a steady
// frequency and level. Speech never qualifies: its harmonics glide and its level jumps.
//
// Removal: per tone a second-order IIR notch (zeros on the unit circle, poles just
// inside them, -3 dB width 25 Hz) at the track's frequency. Parabolic interpolation on
// the Blackman-Harris spectrum, smoothed over frames, puts it within a fraction of a Hz,
// so the narrow notch is deep (> 30 dB) and follows a drifting tone. Up to MAX_NOTCH
// tones at once; notches fade in and out over 20 ms.
#include <stdint.h>

class AutoNotch {
public:
    static const int MAX_NOTCH = 3;
    void begin();
    void setEnabled(bool on);
    bool enabled() const { return on_; }
    void setBandHz(float hz);          // highest audio frequency to look at
    void process(float *x, int n);     // in place, 48 kS/s
    int  active() const;               // tones being notched now
    float freq(int i) const;           // Hz of notch i (0 if idle)
    void dump() const;                 // host test: tracks

private:
    static const int N = 512, DEC = 4, HIST = 6;
    void analyse();

    bool  on_ = false;
    float band_hz_ = 3000;
    // decimator (4-sample average) and analysis buffer
    float acc_ = 0;
    int   acc_n_ = 0;
    float buf_[N];
    int   buf_n_ = 0;
    float win_[N];
    float fft_[2 * N];
    float pdb_[N / 2];

    struct Track {
        bool  used;
        float f;            // Hz, refined
        float db;           // smoothed level
        int   age, miss, steady;
    };
    static const int MAX_TRACK = 8;
    Track tr_[MAX_TRACK] = {};

    struct Notch {
        bool  on;
        int   track;
        float c, c_t;           // cos(w): now, target from the track
        float y1, y2;           // pole-part state
        float mix;              // 0..1 fade in / out
    };
    Notch nt_[MAX_NOTCH] = {};
};
