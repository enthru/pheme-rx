#pragma once
// FT8 receiver: complex 12 kS/s baseband (dial = 0 Hz, USB side = positive
// frequencies) -> waterfall -> ft8_lib decoder.
//
// The waterfall is built from a complex FFT, so the lower sideband never folds
// onto the 200..3000 Hz band the decoder looks at (a real 12 kHz audio stream would
// need a very sharp filter for that).
#include <stdint.h>
#include <time.h>

namespace ft8 {

static const int FS = 12000;               // complex samples per second
static const int BLOCK = 1920;             // one symbol, 160 ms
static const int SLOT_BLOCKS = 93;         // 14.88 s of each 15 s slot
static const int WF_W = 480;               // waterfall row width, 200..3000 Hz
static const float WF_F0 = 200, WF_F1 = 3000;

struct Msg {
    uint32_t slot;          // UTC seconds of the slot start (without UTC: of the decoder's own slot clock)
    int8_t   snr;           // dB in 2500 Hz, WSJT-X style estimate
    int8_t   dt10;          // time offset, 0.1 s
    uint16_t freq;          // audio frequency, Hz
    char     text[36];
};

// 48 kS/s complex -> 12 kS/s complex, low-pass +-3.2 kHz (47 taps, computed once per output)
class Decim4 {
public:
    void begin();
    // returns the number of complex samples written to out (interleaved)
    int process(const float *in, int n, float *out);
private:
    static const int TAPS = 47;
    float h_[TAPS];
    float bi_[2 * TAPS], bq_[2 * TAPS];
    int pos_ = 0, cnt_ = 0;
};

// Waterfall builder and decoder for one slot at a time. Portable (host tests use it).
class Decoder {
public:
    bool begin();
    void reset();                          // start a new slot
    void process(const float *iq);         // BLOCK complex samples
    int  blocks() const;
    // decode the accumulated slot; slot_utc is stamped into the messages
    int  decode(Msg *out, int max, uint32_t slot_utc);
    // last waterfall row (0..255, ~0.5 dB steps, noise floor near 50)
    const uint8_t *row() const { return row_; }
    void (*yield)() = nullptr;             // called between candidates (RTOS friendliness)
    float floorDb() const { return floor_db_; }
private:
    void *mon_ = nullptr;
    uint8_t row_[WF_W];
    float floor_db_ = -999, acc_db_ = 0;
    int acc_n_ = 0;
    bool first_ = true;
};

// ---- device side (ESP32) ----
void begin();                              // allocate, start the decoder task
void setActive(bool on);
bool active();
// called by the DSP task with 48 kS/s complex baseband (after the /5 decimator)
void feed48k(const float *iq, int n);
// history of decoded messages, oldest first; returns count. serial changes on new decodes.
int  messages(Msg *out, int max, uint32_t *serial);
// waterfall rows produced since `seq`; copies up to max rows (WF_W bytes each), newest last
int  wfRows(uint8_t *out, int max, uint32_t &seq);
struct Stats {
    uint32_t slots, decoded, last_ms, cands;
    float floor_db;
    bool time_ok;           // UTC set
    bool phase_ok;          // slot timing known: UTC set, or locked from the decodes
    int slot_pos_ms;
    int dt_avg_ms;          // smoothed median DT of the decodes (clock error estimate)
    uint32_t clock_fixes;   // clock corrections made from the decodes
    int last_fix_ms;        // the last one, + = clock moved forward
};
Stats stats();

} // namespace ft8
