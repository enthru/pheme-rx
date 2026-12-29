#include "ft8_rx.h"
#include <math.h>
#include <string.h>
#include <stdlib.h>
#include <algorithm>

extern "C" {
#include <ft8/decode.h>
#include <ft8/encode.h>
#include <ft8/message.h>
#include <fft/kiss_fft.h>
}

#ifdef ARDUINO
#include <Arduino.h>
#include <esp_heap_caps.h>
#include <sys/time.h>
static void *big_alloc(size_t n) { return heap_caps_malloc(n, MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT); }
#else
static void *big_alloc(size_t n) { return malloc(n); }
#endif

namespace ft8 {

static const float K_2PI = 6.283185307f;
static const int TIME_OSR = 2, FREQ_OSR = 2;
static const int NFFT = BLOCK * FREQ_OSR;          // 3840 -> 3.125 Hz bins
static const int SUB = BLOCK / TIME_OSR;           // 960
static const float FLOOR_AT = -95.0f;              // noise floor is mapped here (ft8_lib scale: -120..+7.5 dB)
static const int K_MIN_SCORE = 10, K_MAX_CAND = 140, K_LDPC_ITER = 25, K_MAX_DECODED = 50;

// ---------------------------------------------------------------- decimator
void Decim4::begin()
{
    // Kaiser low-pass, cutoff 5.5 kHz at 48 kHz: flat to ~3.2 kHz, deep stop above ~7.8 kHz
    const float fc = 5500.0f / 48000.0f, beta = 7.0f;
    auto i0 = [](float x) { float s = 1, t = 1; for (int k = 1; k < 25; k++) { t *= (x / (2 * k)) * (x / (2 * k)); s += t; } return s; };
    float m = (TAPS - 1) * 0.5f, sum = 0;
    for (int i = 0; i < TAPS; i++) {
        float t = i - m, r = t / m;
        float s = t == 0 ? 2 * fc : sinf(K_2PI * fc * t) / ((float)M_PI * t);
        h_[i] = s * i0(beta * sqrtf(std::max(0.0f, 1 - r * r))) / i0(beta);
        sum += h_[i];
    }
    for (int i = 0; i < TAPS; i++) h_[i] /= sum;
    memset(bi_, 0, sizeof(bi_));
    memset(bq_, 0, sizeof(bq_));
    pos_ = cnt_ = 0;
}

int Decim4::process(const float *in, int n, float *out)
{
    int k = 0;
    for (int s = 0; s < n; s++) {
        bi_[pos_] = bi_[pos_ + TAPS] = in[2 * s];
        bq_[pos_] = bq_[pos_ + TAPS] = in[2 * s + 1];
        if (++pos_ == TAPS) pos_ = 0;
        if (++cnt_ < 4) continue;
        cnt_ = 0;
        const float *pi = bi_ + pos_, *pq = bq_ + pos_;   // oldest .. newest (symmetric taps)
        float a = 0, b = 0;
        for (int i = 0; i < TAPS; i++) { a += h_[i] * pi[i]; b += h_[i] * pq[i]; }
        out[2 * k] = a;
        out[2 * k + 1] = b;
        k++;
    }
    return k;
}

// ---------------------------------------------------------------- waterfall
struct Mon {
    ftx_waterfall_t wf;
    int min_bin, max_bin;
    float *window;          // NFFT
    float *frame;           // NFFT complex, sliding analysis frame
    kiss_fft_cfg cfg;
    kiss_fft_cpx *tin, *tout;
};

bool Decoder::begin()
{
    Mon *m = (Mon *)calloc(1, sizeof(Mon));
    if (!m) return false;
    m->min_bin = (int)(WF_F0 * FT8_SYMBOL_PERIOD);
    m->max_bin = (int)(WF_F1 * FT8_SYMBOL_PERIOD) + 1;
    ftx_waterfall_t &wf = m->wf;
    wf.max_blocks = SLOT_BLOCKS;
    wf.num_bins = m->max_bin - m->min_bin;
    wf.time_osr = TIME_OSR;
    wf.freq_osr = FREQ_OSR;
    wf.block_stride = TIME_OSR * FREQ_OSR * wf.num_bins;
    wf.protocol = FTX_PROTOCOL_FT8;
    wf.mag = (WF_ELEM_T *)big_alloc((size_t)SLOT_BLOCKS * wf.block_stride);
    m->window = (float *)big_alloc(NFFT * sizeof(float));
    m->frame = (float *)big_alloc(2 * NFFT * sizeof(float));
    m->tin = (kiss_fft_cpx *)big_alloc(NFFT * sizeof(kiss_fft_cpx));
    m->tout = (kiss_fft_cpx *)big_alloc(NFFT * sizeof(kiss_fft_cpx));
    size_t len = 0;
    kiss_fft_alloc(NFFT, 0, nullptr, &len);
    m->cfg = kiss_fft_alloc(NFFT, 0, big_alloc(len), &len);
    if (!wf.mag || !m->window || !m->frame || !m->tin || !m->tout || !m->cfg) return false;
    for (int i = 0; i < NFFT; i++) {
        float x = sinf((float)M_PI * i / NFFT);
        m->window[i] = x * x / NFFT;
    }
    memset(m->frame, 0, 2 * NFFT * sizeof(float));
    mon_ = m;
    reset();
    return true;
}

void Decoder::reset()
{
    Mon *m = (Mon *)mon_;
    m->wf.num_blocks = 0;
    if (acc_n_ > 0) { floor_db_ = acc_db_ / acc_n_; first_ = false; }   // the previous slot sets the scale
    acc_db_ = 0;
    acc_n_ = 0;
}

int Decoder::blocks() const { return ((Mon *)mon_)->wf.num_blocks; }

void Decoder::process(const float *iq)
{
    Mon *m = (Mon *)mon_;
    ftx_waterfall_t &wf = m->wf;
    if (wf.num_blocks >= wf.max_blocks) return;
    int offset = wf.num_blocks * wf.block_stride;
    for (int ts = 0; ts < TIME_OSR; ts++) {
        memmove(m->frame, m->frame + 2 * SUB, 2 * (NFFT - SUB) * sizeof(float));
        memcpy(m->frame + 2 * (NFFT - SUB), iq + 2 * ts * SUB, 2 * SUB * sizeof(float));
        for (int i = 0; i < NFFT; i++) {
            m->tin[i].r = m->window[i] * m->frame[2 * i];
            m->tin[i].i = m->window[i] * m->frame[2 * i + 1];
        }
        kiss_fft(m->cfg, m->tin, m->tout);

        // dB of every bin; the first slot has no history yet, so its floor follows the
        // current frame (from block 1 on: block 0 still holds the zeroed start)
        static float dbs[FREQ_OSR * 512];
        int cnt = 0;
        float sum = 0;
        for (int fs = 0; fs < FREQ_OSR; fs++) {
            for (int bin = m->min_bin; bin < m->max_bin; bin++) {
                const kiss_fft_cpx &c = m->tout[bin * FREQ_OSR + fs];
                float db = 10.0f * log10f(1e-20f + c.r * c.r + c.i * c.i);
                dbs[cnt++] = db;
                sum += db;
            }
        }
        if (wf.num_blocks >= 1 || floor_db_ > -900) {
            acc_db_ += sum;
            acc_n_ += cnt;
        }
        if (first_ && wf.num_blocks >= 1) floor_db_ = sum / cnt;
        float shift = floor_db_ < -900 ? 0 : FLOOR_AT - floor_db_;
        for (int i = 0; i < cnt; i++) {
            int scaled = (int)(2 * (dbs[i] + shift) + 240);
            wf.mag[offset++] = scaled < 0 ? 0 : (scaled > 255 ? 255 : scaled);
        }

        if (ts == TIME_OSR - 1) {
            // display row: max over the 3.125 Hz bins under each pixel
            const float bin_hz = (float)FS / NFFT;
            for (int px = 0; px < WF_W; px++) {
                int i0 = (int)((WF_F0 + px * (WF_F1 - WF_F0) / WF_W) / bin_hz);
                int i1 = std::max(i0 + 1, (int)((WF_F0 + (px + 1) * (WF_F1 - WF_F0) / WF_W) / bin_hz));
                float p = 0;
                for (int i = i0; i < i1; i++) p = std::max(p, m->tout[i].r * m->tout[i].r + m->tout[i].i * m->tout[i].i);
                int v = (int)(2 * (10.0f * log10f(1e-20f + p) + shift) + 240);
                row_[px] = v < 0 ? 0 : (v > 255 ? 255 : v);
            }
        }
    }
    wf.num_blocks++;
}

// ---------------------------------------------------------------- callsign hashes (from ft8_lib demo)
#define HASH_SIZE 256
static struct { char callsign[12]; uint32_t hash; } s_hash[HASH_SIZE];

static void hash_cleanup(uint8_t max_age)
{
    for (int i = 0; i < HASH_SIZE; i++) {
        if (!s_hash[i].callsign[0]) continue;
        uint8_t age = (uint8_t)(s_hash[i].hash >> 24);
        if (age > max_age) { s_hash[i].callsign[0] = 0; s_hash[i].hash = 0; }
        else s_hash[i].hash = (((uint32_t)age + 1u) << 24) | (s_hash[i].hash & 0x3FFFFFu);
    }
}

static void hash_add(const char *callsign, uint32_t hash)
{
    uint16_t h10 = (hash >> 12) & 0x3FFu;
    int i = (h10 * 23) % HASH_SIZE;
    for (int n = 0; s_hash[i].callsign[0] && n < HASH_SIZE; n++) {
        if ((s_hash[i].hash & 0x3FFFFFu) == hash && !strcmp(s_hash[i].callsign, callsign)) {
            s_hash[i].hash &= 0x3FFFFFu;
            return;
        }
        i = (i + 1) % HASH_SIZE;
    }
    strncpy(s_hash[i].callsign, callsign, 11);
    s_hash[i].callsign[11] = 0;
    s_hash[i].hash = hash;
}

static bool hash_lookup(ftx_callsign_hash_type_t type, uint32_t hash, char *callsign)
{
    uint8_t shift = type == FTX_CALLSIGN_HASH_10_BITS ? 12 : (type == FTX_CALLSIGN_HASH_12_BITS ? 10 : 0);
    uint16_t h10 = (hash >> (12 - shift)) & 0x3FFu;
    int i = (h10 * 23) % HASH_SIZE;
    for (int n = 0; s_hash[i].callsign[0] && n < HASH_SIZE; n++) {
        if (((s_hash[i].hash & 0x3FFFFFu) >> shift) == hash) {
            strcpy(callsign, s_hash[i].callsign);
            return true;
        }
        i = (i + 1) % HASH_SIZE;
    }
    callsign[0] = 0;
    return false;
}

static ftx_callsign_hash_interface_t s_hash_if = {hash_lookup, hash_add};

// ---------------------------------------------------------------- decode
int Decoder::decode(Msg *out, int max, uint32_t slot_utc)
{
    Mon *m = (Mon *)mon_;
    const ftx_waterfall_t *wf = &m->wf;
    static ftx_candidate_t cand[K_MAX_CAND];
    int ncand = ftx_find_candidates(wf, K_MAX_CAND, cand, K_MIN_SCORE);

    // noise: median of the waterfall (median of exponential power = mean - 1.6 dB)
    static uint32_t hist[256];
    memset(hist, 0, sizeof(hist));
    size_t total = (size_t)wf->num_blocks * wf->block_stride;
    for (size_t i = 0; i < total; i += 3) hist[wf->mag[i]]++;
    uint32_t half = 0, acc = 0;
    for (int i = 0; i < 256; i++) half += hist[i];
    half /= 2;
    int med = 0;
    for (; med < 255 && acc + hist[med] < half; med++) acc += hist[med];
    float noise_db = med * 0.5f - 120.0f + 1.6f;
    const float enbw_db = 10.0f * log10f(2500.0f / (1.5f * FS / NFFT));   // hann ENBW of one bin

    static ftx_message_t seen[K_MAX_DECODED];
    int nseen = 0, nout = 0;
    for (int c = 0; c < ncand && nout < max; c++) {
        if (yield) yield();
        const ftx_candidate_t *cd = &cand[c];
        ftx_message_t msg;
        ftx_decode_status_t st;
        if (!ftx_decode_candidate(wf, cd, K_LDPC_ITER, &msg, &st)) continue;
        bool dup = false;
        for (int i = 0; i < nseen && !dup; i++)
            dup = seen[i].hash == msg.hash && !memcmp(seen[i].payload, msg.payload, sizeof(msg.payload));
        if (dup) continue;
        if (nseen < K_MAX_DECODED) seen[nseen++] = msg;

        Msg &o = out[nout];
        ftx_message_offsets_t offs;
        if (ftx_message_decode(&msg, &s_hash_if, o.text, &offs) != FTX_MESSAGE_RC_OK) continue;
        float freq = (m->min_bin + cd->freq_offset + (float)cd->freq_sub / wf->freq_osr) / FT8_SYMBOL_PERIOD;
        float t = (cd->time_offset + (float)cd->time_sub / wf->time_osr) * FT8_SYMBOL_PERIOD;

        // SNR from the power in the bins of the decoded tones
        uint8_t tones[FT8_NN];
        ft8_encode(msg.payload, tones);
        float sp = 0;
        int ns = 0;
        for (int k = 0; k < FT8_NN; k++) {
            int blk = cd->time_offset + k;
            if (blk < 0 || blk >= wf->num_blocks) continue;
            int bin = cd->freq_offset + tones[k];
            if (bin < 0 || bin >= wf->num_bins) continue;
            int idx = blk * wf->block_stride + cd->time_sub * wf->freq_osr * wf->num_bins + cd->freq_sub * wf->num_bins + bin;
            sp += powf(10.0f, (wf->mag[idx] * 0.5f - 120.0f) / 10.0f);
            ns++;
        }
        float nlin = powf(10.0f, noise_db / 10.0f);
        float s = ns ? sp / ns - nlin : 0;
        // -8 dB: fitted to WSJT-X on the ft8_lib test recordings (672 decodes, sd 4.6 dB)
        float snr = s > 0 ? 10.0f * log10f(s / nlin) - enbw_db - 8.0f : -30;

        o.slot = slot_utc;
        o.snr = (int8_t)std::max(-30.0f, std::min(40.0f, roundf(snr)));
        o.dt10 = (int8_t)std::max(-99.0f, std::min(99.0f, roundf((t - 0.5f) * 10)));
        o.freq = (uint16_t)lroundf(freq);
        nout++;
    }
    hash_cleanup(10);
    return nout;
}

} // namespace ft8

// ======================================================================== device glue
#ifdef ARDUINO
namespace ft8 {

static const int RING = 1 << 16;               // complex samples, 5.4 s
static float *s_ring;
static volatile uint32_t s_w;                  // total samples written
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static uint32_t s_anchor_w;                    // sample count ...
static int64_t s_anchor_us;                    // ... and UTC (us) of its arrival
static volatile bool s_active;
static Decim4 s_dec4;
static Decoder s_dec;

static const int HIST = 64;
static Msg s_hist[HIST];
static int s_hist_n, s_hist_head;              // ring of messages
static volatile uint32_t s_serial;

static const int WF_ROWS = 48;
static uint8_t *s_wf;                          // WF_ROWS x WF_W
static volatile uint32_t s_wf_seq;

static Stats s_stats;

static int64_t utc_us()
{
    struct timeval tv;
    gettimeofday(&tv, nullptr);
    return (int64_t)tv.tv_sec * 1000000 + tv.tv_usec;
}

static bool time_ok() { return utc_us() > 1735689600LL * 1000000; }   // after 2025-01-01

// Without UTC the decoder runs on its own slot phase: the clock since boot plus s_ofs_us.
// Hunting: after every slot without decodes the phase moves on by 3.75 s (the decoder
// sees DT of about -2...+2.5 s, so four steps cover the 15 s slot); the first decodes
// lock it, then their DT keeps it in place like the UTC clock below.
static const int64_t HUNT_STEP_US = 3750000;
static const int LOCK_EMPTY_SLOTS = 8;   // a locked phase without decodes this long: hunt again
static volatile int64_t s_ofs_us = 0;
static bool s_locked = false;
static int s_empty = 0;

static int64_t phase_ofs() { return time_ok() ? 0 : s_ofs_us; }

void setActive(bool on) { s_active = on; }
bool active() { return s_active; }

void feed48k(const float *iq, int n)
{
    if (!s_active || !s_ring) return;
    float tmp[2 * 32];
    while (n > 0) {
        int chunk = std::min(n, 120);
        int k = s_dec4.process(iq, chunk, tmp);
        iq += 2 * chunk;
        n -= chunk;
        uint32_t w = s_w;
        for (int i = 0; i < k; i++) {
            uint32_t p = (w + i) & (RING - 1);
            s_ring[2 * p] = tmp[2 * i];
            s_ring[2 * p + 1] = tmp[2 * i + 1];
        }
        s_w = w + k;
    }
    int64_t t = utc_us();   // raw: the phase offset is added when anchoring
    portENTER_CRITICAL(&s_mux);
    s_anchor_w = s_w;
    s_anchor_us = t;
    portEXIT_CRITICAL(&s_mux);
}

static void yield_fn() { vTaskDelay(1); }

// Clock check from the decodes. A clock that runs ahead by x starts our slot x early,
// so every station shows DT = +x. The median DT of the confident decodes, smoothed over
// slots, says how far off the clock is; it is moved only outside a dead band (stations'
// own DT spread is ~0.1-0.2 s; the decoder copes with ~2 s), between slots.
static const int DT_MIN_DECODES = 3;     // per slot, SNR >= DT_MIN_SNR
static const int DT_MIN_SNR = -20;
static const int DT_MIN_SLOTS = 2;       // agreeing slots before a correction
static const float DT_DEADBAND = 0.25f;  // s
static float s_dt_avg = 0;
static int s_dt_slots = 0;

// shift the time base by -dt: the system clock with UTC set, else the FT8 slot phase
static void shiftClock(float dt)
{
    if (time_ok()) {
        int64_t t = utc_us() - (int64_t)lroundf(dt * 1e6f);
        struct timeval tv = {(time_t)(t / 1000000), (suseconds_t)(t % 1000000)};
        settimeofday(&tv, nullptr);
    } else {
        s_ofs_us = s_ofs_us - (int64_t)lroundf(dt * 1e6f);
    }
    s_stats.clock_fixes++;
    s_stats.last_fix_ms = -(int)lroundf(dt * 1000);
}

static void checkClock(const Msg *out, int n)
{
    float d[K_MAX_DECODED];
    int m = 0;
    for (int i = 0; i < n; i++)
        if (out[i].snr >= DT_MIN_SNR) d[m++] = out[i].dt10 * 0.1f;
    if (!time_ok()) {
        if (m == 0) {
            if (s_locked && ++s_empty >= LOCK_EMPTY_SLOTS) {
                s_locked = false;
                Serial.println("ft8: no decodes for 2 min, hunting for the slot phase again");
            }
            if (!s_locked) s_ofs_us = s_ofs_us + HUNT_STEP_US;
            return;
        }
        s_empty = 0;
        if (!s_locked) {
            // first decodes: the phase straight from their median DT
            std::nth_element(d, d + m / 2, d + m);
            float med = d[m / 2];
            s_locked = true;
            s_dt_avg = 0;
            s_dt_slots = 0;
            s_stats.dt_avg_ms = 0;
            shiftClock(med);
            Serial.printf("ft8: slot phase locked from %d decodes (median DT %+.2f s), no UTC\n", m, med);
            return;
        }
    }
    if (m < DT_MIN_DECODES) return;
    std::nth_element(d, d + m / 2, d + m);
    float med = d[m / 2];
    s_dt_avg = s_dt_slots ? s_dt_avg + (med - s_dt_avg) * 0.5f : med;
    s_dt_slots++;
    s_stats.dt_avg_ms = (int)lroundf(s_dt_avg * 1000);
    if (s_dt_slots < DT_MIN_SLOTS || fabsf(s_dt_avg) <= DT_DEADBAND) return;
    shiftClock(s_dt_avg);
    Serial.printf("ft8: %s moved %+.2f s (median DT %+.2f s over %d slots, %d decodes in the last)\n",
                  time_ok() ? "clock" : "slot phase", -s_dt_avg, s_dt_avg, s_dt_slots, m);
    s_dt_avg = 0;
    s_dt_slots = 0;
    s_stats.dt_avg_ms = 0;
}

static void task(void *)
{
    static float blk[2 * BLOCK];
    static Msg out[K_MAX_DECODED];
    enum { WAIT, RUN } state = WAIT;
    uint32_t s0 = 0, slot = 0;
    int k = 0;
    bool was_ok = false;
    for (;;) {
        s_stats.time_ok = time_ok();
        if (s_stats.time_ok != was_ok) {        // UTC came (or went): a different time base
            was_ok = s_stats.time_ok;
            s_locked = false;
            s_empty = 0;
            s_dt_avg = 0;
            s_dt_slots = 0;
            state = WAIT;
        }
        s_stats.phase_ok = s_stats.time_ok || s_locked;
        if (!s_active) {
            state = WAIT;
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }
        if (state == WAIT) {
            portENTER_CRITICAL(&s_mux);
            uint32_t aw = s_anchor_w;
            int64_t at = s_anchor_us;
            portEXIT_CRITICAL(&s_mux);
            at += phase_ofs();
            if (aw < (uint32_t)BLOCK) { vTaskDelay(pdMS_TO_TICKS(50)); continue; }
            int64_t slot_us = at / 15000000 * 15000000;
            int64_t into = at - slot_us;                       // how far the anchor is into its slot
            slot = (uint32_t)(slot_us / 1000000);
            s0 = aw - (uint32_t)(into * FS / 1000000);
            if (into > 4000000) { slot += 15; s0 += 15 * FS; }   // too late (ring would not hold it): next slot
            s_dec.reset();
            k = 0;
            state = RUN;
        }
        uint32_t w = s_w;
        uint32_t start = s0 + (uint32_t)k * BLOCK;
        if ((int32_t)(w - (start + BLOCK)) < 0) { vTaskDelay(pdMS_TO_TICKS(20)); continue; }
        if (w - start > (uint32_t)(RING - BLOCK)) { state = WAIT; continue; }   // fell behind
        for (int i = 0; i < BLOCK; i++) {
            uint32_t p = (start + i) & (RING - 1);
            blk[2 * i] = s_ring[2 * p];
            blk[2 * i + 1] = s_ring[2 * p + 1];
        }
        s_dec.process(blk);
        memcpy(s_wf + (s_wf_seq % WF_ROWS) * WF_W, s_dec.row(), WF_W);
        s_wf_seq++;
        if (++k < SLOT_BLOCKS) continue;

        uint32_t t0 = millis();
        int n = s_dec.decode(out, K_MAX_DECODED, slot);
        s_stats.last_ms = millis() - t0;
        s_stats.slots++;
        s_stats.decoded += n;
        s_stats.floor_db = s_dec.floorDb();
        // strongest first within the slot
        std::sort(out, out + n, [](const Msg &a, const Msg &b) { return a.snr > b.snr; });
        checkClock(out, n);   // at the slot boundary: the next slot is anchored afresh
        portENTER_CRITICAL(&s_mux);
        for (int i = 0; i < n; i++) {
            s_hist[s_hist_head] = out[i];
            s_hist_head = (s_hist_head + 1) % HIST;
            if (s_hist_n < HIST) s_hist_n++;
        }
        s_serial++;
        portEXIT_CRITICAL(&s_mux);
        state = WAIT;
    }
}

void begin()
{
    s_ring = (float *)big_alloc(2 * RING * sizeof(float));
    s_wf = (uint8_t *)big_alloc(WF_ROWS * WF_W);
    if (!s_ring || !s_wf || !s_dec.begin()) {
        Serial.println("ft8: alloc failed");
        s_ring = nullptr;
        return;
    }
    memset(s_wf, 0, WF_ROWS * WF_W);
    s_dec4.begin();
    s_dec.yield = yield_fn;
    // core 0, below the DSP task: decoding uses the idle time there
    xTaskCreatePinnedToCore(task, "ft8", 12288, nullptr, 1, nullptr, 0);
}

int messages(Msg *out, int max, uint32_t *serial)
{
    portENTER_CRITICAL(&s_mux);
    int n = std::min(max, s_hist_n);
    for (int i = 0; i < n; i++) out[i] = s_hist[(s_hist_head - n + i + HIST) % HIST];
    if (serial) *serial = s_serial;
    portEXIT_CRITICAL(&s_mux);
    return n;
}

int wfRows(uint8_t *out, int max, uint32_t &seq)
{
    uint32_t cur = s_wf_seq;
    if (cur - seq > (uint32_t)WF_ROWS) seq = cur - WF_ROWS;
    int n = 0;
    while (seq != cur && n < max) {
        memcpy(out + n * WF_W, s_wf + (seq % WF_ROWS) * WF_W, WF_W);
        seq++;
        n++;
    }
    return n;
}

Stats stats()
{
    Stats s = s_stats;
    s.slot_pos_ms = (int)(((utc_us() + phase_ofs()) / 1000) % 15000);
    return s;
}

} // namespace ft8
#endif
