#include "rds.h"
#include <math.h>
#include <string.h>

#ifdef ESP_PLATFORM
#include <esp_attr.h>
#include "dsps_dotprod.h"
#define HOT IRAM_ATTR
// a, b 16-byte aligned, n multiple of 4
static inline float dot(const float *a, const float *b, int n)
{
    float r;
    dsps_dotprod_f32_aes3(a, b, &r, n);
    return r;
}
#else
#define HOT
static inline float dot(const float *a, const float *b, int n)
{
    float r = 0;
    for (int i = 0; i < n; i++) r += a[i] * b[i];
    return r;
}
#endif

namespace rds {

static const float TWO_PI = 6.283185307f;
static const int   DEC = 4;                    // 48 -> 12 kS/s
static const float FS = 12000.0f;
static const int   NT = 96;                    // low-pass taps (multiple of 4: aligned windows)
static const float BIT_HZ = 1187.5f;
static const int   HALF = 5;                   // samples per half symbol at 12 kS/s (10.1 per symbol)

// ---------------- front end: low-pass +-3.2 kHz, decimate by 4 ----------------
alignas(16) static float s_h[NT];
alignas(16) static float s_bi[2 * NT], s_bq[2 * NT];
static int  s_pos = 0;
static bool s_ready = false;

// ---------------- Costas loop ----------------
static float c_c = 1, c_s = 0, c_f = 0, c_pwr = 1e-12f;
static float c_kp, c_ki, c_fmax;

// ---------------- matched filter, symbol clock ----------------
static float m_ring[2 * HALF];
static int   m_pos = 0;
static float m_prev = 0, m_center = 0, m_early = 0;
static float t_ph = 0;
static bool  t_pend = false;
static int   last_sym = 0;

// ---------------- blocks ----------------
static const uint16_t G = 0x5B9;               // x^10 + x^8 + x^7 + x^5 + x^4 + x^3 + 1
static const uint16_t OFS[5] = {0x0FC, 0x198, 0x168, 0x350, 0x1B4};   // A B C C' D
static uint16_t s_syn1[26];                    // syndrome of a single-bit error at bit i
static uint32_t s_reg = 0;                     // last 26 bits, newest in bit 0
static int  s_nbits = 0;                       // bits received (saturates)
static bool s_sync = false;
static int  s_exp = 0;                         // synced: next block 0..3 (A B C D)
static int  s_bitcnt = 0;                      // synced: bits into the current block
static int  s_prev_blk = -1, s_since = 0;      // searching: last block found, bits since
static int  s_bad_run = 0;
static uint32_t s_ok = 0, s_bad = 0;

// ---------------- groups ----------------
static uint16_t g_blk[4];
static bool     g_val[4];
static bool     g_cprime = false;
static uint16_t s_pi = 0;
static uint8_t  s_pty = 0;
static char     ps_buf[8], ps_cand[8];
static uint8_t  ps_mask = 0;                   // confirmed segments
static bool     ps_have = false;
static char     rt_buf[64];
static int      rt_ab = -1;
static bool     rt_have = false;
static int64_t  ct_utc = 0;
static bool     ct_new = false;
static bool     s_dirty = true;

// ---------------- published snapshot (seqlock) ----------------
static volatile uint32_t s_seq = 0;
static Info s_pub;

static uint16_t rem26(uint32_t v)
{
    for (int i = 25; i >= 10; i--)
        if (v >> i & 1) v ^= (uint32_t)G << (i - 10);
    return (uint16_t)v;
}

static void init()
{
    // Kaiser low-pass, beta 5, cutoff 3.2 kHz at 48 kS/s: passes the RDS band
    // (+-2.4 kHz), stops the stereo difference signal from ~4 kHz on
    const float fc = 3200.0f / 48000.0f, beta = 5.0f;
    auto i0 = [](float x) {
        float s = 1, t = 1, q = x * x / 4;
        for (int k = 1; k < 25; k++) { t *= q / (k * k); s += t; }
        return s;
    };
    float m = (NT - 1) * 0.5f, sum = 0, ib = i0(beta);
    for (int i = 0; i < NT; i++) {
        float t = i - m;
        float s = sinf(TWO_PI * fc * t) / ((float)M_PI * t);
        float r = t / m;
        s_h[i] = s * i0(beta * sqrtf(fmaxf(0, 1 - r * r))) / ib;
        sum += s_h[i];
    }
    for (int i = 0; i < NT; i++) s_h[i] /= sum;
    for (int i = 0; i < 26; i++) s_syn1[i] = rem26(1u << i);
    // Costas: 2nd order, natural frequency 10 Hz, damping 0.707; pulls in the few Hz
    // between the station's and our clock (57 kHz x ppm)
    float wn = TWO_PI * 10.0f / FS;
    c_kp = 2 * 0.707f * wn;
    c_ki = wn * wn;
    c_fmax = TWO_PI * 60.0f / FS;
    s_ready = true;
}

static void publish()
{
    s_seq++;
    __sync_synchronize();
    s_pub.synced = s_sync;
    s_pub.pi = s_pi;
    s_pub.pty = s_pty;
    if (ps_have) { memcpy(s_pub.ps, ps_buf, 8); s_pub.ps[8] = 0; }
    else s_pub.ps[0] = 0;
    if (rt_have) {
        int n = 64;
        memcpy(s_pub.rt, rt_buf, 64);
        for (int i = 0; i < 64; i++) if (rt_buf[i] == '\r') { n = i; break; }
        while (n > 0 && s_pub.rt[n - 1] == ' ') n--;
        s_pub.rt[n] = 0;
    } else {
        s_pub.rt[0] = 0;
    }
    s_pub.blocks_ok = s_ok;
    s_pub.blocks_bad = s_bad;
    __sync_synchronize();
    s_seq++;
    s_dirty = false;
}

void reset()
{
    if (!s_ready) init();
    memset(s_bi, 0, sizeof(s_bi));
    memset(s_bq, 0, sizeof(s_bq));
    s_pos = 0;
    c_c = 1; c_s = 0; c_f = 0; c_pwr = 1e-12f;
    memset(m_ring, 0, sizeof(m_ring));
    m_pos = 0; m_prev = m_center = m_early = 0; t_ph = 0; t_pend = false; last_sym = 0;
    s_reg = 0; s_nbits = 0; s_sync = false; s_exp = 0; s_bitcnt = 0;
    s_prev_blk = -1; s_since = 0; s_bad_run = 0; s_ok = s_bad = 0;
    memset(g_val, 0, sizeof(g_val));
    s_pi = 0; s_pty = 0;
    memset(ps_buf, ' ', 8); memset(ps_cand, 0, 8); ps_mask = 0; ps_have = false;
    memset(rt_buf, ' ', 64); rt_ab = -1; rt_have = false;
    ct_new = false;
    publish();
}

static char chr(uint8_t c)
{
    if (c == 0x0D) return '\r';
    return (c >= 0x20 && c < 0x7F) ? (char)c : '?';
}

static void group()
{
    if (g_val[0]) { if (s_pi != g_blk[0]) s_dirty = true; s_pi = g_blk[0]; }
    if (!g_val[1]) return;
    uint16_t b = g_blk[1], c = g_blk[2], d = g_blk[3];
    int type = b >> 12, ver = b >> 11 & 1;
    uint8_t pty = b >> 5 & 31;
    if (pty != s_pty) { s_pty = pty; s_dirty = true; }
    if (type == 0 && g_val[3]) {
        // programme service name: two characters per group; a pair is taken when it
        // came twice in a row (a wrong pair that passed the check does not stick)
        int seg = b & 3;
        char p0 = chr(d >> 8), p1 = chr(d & 0xFF);
        if (ps_cand[2 * seg] == p0 && ps_cand[2 * seg + 1] == p1) {
            if (ps_buf[2 * seg] != p0 || ps_buf[2 * seg + 1] != p1) s_dirty = true;
            ps_buf[2 * seg] = p0;
            ps_buf[2 * seg + 1] = p1;
            ps_mask |= 1 << seg;
            if (ps_mask == 15 && !ps_have) { ps_have = true; s_dirty = true; }
        }
        ps_cand[2 * seg] = p0;
        ps_cand[2 * seg + 1] = p1;
    } else if (type == 2) {
        int ab = b >> 4 & 1, a = b & 15;
        if (ab != rt_ab) {                      // the A/B flag flips: a new text
            if (rt_ab >= 0) memset(rt_buf, ' ', 64);
            rt_ab = ab;
        }
        if (ver == 0) {
            if (g_val[2]) { rt_buf[4 * a] = chr(c >> 8); rt_buf[4 * a + 1] = chr(c & 0xFF); rt_have = true; }
            if (g_val[3]) { rt_buf[4 * a + 2] = chr(d >> 8); rt_buf[4 * a + 3] = chr(d & 0xFF); rt_have = true; }
        } else if (g_val[3]) {
            rt_buf[2 * a] = chr(d >> 8);
            rt_buf[2 * a + 1] = chr(d & 0xFF);
            rt_have = true;
        }
        s_dirty = true;
    } else if (type == 4 && ver == 0 && g_val[2] && g_val[3]) {
        // clock time: modified Julian day, UTC hour and minute
        uint32_t mjd = (uint32_t)(b & 3) << 15 | c >> 1;
        int hour = (c & 1) << 4 | d >> 12, minute = d >> 6 & 63;
        if (mjd > 58000 && mjd < 80000 && hour < 24 && minute < 60) {
            ct_utc = ((int64_t)mjd - 40587) * 86400 + hour * 3600 + minute * 60;
            ct_new = true;
        }
    }
}

static void block(int idx, uint16_t data, bool ok)
{
    if (ok) s_ok++; else s_bad++;
    if (idx == 0) memset(g_val, 0, sizeof(g_val));
    g_blk[idx] = data;
    g_val[idx] = ok;
    if (idx == 3) group();
}

static void bit(int b)
{
    s_reg = (s_reg << 1 | b) & 0x3FFFFFF;
    if (s_nbits < 26) s_nbits++;
    if (!s_sync) {
        // search: a block with any offset; two of them 26 bits apart, in order, = sync
        s_since++;
        if (s_nbits < 26) return;
        uint16_t r = rem26(s_reg);
        int found = -1;
        for (int i = 0; i < 5; i++) if (r == OFS[i]) found = i == 4 ? 3 : i == 3 ? 2 : i;
        if (found < 0) return;
        if (s_prev_blk >= 0 && s_since == 26 && found == (s_prev_blk + 1) % 4) {
            s_sync = true;
            s_bad_run = 0;
            s_bitcnt = 0;
            s_exp = (found + 1) % 4;
            block(found, s_reg >> 10, true);
            s_dirty = true;
        }
        s_prev_blk = found;
        s_since = 0;
        return;
    }
    if (++s_bitcnt < 26) return;
    s_bitcnt = 0;
    uint16_t r = rem26(s_reg);
    uint32_t v = s_reg;
    bool ok = false;
    int nofs = s_exp == 2 ? 2 : 1;
    for (int k = 0; k < nofs && !ok; k++) {
        uint16_t o = OFS[s_exp == 3 ? 4 : s_exp == 2 ? 2 + k : s_exp];
        uint16_t syn = r ^ o;
        if (syn == 0) { ok = true; break; }
        for (int i = 0; i < 26; i++)
            if (s_syn1[i] == syn) { v ^= 1u << i; ok = true; break; }
    }
    block(s_exp, v >> 10, ok);
    s_exp = (s_exp + 1) % 4;
    if (ok) s_bad_run = 0;
    else if (++s_bad_run >= 12) {               // ~0.26 s of garbage: search again
        s_sync = false;
        s_prev_blk = -1;
        s_dirty = true;
    }
}

// one 12 kS/s complex sample
static void HOT sample(float zr, float zi)
{
    // Costas loop: the BPSK subcarrier onto I
    float yr = zr * c_c + zi * c_s;
    float yi = zi * c_c - zr * c_s;
    float p = yr * yr + yi * yi;
    c_pwr += (p - c_pwr) * 0.002f;
    float err = yr * yi / (c_pwr + 1e-20f);
    if (err > 1) err = 1;
    if (err < -1) err = -1;
    c_f += c_ki * err;
    if (c_f > c_fmax) c_f = c_fmax;
    if (c_f < -c_fmax) c_f = -c_fmax;
    float d = c_f + c_kp * err;
    float d2 = d * d, cd = 1 - 0.5f * d2, sd = d * (1 - d2 * (1.0f / 6));
    float c = c_c * cd - c_s * sd, s = c_s * cd + c_c * sd;
    float g = 1.5f - 0.5f * (c * c + s * s);
    c_c = c * g;
    c_s = s * g;

    // biphase matched filter: newer half minus older half of the last symbol length
    m_ring[m_pos] = yr;
    if (++m_pos == 2 * HALF) m_pos = 0;
    float m = 0;
    for (int i = 0; i < 2 * HALF; i++) {
        int age = (m_pos - 1 - i + 2 * HALF) % (2 * HALF);   // 0 = newest
        m += age < HALF ? m_ring[i] : -m_ring[i];
    }

    // symbol clock: decide one sample after the wrap, with the samples on both sides
    // for the early-late timing error
    if (t_pend) {
        t_pend = false;
        float e = (fabsf(m) - fabsf(m_early)) / (fabsf(m_center) + 1e-20f);
        if (e > 1) e = 1;
        if (e < -1) e = -1;
        t_ph -= 0.02f * e;                       // late side larger: sample later
        int sym = m_center > 0 ? 1 : 0;
        bit(sym ^ last_sym);                     // differential decoding
        last_sym = sym;
    }
    t_ph += BIT_HZ / FS;
    if (t_ph >= 1) {
        t_ph -= 1;
        t_pend = true;
        m_center = m;
        m_early = m_prev;
    }
    m_prev = m;
}

void HOT feed(const float *iq, int n)
{
    if (!s_ready) reset();
    for (int k = 0; k < n; k++) {
        s_bi[s_pos] = s_bi[s_pos + NT] = iq[2 * k];
        s_bq[s_pos] = s_bq[s_pos + NT] = iq[2 * k + 1];
        if (++s_pos == NT) s_pos = 0;
        if ((s_pos & (DEC - 1)) == 0)            // aligned window: the last NT samples
            sample(dot(s_bi + s_pos, s_h, NT), dot(s_bq + s_pos, s_h, NT));
    }
    static uint32_t cnt = 0;
    if (s_dirty || ++cnt >= 64) { cnt = 0; publish(); }
}

Info info()
{
    Info r;
    for (;;) {
        uint32_t a = s_seq;
        if (a & 1) continue;
        __sync_synchronize();
        r = s_pub;
        __sync_synchronize();
        if (s_seq == a) return r;
    }
}

bool takeTime(int64_t &utc)
{
    if (!ct_new) return false;
    ct_new = false;
    utc = ct_utc;
    return true;
}

const char *ptyName(uint8_t pty)
{
    static const char *n[32] = {
        "", "News", "Affairs", "Info", "Sport", "Educate", "Drama", "Culture",
        "Science", "Varied", "Pop M", "Rock M", "Easy M", "Light M", "Classics", "Other M",
        "Weather", "Finance", "Children", "Social", "Religion", "Phone In", "Travel", "Leisure",
        "Jazz", "Country", "Nation M", "Oldies", "Folk M", "Document", "TEST", "Alarm !"};
    return pty < 32 ? n[pty] : "";
}

} // namespace rds
