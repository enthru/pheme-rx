#include "recorder.h"
#include "config.h"
#include "net.h"
#include <Arduino.h>
#include <FS.h>
#include <SD_MMC.h>
#include "usb_mode.h"
#include <esp_heap_caps.h>
#include <string.h>
#include <time.h>
#include <math.h>

namespace rec {

// ---------------- single producer / single consumer ring in PSRAM ----------------
struct Ring {
    uint8_t *buf = nullptr;
    uint32_t size = 0;
    volatile uint32_t head = 0, tail = 0;   // byte counters, wrap modulo 2^32
    uint32_t used() const { return head - tail; }
    bool put(const void *p, uint32_t n)
    {
        if (size - used() < n) return false;
        uint32_t o = head % size, k = n < size - o ? n : size - o;
        memcpy(buf + o, p, k);
        memcpy(buf, (const uint8_t *)p + k, n - k);
        __sync_synchronize();
        head += n;
        return true;
    }
};

static const uint32_t AUDIO_RING = 256 * 1024, IQ_RING = 1024 * 1024;
static const uint32_t CHUNK = 16 * 1024;                // card writes, via an internal DMA buffer
static uint8_t *s_bounce = nullptr;                     // SDMMC cannot DMA from PSRAM
static volatile uint32_t s_wmax_us = 0;
static const uint32_t MAX_FILE = 2000u * 1024 * 1024;   // split files at ~2 GB
static const char *DIR = "/PHEME";

static Ring s_ra, s_rq;
static volatile bool s_want_a = false, s_want_q = false;   // requested by the UI
static volatile bool s_on_a = false, s_on_q = false;       // producer may push
static volatile uint32_t s_dropped = 0;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static Status s_st;
static char s_mode[8] = "USB";
static volatile double s_freq = 0;

// I/Q file split when the channel moves: the frequency must have stayed put for
// 0.5 s (no file per encoder click); the tuning sweep itself stays in the old file
static double s_seen_center = 0;
static uint32_t s_change_pos = 0, s_change_ms = 0;
static bool s_change_pending = false;
static double s_file_center_req = 0;
static volatile bool s_split = false;
static volatile uint32_t s_split_pos = 0;
static volatile double s_split_center = 0;
static volatile double s_iq_center = 0;   // latest centre seen by the producer

// screenshot hand-over
static uint8_t *volatile s_shot = nullptr;
static volatile uint32_t s_shot_len = 0;

static bool s_mounted = false;

static void setError(const char *e)
{
    portENTER_CRITICAL(&s_mux);
    strncpy(s_st.error, e, sizeof(s_st.error) - 1);
    s_st.error[sizeof(s_st.error) - 1] = 0;
    portEXIT_CRITICAL(&s_mux);
    Serial.printf("rec: %s\n", e);
}

static bool mount()
{
    if (s_mounted) return true;
    if (usbmode::mode() == usbmode::DISK) {   // the card belongs to the computer
        setError("card is the USB disk");
        return false;
    }
    pinMode(PIN_SD_D3, OUTPUT);       // DAT3 high: the card stays in SD mode
    digitalWrite(PIN_SD_D3, HIGH);
    SD_MMC.setPins(PIN_SD_CLK, PIN_SD_CMD, PIN_SD_D0);
    if (!SD_MMC.begin("/sdcard", true, false, SDMMC_FREQ_DEFAULT, 4)) {
        setError("no card");
        return false;
    }
    if (!SD_MMC.exists(DIR)) SD_MMC.mkdir(DIR);
    s_mounted = true;
    portENTER_CRITICAL(&s_mux);
    s_st.card = true;
    s_st.error[0] = 0;
    portEXIT_CRITICAL(&s_mux);
    uint64_t tot = SD_MMC.totalBytes(), used = SD_MMC.usedBytes();
    portENTER_CRITICAL(&s_mux);
    s_st.total_bytes = tot;
    s_st.free_bytes = tot - used;
    portEXIT_CRITICAL(&s_mux);
    Serial.printf("rec: card %llu MB, %llu MB free\n", tot >> 20, (tot - used) >> 20);
    return true;
}

bool mountCard() { return mount(); }

static void unmountOnError()
{
    SD_MMC.end();
    s_mounted = false;
    portENTER_CRITICAL(&s_mux);
    s_st.card = false;
    portEXIT_CRITICAL(&s_mux);
}

// file name stem: 20261228_142501Z_14074000Hz
static void stem(char *s, size_t n, double hz)
{
    time_t t = time(nullptr);
    if (net::timeOk()) {
        struct tm tmv;
        gmtime_r(&t, &tmv);
        snprintf(s, n, "%s/%04d%02d%02d_%02d%02d%02dZ_%.0fHz", DIR, tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday,
                 tmv.tm_hour, tmv.tm_min, tmv.tm_sec, hz);
    } else {
        snprintf(s, n, "%s/noclock_%06lu_%.0fHz", DIR, (unsigned long)(millis() / 1000), hz);
    }
}

// ---------------- WAV writing ----------------
struct WavFile {
    File f;
    bool open = false;
    bool iq = false;
    uint32_t data = 0;          // data bytes written
    uint32_t start_ms = 0;
    time_t start_t = 0;
    double center = 0;
    char name[64];
};
static WavFile s_wa, s_wq;

static void put16(uint8_t *&p, uint16_t v) { memcpy(p, &v, 2); p += 2; }
static void put32(uint8_t *&p, uint32_t v) { memcpy(p, &v, 4); p += 4; }

static void systemTime(uint8_t *&p, time_t t)
{
    struct tm tmv;
    gmtime_r(&t, &tmv);
    put16(p, tmv.tm_year + 1900);
    put16(p, tmv.tm_mon + 1);
    put16(p, tmv.tm_wday);
    put16(p, tmv.tm_mday);
    put16(p, tmv.tm_hour);
    put16(p, tmv.tm_min);
    put16(p, tmv.tm_sec);
    put16(p, 0);
}

// header with the sizes so far; returns its length
static int header(const WavFile &w, uint8_t *h)
{
    const int ch = w.iq ? 2 : 1, bits = w.iq ? 24 : 16, ba = ch * bits / 8;
    const int auxi = w.iq ? 8 + 164 : 0;
    const int hlen = 12 + 24 + auxi + 8;
    uint8_t *p = h;
    memcpy(p, "RIFF", 4); p += 4;
    put32(p, hlen - 8 + w.data);
    memcpy(p, "WAVEfmt ", 8); p += 8;
    put32(p, 16);
    put16(p, 1);                       // PCM
    put16(p, ch);
    put32(p, AUDIO_FS);
    put32(p, AUDIO_FS * ba);
    put16(p, ba);
    put16(p, bits);
    if (w.iq) {
        // SpectraVue / HDSDR "auxi": SYSTEMTIME start, stop, then centre frequency,
        // A/D rate, IF frequency, bandwidth, I/Q offset, 4 unused, next file name
        memcpy(p, "auxi", 4); p += 4;
        put32(p, 164);
        systemTime(p, w.start_t);
        systemTime(p, w.start_t + w.data / (AUDIO_FS * ba));
        put32(p, (uint32_t)llround(w.center));
        put32(p, AUDIO_FS);
        put32(p, 0);
        put32(p, AUDIO_FS);
        put32(p, 0);
        for (int i = 0; i < 4; i++) put32(p, 0);
        memset(p, 0, 96); p += 96;
    }
    memcpy(p, "data", 4); p += 4;
    put32(p, w.data);
    return p - h;
}

static bool openWav(WavFile &w, bool iq, double center)
{
    if (!mount()) return false;
    char s[48];
    w.iq = iq;
    w.center = center;
    stem(s, sizeof(s), iq ? center : s_freq);
    snprintf(w.name, sizeof(w.name), "%s_%s.wav", s, iq ? "IQ" : s_mode);
    w.f = SD_MMC.open(w.name, FILE_WRITE);
    if (!w.f) {
        setError("cannot create file");
        unmountOnError();
        return false;
    }
    w.data = 0;
    w.start_ms = millis();
    w.start_t = time(nullptr);
    uint8_t h[256];
    int n = header(w, h);
    if (w.f.write(h, n) != (size_t)n) {
        setError("write error");
        w.f.close();
        unmountOnError();
        return false;
    }
    w.open = true;
    Serial.printf("rec: %s\n", w.name);
    return true;
}

static void updateHeader(WavFile &w)
{
    uint8_t h[256];
    int n = header(w, h);
    size_t end = w.f.position();
    w.f.seek(0);
    w.f.write(h, n);
    w.f.seek(end);
    w.f.flush();
}

static void closeWav(WavFile &w)
{
    if (!w.open) return;
    updateHeader(w);
    w.f.close();
    w.open = false;
    Serial.printf("rec: closed %s, %u bytes\n", w.name, (unsigned)w.data);
}

// write up to `limit` bytes from the ring (contiguous pieces); false on a card error
static bool drain(WavFile &w, Ring &r, uint32_t limit)
{
    while (limit) {
        uint32_t o = r.tail % r.size, k = r.size - o;
        if (k > limit) k = limit;
        if (k > CHUNK) k = CHUNK;
        memcpy(s_bounce, r.buf + o, k);
        uint32_t t0 = micros();
        if (w.f.write(s_bounce, k) != k) return false;
        uint32_t dt = micros() - t0;
        if (dt > s_wmax_us) s_wmax_us = dt;
        __sync_synchronize();
        r.tail += k;
        w.data += k;
        limit -= k;
    }
    return true;
}

static void failStream(WavFile &w, volatile bool &want, volatile bool &on)
{
    on = false;
    want = false;
    if (w.open) { w.f.close(); w.open = false; }
    setError("card write error");
    unmountOnError();
}

// one stream: open / write / close as requested
static void serviceStream(WavFile &w, Ring &r, volatile bool &want, volatile bool &on, bool iq)
{
    if (want && !w.open) {
        double c = iq ? (double)s_iq_center : 0;
        if (iq) { s_file_center_req = c; s_split = false; }
        if (!openWav(w, iq, c)) { want = false; return; }
        r.tail = r.head;   // discard anything old
        on = true;
    }
    if (!w.open) return;
    if (!want) on = false;
    // planned split (I/Q moved, or the file is getting large)
    if (iq && s_split) {
        // the marker can already be behind the written part (it is set 0.5 s late):
        // then split right here
        int32_t upto = (int32_t)(s_split_pos - r.tail);
        if (upto < 0) upto = 0;
        {
            if (!drain(w, r, upto)) { failStream(w, want, on); return; }
            closeWav(w);
            double c = s_split_center;
            s_split = false;
            if (!openWav(w, true, c)) { on = false; want = false; }
            return;
        }
    }
    uint32_t avail = r.used();
    if (avail >= CHUNK || (!on && avail)) {
        if (!drain(w, r, on ? avail - avail % CHUNK : avail)) { failStream(w, want, on); return; }
    }
    if (!on && !r.used()) { closeWav(w); return; }
    if (w.data > MAX_FILE) {
        double c = w.center;
        closeWav(w);
        if (!openWav(w, iq, c)) { on = false; want = false; }
    }
}

static void writeShot()
{
    uint8_t *p = s_shot;
    if (!p) return;
    uint32_t len = s_shot_len;
    if (mount()) {
        char s[48], name[64];
        stem(s, sizeof(s), s_freq);
        snprintf(name, sizeof(name), "%s_screen.bmp", s);
        File f = SD_MMC.open(name, FILE_WRITE);
        bool ok = f && f.write(p, len) == len;
        if (f) f.close();
        if (ok) {
            portENTER_CRITICAL(&s_mux);
            strncpy(s_st.last_shot, name, sizeof(s_st.last_shot) - 1);
            portEXIT_CRITICAL(&s_mux);
            Serial.printf("rec: %s\n", name);
        } else {
            setError("screenshot: write error");
            unmountOnError();
        }
    }
    free(p);
    s_shot = nullptr;
}

static void doDebugFile(const char *name);
static char s_dbg_name[64];
static volatile bool s_dbg = false;

static void writerTask(void *)
{
    uint32_t last_hdr = 0, last_free = 0;
    for (;;) {
        serviceStream(s_wa, s_ra, s_want_a, s_on_a, false);
        serviceStream(s_wq, s_rq, s_want_q, s_on_q, true);
        writeShot();
        if (s_dbg) { doDebugFile(s_dbg_name); s_dbg = false; }
        uint32_t now = millis();
        if (now - last_hdr > 5000) {   // keep the files readable if power fails
            last_hdr = now;
            if (s_wa.open) updateHeader(s_wa);
            if (s_wq.open) updateHeader(s_wq);
        }
        // free space: f_getfree scans the FAT (seconds on a big card), so only while
        // nothing is being recorded
        if (s_mounted && !s_want_a && !s_want_q && !s_wa.open && !s_wq.open && (now - last_free > 10000 || !last_free)) {
            last_free = now;
            uint64_t tot = SD_MMC.totalBytes(), used = SD_MMC.usedBytes();
            portENTER_CRITICAL(&s_mux);
            s_st.total_bytes = tot;
            s_st.free_bytes = tot - used;
            portEXIT_CRITICAL(&s_mux);
        }
        portENTER_CRITICAL(&s_mux);
        s_st.audio = s_wa.open;
        s_st.iq = s_wq.open;
        s_st.audio_bytes = s_wa.data;
        s_st.iq_bytes = s_wq.data;
        s_st.audio_ms = s_wa.open ? now - s_wa.start_ms : 0;
        s_st.iq_ms = s_wq.open ? now - s_wq.start_ms : 0;
        s_st.dropped = s_dropped;
        s_st.wmax_us = s_wmax_us;
        strcpy(s_st.audio_name, s_wa.open ? s_wa.name + strlen(DIR) + 1 : "");
        strcpy(s_st.iq_name, s_wq.open ? s_wq.name + strlen(DIR) + 1 : "");
        portEXIT_CRITICAL(&s_mux);
        bool busy = s_ra.used() >= CHUNK || s_rq.used() >= CHUNK;
        vTaskDelay(pdMS_TO_TICKS(busy ? 1 : 20));
    }
}

// console: list /PHEME, or dump the first bytes of a file (debugging); runs in the
// writer task (the card stack is deep)
void debugFile(const char *name)
{
    if (s_dbg) return;
    strncpy(s_dbg_name, name ? name : "", sizeof(s_dbg_name) - 1);
    s_dbg = true;
}

static void doDebugFile(const char *name)
{
    if (!mount()) return;
    if (!name || !name[0]) {
        File d = SD_MMC.open(DIR);
        for (File f = d.openNextFile(); f; f = d.openNextFile()) Serial.printf("  %s  %u\n", f.name(), (unsigned)f.size());
        return;
    }
    char path[80];
    snprintf(path, sizeof(path), "%s/%s", DIR, name);
    File f = SD_MMC.open(path);
    if (!f) { Serial.println("no such file"); return; }
    uint8_t b[256];
    int n = f.read(b, sizeof(b));
    Serial.printf("%s  %u bytes\n", path, (unsigned)f.size());
    for (int i = 0; i < n; i++) Serial.printf("%02X%s", b[i], (i & 31) == 31 ? "\n" : " ");
    Serial.println();
}

bool begin()
{
    s_ra.buf = (uint8_t *)heap_caps_malloc(AUDIO_RING, MALLOC_CAP_SPIRAM);
    s_rq.buf = (uint8_t *)heap_caps_malloc(IQ_RING, MALLOC_CAP_SPIRAM);
    s_bounce = (uint8_t *)heap_caps_malloc(CHUNK, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!s_ra.buf || !s_rq.buf || !s_bounce) return false;
    s_ra.size = AUDIO_RING;
    s_rq.size = IQ_RING;
    // core 0 next to the DSP, above FT8; card I/O mostly waits for DMA
    xTaskCreatePinnedToCore(writerTask, "rec", 8192, nullptr, 2, nullptr, 0);
    return true;
}

bool setAudio(bool on)
{
    s_want_a = on;
    if (on) setError("");
    return true;
}

bool setIq(bool on)
{
    s_want_q = on;
    if (on) setError("");
    return true;
}

bool screenshot(const uint16_t *fb, int w, int h)
{
    if (s_shot) return false;   // previous one still being written
    const uint32_t hdr = 14 + 40 + 12, row = w * 2, len = hdr + row * h;
    uint8_t *p = (uint8_t *)heap_caps_malloc(len, MALLOC_CAP_SPIRAM);
    if (!p) return false;
    // BMP, 16 bit RGB565 (BI_BITFIELDS), rows bottom-up
    uint8_t *q = p;
    memcpy(q, "BM", 2); q += 2;
    put32(q, len); put32(q, 0); put32(q, hdr);
    put32(q, 40); put32(q, w); put32(q, h);
    put16(q, 1); put16(q, 16); put32(q, 3); put32(q, row * h);
    put32(q, 2835); put32(q, 2835); put32(q, 0); put32(q, 0);
    put32(q, 0xF800); put32(q, 0x07E0); put32(q, 0x001F);
    for (int y = 0; y < h; y++) memcpy(p + hdr + (uint32_t)(h - 1 - y) * row, fb + y * w, row);
    s_shot_len = len;
    s_shot = p;
    return true;
}

Status status()
{
    Status s;
    portENTER_CRITICAL(&s_mux);
    s = s_st;
    portEXIT_CRITICAL(&s_mux);
    return s;
}

bool active() { return s_want_a || s_want_q || s_on_a || s_on_q; }

void setModeName(const char *m)
{
    strncpy(s_mode, m, sizeof(s_mode) - 1);
}

void setFrequency(double hz) { s_freq = hz; }

void pushAudio(const int16_t *mono, int n)
{
    if (!s_on_a) return;
    if (!s_ra.put(mono, n * 2)) s_dropped += n * 2;
}

void pushIq(const float *iq, int n, double center_hz)
{
    s_iq_center = center_hz;
    if (!s_on_q) {
        s_seen_center = center_hz;
        s_change_pending = false;
        return;
    }
    uint32_t now = millis();
    if (center_hz != s_seen_center) {
        s_seen_center = center_hz;
        s_change_pos = s_rq.head;
        s_change_ms = now;
        s_change_pending = true;
    }
    if (s_change_pending && now - s_change_ms > 500 && !s_split) {
        s_change_pending = false;
        if (center_hz != s_file_center_req) {
            s_file_center_req = center_hz;
            s_split_center = center_hz;
            s_split_pos = s_change_pos;
            __sync_synchronize();
            s_split = true;
        }
    }
    // 24-bit little endian, I then Q
    uint8_t b[6 * 64];
    while (n > 0) {
        int k = n < 64 ? n : 64;
        uint8_t *p = b;
        for (int i = 0; i < 2 * k; i++) {
            // (lrintf with a clamp here crashes this GCC 8.4)
            float v = iq[i] * 8388607.0f;
            int32_t x = (int32_t)(v >= 0 ? v + 0.5f : v - 0.5f);
            if (x > 8388607) x = 8388607;
            if (x < -8388607) x = -8388607;
            *p++ = x;
            *p++ = x >> 8;
            *p++ = x >> 16;
        }
        if (!s_rq.put(b, 6 * k)) s_dropped += 6 * k;
        iq += 2 * k;
        n -= k;
    }
}

} // namespace rec
