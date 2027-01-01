// Host preview of the UI: renders ui.cpp with a simulated radio into PNG files.
//   make -C firmware/test/ui_preview   (writes out/*.png)
#include "Arduino.h"
#include "lcd.h"
#include "canvas.h"
#include "radio.h"
#include "touch_gt911.h"
#include "ui.h"
#include "config.h"
#include <cmath>
#include <random>
#include <vector>
#include <cstring>
#include "rds.h"

// RDS for the WFM screenshot: groups 0A (PS) and 2A (radiotext) as the FPGA would
// deliver them (complex baseband, 48 kS/s), fed straight into the decoder
static void feedRds(const char *ps, const char *rt, int pty)
{
    auto rem26 = [](uint32_t v) { for (int i = 25; i >= 10; i--) if (v >> i & 1) v ^= 0x5B9u << (i - 10); return (uint16_t)v; };
    static const uint16_t ofs[4] = {0x0FC, 0x198, 0x168, 0x1B4};
    std::vector<int> bits;
    auto group = [&](uint16_t b, uint16_t c, uint16_t d) {
        uint16_t blk[4] = {0x7F12, b, c, d};
        for (int i = 0; i < 4; i++) {
            uint32_t w = (uint32_t)blk[i] << 10;
            w |= rem26(w) ^ ofs[i];
            for (int k = 25; k >= 0; k--) bits.push_back(w >> k & 1);
        }
    };
    int len = strlen(rt);
    for (int r = 0; r < 3; r++) {
        for (int sg = 0; sg < 4; sg++) group(pty << 5 | sg, 0, (uint8_t)ps[2 * sg] << 8 | (uint8_t)ps[2 * sg + 1]);
        for (int a = 0; a < (len + 3) / 4; a++) {
            char ch[4];
            for (int k = 0; k < 4; k++) ch[k] = 4 * a + k < len ? rt[4 * a + k] : ' ';
            group(0x2000 | pty << 5 | a, (uint8_t)ch[0] << 8 | (uint8_t)ch[1], (uint8_t)ch[2] << 8 | (uint8_t)ch[3]);
        }
    }
    int e = 0;
    std::vector<float> buf(128);
    size_t n = (size_t)(bits.size() / 1187.5 * 48000);
    for (size_t n0 = 0; n0 + 64 <= n; n0 += 64) {
        for (int k = 0; k < 64; k++) {
            double bt = (n0 + k) / 48000.0 * 1187.5;
            size_t bi = (size_t)bt;
            static size_t last = (size_t)-1;
            if (bi != last) { e ^= bits[bi]; last = bi; }
            buf[2 * k] = (e ? 1.0f : -1.0f) * (bt - bi < 0.5 ? 1.0f : -1.0f);
            buf[2 * k + 1] = 0;
        }
        rds::feed(buf.data(), 64);
    }
}

uint16_t g_screen[480 * 272];
namespace lcd {
bool begin() { return true; }
static uint32_t s_t = 0;
uint32_t flush(const uint16_t *fb, int x, int y, int w, int h)
{
    for (int j = y; j < y + h; j++) memcpy(&g_screen[j * 480 + x], fb + j * 480 + x, w * 2);
    return ++s_t;
}
uint32_t flushRing(const uint16_t *ring, int rows, int top, int y, int h, int mx, uint16_t mc, int ma,
                   int b0, int b1, uint16_t bc, int ba)
{
    for (int r = 0; r < h; r++) {
        uint16_t *d = &g_screen[(y + r) * 480];
        memcpy(d, ring + ((top + r) % rows) * 480, 960);
        if (ba > 0)
            for (int i = b0 < 0 ? 0 : b0; i <= b1 && i < 480; i++) d[i] = cv::blend(d[i], bc, ba);
        if (ma > 0 && mx >= 0 && mx < 480) d[mx] = cv::blend(d[mx], mc, ma);
    }
    return ++s_t;
}
bool done(uint32_t) { return true; }
void wait(uint32_t) {}
void waitAll() {}
uint32_t busyUs() { return 0; }
}
SerialStub Serial;
static uint32_t g_ms = 0;
uint32_t millis() { return g_ms; }
void delay(int ms) { g_ms += ms; }

bool touch::begin(int, int) { return true; }
bool touch::read(int &, int &) { return false; }
void fpga::debugInfo(uint32_t &b, uint32_t &t, uint8_t r[12]) { b = t = 0; memset(r, 0, 12); }

// ---------------- simulated RF front-end board ----------------
#include "frontend.h"
namespace frontend {
const uint16_t BANK[8] = {R_F1, R_F2, R_F3, R_F4, R_F5, R_F6, R_F7, R_F8};
static bool s_man = false;
static State s_m = {0, 0};
State autoState(double hz);
void setManual(bool on) { s_man = on; }
bool manual() { return s_man; }
void setManualState(State s) { s_m = s; }
State manualState() { return s_m; }
State applied();
bool present(int) { return true; }
uint32_t errors() { return 0; }
void poll(double) {}
static uint8_t s_att = 0; static bool s_hfa = false, s_lna = true;
void setAutoAtt(uint8_t a) { s_att = a; }
uint8_t autoAtt() { return s_att; }
void setHfAmp(bool on) { s_hfa = on; }
bool hfAmp() { return s_hfa; }
void setLna(bool on) { s_lna = on; }
bool lna() { return s_lna; }
static bool s_agc = false;
void setAutoGain(bool on) { s_agc = on; }
bool autoGain() { return s_agc; }
void autoGainOff(double) { s_agc = false; }
bool levelKnown() { return true; }
float levelPeakDb() { return -12; }
uint32_t levelClip() { return 0; }
float gainDb() { return 0; }
static const Filter DEF[8] = {{50000000, 54000000, true}, {66000000, 74000000, true}, {87500000, 108000000, true},
    {108000000, 118000000, true}, {118000000, 138000000, true}, {156000000, 162000000, true},
    {144000000, 148000000, true}, {243000000, 270000000, true}};
static Filter s_f[8] = {DEF[0], DEF[1], DEF[2], DEF[3], DEF[4], DEF[5], DEF[6], DEF[7]};
Filter filter(int i) { return s_f[i & 7]; }
Filter filterDefault(int i) { return DEF[i & 7]; }
void setFilter(int i, Filter f) { s_f[i & 7] = f; }
void loadFilters() {}
}

// ---------------- simulated radio ----------------
static RadioSettings S;
static bool g_link = true, g_ovl = false;
namespace fpga {
void ffStats(uint32_t &b, uint32_t &w, int16_t s[8]) { b = w = 0; for (int i = 0; i < 8; i++) s[i] = 0; }
}

namespace radio {
bool begin(const RadioSettings &i) { S = i; return true; }
RadioSettings settings() { return S; }
static int g_zoom = 2;
void setZoom(int z) { g_zoom = z; S.center = S.freq; }
int zoom() { return g_zoom; }
void setFrequency(double hz)
{
    S.freq = hz;
    double span = PAN_FS / g_zoom, limit = span * 0.4, px = span / LCD_W, off = hz - S.center;
    if (fabs(off) > span * 0.5) S.center = hz;
    else if (off > limit) S.center = ceil((hz - limit) / px) * px;
    else if (off < -limit) S.center = floor((hz + limit) / px) * px;
}
void setTuning(double f, double c) { S.freq = f; S.center = c; }
void setMode(Mode m) { S.mode = m; S.bw_idx = 0; S.bw_hz = bandwidthPresets(m)[0]; S.shift = 0; }
void setBandwidthIndex(uint8_t i) { S.bw_idx = i; S.bw_hz = bandwidthPresets(S.mode)[i]; }
void setBandwidthHz(uint32_t hz)
{
    BwRange r = bandwidthRange(S.mode);
    hz = (hz + r.step / 2) / r.step * r.step;
    S.bw_hz = hz < r.lo ? r.lo : hz > r.hi ? r.hi : hz;
    S.bw_idx = BW_CUSTOM;
    for (int i = 0; bandwidthPresets(S.mode)[i]; i++) if (bandwidthPresets(S.mode)[i] == S.bw_hz) S.bw_idx = i;
}
void setShift(int hz) { int m = bandwidthRange(S.mode).shift_max; S.shift = hz < -m ? -m : hz > m ? m : hz; }
void setVolume(int v) { S.volume = v < 0 ? 0 : (v > 30 ? 30 : v); }
void setMute(bool) {}
bool muted() { return false; }
void setTestTone(bool on) { S.test_tone = on; }
void setAgc(Agc a) { S.agc = a; }
void setAgcGain(int db) { S.agc_gain = db; }
void setNr(int l) { S.nr = l; }
void setNb(int l) { S.nb = l; }
void setAr(bool on) { S.ar = on; }
void setBlankerRaw(int, int) {}
bool captureRaw(uint16_t *c, uint32_t)
{
    // a -18 dBFS 14.1 MHz tone on the working point, 0.7 LSB of noise
    static std::mt19937 rng(7);
    std::normal_distribution<float> nz(0, 0.7f);
    static double ph = 0;
    for (int i = 0; i < 4096; i++, ph += 2 * M_PI * 14.1e6 / 61.4328e6)
        c[i] = (uint16_t)lrint(2058 + 260 * sin(ph) + 3 * sin(2 * ph + 1) + nz(rng));
    return true;
}
void blankerStats(uint32_t &i, uint32_t &s, uint32_t &a) { i = 12; s = 400; a = 0; }
void setNotch(bool on) { S.notch = on; }
void setSquelch(int l) { S.sql = l; }
int notches() { return S.notch ? 1 : 0; }
bool samLocked() { return true; }
float samOffsetHz() { return 12; }
bool squelchOpen() { return S.sql < 3; }
bool g_signal = false;
bool signalPresent(int) { return g_signal; }
float squelchMetric() { return 0; }
float agcGainDb() { return 38; }
float bandwidthHz() { return bandwidthPresets(S.mode)[S.bw_idx]; }
bool takeSpectrum(float *d, int *zp, double *c)
{
    const int N = SPEC_N;
    const double FS = PAN_FS / g_zoom;
    *zp = g_zoom;
    static std::mt19937 rng(1);
    static std::normal_distribution<float> n(0, 1);
    static double t = 0;
    // a few stations relative to absolute frequency, plus noise at about -105 dBFS per bin
    struct St { double f; float a; int kind; } st[] = {
        {7074000, 3e-4f, 1}, {7100000, 2e-3f, 0}, {7125500, 6e-4f, 1}, {7160000, 1e-2f, 2},
        {7041000, 1.5e-4f, 0}, {7200000, 4e-3f, 2}, {7012000, 8e-5f, 0}};
    for (int i = 0; i < N; i++) {
        double tt = t + i / FS;
        float re = n(rng) * 1.2e-5f, im = n(rng) * 1.2e-5f;
        for (auto &s : st) {
            double off = s.f - S.center;
            if (fabs(off) > FS / 2) continue;
            int parts = s.kind == 1 ? 8 : (s.kind == 2 ? 3 : 1);
            for (int p = 0; p < parts; p++) {
                double fo = off + (s.kind == 1 ? 300 + p * 280 : (s.kind == 2 ? (p - 1) * 3000 : 0));
                float a = s.a * (s.kind == 2 && p != 1 ? 0.3f : 1) * (s.kind == 1 ? 0.5f + 0.5f * sinf(p * 1.7f + tt * 3) : 1);
                re += a * cos(2 * M_PI * fo * tt + p);
                im += a * sin(2 * M_PI * fo * tt + p);
            }
        }
        d[2 * i] = re;
        d[2 * i + 1] = im;
    }
    t += 0.03;
    *c = S.center;
    return true;
}
float signalDb() { return -79; }
static float g_ppm = 0;
void setPpm(float p) { g_ppm = p; }
float ppm() { return g_ppm; }
float carrierOffsetHz() { return 3.4f; }
float carrierDb() { return -42; }
FpgaStatus status() { FpgaStatus f = {}; f.pll_lock = true; f.overrange = g_ovl; return f; }
bool linkOk() { return g_link; }
uint32_t droppedBlocks() { return 0; }
float dspLoad() { return 0.27f; }
LinkDiag linkDiag() { LinkDiag d = {}; return d; }
void setCtrlXor(uint32_t) {}
uint32_t ctrlXor() { return 0; }
AudioStats audioStats() { AudioStats a = {}; return a; }
uint32_t audioUnderruns() { return 0; }
void clockMHz(double &a, double &b) { a = 27; b = 61.44; }
}

#include "cpu_load.h"
#include "battery.h"
namespace battery {
void begin() {}
void update() {}
bool present() { return true; }
float volts() { return 3.87f; }
int percent() { return 62; }
bool charging() { return false; }
}
namespace cpuload {
void begin() {}
void update() {}
float load(int c) { return c ? 0.23f : 0.41f; }
}

#include "usb_mode.h"
namespace usbmode {
bool begin(Mode, uint32_t) { return false; }
Mode mode() { return OFF; }
void restart() {}
bool active() { return false; }
bool hostConnected() { return false; }
bool streaming() { return false; }
bool diskOk() { return false; }
uint32_t underruns() { return 0; }
void push(const int16_t *, int) {}
void loop(void (*)(double), float) {}
}
#include "fpga_update.h"
static fpgaupd::State upd = {};
namespace fpgaupd {
bool start() { return true; }
State state() { return upd; }
bool busy() { return upd.stage > IDLE && upd.stage < DONE; }
}
#include "recorder.h"
namespace rec {
static bool A = false, Q = false;
bool begin() { return true; }
bool setAudio(bool on) { A = on; return true; }
bool setIq(bool on) { Q = on; return true; }
bool screenshot(const uint16_t *, int, int) { return true; }
Status status()
{
    Status s = {};
    s.card = true; s.total_bytes = 31914983424ull; s.free_bytes = 29740000000ull;
    s.audio = A; s.iq = Q;
    s.audio_ms = 83000; s.audio_bytes = 83 * 96000; s.iq_ms = 61000; s.iq_bytes = 61 * 288000;
    strcpy(s.audio_name, "20261228_142501Z_7100000Hz_LSB.wav");
    strcpy(s.iq_name, "20261228_142523Z_7100000Hz_IQ.wav");
    return s;
}
bool active() { return A || Q; }
bool mountCard() { return true; }
void debugFile(const char *) {}
void pushAudio(const int16_t *, int) {}
void pushIq(const float *, int, double) {}
void setModeName(const char *) {}
void setFrequency(double) {}
}

// ---- FT8 and network stand-ins ----
#include "ft8_rx.h"
#include "net.h"
static bool g_ft8 = false, g_time = true;
static std::vector<ft8::Msg> g_msgs;
static uint32_t g_ft8_serial = 0, g_rows = 0;
namespace ft8 {
void setActive(bool on) { g_ft8 = on; }
bool active() { return g_ft8; }
int messages(Msg *out, int max, uint32_t *serial)
{
    int n = std::min<int>(max, g_msgs.size());
    for (int i = 0; i < n; i++) out[i] = g_msgs[g_msgs.size() - n + i];
    if (serial) *serial = g_ft8_serial;
    return n;
}
int wfRows(uint8_t *out, int max, uint32_t &seq)
{
    // fake: noise plus a few 8-FSK signals
    static const int sig_f[] = {420, 709, 891, 1125, 1369, 1513, 1880, 2328, 2610};
    int n = 0;
    while (seq < g_rows && n < max) {
        for (int x = 0; x < WF_W; x++) out[n * WF_W + x] = 44 + rand() % 16;
        for (int k = 0; k < 9; k++) {
            if ((seq / 90 + k) % 4 == 3) continue;
            int tone = (seq * 7 + k * 3) % 8;
            int f = sig_f[k] + tone * 6;
            int x = (int)((f - WF_F0) * WF_W / (WF_F1 - WF_F0));
            for (int d = 0; d < 2; d++) out[n * WF_W + x + d] = 90 + k * 8;
        }
        seq++; n++;
    }
    return n;
}
Stats stats() { Stats s = {}; s.time_ok = true; s.slot_pos_ms = 9400; return s; }
}
namespace net {
static char g_ssid[33] = "";
void begin() {}
void loop() {}
void setCredentials(const char *s, const char *) { strcpy(g_ssid, s); }
const char *ssid() { return g_ssid; }
void syncNow() {}
static bool g_net_on = true;
void setEnabled(bool on) { g_net_on = on; }
bool enabled() { return g_net_on; }
State state() { return IDLE; }
const char *stateText() { return g_ssid[0] ? "synced 3 min ago" : "not configured"; }
bool timeOk() { return g_time; }
int32_t syncAgeS() { return 180; }
static int g_scan = 0;
void startScan() { g_scan = 3; }
int scanResults(Ap *out, int max)
{
    if (g_scan > 0) { g_scan--; return -1; }
    static const Ap a[] = {{"HomeNet", -48, false}, {"enthru-5G", -57, false}, {"TP-Link_2F1C", -71, false},
                           {"cafe free", -80, true}, {"DIRECT-xx-Printer", -84, false}};
    int n = std::min(max, 5);
    memcpy(out, a, n * sizeof(Ap));
    return n;
}
}
static void addMsgs()
{
    static const struct { int snr; int dt; int f; const char *t; } m[] = {
        {-3, 9, 1369, "CQ OK6LZ JN99"}, {12, 10, 709, "CQ IK4LZH JN54"}, {-4, 9, 2328, "CQ R8AU MO05"},
        {8, 9, 891, "SA5QED IQ5PJ 73"}, {-5, 12, 1291, "EA9ACD HA5LGO -13"}, {-20, 9, 338, "JO1COV PE1OYB JO21"},
        {12, 10, 1125, "CQ HB9CUZ JN47"}, {-3, 21, 772, "JA1FWS OK2BV JN89"}, {-7, 8, 956, "CQ IU8DMZ JN70"},
        {-1, 10, 822, "LY2EW DL1KDA RR73"}, {-16, 9, 1513, "JO1COV DL4SBF 73"}, {-24, 17, 1450, "CQ RX3ASQ KO95"},
    };
    uint32_t slot = 1767000000;
    for (int i = 0; i < 12; i++) {
        ft8::Msg x = {};
        x.slot = slot + (i < 5 ? 0 : 15);
        x.snr = m[i].snr; x.dt10 = m[i].dt; x.freq = m[i].f;
        strcpy(x.text, m[i].t);
        g_msgs.push_back(x);
    }
    g_ft8_serial++;
}

static void save(const char *name)
{
    FILE *f = fopen(name, "wb");
    fprintf(f, "P6\n480 272\n255\n");
    for (auto v : g_screen) {
        uint8_t rgb[3] = {(uint8_t)(((v >> 11) & 31) * 255 / 31), (uint8_t)(((v >> 5) & 63) * 255 / 63),
                          (uint8_t)((v & 31) * 255 / 31)};
        fwrite(rgb, 1, 3, f);
    }
    fclose(f);
}

static void run(int frames) { for (int i = 0; i < frames; i++) { g_ms += 40; ui::loop(); } }
static void cmd(const char *c) { Serial.in += c; Serial.in += "\n"; }

int main()
{
    ui::begin();
    save("out/logo.ppm");   // the boot logo is still on the screen
    run(120);
    save("out/main.ppm");
    cmd("T30,250"); run(6); save("out/band.ppm");
    cmd("T30,250"); run(6);
    cmd("T210,250"); run(6); save("out/agc.ppm");
    cmd("T450,10"); run(4);
    cmd("T450,250"); run(6); save("out/vol.ppm");
    cmd("T450,10"); run(4);
    cmd("T150,250"); run(6); cmd("T244,158"); run(6); cmd("T225,196"); run(6); save("out/filter.ppm");
    cmd("T169,84"); run(6); cmd("T266,120"); run(6); cmd("T200,158"); run(6); cmd("T414,120"); run(6); cmd("T332,196"); run(6); save("out/filter_noise.ppm");
    cmd("T450,10"); run(4); save("out/main_nr.ppm");
    cmd("T150,250"); run(6); cmd("T134,158"); run(6); cmd("T134,196"); run(6); cmd("T68,84"); run(6); cmd("T148,120"); run(6); cmd("T422,196"); run(6); cmd("T450,10"); run(4);
    cmd("T100,30"); run(4);
    for (const char *k : {"T426,114", "T328,154", "T240,154", "T426,114", "T237,114"}) { cmd(k); run(4); }
    save("out/keypad.ppm");
    cmd("T91,194"); run(30); save("out/after_keypad.ppm");
    // setup popup (tap on the S-meter), Wi-Fi list, keyboard
    cmd("T380,30"); run(6); save("out/setup.ppm");
    cmd("T224,69"); run(60); save("out/setup_zoom.ppm");
    cmd("T450,24"); run(60); save("out/main_zoom.ppm");
    // WI-FI page: switch Wi-Fi on; USB page; TOOLS page with its tools
    cmd("T380,30"); run(6); cmd("T183,171"); run(6); save("out/net.ppm"); cmd("T160,69"); run(6);
    cmd("T60,240"); run(6); cmd("T296,171"); run(6); save("out/usb.ppm");
    cmd("T60,240"); run(6); cmd("T409,171"); run(6); save("out/tools.ppm");
    // FRONT END page: AUTO, then MANUAL with F3 and 1.5 dB
    cmd("T280,165"); run(6); save("out/frontend.ppm");
    cmd("T420,240"); run(6); cmd("T235,147"); run(6); cmd("T447,187"); run(6); cmd("T380,187"); run(6); save("out/frontend_manual.ppm");
    cmd("T190,240"); run(6); save("out/fe_filters.ppm");
    cmd("T180,67"); run(6); cmd("T230,187"); run(6); save("out/fe_filters_empty.ppm");
    cmd("T259,67"); run(6); save("out/fe_filters_f4.ppm");
    cmd("T190,107"); run(6);
    for (const char *k : {"T40,85", "T106,85", "T240,143", "T330,143"}) { cmd(k); run(4); }   // 1 2 0 .
    save("out/fe_filters_keypad.ppm");
    cmd("T86,200"); run(6); save("out/fe_filters_refused.ppm");   // MHz: FROM 120 above TO 118
    cmd("T190,147"); run(6); for (const char *k : {"T40,85", "T106,85", "T240,143"}) { cmd(k); run(4); }
    cmd("T86,200"); run(6); save("out/fe_filters_overlap.ppm");   // TO 120: into F5
    cmd("T60,240"); run(6);
    cmd("T314,240"); run(6); cmd("T60,240"); run(6);
    cmd("T190,117"); run(6); cmd("T421,149"); run(6); save("out/cal.ppm");
    cmd("T60,240"); run(6);
    cmd("T374,69"); run(30); save("out/selftest.ppm");
    cmd("T60,240"); run(6);
    // FPGA update page: idle, SURE?, writing, done, failed
    cmd("T374,117"); run(6); save("out/fpga.ppm");
    cmd("T400,240"); run(6); save("out/fpga_sure.ppm");
    upd.stage = fpgaupd::WRITING; upd.done = 400000; upd.total = 907418; upd.jedec = 0xEF4017; upd.touched = true; run(6); save("out/fpga_writing.ppm");
    upd.stage = fpgaupd::DONE; upd.done = upd.total; strcpy(upd.msg, "907418 bytes written and checked"); run(6); save("out/fpga_done.ppm");
    upd.stage = fpgaupd::FAILED; strcpy(upd.msg, "verify failed at 0x0a1200"); run(6); save("out/fpga_failed.ppm");
    upd = {};
    cmd("T60,240"); run(6); cmd("T60,240"); run(6);
    cmd("T70,171"); run(6); cmd("T130,70"); run(6); save("out/main_rec.ppm");
    cmd("T236,48"); run(6); save("out/rec.ppm");
    cmd("T450,10"); run(6);
    // PANORAMA: slow waterfall, spectrum 1:2; SCREEN: brightness 50 %
    cmd("T380,30"); run(6); cmd("T89,125"); run(6); cmd("T327,69"); run(6); cmd("T282,165"); run(6);
    save("out/view.ppm");
    cmd("T60,240"); run(6); cmd("T240,125"); run(6); cmd("T327,69"); run(6); save("out/screen.ppm");
    cmd("T450,24"); run(6); save("out/setup_b.ppm");
    cmd("T450,24"); run(120); save("out/main_split.ppm");
    cmd("T380,30"); run(6); cmd("T89,125"); run(6); cmd("T145,69"); run(6); cmd("T160,165"); run(6); cmd("T450,24"); run(6);
    cmd("T183,171"); run(6); cmd("T282,69"); run(10); save("out/wifi.ppm");
    cmd("T130,69"); run(6);
    for (const char *k : {"T40,211", "T442,135", "T40,211", "T60,173", "T105,173", "T105,173", "T60,249", "T37,135"}) { cmd(k); run(6); }
    save("out/keyboard.ppm");
    cmd("T416,249"); run(6); save("out/setup2.ppm");
    cmd("T450,24"); run(6); cmd("T450,24"); run(6);
    // FT8: MODE -> FT8
    cmd("T90,250"); run(6); save("out/mode_ft8.ppm");
    cmd("T357,164"); run(6);
    g_rows = 60; addMsgs(); run(30); save("out/ft8.ppm");
    cmd("T30,250"); run(6); save("out/ft8_band.ppm"); cmd("T30,250"); run(6);
    g_time = false; g_msgs.clear(); g_ft8_serial++; run(20); save("out/ft8_notime.ppm");
    g_time = true;
    cmd("T90,250"); run(6); cmd("T201,164"); run(30); save("out/main_sam.ppm");   // SAM
    cmd("T90,250"); run(6); cmd("T201,126"); run(6);   // back to LSB
    cmd("T380,30"); run(6); cmd("T160,69"); run(6); save("out/setup_span.ppm"); cmd("T160,69"); run(6); cmd("T450,24"); run(60); save("out/main_480.ppm");   // span 480 kHz
    // colour themes: LIGHT, PAPER, EMBER (DISPLAY -> THEME, four buttons), then back to NIGHT
    cmd("T380,30"); run(6); cmd("T160,69"); run(6); cmd("T160,99"); run(6); cmd("T450,24"); run(6);   // span 240
    {
        static const char *nm[4] = {"night", "light", "paper", "ember"};
        for (int k = 1; k <= 4; k++) {
            int t = k % 4;   // 1, 2, 3, then 0: back to NIGHT
            char tap[16]; snprintf(tap, sizeof(tap), "T%d,117", 100 + (364 * (2 * t + 1)) / 8);
            cmd("T380,30"); run(6); cmd("T240,125"); run(6); cmd(tap); run(6);
            char f[32];
            if (t) { snprintf(f, sizeof(f), "out/view_%s.ppm", nm[t]); save(f); }
            cmd("T450,24"); run(6); cmd("T450,24"); run(120);
            if (t) { snprintf(f, sizeof(f), "out/main_%s.ppm", nm[t]); save(f); }
        }
    }
    // waterfall levels: DISPLAY -> LEVELS, level +10 dB, contrast 30 dB; then back to +1 / 55
    cmd("T380,30"); run(6); cmd("T89,125"); run(6); cmd("T404,117"); run(6); save("out/wf_default.ppm");
    cmd("T147,116"); run(6); cmd("T408,116"); run(120); save("out/wf_levels.ppm");
    cmd("T111,116"); run(6); cmd("T353,116"); run(6); cmd("T240,200"); run(6); save("out/wf_back.ppm"); cmd("T450,24"); run(6); cmd("T450,24"); run(6);
    // waterfall palettes: DISPLAY -> PANORAMA -> COLORS (six buttons), then back to THEME
    {
        static const char *nm[6] = {"theme", "rgby", "turbo", "viridis", "inferno", "gray"};
        for (int k = 1; k <= 6; k++) {
            int t = k % 6;
            static const int cx[6] = {127, 182, 237, 303, 378, 441};   // button centres (widths by name length)
            char tap[16]; snprintf(tap, sizeof(tap), "T%d,198", cx[t]);
            cmd("T380,30"); run(6); cmd("T89,125"); run(6); cmd(tap); run(6);
            char f[32];
            if (t == 2) save("out/view_colors.ppm");
            cmd("T450,24"); run(6); cmd("T450,24"); run(120);
            if (t) { snprintf(f, sizeof(f), "out/wf_%s.ppm", nm[t]); save(f); }
        }
    }
    // WFM on the FM broadcast band (MODE -> WFM, then 100.1 MHz)
    cmd("T90,250"); run(6); save("out/mode.ppm"); cmd("T279,164"); run(6); cmd("f100100000"); run(10);
    rds::reset(); feedRds("PHEME FM", "NOW PLAYING: ARTIST NAME WITH A RATHER LONG SONG TITLE - PHEME", 10);
    run(50); save("out/main_wfm.ppm");
    g_link = false; S.test_tone = true; cmd("f14205300"); run(60); save("out/status.ppm");
    // band memory: 7.150 on 40m, to 20m (remembers 14.2053 from the status shot), back to 40m -> 7.150 in the same mode
    {
        g_link = true; S.test_tone = false; cmd("f7150000"); run(10);
        int m0 = radio::settings().mode;
        cmd("T30,250"); run(6); cmd("T351,143"); run(10);
        double f20 = radio::settings().freq;
        cmd("T30,250"); run(6); cmd("T427,114"); run(10);
        double f40 = radio::settings().freq;
        bool ok = f20 == 14205300 && f40 == 7150000 && radio::settings().mode == m0;
        printf("band memory: 20m %.0f, back on 40m %.0f mode %d (was %d): %s\n", f20, f40, radio::settings().mode, m0, ok ? "OK" : "FAIL");
        if (!ok) return 1;
    }
    // memory channels: MEMORY tab, store 7.150 in 1 and 14.074 in 2 (empty channel = store)
    {
        cmd("T30,250"); run(6); cmd("T157,80"); run(6); cmd("T67,114"); run(6);
        cmd("T450,10"); run(4); cmd("f14074000"); run(10);
        cmd("T30,250"); run(6); cmd("T182,114"); run(6); save("out/band_mem.ppm");
        cmd("T67,114"); run(10);   // recall 1
        bool ok1 = radio::settings().freq == 7150000;
        // scan the channels: moves to 2, a signal holds it there
        // (one frame = 40 ms: settle 100 ms, resume 2.5 s after the signal is gone)
        radio::g_signal = true;
        cmd("T30,250"); run(6); cmd("T428,80"); run(10);
        double f1 = radio::settings().freq;
        run(20); double f2 = radio::settings().freq; save("out/scan_hold.ppm");
        // the first move after the signal is gone: to channel 1, about 2.5 s later
        radio::g_signal = false;
        double f3 = f2; int frames = 0;
        while (f3 == f2 && frames < 200) { run(1); frames++; f3 = radio::settings().freq; }
        printf("scan: moved on after %d ms\n", frames * 40);
        bool ok_t = frames * 40 >= 2300 && frames * 40 <= 2700;   // counted from the last frame with the signal
        cmd("T240,150"); run(10); double f4 = radio::settings().freq; run(30);   // a tap stops it
        bool ok = ok1 && ok_t && f1 == 14074000 && f2 == 14074000 && f3 == 7150000 && radio::settings().freq == f4;
        printf("memory: recall %s, scan %.0f hold %.0f next %.0f stopped %.0f: %s\n", ok1 ? "ok" : "BAD", f1, f2, f3, f4, ok ? "OK" : "FAIL");
        if (!ok) return 1;
        cmd("T30,250"); run(6); cmd("T60,80"); run(6); cmd("T450,10"); run(4);   // back to the BANDS tab
    }
    // BUTTONS: carousel on, add REC, SQL, MEM, SCAN, NR, LOCK; the bar, scrolled by its right arrow
    {
        cmd("T380,30"); run(6); cmd("T391,125"); run(6); cmd("T373,69"); run(6);
        for (const char *k : {"T201,141", "T276,141", "T351,141", "T426,141", "T51,171", "T126,201", "T201,201", "T276,201", "T351,201"}) { cmd(k); run(6); }
        save("out/buttons.ppm");
        cmd("T450,24"); run(6); cmd("T450,24"); run(10); save("out/main_carousel.ppm");
        cmd("T472,250"); run(10); cmd("T472,250"); run(10); save("out/main_carousel2.ppm");
        cmd("T370,250"); run(6); cmd("T305,250"); run(6); save("out/att.ppm"); cmd("T50,123"); run(6); save("out/att_auto.ppm"); cmd("T450,10"); run(6); save("out/main_att_auto.ppm"); cmd("T305,250"); run(6); cmd("T278,123"); run(6); save("out/att12.ppm"); cmd("T450,10"); run(6); save("out/main_att.ppm");
        cmd("T380,30"); run(6); cmd("T391,125"); run(6); cmd("T184,244"); run(6); cmd("T190,69"); run(6);
        cmd("T450,24"); run(6); cmd("T450,24"); run(10); save("out/main_default.ppm");
    }
    return 0;
}

frontend::State frontend::autoState(double hz)
{
    using namespace frontend;
    if (hz < 30.72e6) return State{(uint16_t)((hz >= 1.8e6 ? R_MW : 0) | (s_hfa ? R_HFA : 0)), s_att};
    return State{(uint16_t)(R_VHF | (s_lna ? R_LNA1 : 0) | R_NOTCH), s_att};
}
frontend::State frontend::applied() { return s_man ? s_m : autoState(S.freq); }
