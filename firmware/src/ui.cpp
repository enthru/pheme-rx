#include "ui.h"
#include "ft8_rx.h"
#include "net.h"
#include <sys/time.h>
#include "config.h"
#include "radio.h"
#include "frontend.h"
#include "fpga_link.h"
#include "touch_gt911.h"
#include "canvas.h"
#include "lcd.h"
#include "cpu_load.h"
#include "recorder.h"
#include "fpga_update.h"
#include "battery.h"
#include <Wire.h>
#include "usb_mode.h"
#include <esp_attr.h>
#include <esp_system.h>

#include <Arduino.h>
#include <Preferences.h>
#include <esp_heap_caps.h>
#ifdef ESP_PLATFORM
#include "dsps_fft2r.h"
#endif
#include "selftest.h"
#include "rds.h"
#include "logo_img.h"
#include <math.h>
#include <algorithm>

extern uint32_t g_prof[5];   // dsp.cpp profiling counters


namespace ui {
using namespace cv;

// ---------------- layout ----------------
static const int HDR_H  = 58;
// spectrum, axis strip and waterfall share SPEC_WF_H + AXIS_H; the split is a setting
static const int SPEC_Y = HDR_H, AXIS_H = 14, SPEC_WF_H = 152;
static const int BTN_Y  = SPEC_Y + SPEC_WF_H + AXIS_H, BTN_H = LCD_H - BTN_Y;   // 48
static const int NSPLIT = 3;
static const int SPLIT_SPEC_H[NSPLIT] = {78, 52, 39};          // 1:1, 1:2, 1:3
static const int SPEC_H_MAX = 78, WF_H_MAX = SPEC_WF_H - 39;
static int SPEC_H = 78, AXIS_Y = SPEC_Y + 78, WF_Y = AXIS_Y + AXIS_H, WF_H = SPEC_WF_H - 78;
static int split_idx = 0;
// waterfall speed: one row per wf_avg spectra (averaged): smooth or more history
static const int NWFSPEED = 4;
static const int WF_AVG[NWFSPEED] = {1, 2, 4, 8};
static int wf_speed = 0;
static float wf_acc[LCD_W];
static int wf_nacc = 0;
// waterfall shelves (WATERFALL popup): black at the noise floor + wf_level dB,
// white wf_range dB above that; a narrower range lifts weak signals out of strong noise
static const int WF_LVL_MIN = -20, WF_LVL_MAX = 30, WF_RNG_MIN = 10, WF_RNG_MAX = 100;
static int wf_level = 1, wf_range = 55;
static bool wf_from_page = false;   // the levels popup was opened from PANORAMA: closing returns there
static float spec_rate = 0;    // spectra per second (measured)
static const uint32_t SPEC_PERIOD_US = 33333;   // spectra (= panorama frames) per second: 30
static bool show_info = false; // load line over the spectrum (SCREEN -> INFO)
static bool debug_log = true;  // the 1 s log on the console (console D / D0 / D1)
// display backlight: PWM well above audio, so the switching cannot be heard
static const int NBRIGHT = 4;
static const uint8_t BRIGHT_PCT[NBRIGHT] = {10, 25, 50, 100};
static int bright_idx = NBRIGHT - 1;
static const int BL_CH = 7, BL_BITS = 10, BL_HZ = 25000;
static void setBacklight(int pct) { ledcWrite(BL_CH, pct >= 100 ? (1 << BL_BITS) : pct * (1 << BL_BITS) / 100); }
static const int AREA_Y = SPEC_Y, AREA_H = BTN_Y - SPEC_Y;      // spectrum + axis + waterfall
static const int NBTN   = 8;                                    // bottom bar without the carousel: at most 8
// bottom bar: which buttons, in what order (SETTINGS -> BUTTONS, NVS "bar"); with the
// carousel any number, 7 in sight, swiped sideways, borderless arrows at the edges
enum BtnKind : uint8_t { K_BAND, K_MODE, K_FILTER, K_AGC, K_STEP, K_DOWN, K_UP, K_VOL, K_REC, K_SQL, K_MEM, K_SCAN,
                         K_NR, K_NB, K_NOTCH, K_MUTE, K_SPAN, K_LEVELS, K_SHOT, K_LOCK, K_ATT, K_HFAMP, K_LNA, NKIND };
static const char *const KIND_NAME[NKIND] = {"BAND", "MODE", "FILTER", "AGC", "STEP", "< STEP", "STEP >", "VOL", "REC",
                                             "SQL", "MEM", "SCAN", "NR", "NB", "NOTCH", "MUTE", "SPAN", "LEVELS", "SHOT", "LOCK",
                                             "ATT", "HF AMP", "LNA"};
static uint8_t bar[NKIND] = {K_BAND, K_MODE, K_FILTER, K_AGC, K_STEP, K_DOWN, K_UP, K_VOL};
static int nbar = 8;
static bool carousel = false;
static int car_off = 0;                                          // carousel scroll, pixels
static const int CAR_AW = 12, CAR_SW = (LCD_W - 2 * CAR_AW) / 7;  // arrow strip, slot width
static bool tune_lock = false;                                   // LOCK: manual tuning ignored
static int sql_last = 2, nr_last = 2, nb_last = 1;               // what SQL / NR / NB buttons switch back on
static int barSlotW() { return carousel ? CAR_SW : LCD_W / std::max(1, nbar); }
static int barSlotX(int i) { return carousel ? CAR_AW + i * CAR_SW - car_off : i * barSlotW(); }
static int barMaxOff() { return carousel ? std::max(0, nbar * CAR_SW - (LCD_W - 2 * CAR_AW)) : 0; }
static int barFind(int kind) { for (int i = 0; i < nbar; i++) if (bar[i] == kind) return i; return -1; }
// bar index under x; -1 nothing, -2 / -3 the left / right carousel arrow
static int btnAt(int x)
{
    if (carousel) {
        if (x < CAR_AW) return -2;
        if (x >= LCD_W - CAR_AW) return -3;
        int i = (x - CAR_AW + car_off) / CAR_SW;
        return i < nbar ? i : -1;
    }
    int i = x / barSlotW();
    return i < nbar ? i : -1;
}
static int view_zoom = 2;                                       // panorama zoom shown (2 = 240 kHz)
static float hzPerPx() { return PAN_FS / LCD_W / view_zoom; }  // 500 Hz at 240 kHz
static const int METER_X = 270, METER_W = LCD_W - 8 - METER_X;
static const int MENU_X = 234;                                  // settings icon in the header
// FT8 view: small waterfall, an axis strip with the slot progress, the decode list
static const int F8_WF_Y = AREA_Y, F8_WF_H = 42;
static const int F8_AX_Y = F8_WF_Y + F8_WF_H, F8_AX_H = 12;
static const int F8_LIST_Y = F8_AX_Y + F8_AX_H, F8_LIST_H = BTN_Y - F8_LIST_Y, F8_LINE = 16;

// ---------------- theme ----------------
// Colour themes (SCREEN -> THEME): the interface colours and the waterfall
// palette. Status colours (red, amber, green, the S-meter scale) are the same in all.
struct Theme {
    const char *name;
    uint32_t bg, hdr_top, hdr_bot, line, panel, panel_bd, btn, btn_bd, item;
    uint32_t text, dim, faint, acc, acc_dk, trace, grid, spec_top, fill_top, fill_bot;
    uint32_t well, under, bar_off, key, freq2;
    uint32_t wf[6];   // waterfall stops after the background, weak to strong
};
static const Theme THEMES[] = {
    {"NIGHT", 0x0A0E14, 0x161E2B, 0x0D1219, 0x263042, 0x161D29, 0x33405A, 0x1A2230, 0x2C384C, 0x232D3D,
     0xE8EDF2, 0x7A8799, 0x4A5568, 0x36C5F0, 0x14506A, 0x8BEAFF, 0x5A6B85, 0x101A28, 0x3AB4E8, 0x103550,
     0x0E131B, 0x2A3445, 0x1E2633, 0x2C3748, 0xA9B6C8,
     {0x0B2257, 0x1565C0, 0x2EC9E8, 0xFFE45C, 0xFF7A1A, 0xFFFFFF}},
    {"LIGHT", 0xE9EDF1, 0xF8FAFB, 0xE2E7EC, 0xC7D0DA, 0xF5F7F9, 0xBFC9D4, 0xDFE5EB, 0xC3CDD8, 0xD9E0E8,
     0x1E2630, 0x5A6776, 0x97A2AF, 0x3D82C2, 0xBDD7EE, 0x1D5C96, 0xA3AFBD, 0xF7F9FB, 0x7DB1DE, 0xD3E4F3,
     0xE1E6EC, 0xC0CAD5, 0xD2D9E2, 0xCDD6E0, 0x485666,
     {0xCCDDEE, 0x8AB5DE, 0x3C80C2, 0x1F4892, 0x6E2C7C, 0x2A0B31}},
    {"PAPER", 0xE6D7A8, 0xF5ECCB, 0xDECE9E, 0xC4AE78, 0xF1E5C0, 0xBFA674, 0xDACB98, 0xC0AA76, 0xD2C08C,
     0x2E2614, 0x6C5C3A, 0xA08C5E, 0x23857B, 0xB6DAC6, 0x1B6A62, 0xAA9566, 0xDDCB93, 0x68B19C, 0xC8D5A4,
     0xDCCC98, 0xBFA674, 0xCFBD86, 0xC9B47C, 0x554628,
     {0xD8BF80, 0xC79A4E, 0x23857B, 0x1E5A6E, 0x6A2F4A, 0x24131C}},
    {"EMBER", 0x13110E, 0x25201A, 0x1A1713, 0x3D3426, 0x211D17, 0x52452F, 0x24201A, 0x463B29, 0x302A20,
     0xF7EFDF, 0xBBA886, 0x7F7056, 0xFF9C2A, 0x7E4210, 0xFFC27A, 0x907C58, 0x1D1913, 0xF59224, 0x5E3008,
     0x0E0C0A, 0x52452F, 0x2E2820, 0x463B29, 0xDECDA8,
     {0x301A06, 0x7E3E0A, 0xDE7E1A, 0xFFB444, 0xFFE8B4, 0xFFFFFF}},
};
static const int NTHEMES = sizeof(THEMES) / sizeof(THEMES[0]);
static int theme_idx = 0;

// Waterfall palettes (PANORAMA -> COLORS), weak to strong. THEME: the theme's
// background and its six stops; the others are the same in every theme.
struct WfPal { const char *name; int n; uint32_t s[9]; };
static const WfPal WF_PALS[] = {
    {"THEME", 0, {}},
    {"RGBY", 5, {0x000000, 0x0000FF, 0x00FF00, 0xFFFF00, 0xFF0000}},
    {"TURBO", 9, {0x30123B, 0x466BE3, 0x28BCEB, 0x32F298, 0xA4FC3C, 0xEECF3A, 0xFB7E21, 0xD02F05, 0x7A0403}},
    {"VIRIDIS", 9, {0x440154, 0x472D7B, 0x3B528B, 0x2C728E, 0x21918C, 0x28AE80, 0x5EC962, 0xADDC30, 0xFDE725}},
    {"INFERNO", 9, {0x000004, 0x210C4A, 0x57106E, 0x8A226A, 0xBC3754, 0xE45A31, 0xF98E09, 0xF9CB35, 0xFCFFA4}},
    {"GRAY", 2, {0x000000, 0xFFFFFF}},
};
static const int NWFPAL = sizeof(WF_PALS) / sizeof(WF_PALS[0]);
static int wfpal_idx = 0;
static uint16_t C_BG, C_HDR_TOP, C_HDR_BOT, C_LINE, C_PANEL, C_PANEL_BD, C_BTN, C_BTN_BD, C_ITEM;
static uint16_t C_TEXT, C_DIM, C_FAINT, C_ACC, C_ACC_DK, C_TRACE, C_GRID, C_SPEC_TOP, C_SPEC_BOT, C_FILL_TOP, C_FILL_BOT;
static uint16_t C_WELL, C_UNDER, C_BAR_OFF, C_KEY, C_FREQ2;
static const uint16_t C_AMBER = hex(0xFFB547), C_RED = hex(0xFF4D4D), C_GREEN = hex(0x3DDC84);

static void setThemeColors(int i)
{
    const Theme &t = THEMES[i];
    C_BG = hex(t.bg); C_HDR_TOP = hex(t.hdr_top); C_HDR_BOT = hex(t.hdr_bot); C_LINE = hex(t.line);
    C_PANEL = hex(t.panel); C_PANEL_BD = hex(t.panel_bd); C_BTN = hex(t.btn); C_BTN_BD = hex(t.btn_bd);
    C_ITEM = hex(t.item); C_TEXT = hex(t.text); C_DIM = hex(t.dim); C_FAINT = hex(t.faint);
    C_ACC = hex(t.acc); C_ACC_DK = hex(t.acc_dk); C_TRACE = hex(t.trace); C_GRID = hex(t.grid);
    C_SPEC_TOP = hex(t.spec_top); C_SPEC_BOT = hex(t.bg); C_FILL_TOP = hex(t.fill_top); C_FILL_BOT = hex(t.fill_bot);
    C_WELL = hex(t.well); C_UNDER = hex(t.under); C_BAR_OFF = hex(t.bar_off); C_KEY = hex(t.key); C_FREQ2 = hex(t.freq2);
}

// Two whole-screen frame buffers (PSRAM): one is drawn while the other is still
// going out to the display in the background. Every region (header, spectrum area,
// buttons) is always redrawn whole, so a buffer only needs the regions that the
// other one changed since copied over before drawing (frameBegin).
static uint16_t *fbs[2];
static int fb_cur = 0;
static uint32_t fb_ticket[2];  // last flush of each buffer
static uint16_t *fb;           // the buffer being drawn
static uint16_t *fb_front;     // the last complete frame (screenshots)
// Without a popup over it the waterfall goes to the display straight from its ring
// (wf_px) and is not copied into the frame buffer; the ring must then stay unchanged
// until that flush is done (ringWritable). The frequency axis is drawn and sent only
// when it changes.
struct AxisKey {
    double c;
    int16_t zoom, lo, hi, y;
    bool operator==(const AxisKey &o) const { return c == o.c && zoom == o.zoom && lo == o.lo && hi == o.hi && y == o.y; }
};
static const AxisKey AXIS_NONE = {-1, 0, 0, 0, 0};
static AxisKey axis_fb[2] = {AXIS_NONE, AXIS_NONE}, axis_scr = AXIS_NONE;   // in each buffer, on the screen
static bool wf_direct_fb[2];   // the buffer's waterfall rows are not filled in (sent from the ring)
static uint32_t ring_ticket = 0;
// what the last drawArea() left for the flush
static struct { bool direct, axis_new; int mark_x, band_x0, band_x1; } area_out;
static const int WF_BAND_A = 46;   // passband over the waterfall: same tint as on the spectrum
static void ringWritable() { lcd::wait(ring_ticket); }
// something other than the panorama was drawn over the area rows of this buffer
static void areaOverdrawn()
{
    axis_fb[fb_cur] = axis_scr = AXIS_NONE;
    wf_direct_fb[fb_cur] = false;
}
static uint16_t *wf_px;        // WF_H x LCD_W ring buffer (PSRAM)
static int wf_top = 0;         // ring row shown at the top
static uint16_t palette[256];
static uint16_t spec_bg[SPEC_H_MAX], spec_fill[SPEC_H_MAX];

// esp-dsp SIMD FFT (dsps_fft2r_fc32 on the S3) gives garbage on a buffer that is not
// 16-byte aligned: the panorama broke when new variables shifted it to 4 bytes
alignas(16) static float fft_buf[SPEC_N * 2];
alignas(16) static float window[SPEC_N];
static float bin_comp[SPEC_N]; // shown bins: window normalisation, dB
static float line_db[LCD_W];   // smoothed spectrum, dBFS
static float floor_db = -110;
static double shown_center = -1;   // span centre the spectrum/waterfall currently show

enum { D_HDR = 1, D_AREA = 2, D_BTN = 4, D_ALL = 7, D_METER = 8 };   // D_METER: only the S-meter changed
static int dirty = D_ALL;

// ---------------- bands ----------------
// name, default frequency and mode, edges: inside the edges the band remembers where you were
struct Band { const char *name; uint32_t freq; Mode mode; uint32_t lo, hi; };
static const Band BANDS[] = {
    {"MW",     999000, MODE_AM,     522000,   1710000}, {"160m",  1840000, MODE_LSB,  1810000,   2000000},
    {"80m",   3700000, MODE_LSB,   3500000,   4000000}, {"60m",   5357000, MODE_USB,  5351500,   5366500},
    {"49m",   6000000, MODE_AM,    5900000,   6200000}, {"40m",   7100000, MODE_LSB,  7000000,   7200000},
    {"41m",   7300000, MODE_AM,    7200001,   7450000}, {"31m",   9650000, MODE_AM,   9400000,   9900000},
    {"30m",  10120000, MODE_CW,   10100000,  10150000}, {"25m",  11800000, MODE_AM,  11600000,  12100000},
    {"20m",  14200000, MODE_USB,  14000000,  14350000}, {"19m",  15300000, MODE_AM,  15100000,  15800000},
    {"17m",  18110000, MODE_USB,  18068000,  18168000}, {"15m",  21200000, MODE_USB, 21000000,  21450000},
    {"12m",  24940000, MODE_USB,  24890000,  24990000}, {"CB",   27135000, MODE_AM,  26965000,  27405000},
    {"10m",  28500000, MODE_USB,  28000000,  29700000}, {"6m",   50150000, MODE_USB, 50000000,  54000000},
    {"FM",  100000000, MODE_WFM,  87500000, 108000000}, {"2m",  145500000, MODE_NFM, 144000000, 148000000},
};
static const int NBANDS = sizeof(BANDS) / sizeof(BANDS[0]);
// the last frequency, mode and filter on each band (NVS "bmem")
struct BandMem { uint32_t freq; uint8_t mode, bw, valid, pad; uint16_t bw10; int16_t shift; };   // bw10: width / 10 Hz
struct BandMemV1 { uint32_t freq; uint8_t mode, bw, valid, pad; };   // before the width and shift (preset index only)
static BandMem band_mem[NBANDS];
static bool band_mem_dirty = false;

static int bandAt(double f)
{
    for (int i = 0; i < NBANDS; i++) if (f >= BANDS[i].lo && f <= BANDS[i].hi) return i;
    return -1;
}

// memory channels (BAND -> MEMORY), NVS "mch"; the same record as the band memory
static const int NMEM = 16;
static BandMem mem_ch[NMEM];
static bool mem_dirty = false;
static int band_tab = 0;   // BAND popup: 0 bands, 1 memory
static int mem_arm = 0;    // MEMORY: 1 = STORE, 2 = CLEAR armed for the next channel tapped

// scanner: steps through the band or the memory channels, stops on a signal
enum ScanKind { SCAN_OFF, SCAN_BAND, SCAN_MEM };
static ScanKind scan_kind = SCAN_OFF;
static int scan_ch = 0, scan_band = -1;
static uint32_t scan_t = 0, scan_sig_ms = 0;
static ScanKind scan_last = SCAN_BAND;   // what the SCAN button starts
static bool scan_hold = false, scan_first = false;   // scan_first: the first step goes at once, whatever is heard

// every power of ten a frequency digit can stand for is a step: tapping a digit selects it
static const uint32_t STEPS[] = {1, 10, 100, 500, 1000, 5000, 9000, 10000, 100000, 1000000};
static const int NSTEPS = sizeof(STEPS) / sizeof(STEPS[0]);
static int step_idx = 4;   // 1 kHz

// FT8: dial frequencies (USB)
struct Ft8Band { const char *name; uint32_t freq; };
static const Ft8Band FT8_BANDS[] = {
    {"160m", 1840000}, {"80m", 3573000},  {"60m", 5357000},  {"40m", 7074000},  {"30m", 10136000},
    {"20m", 14074000}, {"17m", 18100000}, {"15m", 21074000}, {"12m", 24915000}, {"10m", 28074000},
};
static const int NFT8 = sizeof(FT8_BANDS) / sizeof(FT8_BANDS[0]);
static bool ft8_view = false;
static uint16_t *ft8_wf;                 // FT8 waterfall ring, F8_WF_H x LCD_W (PSRAM)
static int ft8_wf_top = 0;
static uint32_t ft8_wf_seq = 0, ft8_msg_serial = 0;
static int ft8_scroll = 0;               // list lines scrolled back from the newest

static Preferences prefs;
static uint32_t dirty_since = 0;

// ---------------- encoder ----------------
#if USE_ENCODER
static volatile int enc_count = 0;
static volatile uint8_t enc_state = 0;
static void IRAM_ATTR enc_isr()
{
    static const int8_t table[16] = {0, -1, 1, 0, 1, 0, 0, -1, -1, 0, 0, 1, 0, 1, -1, 0};
    enc_state = ((enc_state << 2) | (digitalRead(PIN_ENC_A) << 1) | digitalRead(PIN_ENC_B)) & 0x0F;
    enc_count += table[enc_state];
}
#endif

// ---------------- helpers ----------------
static void markDirty() { dirty_since = millis() | 1; }
static double snap(double f, uint32_t step) { return round(f / step) * step; }

static void tuneTo(double f)
{
    if (f < FREQ_MIN) f = FREQ_MIN;
    if (f > FREQ_MAX) f = FREQ_MAX;
    radio::setFrequency(f);
    markDirty();
}

static BandMem curMem(const RadioSettings &st)
{
    return BandMem{(uint32_t)lround(st.freq), (uint8_t)st.mode, st.bw_idx, 1, 0, (uint16_t)(st.bw_hz / 10), st.shift};
}

// the current frequency, mode and filter into the memory of the band they are in (not in the FT8 view)
static void bandRemember()
{
    if (ft8_view) return;
    RadioSettings st = radio::settings();
    int b = bandAt(st.freq);
    if (b < 0) return;
    BandMem m = curMem(st);
    if (memcmp(&m, &band_mem[b], sizeof(m))) { band_mem[b] = m; band_mem_dirty = true; }
}

static int bwCount(Mode m);

// go to a stored frequency, mode and filter (mode set only when it changes: that resets the filter)
static void recallMem(const BandMem &m)
{
    if (!m.valid || m.mode >= MODE_COUNT) return;
    RadioSettings st = radio::settings();
    Mode md = (Mode)m.mode;
    if (md != st.mode) radio::setMode(md);
    if (m.bw10) radio::setBandwidthHz(m.bw10 * 10u);
    else if (m.bw < bwCount(md)) radio::setBandwidthIndex(m.bw);
    radio::setShift(m.shift);
    tuneTo(m.freq);
}

static void showToast(const char *t, uint16_t c);

static bool scanStart(ScanKind k)
{
    RadioSettings st = radio::settings();
    if (k == SCAN_BAND) {
        scan_band = bandAt(st.freq);
        if (scan_band < 0) { showToast("NOT IN A BAND", C_AMBER); return false; }
    } else {
        int n = 0;
        for (int i = 0; i < NMEM; i++) n += mem_ch[i].valid;
        if (n < 2) { showToast("STORE 2+ CHANNELS", C_AMBER); return false; }
        scan_ch = -1;
        for (int i = 0; i < NMEM; i++)
            if (mem_ch[i].valid && fabs(mem_ch[i].freq - st.freq) < 1) scan_ch = i;
    }
    scan_kind = k;
    scan_last = k;
    scan_hold = false;
    scan_first = true;
    dirty |= D_AREA;
    return true;
}

static void scanStop()
{
    if (scan_kind == SCAN_OFF) return;
    scan_kind = SCAN_OFF;
    scan_hold = false;
    markDirty();
    dirty |= D_AREA;
}

// every loop: after a tune wait SCAN_SETTLE ms, then a signal holds the scanner
// (the squelch's measure, at its level or level 2 when it is off); SCAN_RESUME ms
// after the signal is gone it moves on
static void scanTick()
{
    if (scan_kind == SCAN_OFF) return;
    const uint32_t SCAN_SETTLE = 100, SCAN_RESUME = 2500;
    uint32_t now = millis();
    if (!scan_first && now - scan_t < SCAN_SETTLE) return;
    RadioSettings st = radio::settings();
    if (!scan_first && radio::signalPresent(st.sql ? st.sql : 2)) {
        if (!scan_hold) dirty |= D_AREA;
        scan_hold = true;
        scan_sig_ms = now;
        return;
    }
    if (scan_hold && now - scan_sig_ms < SCAN_RESUME) return;
    if (scan_hold) dirty |= D_AREA;
    scan_hold = false;
    scan_first = false;
    if (scan_kind == SCAN_MEM) {
        int k = scan_ch;
        for (int n = 0; n < NMEM; n++) {
            k = (k + 1) % NMEM;
            if (mem_ch[k].valid) break;
        }
        if (!mem_ch[k].valid) { scanStop(); return; }
        scan_ch = k;
        recallMem(mem_ch[k]);
    } else {
        const Band &b = BANDS[scan_band];
        double step = std::max<double>(STEPS[step_idx], st.mode == MODE_WFM ? 100000 : 500);
        double f = snap(st.freq, (uint32_t)step) + step;
        if (f > b.hi || f < b.lo) f = ceil(b.lo / step) * step;   // wrap to the bottom edge
        tuneTo(f);
    }
    scan_t = now;
}

static void fmtStep(char *s, uint32_t st)
{
    if (st >= 1000000) sprintf(s, "%luM", (unsigned long)(st / 1000000));
    else if (st >= 1000) sprintf(s, "%luk", (unsigned long)(st / 1000));
    else sprintf(s, "%lu", (unsigned long)st);
}

static void fmtBw(char *s, uint32_t bw)
{
    if (bw >= 1000) {
        if (bw % 100) sprintf(s, "%.2fk", bw / 1000.0f);
        else if (bw % 1000) sprintf(s, "%.1fk", bw / 1000.0f);
        else sprintf(s, "%luk", (unsigned long)(bw / 1000));
    } else {
        sprintf(s, "%lu", (unsigned long)bw);
    }
}

static int bwCount(Mode m)
{
    const uint32_t *b = bandwidthPresets(m);
    int n = 0;
    while (b[n]) n++;
    return n;
}

// UI profiling, microseconds per second of each phase (debug log "ui:")
enum { PF_SPEC, PF_HDR, PF_AREA, PF_BTN, PF_FLUSH, PF_N };
static uint32_t pf_us[PF_N], pf_frames = 0;
struct PfScope {
    int k; uint32_t t0;
    PfScope(int k_) : k(k_), t0(micros()) {}
    ~PfScope() { pf_us[k] += micros() - t0; }
};

// regions of the screen, each always drawn whole
// The header is two regions: the S-meter changes ten times a second, the rest rarely.
static const int HDR_SPLIT = METER_X - 4;   // left of it: frequency, menu, battery, REC; right: the meter
enum { RG_HDR_L, RG_METER, RG_AREA, RG_BTN, NREG };
enum { B_HDR_L = 1 << RG_HDR_L, B_METER = 1 << RG_METER, B_HDR = B_HDR_L | B_METER, B_AREA = 1 << RG_AREA, B_BTN = 1 << RG_BTN };
static uint32_t reg_ver[NREG], fb_ver[2][NREG], reg_count = 0;
static void regRect(int i, int &x, int &y, int &w, int &h)
{
    switch (i) {
    case RG_HDR_L: x = 0; y = 0; w = HDR_SPLIT; h = HDR_H; break;
    case RG_METER: x = HDR_SPLIT; y = 0; w = LCD_W - HDR_SPLIT; h = HDR_H; break;
    case RG_AREA: x = 0; y = HDR_H; w = LCD_W; h = BTN_Y - HDR_H; break;
    default:      x = 0; y = BTN_Y; w = LCD_W; h = LCD_H - BTN_Y; break;
    }
}

// start drawing a frame that redraws the regions in `regs`
static void frameBegin(int regs)
{
    {
        PfScope p(PF_FLUSH);   // waiting for the bus: the frame before last still going out
        lcd::wait(fb_ticket[fb_cur]);
    }
    fb = fbs[fb_cur];
    const uint16_t *other = fbs[fb_cur ^ 1];
    for (int i = 0; i < NREG; i++) {
        if (regs & (1 << i)) {
            fb_ver[fb_cur][i] = reg_ver[i] = ++reg_count;
        } else if (fb_ver[fb_cur][i] != reg_ver[i]) {
            // changed in the other buffer since: take it over
            int x, y, w, h;
            regRect(i, x, y, w, h);
            if (w == LCD_W) memcpy(fb + y * LCD_W, other + y * LCD_W, h * LCD_W * 2);
            else for (int j = y; j < y + h; j++) memcpy(fb + j * LCD_W + x, other + j * LCD_W + x, w * 2);
            fb_ver[fb_cur][i] = reg_ver[i];
            if (i == RG_AREA) {
                axis_fb[fb_cur] = axis_fb[fb_cur ^ 1];
                wf_direct_fb[fb_cur] = wf_direct_fb[fb_cur ^ 1];
            }
        }
    }
    cv::begin(fb, LCD_W, LCD_H);
}

static void flushRect(int x, int y, int w, int h) { fb_ticket[fb_cur] = lcd::flush(fb, x, y, w, h); }
static void flush(int y, int h) { flushRect(0, y, LCD_W, h); }

static void frameEnd()
{
    fb_front = fb;
    fb_cur ^= 1;
}

static void buildPalette()
{
    // THEME: background, then the theme's stops (NIGHT: deep blue, blue, cyan, yellow, orange, white)
    const Theme &th = THEMES[theme_idx];
    const WfPal &wp = WF_PALS[wfpal_idx];
    const uint32_t theme_stops[] = {th.bg, th.wf[0], th.wf[1], th.wf[2], th.wf[3], th.wf[4], th.wf[5]};
    const uint32_t *stops = wp.n ? wp.s : theme_stops;
    const int ns = (wp.n ? wp.n : 7) - 1;
    for (int i = 0; i < 256; i++) {
        float t = i / 255.0f * ns;
        int k = std::min(ns - 1, (int)t);
        palette[i] = lerp(hex(stops[k]), hex(stops[k + 1]), t - k);
    }
}

static void buildTables()
{
    buildPalette();
    for (int y = 0; y < SPEC_H_MAX; y++) {
        float t = (float)y / (SPEC_H_MAX - 1);
        spec_bg[y] = lerp(C_SPEC_TOP, C_SPEC_BOT, t);
        spec_fill[y] = lerp(C_FILL_TOP, C_FILL_BOT, t);
    }

    // 4-term Blackman-Harris
    for (int i = 0; i < SPEC_N; i++) {
        float x = 2 * M_PI * i / SPEC_N;
        window[i] = 0.35875f - 0.48829f * cosf(x) + 0.14128f * cosf(2 * x) - 0.01168f * cosf(3 * x);
    }
    for (int x = 0; x < LCD_W; x++) line_db[x] = -120;
    for (int i = 0; i < LCD_W * WF_H_MAX; i++) wf_px[i] = palette[0];
}

static void setSplit(int i)
{
    split_idx = constrain(i, 0, NSPLIT - 1);
    SPEC_H = SPLIT_SPEC_H[split_idx];
    AXIS_Y = SPEC_Y + SPEC_H;
    WF_Y = AXIS_Y + AXIS_H;
    WF_H = SPEC_WF_H - SPEC_H;
    for (int y = 0; y < SPEC_H; y++) {
        float t = (float)y / (SPEC_H - 1);
        spec_bg[y] = lerp(C_SPEC_TOP, C_SPEC_BOT, t);
        spec_fill[y] = lerp(C_FILL_TOP, C_FILL_BOT, t);
    }
    ringWritable();
    wf_top = 0;
    for (int i = 0; i < LCD_W * WF_H_MAX; i++) wf_px[i] = palette[0];
}

// Corrections for the SPEC_N bins: window normalisation only. The FPGA's
// compensating FIR has already flattened the CIC droop up to 100 kHz (x1; scaled by
// the zoom); the outer bins are its transition band and roll off on purpose (what
// would alias there is removed rather than amplified).
static float bin_norm()
{
    return -20 * log10f(0.35875f * SPEC_N);   // full-scale complex tone -> 0 dBFS
}

static void buildBinComp()
{
    float norm = bin_norm();
    for (int b = 0; b < SPEC_N; b++) bin_comp[b] = norm;
}

static void applyZoom(int z)
{
    if (z != 1 && z != 2 && z != 4 && z != 8 && z != 16) z = 2;
    radio::setZoom(z);
    // narrower bins: the noise floor per bin drops by 3 dB per doubling
    floor_db -= 10 * log10f((float)z / view_zoom);
    view_zoom = z;
    buildBinComp();
    ringWritable();
    for (int x = 0; x < LCD_W; x++) line_db[x] = floor_db;
    for (int i = 0; i < LCD_W * WF_H; i++) wf_px[i] = palette[0];
    shown_center = -1;
    markDirty();
    dirty |= D_AREA;
}

static void setWfPal(int i)
{
    wfpal_idx = constrain(i, 0, NWFPAL - 1);
    buildPalette();
    ringWritable();
    wf_top = 0;
    for (int i = 0; i < LCD_W * WF_H_MAX; i++) wf_px[i] = palette[0];   // old rows: the old colours
    shown_center = -1;
    dirty |= D_AREA;
}

static void setTheme(int i)
{
    theme_idx = constrain(i, 0, NTHEMES - 1);
    setThemeColors(theme_idx);
    buildTables();          // waterfall palette, spectrum gradients
    setSplit(split_idx);    // the spectrum gradients for the current split; clears the waterfall
    for (int x = 0; x < LCD_W; x++) line_db[x] = floor_db;
    axis_fb[0] = axis_fb[1] = axis_scr = AXIS_NONE;   // the axis strip is redrawn in the new colours
    dirty |= D_ALL;
}

// ---------------- popups ----------------
enum Popup { P_NONE, P_BAND, P_MODE, P_BW, P_AGC, P_STEP, P_VOL, P_KEYPAD, P_SETUP, P_WIFI, P_TEXT, P_CAL, P_REC, P_VIEW, P_TEST, P_FPGA, P_NET, P_USB, P_TOOLS, P_WF, P_SCREEN, P_BTNS, P_FE, P_FEF, P_ATT };
static char kp_buf[12];                  // keypad entry
static int kp_len = 0;
static int kp_target = 0;
static const int NATT_PRESET = 5;
static const uint8_t ATT_PRESET[NATT_PRESET] = {0, 12, 24, 40, 63};   // 0, 6, 12, 20, 31.5 dB           // keypad: 0 tunes, 1 / 2 = FROM / TO of the place on P_FEF
static const char *KP_KEYS[] = {"1", "2", "3", "4", "5", "6", "7", "8", "9", "0", ".", "DEL", "MHz", "kHz", "CANCEL"};
static const int KP_N = sizeof(KP_KEYS) / sizeof(KP_KEYS[0]);
struct Item { int16_t x, y, w, h; char label[34]; int8_t extra; };
static Popup pop = P_NONE;
static bool rec_from_hdr = false;
static bool span_open = false;      // SETTINGS: the SPAN drop-down list is open   // P_REC opened from the header's REC mark, not from SETTINGS
// Menu pages take the whole screen (header and buttons hidden); the quick popups
// (band, mode, filter, AGC, step, volume, keypad) stay over the panorama.
static bool fullPage() { return pop == P_SETUP || pop == P_VIEW || pop == P_CAL || pop == P_REC || pop == P_WIFI || pop == P_TEST || pop == P_FPGA || pop == P_NET || pop == P_USB || pop == P_TOOLS || pop == P_SCREEN || pop == P_BTNS || pop == P_FE || pop == P_FEF ||
                              (pop == P_KEYPAD && kp_target); }
// SETTINGS and the section pages under it share the S_* codes
static bool setupPage(Popup p) { return p == P_SETUP || p == P_NET || p == P_USB || p == P_TOOLS; }
static const int FP_X = 4, FP_Y = 4, FP_W = LCD_W - 8, FP_H = LCD_H - 8;
static const int FP_R0 = FP_Y + 46;          // first row under the title
static const int FP_BOTTOM = FP_Y + FP_H - 48;   // BACK row
enum { X_CLOSE = 127 };   // Item::extra is int8_t
// BUTTONS page: a kind's code is the kind itself
enum { BT_CAR = 40 /* +0..1 */, BT_BACK = 45, BT_DEF };
// BAND popup (tabs): band and channel codes, tabs, actions
enum { BD_BAND = 0 /* +0..NBANDS-1 */, BD_MEM = 40 /* +0..NMEM-1 */, BD_TAB = 60 /* +0..1 */, BD_SCAN = 62, BD_STORE, BD_CLEAR };
static int pop_btn = -1;                 // button that opened it
static Item items[48];
static int nitems = 0;
static int pop_x, pop_y, pop_w, pop_h;
static bool has_slider = false;
static int sl_x, sl_y, sl_w, sl_min, sl_max;

// text entry (P_TEXT): on-screen QWERTY keyboard
static char tx_title[48], tx_buf[65];
static int tx_len = 0, tx_max = 64, tx_layer = 0;   // layer: 0 abc, 1 ABC, 2 123, 3 #+=
static void (*tx_done)(const char *) = nullptr;
enum { K_SHIFT = 1, K_DEL, K_LAYER, K_SPACE, K_OK, K_CANCEL };

// settings (P_SETUP): item codes in Item::extra
enum { S_ZOOM = 10 /* +0..4: 480, 240, 120, 60, 30 kHz */, S_SPAN = 16, S_WIFI_ON = 20, S_WIFI_NET, S_SYNC, S_TONE = 29, S_CAL, S_REC, S_TEST, S_FPGA, S_USB = 35 /* +0..3: OFF, AUDIO, I/Q, DISK */, S_VIEW = 40,
       S_NET_PG, S_USB_PG, S_TOOLS_PG, S_BACK, S_SCREEN, S_BTNS, S_FE_PG };
// console test of the USB mode: survives the reboot, runs it for a while, reboots back
RTC_NOINIT_ATTR static uint32_t usb_test;
static const uint32_t USB_TEST_MAGIC = 0x55B70000;
static const int SET_LABEL_W = 84;       // row captions on the left
static const int SET_PAGES_Y = FP_R0 + 62;   // SETTINGS: the page buttons, under the divider

// RF front-end board (P_FE): HF row, VHF row, bank F1..F8, attenuator, mode
enum { E_HF = 1, E_MW, E_HFA, E_VHF, E_NOTCH, E_LNA1, E_BANK = 10 /* +0..7 */, E_ATT = 20 /* +0..3: -1, -0.5, +0.5, +1 dB */,
       E_ATT0 = 24, E_AUTO = 30, E_MAN, E_BACK, E_FILT };
static const int FE_ROW = 40, FE_IH = 34;
static uint32_t fe_draw_ms = 0;

// bank filter settings (P_FEF): place, band edges (keypad), fitted or empty, defaults
enum { F_PLACE = 60 /* +0..7 */, F_LO = 70, F_HI, F_FIT, F_EMPTY, F_DEF, F_ALLDEF, F_BACK };
static int fef_place = 0;           // 0..7 = F1..F8
static bool fef_arm = false;        // ALL DEFAULT asked once: the next tap does it
static const char *fef_msg = "";    // why the last entry was refused

// calibration (P_CAL): item codes
enum { C_SM = 40 /* +0..3: -1, -0.1, +0.1, +1 dB */, C_SM_S9 = 44, C_PPM = 50 /* +0..3 */, C_PPM_ZERO = 54,
       C_PPM_CLOCK, C_BACK };
static const float CAL_STEPS[4] = {-1, -0.1f, 0.1f, 1};
static float smeter_cal = SMETER_CAL_DB;   // dBm at the antenna = channel dBFS + this
// ... without the front-end board; with it its gain comes off (amplifiers, attenuator)
static float smCal() { return smeter_cal - frontend::gainDb(); }
// what AUTO uses now (its settings, or AUTO GAIN's choice): the attenuator on the tuned
// path, each path's amplifier
static uint8_t feAtt() { return frontend::autoState(radio::settings().freq).att; }
static bool feHfa() { return frontend::autoState(1e6).relays & frontend::R_HFA; }
static bool feLna() { return frontend::autoState(100e6).relays & frontend::R_LNA1; }
// a hand on ATT / HF AMP / LNA: AUTO GAIN ends, its choice becomes the settings
static void feHand() { frontend::autoGainOff(radio::settings().freq); markDirty(); }
static const int CAL_X0 = FP_X + 12 + SET_LABEL_W, CAL_BTN = 42, CAL_VAL = 84, CAL_GAP = 6;
static const int CAL_IH = 38, CAL_Y1 = 4 + 46, CAL_Y2 = 4 + 46 + 80;   // full page rows

// recording (P_REC): item codes
enum { R_AUDIO = 90, R_IQ, R_BACK };
// ADC self test (P_TEST): raw captures analysed while the page is open
enum { T_BACK = 95, T_RESET };
// FPGA update (P_FPGA): START asks once more (SURE?), then writes
enum { U_BACK = 97, U_START };
static bool fpga_sure = false;
static uint32_t test_next_ms = 0;
enum { V_SPEED = 100 /* +0..3 */, V_SPLIT = 110 /* +0..2 */, V_BACK = 120, V_INFO = 125 /* +0..1 */, V_BRIGHT = 115 /* +0..3 (Item::extra is int8_t: codes < 128) */, V_THEME = 90 /* +0..NTHEMES-1 */, V_WFPAL = 80 /* +0..NWFPAL-1 */, V_WFADJ = 124 };
static char toast[24];                   // short message in the header (screenshot)
static uint32_t toast_ms = 0;
static uint16_t toast_c = 0;
static int shot_wait = 0;                // 1: waiting for the screenshot to be written
static char shot_prev[64];

// filter / noise reduction (P_BW): item codes
enum { B_BW = 60 /* +preset */, B_NR = 70 /* +0..3 */, B_NB = 80 /* +0..3 */, B_NOTCH = 85, B_AR = 86, B_SQL = 50 /* +0..3 */,
       B_TAB = 90 /* +0..1 */, B_RESET = 92 };
static int filter_tab = 0;   // FILTER popup: 0 filter (width, shift), 1 noise (NR, NB, squelch)
static const int FLT_ROW = 38;   // FILTER popup row pitch
// FILTER tab: slider i (0 width, 1 shift) geometry; value text right of it, RESET at the right end
static void fltSlider(int i, int &x, int &w, int &y);

// Wi-Fi list (P_WIFI)
static net::Ap aps[10];
static int naps = 0;
static bool wifi_scanning = false;
static char pending_ssid[33];

static int ft8BandIdx()
{
    double f = radio::settings().freq;
    for (int i = 0; i < NFT8; i++)
        if (fabs(f - FT8_BANDS[i].freq) < 1) return i;
    return -1;
}

static int popSelected()
{
    RadioSettings st = radio::settings();
    switch (pop) {
    case P_BAND: return ft8_view ? ft8BandIdx() : -1;   // tabs: by item code in drawPopup
    case P_MODE: return ft8_view ? MODE_COUNT : st.mode;
    case P_BW:   return -1;   // by item code in drawPopup
    case P_AGC:  return st.agc;
    case P_STEP: return step_idx;
    case P_ATT:
        if (frontend::autoGain()) return 0;
        for (int i = 0; i < NATT_PRESET; i++) if (ATT_PRESET[i] == frontend::autoAtt()) return i + 1;
        return -1;
    default:     return -1;
    }
}

static int sliderValue()
{
    RadioSettings st = radio::settings();
    if (pop == P_ATT) return feAtt();
    return pop == P_VOL ? st.volume : st.agc_gain;
}

static void sliderSet(int v)
{
    v = constrain(v, sl_min, sl_max);
    if (pop == P_VOL) radio::setVolume(v);
    else if (pop == P_ATT) { feHand(); frontend::setAutoAtt(v); }
    else radio::setAgcGain(v);
    markDirty();
}

static const char *popTitle()
{
    switch (pop) {
    case P_BAND: return ft8_view ? "BAND" : "";
    case P_MODE: return "MODE";
    case P_BW:   return "";   // tabs instead
    case P_AGC:  return "AGC";
    case P_STEP: return "TUNING STEP";
    case P_VOL:  return "VOLUME";
    case P_ATT:  return "ATTENUATOR";
    case P_WF:   return "WATERFALL";
    case P_KEYPAD: {
        if (!kp_target) return "FREQUENCY";
        static char t[12];
        snprintf(t, sizeof(t), "F%d %s", fef_place + 1, kp_target == 1 ? "FROM" : "TO");
        return t;
    }
    case P_SETUP: return "SETTINGS";
    case P_CAL:   return "CALIBRATION";
    case P_REC:   return "RECORDING TO THE SD CARD";
    case P_VIEW:  return "PANORAMA";
    case P_SCREEN: return "SCREEN";
    case P_BTNS:  return "BUTTONS";
    case P_TEST:  return "SELF TEST: ADC";
    case P_FPGA:  return "FPGA UPDATE";
    case P_NET:   return "WI-FI";
    case P_USB:   return "USB";
    case P_TOOLS: return "TOOLS";
    case P_FE:    return "FRONT END";
    case P_FEF:   return "FE FILTERS";
    case P_WIFI:  return wifi_scanning ? "WI-FI: SCANNING..." : "WI-FI: CHOOSE A NETWORK";
    case P_TEXT:  return tx_title;
    default:     return "";
    }
}

static void openPopup(Popup p, int btn);
static void setFt8View(bool on);

static void openText(const char *title, const char *initial, int maxlen, void (*done)(const char *))
{
    strncpy(tx_title, title, sizeof(tx_title) - 1);
    tx_title[sizeof(tx_title) - 1] = 0;
    strncpy(tx_buf, initial, sizeof(tx_buf) - 1);
    tx_len = strlen(tx_buf);
    tx_max = std::min(maxlen, (int)sizeof(tx_buf) - 1);
    tx_layer = 0;
    tx_done = done;
    openPopup(P_TEXT, -1);
}

static void addItem(int x, int y, int w, int h, const char *lab, int code)
{
    Item &it = items[nitems++];
    it.x = x; it.y = y; it.w = w; it.h = h;
    strcpy(it.label, lab);
    it.extra = code;
}

static void addClose()
{
    Item &it = items[nitems++];
    it.w = 46; it.h = 34;
    it.x = FP_X + FP_W - it.w - 12; it.y = FP_Y + 6;
    it.label[0] = 0;
    it.extra = X_CLOSE;
}

// Lays n buttons over [x0, x1] (both edges exact), widths in proportion to wt (all 1
// when null), so every row of a menu ends at the same right edge.
static void rowFill(int x0, int x1, int y, int h, int gap, int n, const char *const *lab, const int *codes,
                    const int *wt = nullptr)
{
    int tw = 0;
    for (int i = 0; i < n; i++) tw += wt ? wt[i] : 1;
    int span = x1 - x0 - (n - 1) * gap, acc = 0, x = x0;
    for (int i = 0; i < n; i++) {
        acc += wt ? wt[i] : 1;
        int xe = x0 + (span * acc + tw / 2) / tw + i * gap;   // right edge of button i
        if (i == n - 1) xe = x1;
        Item &it = items[nitems++];
        it.x = x; it.y = y; it.w = xe - x; it.h = h;
        strcpy(it.label, lab[i]);
        it.extra = codes[i];
        x = xe + gap;
    }
}

static int sq_box_x, sq_box_y, sq_box_w, sq_box_h;
static const int VIEW_IH = 38;                          // PANORAMA and SCREEN pages: rows as in the sections
static int viewRow(int i) { return FP_R0 + i * 43; }

static void openPopup(Popup p, int btn)
{
    pop = p;
    pop_btn = btn;
    RadioSettings st = radio::settings();
    nitems = 0;
    int cols = 1, iw = 70, ih = 32;
    has_slider = false;
    switch (p) {
    case P_BAND:
        if (ft8_view) {
            for (int i = 0; i < NFT8; i++) strcpy(items[nitems++].label, FT8_BANDS[i].name);
            cols = 5; iw = 64; ih = 30;
            break;
        }
        {
            // tabs on the left of the top row, the tab's actions on the right, the grid below
            pop_x = 4; pop_w = LCD_W - 8; pop_y = AREA_Y + 2; pop_h = AREA_H - 4;
            const int pad = 8, gap = 5, th = 28, ty = pop_y + 6, gy = ty + th + 8, gh = pop_y + pop_h - pad - gy;
            auto add = [&](int x, int y, int w, int h, const char *lab, int code) {
                Item &it = items[nitems++];
                it.x = x; it.y = y; it.w = w; it.h = h;
                strncpy(it.label, lab, sizeof(it.label) - 1); it.label[sizeof(it.label) - 1] = 0;
                it.extra = code;
            };
            add(pop_x + pad, ty, 96, th, "BANDS", BD_TAB);
            add(pop_x + pad + 96 + gap, ty, 96, th, "MEMORY", BD_TAB + 1);
            const int xr = pop_x + pop_w - pad;
            if (band_tab == 0) {
                add(xr - 96, ty, 96, th, "SCAN", BD_SCAN);
                const int cols = 6, rows = (NBANDS + cols - 1) / cols;
                const int w = (pop_w - 2 * pad - (cols - 1) * gap) / cols, h = (gh - (rows - 1) * 4) / rows;
                for (int i = 0; i < NBANDS; i++)
                    add(pop_x + pad + (i % cols) * (w + gap), gy + (i / cols) * (h + 4), w, h, BANDS[i].name, BD_BAND + i);
            } else {
                add(xr - 80, ty, 80, th, "SCAN", BD_SCAN);
                add(xr - 2 * 80 - gap, ty, 80, th, "CLEAR", BD_CLEAR);
                add(xr - 3 * 80 - 2 * gap, ty, 80, th, "STORE", BD_STORE);
                const int cols = 4, rows = NMEM / cols;
                const int w = (pop_w - 2 * pad - (cols - 1) * gap) / cols, h = (gh - (rows - 1) * 4) / rows;
                for (int i = 0; i < NMEM; i++) {
                    char l[24];
                    const BandMem &m = mem_ch[i];
                    if (m.valid) snprintf(l, sizeof(l), "%.1f %s", m.freq / 1000.0, modeName((Mode)m.mode));
                    else snprintf(l, sizeof(l), "%d  -", i + 1);
                    add(pop_x + pad + (i % cols) * (w + gap), gy + (i / cols) * (h + 4), w, h, l, BD_MEM + i);
                }
            }
            dirty |= D_AREA | D_BTN;
            return;
        }
    case P_MODE:
        for (int i = 0; i < MODE_COUNT; i++) strcpy(items[nitems++].label, modeName((Mode)i));
        strcpy(items[nitems++].label, "FT8");
        cols = (MODE_COUNT + 2) / 2; iw = 72;   // two rows
        break;
    case P_SETUP: {
        // rows: caption on the left, buttons on the right; two status lines below
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        const int ih = 38, gap = 5, x0 = pop_x + 12 + SET_LABEL_W, x1 = pop_x + pop_w - 12;
        int y = FP_R0;
        if (span_open) {
            // the drop-down: the five widths in a column where the SPAN button is
            const int w = (x1 - x0 - gap) / 2;
            for (int k = 0; k < 5; k++) {
                Item &it = items[nitems++];
                it.x = x0; it.y = y + k * 37; it.w = w; it.h = 33;   // clear of the status line
                snprintf(it.label, sizeof(it.label), "%d kHz", 480 >> k);
                it.extra = S_ZOOM + k;
            }
            addClose();
            dirty |= D_ALL;
            return;
        }
        // quick setting on top (caption on the left, acts at once); under a divider the
        // buttons that open pages, over the full width
        {
            char span[16];
            snprintf(span, sizeof(span), "%g kHz", PAN_FS / 1000 / view_zoom);
            const char *l[1] = {span};
            const int c[1] = {S_SPAN};
            rowFill(x0, x0 + (x1 - x0 - gap) / 2, y, ih, gap, 1, l, c);
        }
        y = SET_PAGES_Y;
        {
            // the look of the screen; then recording, connections, tools
            const char *l[3] = {"PANORAMA...", "SCREEN...", "BUTTONS..."};
            const int c[3] = {S_VIEW, S_SCREEN, S_BTNS};
            rowFill(pop_x + 12, x1, y, ih, gap, 3, l, c);
        }
        y += 46;
        {
            const char *l[4] = {"RECORD...", "WI-FI...", "USB...", "TOOLS..."};
            const int c[4] = {S_REC, S_NET_PG, S_USB_PG, S_TOOLS_PG};
            rowFill(pop_x + 12, x1, y, ih, gap, 4, l, c);
        }
        addClose();
        dirty |= D_ALL;
        return;
    }
    case P_NET:
    case P_USB:
    case P_TOOLS: {
        // a section of SETTINGS: rows of buttons, a status line, BACK
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        const int ih = 38, gap = 5, x0 = pop_x + 12 + SET_LABEL_W, x1 = pop_x + pop_w - 12;
        if (p == P_NET) {
            const char *l[3] = {net::enabled() ? "ON" : "OFF", "NETWORK...", "SYNC TIME"};
            const int c[3] = {S_WIFI_ON, S_WIFI_NET, S_SYNC};
            rowFill(x0, x1, FP_R0, ih, gap, 3, l, c);
        } else if (p == P_USB) {
            const char *l[4] = {"OFF", "AUDIO+CAT", "I/Q+CAT", "DISK"};
            const int c[4] = {S_USB, S_USB + 1, S_USB + 2, S_USB + 3};
            const int w[4] = {4, 6, 5, 4};
            rowFill(x0, x1, FP_R0, ih, gap, 4, l, c, w);
        } else {
            const char *l1[2] = {"TONE", "SELF TEST"};
            const int c1[2] = {S_TONE, S_TEST};
            rowFill(x0, x1, FP_R0, ih, gap, 2, l1, c1);
            const char *l2[2] = {"CALIBRATE", "FPGA UPDATE"};
            const int c2[2] = {S_CAL, S_FPGA};
            rowFill(x0, x1, FP_R0 + 48, ih, gap, 2, l2, c2);
            const char *l3[1] = {"FRONT END..."};
            const int c3[1] = {S_FE_PG};
            rowFill(x0, x1, FP_R0 + 96, ih, gap, 1, l3, c3);
        }
        Item &it = items[nitems++];
        it.x = pop_x + 12; it.y = FP_BOTTOM; it.w = 100; it.h = 40;
        strcpy(it.label, "BACK");
        it.extra = S_BACK;
        addClose();
        dirty |= D_ALL;
        return;
    }
    case P_CAL: {
        // per row: -1 -0.1 [value] +0.1 +1 [action]; a status line under each row
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        const int ih = CAL_IH;
        auto add = [&](int x, int y, int w, const char *lab, int code) {
            Item &it = items[nitems++];
            it.x = x; it.y = y; it.w = w; it.h = ih;
            strcpy(it.label, lab);
            it.extra = code;
        };
        static const char *sl[4] = {"-1", "-.1", "+.1", "+1"};
        const int xs[4] = {CAL_X0, CAL_X0 + CAL_BTN + CAL_GAP, CAL_X0 + 2 * (CAL_BTN + CAL_GAP) + CAL_VAL,
                           CAL_X0 + 3 * (CAL_BTN + CAL_GAP) + CAL_VAL};
        const int xa = xs[3] + CAL_BTN + CAL_GAP, wa = pop_x + pop_w - 12 - xa;
        int y = CAL_Y1;
        for (int i = 0; i < 4; i++) add(xs[i], y, CAL_BTN, sl[i], C_SM + i);
        add(xa, y, wa, "SET S9", C_SM_S9);
        y = CAL_Y2;
        for (int i = 0; i < 4; i++) add(xs[i], y, CAL_BTN, sl[i], C_PPM + i);
        add(xa, y, wa, "ZERO", C_PPM_ZERO);
        y = FP_BOTTOM;
        add(pop_x + 12, y, 100, "BACK", C_BACK);
        add(xa - 124, y, 124 + wa, "PPM FROM CLOCK", C_PPM_CLOCK);
        for (int i = 0; i < nitems; i++) if (items[i].extra == C_BACK || items[i].extra == C_PPM_CLOCK) items[i].h = 40;
        addClose();
        dirty |= D_ALL;
        return;
    }
    case P_VIEW:
    case P_SCREEN: {
        // PANORAMA: waterfall speed, waterfall levels, spectrum : waterfall split
        // SCREEN: brightness, theme, CPU load line; both: BACK
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        const int ih = VIEW_IH, gap = 5, x0 = pop_x + 12 + SET_LABEL_W, x1 = pop_x + pop_w - 12;
        int c[8];
        static_assert(NTHEMES <= 8 && NWFSPEED <= 8 && NWFPAL <= 8, "row codes");
        if (p == P_VIEW) {
            static const char *sp[NWFSPEED] = {"FAST", "NORMAL", "SLOW", "V.SLOW"};
            for (int i = 0; i < NWFSPEED; i++) c[i] = V_SPEED + i;
            rowFill(x0, x1, viewRow(0), ih, gap, NWFSPEED, sp, c);
            {   // the values are drawn to the left of the button
                Item &it = items[nitems++];
                it.w = 120; it.x = x1 - it.w; it.y = viewRow(1); it.h = ih;
                strcpy(it.label, "ADJUST");
                it.extra = V_WFADJ;
            }
            static const char *sl[NSPLIT] = {"1 : 1", "1 : 2", "1 : 3"};
            for (int i = 0; i < NSPLIT; i++) c[i] = V_SPLIT + i;
            rowFill(x0, x1, viewRow(2), ih, gap, NSPLIT, sl, c);
            const char *pl[NWFPAL];
            for (int i = 0; i < NWFPAL; i++) pl[i] = WF_PALS[i].name, c[i] = V_WFPAL + i;
            int wt[NWFPAL];   // wider buttons for the longer names
            for (int i = 0; i < NWFPAL; i++) wt[i] = (int)strlen(pl[i]) + 2;
            rowFill(x0, x1, viewRow(3), ih, gap, NWFPAL, pl, c, wt);
        } else {
            static const char *bl[NBRIGHT] = {"10 %", "25 %", "50 %", "100 %"};
            for (int i = 0; i < NBRIGHT; i++) c[i] = V_BRIGHT + i;
            rowFill(x0, x1, viewRow(0), ih, gap, NBRIGHT, bl, c);
            const char *tl[NTHEMES];
            for (int i = 0; i < NTHEMES; i++) tl[i] = THEMES[i].name, c[i] = V_THEME + i;
            rowFill(x0, x1, viewRow(1), ih, gap, NTHEMES, tl, c);
            static const char *il[2] = {"OFF", "ON"};
            c[0] = V_INFO; c[1] = V_INFO + 1;
            rowFill(x0, x1, viewRow(2), ih, gap, 2, il, c);
        }
        {
            Item &it = items[nitems++];
            it.x = pop_x + 12; it.y = FP_BOTTOM + 4; it.w = 100; it.h = 40;
            strcpy(it.label, "BACK");
            it.extra = V_BACK;
        }
        addClose();
        dirty |= D_ALL;
        return;
    }
    case P_BTNS: {
        // CAROUSEL off / on; every button kind in a grid, those in the bar numbered by
        // their place (a tap removes / appends); BACK, DEFAULT
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        const int ih = VIEW_IH, gap = 5, x0 = pop_x + 12 + SET_LABEL_W, x1 = pop_x + pop_w - 12;
        {
            const char *l[2] = {"OFF", "ON"};
            const int c[2] = {BT_CAR, BT_CAR + 1};
            rowFill(x0, x1, FP_R0, ih, gap, 2, l, c);
        }
        const int cols = 6, rows = (NKIND + cols - 1) / cols, gy = FP_R0 + 48, gh = FP_BOTTOM - 4 - gy;
        const int w = (pop_w - 24 - (cols - 1) * gap) / cols, h = (gh - (rows - 1) * 4) / rows;
        for (int k = 0; k < NKIND; k++) {
            Item &it = items[nitems++];
            it.x = pop_x + 12 + (k % cols) * (w + gap); it.y = gy + (k / cols) * (h + 4); it.w = w; it.h = h;
            int at = barFind(k);
            if (at >= 0) snprintf(it.label, sizeof(it.label), "%d  %s", at + 1, KIND_NAME[k]);
            else snprintf(it.label, sizeof(it.label), "%s", KIND_NAME[k]);
            it.extra = k;
        }
        auto add = [&](int x, int ww, const char *lab, int code) {
            Item &it = items[nitems++];
            it.x = x; it.y = FP_BOTTOM + 4; it.w = ww; it.h = 40;
            strcpy(it.label, lab);
            it.extra = code;
        };
        add(pop_x + 12, 100, "BACK", BT_BACK);
        add(pop_x + 12 + 100 + 8, 120, "DEFAULT", BT_DEF);
        addClose();
        dirty |= D_ALL;
        return;
    }
    case P_REC: {
        // AUDIO and I/Q rows: start/stop button, status beside it; BACK
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        const int ih = 40;
        auto add = [&](int x, int y, int w, const char *lab, int code) {
            Item &it = items[nitems++];
            it.x = x; it.y = y; it.w = w; it.h = ih;
            strcpy(it.label, lab);
            it.extra = code;
        };
        rec::Status rs = rec::status();
        const int x0 = pop_x + 12 + SET_LABEL_W;
        add(x0, FP_R0, 92, rs.audio ? "STOP" : "REC", R_AUDIO);
        add(x0, FP_R0 + 80, 92, rs.iq ? "STOP" : "REC", R_IQ);
        add(pop_x + 12, FP_BOTTOM, 100, "BACK", R_BACK);
        addClose();
        dirty |= D_ALL;
        return;
    }
    case P_FE: {
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        const int gap = 5, x0 = pop_x + 12 + SET_LABEL_W, x1 = pop_x + pop_w - 12;
        {
            const char *l[3] = {"HF PATH", "MW HPF", "HF AMP"};
            const int c[3] = {E_HF, E_MW, E_HFA};
            rowFill(x0, x1, FP_R0, FE_IH, gap, 3, l, c);
        }
        {
            const char *l[3] = {"VHF PATH", "FM NOTCH", "LNA1"};
            const int c[3] = {E_VHF, E_NOTCH, E_LNA1};
            rowFill(x0, x1, FP_R0 + FE_ROW, FE_IH, gap, 3, l, c);
        }
        {
            const char *l[8] = {"F1", "F2", "F3", "F4", "F5", "F6", "F7", "F8"};
            const int c[8] = {E_BANK, E_BANK + 1, E_BANK + 2, E_BANK + 3, E_BANK + 4, E_BANK + 5, E_BANK + 6, E_BANK + 7};
            rowFill(x0, x1, FP_R0 + 2 * FE_ROW, FE_IH, gap, 8, l, c);
        }
        {
            char v[16];
            snprintf(v, sizeof(v), "%.1f dB", frontend::applied().att * 0.5f);
            const char *l[5] = {"-1", "-0.5", v, "+0.5", "+1"};
            const int c[5] = {E_ATT, E_ATT + 1, E_ATT0, E_ATT + 2, E_ATT + 3};
            const int w[5] = {2, 2, 3, 2, 2};
            rowFill(x0, x1, FP_R0 + 3 * FE_ROW, FE_IH, gap, 5, l, c, w);
        }
        {
            const char *l[2] = {"AUTO", "MANUAL"};
            const int c[2] = {E_AUTO, E_MAN};
            rowFill(x1 - 200, x1, FP_BOTTOM, 40, gap, 2, l, c);
        }
        addItem(pop_x + 124, FP_BOTTOM, 130, 40, "FILTERS...", E_FILT);
        Item &it = items[nitems++];
        it.x = pop_x + 12; it.y = FP_BOTTOM; it.w = 100; it.h = 40;
        strcpy(it.label, "BACK");
        it.extra = E_BACK;
        addClose();
        dirty |= D_ALL;
        return;
    }
    case P_FEF: {
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        const int gap = 5, x0 = pop_x + 12 + SET_LABEL_W, x1 = pop_x + pop_w - 12, xm = x0 + 180;
        kp_target = 0;
        {
            const char *l[8] = {"F1", "F2", "F3", "F4", "F5", "F6", "F7", "F8"};
            const int c[8] = {F_PLACE, F_PLACE + 1, F_PLACE + 2, F_PLACE + 3, F_PLACE + 4, F_PLACE + 5, F_PLACE + 6, F_PLACE + 7};
            rowFill(x0, x1, FP_R0, FE_IH, gap, 8, l, c);
        }
        frontend::Filter f = frontend::filter(fef_place);
        char v[20];
        snprintf(v, sizeof(v), "%.3f MHz", f.lo / 1e6);
        addItem(x0, FP_R0 + FE_ROW, xm - x0, FE_IH, v, F_LO);
        snprintf(v, sizeof(v), "%.3f MHz", f.hi / 1e6);
        addItem(x0, FP_R0 + 2 * FE_ROW, xm - x0, FE_IH, v, F_HI);
        {
            const char *l[2] = {"FITTED", "EMPTY"};
            const int c[2] = {F_FIT, F_EMPTY};
            rowFill(x0, xm, FP_R0 + 3 * FE_ROW, FE_IH, gap, 2, l, c);
        }
        char d[16];
        snprintf(d, sizeof(d), "DEFAULT F%d", fef_place + 1);
        const char *l[2] = {d, fef_arm ? "SURE?" : "ALL DEFAULT"};
        const int c[2] = {F_DEF, F_ALLDEF};
        rowFill(x1 - 270, x1, FP_BOTTOM, 40, gap, 2, l, c);
        addItem(pop_x + 12, FP_BOTTOM, 100, 40, "BACK", F_BACK);
        addClose();
        dirty |= D_ALL;
        return;
    }
    case P_TEST: {
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        Item *it = &items[nitems++];
        it->x = pop_x + 12; it->y = FP_BOTTOM; it->w = 100; it->h = 40;
        strcpy(it->label, "BACK");
        it->extra = T_BACK;
        it = &items[nitems++];
        it->x = pop_x + 124; it->y = FP_BOTTOM; it->w = 100; it->h = 40;
        strcpy(it->label, "RESET");
        it->extra = T_RESET;
        addClose();
        selftest::reset();
        test_next_ms = 0;
        dirty |= D_ALL;
        return;
    }
    case P_FPGA: {
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        Item *it = &items[nitems++];
        it->x = pop_x + 12; it->y = FP_BOTTOM; it->w = 100; it->h = 40;
        strcpy(it->label, "BACK");
        it->extra = U_BACK;
        it = &items[nitems++];
        it->x = pop_x + pop_w - 12 - 140; it->y = FP_BOTTOM; it->w = 140; it->h = 40;
        strcpy(it->label, fpga_sure ? "SURE?" : "START");
        it->extra = U_START;
        addClose();
        dirty |= D_ALL;
        return;
    }
    case P_WIFI:
        if (!wifi_scanning) {
            for (int i = 0; i < naps; i++) {
                strcpy(items[nitems].label, aps[i].ssid);
                items[nitems++].extra = aps[i].rssi;
            }
            strcpy(items[nitems].label, "OTHER...");
            items[nitems++].extra = 0;
        }
        cols = 2; iw = 214; ih = 26;
        break;
    case P_TEXT: {
        // QWERTY over the whole lower part of the screen (buttons included)
        static const char *rows[4][3] = {
            {"qwertyuiop", "asdfghjkl", "zxcvbnm"},
            {"QWERTYUIOP", "ASDFGHJKL", "ZXCVBNM"},
            {"1234567890", "-/:;()$&@", ".,?!'\"="},
            {"[]{}#%^*+=", "_\\|~<>`", ".,?!'\"="},
        };
        pop_x = 4; pop_y = AREA_Y + 2; pop_w = LCD_W - 8; pop_h = LCD_H - pop_y - 2;
        const int pad = 13, gap = 4, kh = 34, u = (pop_w - 2 * pad - 9 * gap) / 10;
        int y0 = pop_y + 58;
        auto key = [&](int x, int y, int w, const char *lab, int code) {
            Item &it = items[nitems++];
            it.x = x; it.y = y; it.w = w; it.h = kh;
            strcpy(it.label, lab);
            it.extra = code;
        };
        char ch[2] = {0, 0};
        const char *const *r = rows[tx_layer];
        for (int i = 0; i < 10; i++) { ch[0] = r[0][i]; key(pop_x + pad + i * (u + gap), y0, u, ch, 0); }
        int x1 = pop_x + pad + (u + gap) / 2;
        for (int i = 0; r[1][i]; i++) { ch[0] = r[1][i]; key(x1 + i * (u + gap), y0 + kh + gap, u, ch, 0); }
        int wide = u + u / 2 + gap / 2, y2 = y0 + 2 * (kh + gap);
        key(pop_x + pad, y2, wide, tx_layer < 2 ? (tx_layer ? "abc" : "ABC") : (tx_layer == 2 ? "#+=" : "123"), K_SHIFT);
        int n2 = strlen(r[2]), xs = pop_x + pad + wide + gap + (7 - n2) * (u + gap) / 2;
        for (int i = 0; i < n2; i++) { ch[0] = r[2][i]; key(xs + i * (u + gap), y2, u, ch, 0); }
        key(pop_x + pop_w - pad - wide, y2, wide, "DEL", K_DEL);
        int y3 = y0 + 3 * (kh + gap), w2 = 2 * u + gap;
        key(pop_x + pad, y3, w2, tx_layer < 2 ? "123" : "abc", K_LAYER);
        key(pop_x + pad + w2 + gap, y3, 4 * u + 3 * gap, "space", K_SPACE);
        key(pop_x + pad + w2 + gap + 4 * u + 4 * gap, y3, w2, "CANCEL", K_CANCEL);
        key(pop_x + pad + 2 * w2 + 4 * u + 5 * gap, y3, w2, "OK", K_OK);
        dirty |= D_ALL;
        return;
    }
    case P_BW: {
        // tabs FILTER (presets, WIDTH and SHIFT sliders) and NOISE (NR level + notch,
        // NB level + AR, squelch); stays open
        const int ih = 28, gap = 5, rh = FLT_ROW;
        pop_w = LCD_W - 16; pop_h = 6 + 28 + 8 + 2 * rh + ih + 8;
        pop_x = 8; pop_y = AREA_Y + (AREA_H - pop_h) / 2;
        const int x0 = pop_x + 12 + SET_LABEL_W, x1 = pop_x + pop_w - 12;
        auto add = [&](int x, int yy, int w, int h, const char *lab, int code) {
            Item &it = items[nitems++];
            it.x = x; it.y = yy; it.w = w; it.h = h;
            strcpy(it.label, lab);
            it.extra = code;
        };
        add(pop_x + 12, pop_y + 6, 96, 28, "FILTER", B_TAB);
        add(pop_x + 12 + 96 + gap, pop_y + 6, 96, 28, "NOISE", B_TAB + 1);
        int y = pop_y + 42;
        int c[8];
        if (filter_tab == 0) {
            static char bwl[8][12];
            const char *l[8];
            int nb = bwCount(st.mode);
            for (int i = 0; i < nb; i++) {
                fmtBw(bwl[i], bandwidthPresets(st.mode)[i]);
                l[i] = bwl[i];
                c[i] = B_BW + i;
            }
            rowFill(x0, x1, y, ih, gap, nb, l, c);
            if (bandwidthRange(st.mode).shift_max) add(x1 - 76, y + 2 * rh, 76, ih, "RESET", B_RESET);
        } else {
            // the level rows end with a fifth, wider column (NOTCH, AR, and the squelch
            // state, which is not a button)
            static const int wl[5] = {2, 2, 2, 2, 3};
            static const char *lv[5] = {"OFF", "1", "2", "3", ""};
            lv[4] = "NOTCH";
            for (int i = 0; i < 4; i++) c[i] = B_NR + i;
            c[4] = B_NOTCH;
            rowFill(x0, x1, y, ih, gap, 5, lv, c, wl);
            y += rh;
            lv[4] = "AR";
            for (int i = 0; i < 4; i++) c[i] = B_NB + i;
            c[4] = B_AR;
            rowFill(x0, x1, y, ih, gap, 5, lv, c, wl);
            y += rh;
            for (int i = 0; i < 4; i++) c[i] = B_SQL + i;
            rowFill(x0, x1, y, ih, gap, 5, lv, c, wl);
            nitems--;                                   // the fifth: the squelch state box
            sq_box_x = items[nitems].x; sq_box_y = items[nitems].y;
            sq_box_w = items[nitems].w; sq_box_h = items[nitems].h;
        }
        dirty |= D_AREA | D_BTN;
        return;
    }
    case P_AGC:
        for (int i = 0; i < AGC_COUNT; i++) strcpy(items[nitems++].label, agcName((Agc)i));
        cols = AGC_COUNT;
        has_slider = true; sl_min = 0; sl_max = 100;
        break;
    case P_STEP:
        for (int i = 0; i < NSTEPS; i++) fmtStep(items[nitems].label, STEPS[i]), nitems++;
        cols = 5; ih = 30;
        break;
    case P_VOL:
        has_slider = true; sl_min = 0; sl_max = 30;
        break;
    case P_ATT:
        // presets and the slider, both in 0.5 dB steps of the PE4312
        strcpy(items[nitems++].label, "AUTO");
        for (int i = 0; i < NATT_PRESET; i++) snprintf(items[nitems++].label, sizeof(items[0].label), "%g", ATT_PRESET[i] * 0.5);
        cols = NATT_PRESET + 1;
        has_slider = true; sl_min = 0; sl_max = 63;
        break;
    case P_WF:
        // two sliders side by side at the top of the area, over the spectrum
        pop_x = 4; pop_w = LCD_W - 8; pop_y = AREA_Y + 2; pop_h = 74;
        dirty |= D_AREA | D_BTN;
        return;
    case P_KEYPAD: {
        // rows of 7, 5 and 3 keys over the full width; a band edge of FE FILTERS
        // (kp_target set before) takes the whole screen, over its page
        kp_len = 0;
        kp_buf[0] = 0;
        const int pad = 10, gap = kp_target ? 8 : 6, ih = kp_target ? 50 : 34, title_h = kp_target ? 56 : 36;
        if (kp_target) {
            pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        } else {
            pop_w = 460;
            pop_h = title_h + 3 * ih + 2 * gap + pad;
            pop_x = (LCD_W - pop_w) / 2;
            pop_y = AREA_Y + (AREA_H - pop_h) / 2;
        }
        static const int row_n[3] = {7, 5, 3};
        int k = 0;
        for (int r = 0; r < 3; r++) {
            int iw = (pop_w - 2 * pad - (row_n[r] - 1) * gap) / row_n[r];
            for (int c = 0; c < row_n[r]; c++, k++) {
                strcpy(items[k].label, KP_KEYS[k]);
                items[k].x = pop_x + pad + c * (iw + gap);
                items[k].y = pop_y + title_h + r * (ih + gap);
                items[k].w = iw;
                items[k].h = ih;
            }
        }
        nitems = KP_N;
        dirty |= D_AREA | D_BTN;
        return;
    }
    default: return;
    }
    const int pad = 10, gap = 6, title_h = 22;
    int rows = nitems ? (nitems + cols - 1) / cols : 0;
    int grid_w = nitems ? cols * iw + (cols - 1) * gap : 0;
    pop_w = std::max(grid_w, has_slider ? 300 : 0) + 2 * pad;
    pop_h = title_h + (rows ? rows * ih + (rows - 1) * gap : 0) + (has_slider ? 44 : 0) + pad + (rows ? 4 : 0);
    if (p == P_WIFI && wifi_scanning) { pop_w = 300; pop_h = 70; }
    pop_x = (LCD_W - pop_w) / 2;
    pop_y = AREA_Y + (AREA_H - pop_h) / 2;
    int gx = pop_x + (pop_w - grid_w) / 2, gy = pop_y + title_h;
    for (int i = 0; i < nitems; i++) {
        items[i].x = gx + (i % cols) * (iw + gap);
        items[i].y = gy + (i / cols) * (ih + gap);
        items[i].w = iw;
        items[i].h = ih;
    }
    if (p == P_WIFI) {
        // full page: the list under the title, taller rows
        pop_x = FP_X; pop_w = FP_W; pop_y = FP_Y; pop_h = FP_H;
        const int rh = 38, rg = 8;
        gx = pop_x + (pop_w - grid_w) / 2;
        for (int i = 0; i < nitems; i++) {
            items[i].x = gx + (i % cols) * (iw + gap);
            items[i].y = FP_R0 + (i / cols) * (rh + rg);
            items[i].h = rh;
        }
        addClose();
        dirty |= D_ALL;
    }
    if (has_slider) {
        sl_x = pop_x + pad + 10;
        sl_w = pop_w - 2 * pad - 20;
        sl_y = pop_y + pop_h - pad - 10;
    }
    dirty |= D_AREA | D_BTN;
}

static void closePopup()
{
    if (pop == P_NONE) return;
    pop = P_NONE;
    pop_btn = -1;
    kp_target = 0;
    span_open = false;
    dirty |= D_ALL;
}

// one level up: SETTINGS -> closed, a section -> SETTINGS, a tool -> its section
static void goBack()
{
    switch (pop) {
    case P_SETUP: closePopup(); break;
    case P_REC:   if (rec_from_hdr) closePopup(); else openPopup(P_SETUP, -1); break;
    case P_CAL: case P_TEST: case P_FPGA: case P_FE: openPopup(P_TOOLS, -1); break;
    case P_FEF:   openPopup(P_FE, -1); break;
    case P_WIFI:  openPopup(P_NET, -1); break;
    default:      openPopup(P_SETUP, -1); break;
    }
}

static void popupSelect(int i)
{
    if (pop == P_FPGA && fpgaupd::busy()) return;   // the page stays until the write is over
    if (items[i].extra == X_CLOSE && fullPage()) {
        // a page closes one level up; SETTINGS itself closes
        if (pop == P_SETUP && span_open) { span_open = false; openPopup(P_SETUP, -1); }
        else goBack();
        return;
    }
    RadioSettings st = radio::settings();
    switch (pop) {
    case P_BAND:
        if (ft8_view) { tuneTo(FT8_BANDS[i].freq); break; }
        {
            int code = items[i].extra;
            if (code >= BD_TAB && code < BD_TAB + 2) { band_tab = code - BD_TAB; mem_arm = 0; openPopup(P_BAND, pop_btn); return; }
            if (code == BD_STORE || code == BD_CLEAR) {
                int a = code == BD_STORE ? 1 : 2;
                mem_arm = mem_arm == a ? 0 : a;
                dirty |= D_AREA;
                return;
            }
            if (code == BD_SCAN) {
                if (!scanStart(band_tab ? SCAN_MEM : SCAN_BAND)) return;   // a toast says why
                break;
            }
            if (code >= BD_MEM && code < BD_MEM + NMEM) {
                int k = code - BD_MEM;
                if (mem_arm == 2) { mem_ch[k] = BandMem{}; }
                else if (mem_arm == 1 || !mem_ch[k].valid) {
                    mem_ch[k] = curMem(st);
                } else {
                    recallMem(mem_ch[k]);
                    break;
                }
                mem_arm = 0;
                mem_dirty = true;
                markDirty();
                openPopup(P_BAND, pop_btn);   // new labels
                return;
            }
            i = code - BD_BAND;
        }
        bandRemember();   // where we were, for coming back
        {
            const BandMem &m = band_mem[i];
            if (m.valid && bandAt(m.freq) == i && m.mode < MODE_COUNT) recallMem(m);
            else { radio::setMode(BANDS[i].mode); tuneTo(BANDS[i].freq); }
        }
        break;
    case P_MODE:
        if (i == MODE_COUNT) { setFt8View(true); break; }
        if (ft8_view) setFt8View(false);
        if (i != st.mode) radio::setMode((Mode)i);
        break;
    case P_SETUP:
    case P_NET:
    case P_USB:
    case P_TOOLS: {
        dirty |= D_AREA;
        int code = items[i].extra;
        if (code == S_BACK) {
            goBack();
        } else if (code == S_NET_PG) {
            openPopup(P_NET, -1);
        } else if (code == S_USB_PG) {
            openPopup(P_USB, -1);
        } else if (code == S_TOOLS_PG) {
            openPopup(P_TOOLS, -1);
        } else if (code == S_SPAN) {
            span_open = true;
            openPopup(P_SETUP, -1);
        } else if (code >= S_ZOOM && code < S_ZOOM + 5) {
            applyZoom(1 << (code - S_ZOOM));
            span_open = false;
            openPopup(P_SETUP, -1);
        } else if (code == S_WIFI_ON) {
            net::setEnabled(!net::enabled());
            strcpy(items[i].label, net::enabled() ? "ON" : "OFF");
        } else if (code == S_WIFI_NET) {
            net::startScan();
            wifi_scanning = true;
            openPopup(P_WIFI, -1);
        } else if (code == S_SYNC) {
            net::syncNow();
        } else if (code == S_TONE) {
            radio::setTestTone(!st.test_tone);
        } else if (code == S_CAL) {
            openPopup(P_CAL, -1);
        } else if (code == S_REC) {
            rec_from_hdr = false;
            openPopup(P_REC, -1);
        } else if (code == S_TEST) {
            openPopup(P_TEST, -1);
        } else if (code == S_FE_PG) {
            openPopup(P_FE, -1);
        } else if (code == S_FPGA) {
            fpga_sure = false;
            openPopup(P_FPGA, -1);
        } else if (code == S_VIEW) {
            openPopup(P_VIEW, -1);
        } else if (code == S_SCREEN) {
            openPopup(P_SCREEN, -1);
        } else if (code == S_BTNS) {
            openPopup(P_BTNS, -1);
        } else if (code >= S_USB && code < S_USB + 4) {
            int m = code - S_USB;
            if (m != prefs.getUChar("usb", 0)) {
                // the USB port is either the JTAG/console or our device: reboot to switch
                prefs.putUChar("usb", m);
                usb_test = 0;
                frameBegin(B_AREA);
                fill(0, AREA_Y, LCD_W, AREA_H, C_BG);
                textIn(F_MED, 0, AREA_Y, LCD_W, AREA_H, "restarting...", C_TEXT);
                areaOverdrawn();
                flush(AREA_Y, AREA_H);
                frameEnd();
                lcd::waitAll();
                delay(300);
                usbmode::restart();
            }
        }
        return;
    }
    case P_REC: {
        dirty |= D_AREA | D_HDR;
        int code = items[i].extra;
        rec::Status rs = rec::status();
        // start or stop and stay here (audio and I/Q may both be wanted); the page is
        // rebuilt so the buttons read REC/STOP
        if (code == R_AUDIO) { rec::setAudio(!rs.audio); openPopup(P_REC, -1); }
        else if (code == R_IQ) { rec::setIq(!rs.iq); openPopup(P_REC, -1); }
        else if (code == R_BACK) { goBack(); return; }
        return;
    }
    case P_BTNS: {
        int code = items[i].extra;
        if (code == BT_BACK) { goBack(); return; }
        if (code == BT_CAR || code == BT_CAR + 1) {
            carousel = code == BT_CAR + 1;
            if (!carousel && nbar > NBTN) nbar = NBTN;   // without the carousel only 8 fit: the first 8 stay
        } else if (code == BT_DEF) {
            static const uint8_t def[NBTN] = {K_BAND, K_MODE, K_FILTER, K_AGC, K_STEP, K_DOWN, K_UP, K_VOL};
            memcpy(bar, def, NBTN);
            nbar = NBTN;
        } else if (code >= 0 && code < NKIND) {
            int at = barFind(code);
            if (at >= 0) {
                if (nbar > 1) { memmove(bar + at, bar + at + 1, nbar - at - 1); nbar--; }
            } else if (carousel || nbar < NBTN) {
                bar[nbar++] = code;
            }
        }
        car_off = std::min(car_off, barMaxOff());
        markDirty();
        openPopup(P_BTNS, -1);   // new numbers
        return;
    }
    case P_VIEW:
    case P_SCREEN: {
        dirty |= D_AREA;
        int code = items[i].extra;
        if (code >= V_SPEED && code < V_SPEED + NWFSPEED) {
            wf_speed = code - V_SPEED;
            wf_nacc = 0;
            markDirty();
        } else if (code >= V_SPLIT && code < V_SPLIT + NSPLIT) {
            setSplit(code - V_SPLIT);
            markDirty();
        } else if (code == V_INFO || code == V_INFO + 1) {
            show_info = code == V_INFO + 1;
            markDirty();
        } else if (code >= V_BRIGHT && code < V_BRIGHT + NBRIGHT) {
            bright_idx = code - V_BRIGHT;
            setBacklight(BRIGHT_PCT[bright_idx]);
            markDirty();
        } else if (code >= V_WFPAL && code < V_WFPAL + NWFPAL) {
            setWfPal(code - V_WFPAL);
            markDirty();
        } else if (code >= V_THEME && code < V_THEME + NTHEMES) {
            setTheme(code - V_THEME);
            markDirty();
        } else if (code == V_WFADJ) {
            openPopup(P_WF, -1);   // over the panorama: the waterfall stays in sight
            wf_from_page = true;
        } else if (code == V_BACK) {
            goBack();
        }
        return;
    }
    case P_FPGA: {
        dirty |= D_AREA;
        if (items[i].extra == U_BACK) { goBack(); return; }
        if (items[i].extra == U_START) {
            if (!fpga_sure) fpga_sure = true;
            else { fpga_sure = false; fpgaupd::start(); }
            openPopup(P_FPGA, -1);
        }
        return;
    }
    case P_FE: {
        dirty |= D_AREA;
        int c = items[i].extra;
        if (c == E_BACK) { goBack(); return; }
        if (c == E_FILT) { fef_arm = false; fef_msg = ""; openPopup(P_FEF, -1); return; }
        if (c == E_AUTO) { frontend::setManual(false); return; }
        if (c == E_MAN) {
            // MANUAL starts from what AUTO has set now
            if (!frontend::manual()) frontend::setManualState(frontend::autoState(st.freq));
            frontend::setManual(true);
            return;
        }
        using namespace frontend;
        if (!manual()) {
            // AUTO: its own settings (HF AMP, LNA1, the attenuator) switch, the rest shows the state
            bool own = c == E_HFA || c == E_LNA1 || c == E_ATT0 || (c >= E_ATT && c < E_ATT + 4);
            if (!own) return;
            feHand();
            if (c == E_HFA) setHfAmp(!hfAmp());
            else if (c == E_LNA1) setLna(!lna());
            else if (c == E_ATT0) setAutoAtt(0);
            else {
                static const int8_t d[4] = {-2, -1, 1, 2};
                setAutoAtt((uint8_t)std::max(0, std::min(63, autoAtt() + d[c - E_ATT])));
            }
            return;
        }
        frontend::State m = frontend::manualState();
        switch (c) {
        case E_HF:    m.relays &= ~R_VHF; break;
        case E_VHF:   m.relays |= R_VHF; break;
        case E_MW:    m.relays ^= R_MW; break;
        case E_HFA:   m.relays ^= R_HFA; break;
        case E_NOTCH: m.relays ^= R_NOTCH; break;
        case E_LNA1:  m.relays ^= R_LNA1; break;
        case E_ATT0:  m.att = 0; break;
        default:
            if (c >= E_BANK && c < E_BANK + 8) m.relays ^= BANK[c - E_BANK];
            if (c >= E_ATT && c < E_ATT + 4) {
                static const int8_t d[4] = {-2, -1, 1, 2};
                m.att = (uint8_t)std::max(0, std::min(63, m.att + d[c - E_ATT]));
            }
        }
        setManualState(m);
        return;
    }
    case P_TEST: {
        dirty |= D_AREA;
        if (items[i].extra == T_BACK) goBack();
        else if (items[i].extra == T_RESET) { selftest::reset(); test_next_ms = 0; }
        return;
    }
    case P_CAL: {
        dirty |= D_AREA;
        int code = items[i].extra;
        if (code >= C_SM && code < C_SM + 4) {
            smeter_cal = roundf((smeter_cal + CAL_STEPS[code - C_SM]) * 10) / 10;
        } else if (code == C_SM_S9) {
            smeter_cal = roundf((-73 - radio::signalDb() + frontend::gainDb()) * 10) / 10;   // the signal now in the channel = S9
        } else if (code >= C_PPM && code < C_PPM + 4) {
            radio::setPpm(roundf((radio::ppm() + CAL_STEPS[code - C_PPM]) * 10) / 10);
        } else if (code == C_PPM_ZERO) {
            // carrier seen at +off Hz while tuned exactly to it: the NCO runs low by off
            double f = st.freq;
            float off = radio::carrierOffsetHz();   // NAN: still measuring after a change
            if (f > 100000 && !isnan(off)) radio::setPpm(roundf((radio::ppm() - off / f * 1e6f) * 10) / 10);
        } else if (code == C_PPM_CLOCK) {
            double f27, fadc;
            radio::clockMHz(f27, fadc);
            if (fadc > 0) radio::setPpm(roundf((fadc / (ADC_FS / 1e6) - 1) * 1e7) / 10);
        } else if (code == C_BACK) {
            goBack();
            return;
        }
        markDirty();
        return;
    }
    case P_WIFI:
        if (i < naps) {
            strcpy(pending_ssid, aps[i].ssid);
            if (aps[i].open) { net::setCredentials(pending_ssid, ""); openPopup(P_NET, -1); }
            else {
                char t[48];
                snprintf(t, sizeof(t), "PASSWORD FOR %s", pending_ssid);
                openText(t, "", 63, [](const char *pw) { net::setCredentials(pending_ssid, pw); openPopup(P_NET, -1); });
            }
        } else {
            openText("NETWORK NAME (SSID)", "", 32, [](const char *ss) {
                strncpy(pending_ssid, ss, 32);
                pending_ssid[32] = 0;
                char t[48];
                snprintf(t, sizeof(t), "PASSWORD FOR %s", pending_ssid);
                openText(t, "", 63, [](const char *pw) { net::setCredentials(pending_ssid, pw); openPopup(P_NET, -1); });
            });
        }
        return;
    case P_TEXT: {
        dirty |= D_ALL;
        int code = items[i].extra;
        if (code == 0) {
            if (tx_len < tx_max) { tx_buf[tx_len++] = items[i].label[0]; tx_buf[tx_len] = 0; }
        } else if (code == K_SPACE) {
            if (tx_len < tx_max) { tx_buf[tx_len++] = ' '; tx_buf[tx_len] = 0; }
        } else if (code == K_DEL) {
            if (tx_len) tx_buf[--tx_len] = 0;
        } else if (code == K_SHIFT) {
            tx_layer ^= 1;
            openPopup(P_TEXT, -1);
        } else if (code == K_LAYER) {
            tx_layer = tx_layer < 2 ? 2 : 0;
            openPopup(P_TEXT, -1);
        } else if (code == K_CANCEL) {
            openPopup(P_WIFI, -1);   // text entry only asks for Wi-Fi name/password: back to the list
        } else if (code == K_OK) {
            closePopup();
            if (tx_done) tx_done(tx_buf);   // may open another popup
        }
        return;
    }
    case P_BW: {
        int code = items[i].extra;
        RadioSettings rs = radio::settings();
        if (code == B_TAB || code == B_TAB + 1) { filter_tab = code - B_TAB; openPopup(P_BW, pop_btn); return; }
        if (code == B_RESET) radio::setShift(0);
        else if (code == B_NOTCH) radio::setNotch(!rs.notch);
        else if (code == B_AR) radio::setAr(!rs.ar);
        else if (code >= B_SQL && code < B_SQL + 4) radio::setSquelch(code - B_SQL);
        else if (code >= B_NB && code < B_NB + 4) radio::setNb(code - B_NB);
        else if (code >= B_NR && code < B_NR + 4) radio::setNr(code - B_NR);
        else if (code >= B_BW && code < B_BW + bwCount(rs.mode)) radio::setBandwidthIndex(code - B_BW);
        markDirty();
        dirty |= D_AREA | D_BTN;
        return;
    }
    case P_AGC:  radio::setAgc((Agc)i); break;
    case P_ATT:
        if (i == 0) frontend::setAutoGain(true);
        else { feHand(); frontend::setAutoAtt(ATT_PRESET[i - 1]); }
        break;
    case P_STEP: step_idx = i; break;
    case P_FEF: {
        int c = items[i].extra;
        if (c == F_BACK) { goBack(); return; }
        frontend::Filter f = frontend::filter(fef_place);
        if (c != F_ALLDEF) fef_arm = false;
        fef_msg = "";
        if (c >= F_PLACE && c < F_PLACE + 8) fef_place = c - F_PLACE;
        else if (c == F_LO || c == F_HI) {
            kp_target = c == F_LO ? 1 : 2;
            openPopup(P_KEYPAD, -1);
            return;
        }
        else if (c == F_FIT || c == F_EMPTY) { f.fitted = c == F_FIT; frontend::setFilter(fef_place, f); }
        else if (c == F_DEF) frontend::setFilter(fef_place, frontend::filterDefault(fef_place));
        else if (c == F_ALLDEF) {
            if (!fef_arm) fef_arm = true;
            else {
                for (int k = 0; k < 8; k++) frontend::setFilter(k, frontend::filterDefault(k));
                fef_arm = false;
            }
        }
        openPopup(P_FEF, -1);   // labels show the values
        return;
    }
    case P_KEYPAD: {
        const char *k = KP_KEYS[i];
        dirty |= D_AREA;
        if (!strcmp(k, "DEL")) { if (kp_len) kp_buf[--kp_len] = 0; return; }
        if (!strcmp(k, "CANCEL")) { if (kp_target) openPopup(P_FEF, -1); else closePopup(); return; }
        if (kp_target && (!strcmp(k, "MHz") || !strcmp(k, "kHz"))) {
            // a band edge of the bank place: FROM below TO, within the VHF path
            if (kp_len) {
                double hz = atof(kp_buf) * (k[0] == 'M' ? 1e6 : 1e3);
                frontend::Filter f = frontend::filter(fef_place);
                uint32_t v = (uint32_t)std::min(std::max(hz, 0.0), 4.0e9);
                if (hz < ADC_FS / 2 || hz > 400e6) fef_msg = "30.72-400 MHz only";
                else if (kp_target == 1 ? v >= f.hi : v <= f.lo) fef_msg = "FROM must be below TO";
                else {
                    (kp_target == 1 ? f.lo : f.hi) = v;
                    frontend::setFilter(fef_place, f);
                }
            }
            openPopup(P_FEF, -1);
            return;
        }
        if (!strcmp(k, "MHz") || !strcmp(k, "kHz")) {
            if (kp_len) tuneTo(atof(kp_buf) * (k[0] == 'M' ? 1e6 : 1e3));
            closePopup();
            dirty |= D_ALL;
            return;
        }
        if (k[0] == '.' && strchr(kp_buf, '.')) return;
        if (kp_len < (int)sizeof(kp_buf) - 1) { kp_buf[kp_len++] = k[0]; kp_buf[kp_len] = 0; }
        return;
    }
    default: break;
    }
    markDirty();
    dirty |= D_ALL;
    if (pop != P_AGC && pop != P_ATT) closePopup();
}

static void fltSlider(int i, int &x, int &w, int &y)
{
    const int x0 = pop_x + 12 + SET_LABEL_W, x1 = pop_x + pop_w - 12;
    x = x0 + 8;
    w = x1 - 160 - x;
    y = pop_y + 42 + (i + 1) * FLT_ROW + 14;
}

// WATERFALL popup: slider i (0 level, 1 contrast) geometry
static void wfSlider(int i, int &x, int &w, int &y)
{
    const int half = (pop_w - 20) / 2;
    x = pop_x + 10 + i * half + 14;
    w = half - 28;
    y = pop_y + pop_h - 18;
}

// returns true if the touch was used
static bool popupTouch(int x, int y, bool press)
{
    if (pop == P_BW && filter_tab == 0) {
        for (int i = 0; i < 2; i++) {
            int sx, sw, sy;
            fltSlider(i, sx, sw, sy);
            if (y > sy - 17 && y < sy + 17 && x > sx - 14 && x < sx + sw + 14) {
                RadioSettings st = radio::settings();
                BwRange r = bandwidthRange(st.mode);
                float t = constrain((float)(x - sx) / sw, 0.0f, 1.0f);
                if (i == 0) radio::setBandwidthHz(r.lo + (uint32_t)lroundf(t * (r.hi - r.lo)));
                else if (r.shift_max) radio::setShift((int)lroundf((t * 2 - 1) * r.shift_max / 50) * 50);
                markDirty();
                dirty |= D_AREA | D_BTN;
                return true;
            }
        }
    }
    if (pop == P_WF) {
        for (int i = 0; i < 2; i++) {
            int sx, sw, sy;
            wfSlider(i, sx, sw, sy);
            if (y > sy - 22 && y < sy + 18 && x > sx - 14 && x < sx + sw + 14) {
                float t = constrain((float)(x - sx) / sw, 0.0f, 1.0f);
                if (i == 0) wf_level = WF_LVL_MIN + (int)lroundf(t * (WF_LVL_MAX - WF_LVL_MIN));
                else wf_range = WF_RNG_MAX - (int)lroundf(t * (WF_RNG_MAX - WF_RNG_MIN));   // right = more contrast
                markDirty();
                dirty |= D_AREA;
                return true;
            }
        }
        return false;
    }
    if (has_slider && y > sl_y - 18 && y < sl_y + 18 && x > sl_x - 20 && x < sl_x + sl_w + 20) {
        sliderSet(sl_min + (int)lroundf((float)(x - sl_x) / sl_w * (sl_max - sl_min)));
        dirty |= D_AREA | D_BTN;
        return true;
    }
    if (!press) return false;
    for (int i = 0; i < nitems; i++) {
        const Item &it = items[i];
        if (x >= it.x - 3 && x < it.x + it.w + 3 && y >= it.y - 3 && y < it.y + it.h + 3) {
            popupSelect(i);
            return true;
        }
    }
    if (pop == P_SETUP && span_open) {   // a tap beside the drop-down closes it
        span_open = false;
        openPopup(P_SETUP, -1);
        return true;
    }
    return false;
}

// SELF TEST page: data lines as 12 boxes, then the input and the tone
static void drawSelfTest()
{
    const selftest::Result &r = selftest::result();
    char s[96];
    const int x0 = pop_x + 12 + SET_LABEL_W, x1 = pop_x + pop_w - 12;
    int y = FP_R0;
    text(F_SMALL, pop_x + 14, y + 24, "DATA LINES", C_DIM);
    const int bw = (x1 - x0 - 11 * 4) / 12;
    static const uint32_t LC[3] = {0xC0392B, 0xD4A017, 0x2E9E4F};
    for (int i = 0; i < 12; i++) {
        int b = 11 - i, bx = x0 + i * (bw + 4);
        roundRect(bx, y, bw, 34, 0, r.captures ? hex(LC[r.line[b]]) : hex(0x2A3340));
        snprintf(s, sizeof(s), "D%d", b);
        textIn(F_SMALL, bx, y, bw, 34, s, r.captures ? C_BG : C_DIM);
    }
    y += 34 + 18;
    if (!r.captures) text(F_SMALL, pop_x + 14, y, "capturing...", C_DIM);
    else if (r.swap_a >= 0) {
        snprintf(s, sizeof(s), "D%d and D%d look swapped: the tone is %.0f dB cleaner with them exchanged", r.swap_b,
                 r.swap_a, r.swap_gain_db);
        text(F_SMALL, pop_x + 14, y, s, C_AMBER);
    } else {
        text(F_SMALL, pop_x + 14, y, "red: never changes   yellow: not yet seen apart from a neighbour   green: OK", C_FAINT);
    }
    y += 15;
    text(F_TINY, pop_x + 14, y, "D9..D11 need a strong tone (about -10 dBm); a swapped pair is found with any tone", C_FAINT);
    y += 26;
    text(F_SMALL, pop_x + 14, y, "INPUT", C_DIM);
    if (r.captures) {
        snprintf(s, sizeof(s), "mid %+.1f LSB   peaks +%.0f / -%.0f   asymmetry %+.1f %%", r.dc, r.peak_pos, r.peak_neg,
                 r.asym_pct);
        bool bad = fabsf(r.dc) > 100 || (r.tone && r.tone_dbfs > -40 && fabsf(r.asym_pct) > 5);
        text(F_SMALL, x0, y, s, bad ? C_AMBER : C_TEXT);
        snprintf(s, sizeof(s), "noise %.2f LSB rms%s", r.noise_lsb, r.clip ? "   CLIPPING" : "");
        text(F_SMALL, x0, y + 16, s, r.clip ? C_AMBER : C_TEXT);
    }
    y += 40;
    text(F_SMALL, pop_x + 14, y, "TONE", C_DIM);
    if (r.captures && r.tone) {
        snprintf(s, sizeof(s), "%.4f MHz   %.1f dBFS   SINAD %.1f dB", r.tone_hz / 1e6, r.tone_dbfs, r.sinad_db);
        text(F_SMALL, x0, y, s, C_TEXT);
        snprintf(s, sizeof(s), "H2 %.1f dBc   H3 %.1f dBc", r.h2_dbc, r.h3_dbc);
        text(F_SMALL, x0, y + 16, s, r.h2_dbc > -40 || r.h3_dbc > -40 ? C_AMBER : C_TEXT);
    } else if (r.captures) {
        text(F_SMALL, x0, y, "none: feed a sine (e.g. -20 dBm) for the tone checks", C_FAINT);
    }
    snprintf(s, sizeof(s), "%lu captures", (unsigned long)r.captures);
    text(F_SMALL, pop_x + pop_w - 14, FP_BOTTOM + 25, s, C_DIM, RIGHT);
}

// FPGA UPDATE page: what it does, then the state of the write
static void drawFpgaUpdate()
{
    const int x = pop_x + 14;
    int y = FP_R0 + 14;
    static const char *about[] = {
        "Writes " FPGA_UPDATE_FILE " from the SD card into the flash of the Tang Nano",
        "(the file fpga/build/sdr_top.fs of the FPGA build, as it is) and reads it back.",
        "The FPGA keeps running the old firmware until the power is turned off.",
        "Do not turn the receiver off while it works (about half a minute).",
    };
    for (const char *l : about) { text(F_SMALL, x, y, l, C_DIM); y += 20; }
    y += 14;
    fpgaupd::State u = fpgaupd::state();
    static const char *stage[] = {"", "reading the file", "erasing", "writing", "checking", "", ""};
    char s[96];
    uint16_t col = C_TEXT;
    if (u.stage == fpgaupd::IDLE) {
        snprintf(s, sizeof(s), fpga_sure ? "press SURE? to write the flash" : "insert the card, press START");
    } else if (u.stage == fpgaupd::DONE) {
        snprintf(s, sizeof(s), "done: %s", u.msg);
        col = C_GREEN;
    } else if (u.stage == fpgaupd::FAILED) {
        snprintf(s, sizeof(s), "failed: %s", u.msg);
        col = C_AMBER;
    } else {
        snprintf(s, sizeof(s), "%s...", stage[u.stage]);
    }
    text(F_MED, x, y, s, col);
    y += 14;
    const int bw = pop_w - 28;
    if (u.stage != fpgaupd::IDLE && u.stage != fpgaupd::FAILED) {
        roundRect(x, y, bw, 10, 0, C_WELL);
        int w = u.total ? (int)((uint64_t)bw * u.done / u.total) : 0;
        if (w > 0) fill(x, y, w, 10, u.stage == fpgaupd::DONE ? C_GREEN : C_ACC);
    }
    y += 30;
    if (u.stage == fpgaupd::DONE)
        text(F_SMALL, x, y, "Turn the receiver off and on: the FPGA then starts the new firmware.", C_TEXT);
    else if (u.stage == fpgaupd::FAILED && u.touched)
        text(F_SMALL, x, y, "The old firmware still runs: press START again before turning off.", C_DIM);
    if (u.jedec) {
        snprintf(s, sizeof(s), "flash ID %06lX", (unsigned long)u.jedec);
        text(F_SMALL, pop_x + 124, FP_BOTTOM + 25, s, C_FAINT);
    }
}

static void drawPopup()
{
    if (fullPage()) {
        fill(0, 0, LCD_W, LCD_H, C_BG);
        panel(pop_x, pop_y, pop_w, pop_h, 0, C_PANEL, C_PANEL_BD);
        text(F_MED, pop_x + 14, pop_y + 28, popTitle(), C_TEXT);
    } else {
        if (pop != P_WF)   // the waterfall is what is being adjusted: no dimming
            fillBlend(0, AREA_Y, LCD_W, (pop == P_TEXT ? LCD_H : BTN_Y) - AREA_Y, C_BG, 150);
        panel(pop_x, pop_y, pop_w, pop_h, 0, C_PANEL, C_PANEL_BD);
        text(F_SMALL, pop_x + 12, pop_y + 16, popTitle(), C_DIM);
    }
    int sel = popSelected();
    for (int i = 0; i < nitems; i++) {
        const Item &it = items[i];
        bool on = i == sel;
        if (pop == P_BAND && !ft8_view) {
            int c = it.extra;
            RadioSettings rs = radio::settings();
            on = c == BD_TAB + band_tab || (c == BD_STORE && mem_arm == 1) || (c == BD_CLEAR && mem_arm == 2) ||
                 (c >= BD_BAND && c < BD_BAND + NBANDS && c - BD_BAND == bandAt(rs.freq)) ||
                 (c >= BD_MEM && c < BD_MEM + NMEM && mem_ch[c - BD_MEM].valid &&
                  fabs(mem_ch[c - BD_MEM].freq - rs.freq) < 1 && mem_ch[c - BD_MEM].mode == rs.mode);
        }
        if (pop == P_BW) {
            RadioSettings rs = radio::settings();
            int c = it.extra;
            on = c == B_TAB || c == B_TAB + 1 ? c - B_TAB == filter_tab
               : c == B_RESET ? false
               : c == B_NOTCH ? rs.notch
               : c == B_AR ? rs.ar
               : c >= B_SQL && c < B_SQL + 4 ? c - B_SQL == rs.sql
               : c >= B_NB && c < B_NB + 4 ? c - B_NB == rs.nb
               : c >= B_NR && c < B_NR + 4 ? c - B_NR == rs.nr : c - B_BW == rs.bw_idx;
        }
        if (pop == P_BTNS) {
            int c = it.extra;
            on = c == BT_CAR + carousel || (c >= 0 && c < NKIND && barFind(c) >= 0);
        }
        if (pop == P_VIEW || pop == P_SCREEN) {
            int c = it.extra;
            on = (c >= V_SPEED && c < V_SPEED + NWFSPEED && c - V_SPEED == wf_speed) ||
                 (c >= V_SPLIT && c < V_SPLIT + NSPLIT && c - V_SPLIT == split_idx) ||
                 (c >= V_BRIGHT && c < V_BRIGHT + NBRIGHT && c - V_BRIGHT == bright_idx) ||
                 (c == V_INFO + show_info) || (c == V_THEME + theme_idx) || (c == V_WFPAL + wfpal_idx);
        }
        if (setupPage(pop)) {
            int c = it.extra;
            on = (c >= S_ZOOM && c < S_ZOOM + 5 && (1 << (c - S_ZOOM)) == view_zoom) ||
                 (c >= S_USB && c < S_USB + 4 && c - S_USB == (usbmode::active() ? usbmode::mode() : 0)) ||
                 (c == S_WIFI_ON && net::enabled()) || (c == S_TONE && radio::settings().test_tone);
            if (c == S_SYNC && (!net::enabled() || !net::ssid()[0])) {
                roundRect(it.x, it.y, it.w, it.h, 0, C_ITEM);
                textIn(F_MED, it.x, it.y, it.w, it.h, it.label, C_FAINT);
                continue;
            }
        }
        if (pop == P_FE && it.extra != X_CLOSE && it.extra != E_BACK) {
            using namespace frontend;
            int c = it.extra;
            bool man = manual();
            State a = man ? manualState() : applied();
            bool vhf = a.relays & R_VHF;
            // AUTO's own settings show the setting, not only what the current path took
            bool own = c == E_HFA || c == E_LNA1 || c == E_ATT0 || (c >= E_ATT && c < E_ATT + 4);
            on = c == E_HF ? !vhf : c == E_VHF ? vhf : c == E_MW ? (a.relays & R_MW)
               : c == E_HFA ? (man ? (a.relays & R_HFA) : feHfa())
               : c == E_NOTCH ? (a.relays & R_NOTCH) : c == E_LNA1 ? (man ? (a.relays & R_LNA1) : feLna())
               : c >= E_BANK && c < E_BANK + 8 ? (a.relays & BANK[c - E_BANK])
               : c == E_AUTO ? !man : c == E_MAN ? man : false;
            if (c == E_ATT0) snprintf(items[i].label, sizeof(items[i].label), "%s%.1f dB", !man && autoGain() ? "A " : "", (man ? a.att : feAtt()) * 0.5f);
            if (!man && !own && c != E_AUTO && c != E_MAN && c != E_FILT) {
                // AUTO: the state, the buttons do nothing
                roundRect(it.x, it.y, it.w, it.h, 0, on ? C_ACC_DK : C_ITEM);
                textIn(F_MED, it.x, it.y, it.w, it.h, it.label, on ? C_TEXT : C_FAINT);
                continue;
            }
        }
        if (pop == P_FEF) {
            int c = it.extra;
            frontend::Filter f = frontend::filter(fef_place);
            on = c == F_PLACE + fef_place || (c == F_FIT && f.fitted) || (c == F_EMPTY && !f.fitted) ||
                 (c == F_ALLDEF && fef_arm);
        }
        if (pop == P_FPGA && fpgaupd::busy() && it.extra != X_CLOSE) {
            roundRect(it.x, it.y, it.w, it.h, 0, C_ITEM);
            textIn(F_MED, it.x, it.y, it.w, it.h, it.label, C_FAINT);
            continue;
        }
        if (it.extra == X_CLOSE && fullPage()) {
            // a cross
            roundRect(it.x, it.y, it.w, it.h, 0, C_ITEM);
            int cx = it.x + it.w / 2, cy = it.y + it.h / 2;
            for (int d = -7; d <= 7; d++)
                for (int t = 0; t < 2; t++) {
                    row(cy + d)[cx + d + t] = C_TEXT;
                    row(cy + d)[cx - d + t] = C_TEXT;
                }
            continue;
        }
        uint16_t bg = on ? C_ACC : C_ITEM;
        if (pop == P_KEYPAD && i >= 12) bg = i == 14 ? hex(0x3A2A30) : C_ACC_DK;   // MHz, kHz, CANCEL
        if (pop == P_TEXT && it.extra) bg = it.extra == K_OK ? C_ACC_DK : (it.extra == K_CANCEL ? hex(0x3A2A30) : C_KEY);
        roundRect(it.x, it.y, it.w, it.h, 0, bg);
        if (pop == P_SETUP && it.extra == S_SPAN) {
            // drop-down button: the value, and a small triangle at the right
            textIn(F_MED, it.x, it.y, it.w - 16, it.h, it.label, C_TEXT);
            int tx = it.x + it.w - 22, ty = it.y + it.h / 2 - 3;
            triangle(tx, ty, tx + 11, ty, tx + 5, ty + 6, C_DIM);
            continue;
        }
        if (pop == P_WIFI) {
            // name on the left, signal bars on the right
            clip(it.x, it.y, it.w - 30, it.h);
            textIn(F_MED, it.x + 10, it.y, it.w, it.h, it.label, C_TEXT, LEFT);
            noClip();
            if (it.extra) {
                int bars = it.extra > -55 ? 4 : it.extra > -65 ? 3 : it.extra > -75 ? 2 : 1;
                for (int b = 0; b < 4; b++)
                    fill(it.x + it.w - 26 + b * 5, it.y + it.h - 8 - (b + 1) * 3, 3, (b + 1) * 3, b < bars ? C_ACC : C_FAINT);
            }
            continue;
        }
        const Font &f = (pop == P_KEYPAD || (pop == P_TEXT && !it.extra)) ? F_VAL
                      : textWidth(F_MED, it.label) > it.w - 6 ? F_SMALL : F_MED;   // a long label: smaller
        textIn(f, it.x, it.y, it.w, it.h, it.label, on ? C_BG : C_TEXT);
    }
    if (setupPage(pop)) {
        // row captions; one status line at the bottom of SETTINGS and its sections
        if (pop == P_SETUP) {
            text(F_SMALL, pop_x + 14, FP_R0 + 24, "SPAN", C_DIM);
            if (!span_open) hline(pop_x + 12, SET_PAGES_Y - 12, pop_w - 24, C_PANEL_BD);
        } else {
            // a section: captions, its own status under the buttons (BACK takes the bottom)
            char s[96];
            const int xs = pop_x + 12 + SET_LABEL_W;
            if (pop == P_NET) {
                text(F_SMALL, pop_x + 14, FP_R0 + 24, "WI-FI", C_DIM);
                if (net::ssid()[0]) snprintf(s, sizeof(s), "network: %s - %s", net::ssid(), net::stateText());
                else snprintf(s, sizeof(s), "network: not configured");
                text(F_SMALL, xs, FP_R0 + 66, s, C_DIM);
                time_t t = time(nullptr);
                if (net::timeOk()) {
                    struct tm tmv;
                    gmtime_r(&t, &tmv);
                    snprintf(s, sizeof(s), "UTC %02d:%02d:%02d %04d-%02d-%02d", tmv.tm_hour, tmv.tm_min, tmv.tm_sec,
                             tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday);
                    text(F_SMALL, xs, FP_R0 + 86, s, C_TEXT);
                } else {
                    text(F_SMALL, xs, FP_R0 + 86, "time: not set", C_DIM);
                }
            } else if (pop == P_USB) {
                text(F_SMALL, pop_x + 14, FP_R0 + 24, "MODE", C_DIM);
                if (usbmode::active())
                    snprintf(s, sizeof(s), "state: %s", usbmode::mode() == usbmode::DISK && !usbmode::diskOk() ? "no card"
                             : !usbmode::hostConnected() ? "no host" : usbmode::streaming() ? "streaming" : "connected");
                else
                    snprintf(s, sizeof(s), "state: off (the port is the console)");
                text(F_SMALL, xs, FP_R0 + 66, s, C_DIM);
                text(F_SMALL, xs, FP_R0 + 86, "a change restarts the receiver", C_DIM);
            } else {
                text(F_SMALL, pop_x + 14, FP_R0 + 24, "TEST", C_DIM);
                text(F_SMALL, pop_x + 14, FP_R0 + 48 + 24, "SETUP", C_DIM);
                text(F_SMALL, pop_x + 14, FP_R0 + 96 + 24, "DEBUG", C_DIM);
            }
        }
    }
    if (pop == P_SETUP) {
        char s[96];
        // one status line: Wi-Fi (USB when on) and UTC
        int y = pop_y + pop_h - 9;
        int k;
        if (usbmode::active())
            k = snprintf(s, sizeof(s), "USB: %s   ", usbmode::mode() == usbmode::DISK && !usbmode::diskOk() ? "no card"
                         : !usbmode::hostConnected() ? "no host" : usbmode::streaming() ? "streaming" : "connected");
        else
            k = 0;
        if (net::ssid()[0]) k += snprintf(s + k, sizeof(s) - k, "Wi-Fi: %s - %s", net::ssid(), net::stateText());
        else k += snprintf(s + k, sizeof(s) - k, "Wi-Fi: not configured");
        if (battery::present() && k < (int)sizeof(s))
            snprintf(s + k, sizeof(s) - k, "   battery %.2f V %d%%%s", battery::volts(), battery::percent(),
                     battery::charging() ? " (charging)" : "");
        text(F_SMALL, pop_x + 14, y, s, C_DIM);
        time_t t = time(nullptr);
        if (net::timeOk()) {
            struct tm tmv;
            gmtime_r(&t, &tmv);
            snprintf(s, sizeof(s), "UTC %02d:%02d:%02d %04d-%02d-%02d", tmv.tm_hour, tmv.tm_min, tmv.tm_sec,
                     tmv.tm_year + 1900, tmv.tm_mon + 1, tmv.tm_mday);
            text(F_SMALL, pop_x + pop_w - 14, y, s, C_TEXT, RIGHT);
        }
    }
    if (pop == P_BW) {
        RadioSettings rs = radio::settings();
        const int y0 = pop_y + 42;
        if (filter_tab == 0) {
            static const char *cap[3] = {"PRESET", "WIDTH", "SHIFT"};
            for (int r = 0; r < 3; r++) text(F_SMALL, pop_x + 14, y0 + r * FLT_ROW + 19, cap[r], C_DIM);
            BwRange br = bandwidthRange(rs.mode);
            for (int i = 0; i < 2; i++) {
                int sx, sw, sy;
                fltSlider(i, sx, sw, sy);
                bool off = i == 1 && !br.shift_max;
                float t = i == 0 ? (float)(rs.bw_hz - br.lo) / (br.hi - br.lo)
                                 : off ? 0.5f : (rs.shift + br.shift_max) / (2.0f * br.shift_max);
                char v[16];
                if (i == 0) fmtBw(v, rs.bw_hz);
                else if (off) strcpy(v, "-");
                else snprintf(v, sizeof(v), "%+d Hz", rs.shift);
                text(F_MED, pop_x + pop_w - 12 - 84, sy + 6, v, off ? C_FAINT : C_TEXT, RIGHT);
                int kx = sx + (int)lroundf(constrain(t, 0.0f, 1.0f) * sw);
                roundRect(sx, sy - 3, sw, 6, 3, C_ITEM);
                if (i == 0) roundRect(sx, sy - 3, kx - sx + 3, 6, 3, C_ACC);
                else if (!off) {   // from the middle (no shift) to the knob
                    int mx = sx + sw / 2;
                    roundRect(std::min(mx, kx) - 1, sy - 3, abs(kx - mx) + 3, 6, 3, C_ACC);
                    vline(mx, sy - 6, 12, C_DIM);
                }
                if (!off) roundRect(kx - 9, sy - 9, 18, 18, 9, C_TEXT);
            }
        } else {
            static const char *cap[3] = {"NR", "NB", "SQUELCH"};
            for (int r = 0; r < 3; r++) text(F_SMALL, pop_x + 14, y0 + r * FLT_ROW + 19, cap[r], C_DIM);
            // squelch state (not a button): open / closed, in the NOTCH/AR column
            panel(sq_box_x, sq_box_y, sq_box_w, sq_box_h, 0, C_BG, C_ITEM);
            const char *sq = !rs.sql ? "-" : radio::squelchOpen() ? "OPEN" : "CLOSED";
            textIn(F_SMALL, sq_box_x, sq_box_y, sq_box_w, sq_box_h, sq, rs.sql && radio::squelchOpen() ? C_GREEN : C_FAINT);
        }
    }
    if (pop == P_VIEW) {
        text(F_SMALL, pop_x + 14, viewRow(0) + 24, "WATERFALL", C_DIM);
        text(F_SMALL, pop_x + 14, viewRow(1) + 17, "LEVELS", C_DIM);
        text(F_TINY, pop_x + 14, viewRow(1) + 31, "hold panorama", C_FAINT);
        text(F_SMALL, pop_x + 14, viewRow(2) + 17, "SPLIT", C_DIM);
        text(F_TINY, pop_x + 14, viewRow(2) + 31, "spectrum : wf", C_FAINT);
        text(F_SMALL, pop_x + 14, viewRow(3) + 24, "COLORS", C_DIM);
        char s[80];
        snprintf(s, sizeof(s), "level %+d dB    contrast %d dB", wf_level, wf_range);
        text(F_SMALL, pop_x + 12 + SET_LABEL_W + 16, viewRow(1) + 24, s, C_TEXT);
        // history the waterfall holds at this speed and height
        float rows_s = spec_rate > 0 ? spec_rate / WF_AVG[wf_speed] : 0;
        if (rows_s > 0) snprintf(s, sizeof(s), "waterfall %.0f lines/s, %.0f s   span %g kHz", rows_s, WF_H / rows_s,
                                 PAN_FS / 1000 / view_zoom);
        else snprintf(s, sizeof(s), "span %g kHz", PAN_FS / 1000 / view_zoom);
        text(F_SMALL, pop_x + pop_w - 14, FP_BOTTOM + 29, s, C_DIM, RIGHT);
    }
    if (pop == P_BTNS) {
        text(F_SMALL, pop_x + 14, FP_R0 + 17, "CAROUSEL", C_DIM);
        text(F_TINY, pop_x + 14, FP_R0 + 31, "swipe the bar", C_FAINT);
        char s[64];
        if (carousel) snprintf(s, sizeof(s), "%d buttons, 7 in sight", nbar);
        else snprintf(s, sizeof(s), "%d of %d%s", nbar, NBTN, nbar == NBTN ? ": more with CAROUSEL" : "");
        text(F_SMALL, pop_x + pop_w - 14, FP_BOTTOM + 29, s, C_DIM, RIGHT);
    }
    if (pop == P_SCREEN) {
        text(F_SMALL, pop_x + 14, viewRow(0) + 13, "BRIGHTNESS", C_DIM);
        text(F_TINY, pop_x + 14, viewRow(0) + 25, "below 100 %:", C_FAINT);
        text(F_TINY, pop_x + 14, viewRow(0) + 35, "PWM noise", C_FAINT);
        text(F_SMALL, pop_x + 14, viewRow(1) + 24, "THEME", C_DIM);
        text(F_SMALL, pop_x + 14, viewRow(2) + 17, "INFO", C_DIM);
        text(F_TINY, pop_x + 14, viewRow(2) + 31, "CPU load line", C_FAINT);
    }
    if (pop == P_REC) {
        rec::Status rs = rec::status();
        char s[96];
        auto row = [&](int y, const char *cap, bool on, uint32_t ms, uint32_t bytes, const char *name, const char *what) {
            text(F_SMALL, pop_x + 14, y + 25, cap, C_DIM);
            int x = pop_x + 12 + SET_LABEL_W + 92 + 12;
            if (on) {
                snprintf(s, sizeof(s), "%02lu:%02lu:%02lu   %.1f MB", (unsigned long)(ms / 3600000),
                         (unsigned long)(ms / 60000 % 60), (unsigned long)(ms / 1000 % 60), bytes / 1048576.0);
                fill(x, y + 16, 8, 8, (millis() / 500) & 1 ? hex(0xFF4D4D) : hex(0x7A2A2A));
                text(F_MED, x + 14, y + 26, s, C_TEXT);
                text(F_SMALL, pop_x + 14, y + 60, name, C_DIM);
            } else {
                text(F_SMALL, x, y + 25, what, C_FAINT);
            }
        };
        row(FP_R0, "AUDIO", rs.audio, rs.audio_ms, rs.audio_bytes, rs.audio_name, "WAV 16 bit mono 48 kHz, after the AGC");
        row(FP_R0 + 80, "I/Q", rs.iq, rs.iq_ms, rs.iq_bytes, rs.iq_name, "WAV 24 bit stereo 48 kHz, channel I/Q");
        if (rs.error[0]) snprintf(s, sizeof(s), "card: %s", rs.error);
        else if (rs.card)
            snprintf(s, sizeof(s), "card: %.1f of %.1f GB free%s", rs.free_bytes / 1e9, rs.total_bytes / 1e9,
                     rs.dropped ? "  (card too slow: data lost)" : "");
        else snprintf(s, sizeof(s), "card: mounted on first use");
        text(F_SMALL, pop_x + pop_w - 14, FP_BOTTOM + 25, s, rs.error[0] || rs.dropped ? C_AMBER : C_DIM, RIGHT);
        // the buttons follow the state (a card error stops a recording)
        for (int i = 0; i < nitems; i++) {
            if (items[i].extra == R_AUDIO) strcpy(items[i].label, rs.audio ? "STOP" : "REC");
            if (items[i].extra == R_IQ) strcpy(items[i].label, rs.iq ? "STOP" : "REC");
        }
    }
    if (pop == P_CAL) {
        char s[80];
        const int xv = CAL_X0 + 2 * (CAL_BTN + CAL_GAP), yv1 = CAL_Y1, yv2 = CAL_Y2;
        text(F_SMALL, pop_x + 14, yv1 + 24, "S-METER", C_DIM);
        text(F_SMALL, pop_x + 14, yv2 + 24, "FREQ", C_DIM);
        roundRect(xv, yv1, CAL_VAL - CAL_GAP, CAL_IH, 0, C_WELL);
        roundRect(xv, yv2, CAL_VAL - CAL_GAP, CAL_IH, 0, C_WELL);
        snprintf(s, sizeof(s), "%+.1f dB", smeter_cal);
        textIn(F_MED, xv, yv1, CAL_VAL - CAL_GAP, CAL_IH, s, C_TEXT);
        snprintf(s, sizeof(s), "%+.1f ppm", radio::ppm());
        textIn(F_MED, xv, yv2, CAL_VAL - CAL_GAP, CAL_IH, s, C_TEXT);
        float dbm = radio::signalDb() + smCal();
        snprintf(s, sizeof(s), "now %.1f dBm.  SET S9: feed -73 dBm and press", dbm);
        text(F_SMALL, pop_x + 14, yv1 + CAL_IH + 20, s, C_DIM);
        double f27, fadc;
        radio::clockMHz(f27, fadc);
        float off = radio::carrierOffsetHz();
        if (isnan(off))
            snprintf(s, sizeof(s), "carrier: measuring...   ADC clock %+.0f ppm vs ESP",
                     fadc > 0 ? (fadc / (ADC_FS / 1e6) - 1) * 1e6 : 0.0);
        else
            snprintf(s, sizeof(s), "carrier %+.1f Hz (%.0f dBFS)   ADC clock %+.0f ppm vs ESP", off,
                     radio::carrierDb(), fadc > 0 ? (fadc / (ADC_FS / 1e6) - 1) * 1e6 : 0.0);
        text(F_SMALL, pop_x + 14, yv2 + CAL_IH + 20, s, C_DIM);
    }
    if (pop == P_TEST) drawSelfTest();
    if (pop == P_FPGA) drawFpgaUpdate();
    if (pop == P_FE) {
        static const char *cap[4] = {"HF", "VHF", "BANK", "ATT"};
        for (int r = 0; r < 4; r++) text(F_SMALL, pop_x + 14, FP_R0 + r * FE_ROW + 22, cap[r], C_DIM);
        // what the board took, in the title row: relay register (port 0, port 1), the attenuator, answers
        char s[48];
        frontend::State a = frontend::applied();
        int xs = pop_x + 150, y = pop_y + 27;
        if (frontend::present(0)) snprintf(s, sizeof(s), "0x20: %02X %02X", a.relays & 0xFF, a.relays >> 8);
        else snprintf(s, sizeof(s), "0x20: no answer");
        xs = text(F_SMALL, xs, y, s, frontend::present(0) ? C_TEXT : C_AMBER) + 20;
        if (frontend::present(1)) snprintf(s, sizeof(s), "0x21: att %u", a.att);
        else snprintf(s, sizeof(s), "0x21: no answer");
        text(F_SMALL, xs, y, s, frontend::present(1) ? C_TEXT : C_AMBER);
    }
    if (pop == P_FEF) {
        static const char *cap[4] = {"PLACE", "FROM", "TO", "SLOT"};
        for (int r = 0; r < 4; r++) text(F_SMALL, pop_x + 14, FP_R0 + r * FE_ROW + 22, cap[r], C_DIM);
        // the defaults next to the edges; an overlap with a lower place, which AUTO prefers
        frontend::Filter f = frontend::filter(fef_place), d = frontend::filterDefault(fef_place);
        const int xt = pop_x + 12 + SET_LABEL_W + 180 + 14;
        char s[48];
        snprintf(s, sizeof(s), "default %.3f", d.lo / 1e6);
        text(F_SMALL, xt, FP_R0 + FE_ROW + 22, s, C_DIM);
        snprintf(s, sizeof(s), "default %.3f", d.hi / 1e6);
        text(F_SMALL, xt, FP_R0 + 2 * FE_ROW + 22, s, C_DIM);
        if (fef_msg[0]) text(F_SMALL, xt, FP_R0 + 3 * FE_ROW + 22, fef_msg, C_AMBER);
        else if (f.fitted) {
            for (int k = 0; k < 8; k++) {
                frontend::Filter o = frontend::filter(k);
                if (k == fef_place || !o.fitted || o.lo >= f.hi || o.hi <= f.lo) continue;   // a shared edge is no overlap
                if (k < fef_place) snprintf(s, sizeof(s), "overlaps F%d: F%d wins", k + 1, k + 1);
                else snprintf(s, sizeof(s), "overlaps F%d: this wins", k + 1);
                text(F_SMALL, xt, FP_R0 + 3 * FE_ROW + 22, s, C_AMBER);
                break;
            }
        }
    }
    if (pop == P_WIFI && wifi_scanning) textIn(F_MED, pop_x, FP_R0 + 40, pop_w, 36, "looking for networks...", C_DIM);
    if (pop == P_TEXT) {
        int bx = pop_x + 12, by = pop_y + 24, bw = pop_w - 24;
        roundRect(bx, by, bw, 28, 0, C_WELL);
        const char *shown = tx_buf;
        while (*shown && textWidth(F_VAL, shown) > bw - 20) shown++;   // keep the tail visible
        int x1 = text(F_VAL, bx + 8, by + 21, shown, C_TEXT);
        fill(x1 + 2, by + 5, 2, 18, C_ACC);
    }
    if (pop == P_KEYPAD) {
        // entry, right-aligned in the title row, with a cursor
        int bx = pop_x + pop_w - 14;
        roundRect(pop_x + 120, pop_y + 6, pop_w - 130, 26, 0, C_WELL);
        if (kp_len) {
            int x1 = text(F_VAL, bx - 8, pop_y + 26, kp_buf, C_TEXT, RIGHT);
            (void)x1;
            fill(bx - 5, pop_y + 10, 2, 18, C_ACC);
        } else {
            text(F_SMALL, bx - 4, pop_y + 24, "type, then MHz or kHz", C_FAINT, RIGHT);
        }
    }
    if (pop == P_WF) {
        for (int i = 0; i < 2; i++) {
            int sx, sw, sy;
            wfSlider(i, sx, sw, sy);
            char s[16];
            float t;
            if (i == 0) { snprintf(s, sizeof(s), "%+d dB", wf_level); t = (float)(wf_level - WF_LVL_MIN) / (WF_LVL_MAX - WF_LVL_MIN); }
            else { snprintf(s, sizeof(s), "%d dB", wf_range); t = (float)(WF_RNG_MAX - wf_range) / (WF_RNG_MAX - WF_RNG_MIN); }
            text(F_SMALL, sx, sy - 16, i == 0 ? "LEVEL" : "CONTRAST", C_DIM);
            text(F_SMALL, sx + sw, sy - 16, s, C_TEXT, RIGHT);
            int kx = sx + (int)lroundf(t * sw);
            roundRect(sx, sy - 3, sw, 6, 3, C_ITEM);
            roundRect(sx, sy - 3, kx - sx + 3, 6, 3, C_ACC);
            roundRect(kx - 9, sy - 9, 18, 18, 9, C_TEXT);
        }
    }
    if (has_slider) {
        int v = sliderValue();
        char s[16];
        if (pop == P_VOL) sprintf(s, "%d", v);
        else if (pop == P_ATT) sprintf(s, "%s%.1f dB", frontend::autoGain() ? "A " : "", v * 0.5f);
        else sprintf(s, "%d dB", v);
        text(F_SMALL, sl_x, sl_y - 14, pop == P_VOL ? "LEVEL" : pop == P_ATT ? "ATTENUATION"
                                       : (radio::settings().agc == AGC_OFF ? "FIXED GAIN" : "MAX GAIN"),
             C_DIM);
        text(F_MED, sl_x + sl_w, sl_y - 13, s, C_TEXT, RIGHT);
        int kx = sl_x + (v - sl_min) * sl_w / (sl_max - sl_min);
        roundRect(sl_x, sl_y - 3, sl_w, 6, 3, C_ITEM);
        roundRect(sl_x, sl_y - 3, kx - sl_x + 3, 6, 3, C_ACC);
        roundRect(kx - 9, sl_y - 9, 18, 18, 9, C_TEXT);
    }
}

// ---------------- header ----------------
struct DigitBox { int16_t x0, x1; int8_t pow10; };
static DigitBox digits[8];
static int ndigits = 0;
static float meter_dbm = -130, meter_peak = -130;
static uint32_t meter_peak_ms = 0;

static float meterT(float dbm)
{
    // S0 (-127 dBm) .. S9 (-73) over 60 % of the bar, S9 .. S9+60 over the rest
    float t = dbm <= -73 ? (dbm + 127) / 54 * 0.6f : 0.6f + (dbm + 73) / 60 * 0.4f;
    return std::min(1.0f, std::max(0.0f, t));
}

static void pill(int x, int y, const char *s, uint16_t bg, uint16_t fg, int *x_after)
{
    int w = textWidth(F_SMALL, s) + 12;
    roundRect(x, y, w, 15, 7, bg);
    textIn(F_SMALL, x, y, w, 15, s, fg);
    if (x_after) *x_after = x + w + 5;
}

static void drawFrequency(uint32_t f)
{
    const int base = 42;
    // from 100 MHz: a third MHz digit, the 1 Hz digit dropped, so the width stays
    const bool vhf = f >= 100000000;
    int x = vhf ? 4 : 10;
    int adv_big = F_FREQ.glyph[strchr(F_FREQ.chars, '0') - F_FREQ.chars].adv;
    int adv_dot = F_FREQ.glyph[strchr(F_FREQ.chars, '.') - F_FREQ.chars].adv;
    int adv_small = F_FREQS.glyph[strchr(F_FREQS.chars, '0') - F_FREQS.chars].adv;
    uint32_t mhz = f / 1000000, khz = f / 1000 % 1000, hz = f % 1000;
    char d[2] = {0, 0};
    ndigits = 0;
    // MHz: two slots, leading slot blank (VHF: three)
    const int nm = vhf ? 3 : 2;
    for (int i = 0; i < nm; i++) {
        int p = nm - 1 - i, v = (p == 2 ? mhz / 100 : p == 1 ? mhz / 10 : mhz) % 10;
        if (p == 0 || v || vhf) {
            d[0] = '0' + v;
            text(F_FREQ, x, base, d, C_TEXT);
        }
        digits[ndigits++] = {(int16_t)x, (int16_t)(x + adv_big), (int8_t)(6 + p)};
        x += adv_big;
    }
    text(F_FREQ, x, base, ".", C_DIM);
    x += adv_dot;
    for (int i = 0; i < 3; i++) {
        d[0] = '0' + (i == 0 ? khz / 100 : (i == 1 ? khz / 10 % 10 : khz % 10));
        text(F_FREQ, x, base, d, C_TEXT);
        digits[ndigits++] = {(int16_t)x, (int16_t)(x + adv_big), (int8_t)(5 - i)};
        x += adv_big;
    }
    text(F_FREQ, x, base, ".", C_DIM);
    x += adv_dot;
    for (int i = 0; i < (vhf ? 2 : 3); i++) {
        d[0] = '0' + (i == 0 ? hz / 100 : (i == 1 ? hz / 10 % 10 : hz % 10));
        text(F_FREQS, x, base, d, C_FREQ2);
        digits[ndigits++] = {(int16_t)x, (int16_t)(x + adv_small), (int8_t)(2 - i)};
        x += adv_small;
    }
    // underline the digit the tuning step acts on
    int sp = (int)lroundf(log10f((float)STEPS[step_idx]));
    for (int i = 0; i < ndigits; i++)
        if (digits[i].pow10 == sp) {
            int w = digits[i].x1 - digits[i].x0;
            roundRect(digits[i].x0 + 2, base + 4, w - 4, 3, 1, C_ACC);
        }
}

// all: the whole header; otherwise only the S-meter region
static void drawHeader(bool all)
{
    RadioSettings st = radio::settings();
    clip(HDR_SPLIT, 0, LCD_W - HDR_SPLIT, HDR_H);
    vgradient(HDR_SPLIT, 0, LCD_W - HDR_SPLIT, HDR_H - 1, C_HDR_TOP, C_HDR_BOT);
    hline(HDR_SPLIT, HDR_H - 1, LCD_W - HDR_SPLIT, C_LINE);
    if (all) {
    clip(0, 0, HDR_SPLIT, HDR_H);
    vgradient(0, 0, HDR_SPLIT, HDR_H - 1, C_HDR_TOP, C_HDR_BOT);
    hline(0, HDR_H - 1, HDR_SPLIT, C_LINE);
    drawFrequency((uint32_t)st.freq);
    // settings icon: three bars
    for (int i = 0; i < 3; i++) roundRect(MENU_X, 19 + i * 7, 20, 3, 1, pop == P_SETUP ? C_ACC : C_DIM);
    // battery above it: fill = charge; amber < 20 %, red and blinking < 10 %; a bolt while charging
    if (battery::present()) {
        int pc = battery::percent();
        bool chg = battery::charging();
        uint16_t c = pc < 10 ? hex(0xFF4D4D) : pc < 20 ? C_AMBER : hex(0x2BD576);
        const int bx = MENU_X - 2, by = 4, bw = 21, bh = 10;
        roundRect(bx, by, bw, bh, 2, C_DIM);
        roundRect(bx + 1, by + 1, bw - 2, bh - 2, 1, C_HDR_TOP);
        fill(bx + bw, by + 3, 2, 4, C_DIM);   // the + terminal
        int fw = (bw - 4) * pc / 100;
        if (!(pc < 10 && !chg && (millis() / 500) & 1)) fill(bx + 2, by + 2, std::max(fw, 1), bh - 4, c);
        if (chg) {
            const int cx = bx + bw / 2;
            triangle(cx + 1, by - 1, cx - 4, by + 6, cx + 1, by + 5, C_TEXT);
            triangle(cx - 1, by + 4, cx + 4, by + 4, cx - 1, by + 11, C_TEXT);
        }
    }
    // under it: recording indicator, or a short message
    if (toast_ms && millis() - toast_ms > 2500) toast_ms = 0;
    if (toast_ms) {
        text(F_TINY, MENU_X + 10, 52, toast, toast_c, CENTER);
    } else if (rec::active()) {
        // blinking dot and the length of the recording
        rec::Status rs = rec::status();
        uint32_t ms = std::max(rs.audio_ms, rs.iq_ms);
        char t[12];
        if (ms >= 3600000) snprintf(t, sizeof(t), "%lu:%02lu", (unsigned long)(ms / 3600000), (unsigned long)(ms / 60000 % 60));
        else snprintf(t, sizeof(t), "%02lu:%02lu", (unsigned long)(ms / 60000), (unsigned long)(ms / 1000 % 60));
        uint16_t c = (millis() / 500) & 1 ? hex(0xFF4D4D) : hex(0x7A2A2A);
        roundRect(MENU_X - 6, 45, 7, 7, 3, c);
        text(F_TINY, MENU_X + 4, 52, t, rs.dropped || rs.error[0] ? C_AMBER : hex(0xFF8080));
    }
    }
    clip(HDR_SPLIT, 0, LCD_W - HDR_SPLIT, HDR_H);

    // ---- S-meter ----
    static const struct { float dbm; const char *s; } marks[] = {
        {-121, "1"}, {-109, "3"}, {-97, "5"}, {-85, "7"}, {-73, "9"}, {-53, "+20"}, {-33, "+40"}};
    for (auto &m : marks) {
        int x = METER_X + (int)(meterT(m.dbm) * METER_W);
        text(F_TINY, x, 12, m.s, m.dbm > -73 ? hex(0xE07A6A) : C_DIM, CENTER);
    }
    const int seg_w = 4, seg_gap = 2, nseg = (METER_W + seg_gap) / (seg_w + seg_gap);
    int lit = (int)lroundf(meterT(meter_dbm) * nseg);
    int peak = (int)lroundf(meterT(meter_peak) * nseg);
    for (int i = 0; i < nseg; i++) {
        float t = (i + 0.5f) / nseg;
        uint16_t on = t < 0.6f ? lerp(hex(0x2BD576), hex(0xB5E35A), t / 0.6f)
                               : lerp(hex(0xFFB547), hex(0xFF4D4D), (t - 0.6f) / 0.4f);
        uint16_t c = i < lit ? on : (i == peak - 1 ? blend(C_BAR_OFF, on, 170) : C_BAR_OFF);
        roundRect(METER_X + i * (seg_w + seg_gap), 17, seg_w, 11, 1, c);
    }
    char s[24];
    float dbm = meter_dbm;
    if (dbm < -73) sprintf(s, "S%d", (int)constrain(lroundf((dbm + 127) / 6), 0, 9));
    else sprintf(s, "S9+%d", (int)lroundf(dbm + 73));
    text(F_VAL, METER_X, 50, s, C_TEXT);
    sprintf(s, "%d dBm", (int)lroundf(dbm));
    text(F_SMALL, LCD_W - 8, 49, s, C_DIM, RIGHT);
    if (st.agc != AGC_OFF) {
        sprintf(s, "AGC %+d dB", (int)lroundf(radio::agcGainDb()));
        text(F_TINY, METER_X + 116, 48, s, C_FAINT, CENTER);
    }

    noClip();
}

// ---------------- spectrum, axis, waterfall ----------------
static void passband(const RadioSettings &st, float &lo, float &hi)
{
    // as Demod::designChannel draws it (CW: around the pitch, shown around the carrier)
    float bw = st.bw_hz;
    float edge = bw >= 2400 ? 200 : 300;
    switch (st.mode) {
    case MODE_USB: lo = edge; hi = edge + bw; break;
    case MODE_LSB: lo = -edge - bw; hi = -edge; break;
    default: lo = -bw / 2; hi = bw / 2; break;
    }
    lo += st.shift;
    hi += st.shift;
}

static void drawFt8();

// the waterfall ring into the frame buffer, with the passband and the tuned frequency line
static void composeWaterfall(int tuned_x, int band_x0, int band_x1)
{
    noClip();
    int first = WF_H - wf_top;   // rows from wf_top to the end of the ring
    memcpy(row(WF_Y), &wf_px[wf_top * LCD_W], first * LCD_W * 2);
    if (wf_top) memcpy(row(WF_Y + first), wf_px, wf_top * LCD_W * 2);
    clip(0, WF_Y, LCD_W, WF_H);
    fillBlend(band_x0, WF_Y, band_x1 - band_x0 + 1, WF_H, C_AMBER, WF_BAND_A);
    vlineBlend(tuned_x, WF_Y, WF_H, C_RED, 110);
    noClip();
}

static void drawArea()
{
    area_out.direct = false;   // the whole area from the frame buffer unless found otherwise
    area_out.axis_new = true;
    if (ft8_view) {
        axis_fb[fb_cur] = AXIS_NONE;
        wf_direct_fb[fb_cur] = false;
        drawFt8();
        if (pop != P_NONE) drawPopup();
        return;
    }
    RadioSettings st = radio::settings();
    double c = shown_center >= 0 ? shown_center : st.center;
    const float top_db = floor_db + 62, range = 82;
    const float hpp = hzPerPx();
    const int tuned_x = LCD_W / 2 + (int)lround((st.freq - c) / hpp);
    // axis labels every 40 kHz at 240 kHz (80 at 480, 5 at 30), grid lines at half that, ticks at a quarter
    const double lab_step = 80000.0 / view_zoom, grid_step = lab_step / 2, tick_step = lab_step / 4;

    // ---- spectrum ----
    clip(0, SPEC_Y, LCD_W, SPEC_H);
    int ys[LCD_W];
    for (int x = 0; x < LCD_W; x++) {
        int y = (int)((top_db - line_db[x]) / range * SPEC_H);
        ys[x] = constrain(y, 0, SPEC_H - 1);
    }
    for (int y = 0; y < SPEC_H; y++) {
        uint16_t *r = row(SPEC_Y + y);
        uint16_t bg = spec_bg[y], fl = spec_fill[y];
        for (int x = 0; x < LCD_W; x++) r[x] = y > ys[x] ? fl : bg;
    }
    // grid: dB lines every 20 dB, frequency lines every 20 kHz at x1 (absolute)
    for (int g = (int)ceilf((top_db - range) / 20) * 20; g <= top_db; g += 20) {
        int y = SPEC_Y + (int)((top_db - g) / range * SPEC_H);
        for (int x = 0; x < LCD_W; x += 3) pixelBlend(x, y, C_GRID, 110);
        char s[8];
        sprintf(s, "%d", g);
        // labels every 20 dB, every 40 dB in a short spectrum
        if (y > SPEC_Y + 9 && (SPEC_H >= 60 || g % 40 == 0)) text(F_TINY, 3, y - 2, s, C_FAINT);
    }
    double f_left = c - LCD_W / 2 * hpp;
    for (double f = ceil(f_left / grid_step) * grid_step; f < f_left + LCD_W * hpp; f += grid_step) {
        int x = (int)lround((f - f_left) / hpp);
        for (int y = SPEC_Y; y < SPEC_Y + SPEC_H; y += 3) pixelBlend(x, y, C_GRID, 80);
    }
    // passband
    float lo, hi;
    passband(st, lo, hi);
    int px_lo = tuned_x + (int)floorf(lo / hpp), px_hi = tuned_x + (int)ceilf(hi / hpp);
    fillBlend(px_lo, SPEC_Y, px_hi - px_lo + 1, SPEC_H, C_AMBER, 46);
    // trace with a soft glow
    for (int x = 0; x < LCD_W; x++) {
        int y0 = ys[x], y1 = x ? ys[x - 1] : ys[x];
        int a = std::min(y0, y1), b = std::max(y0, y1);
        if (b > a) b--;   // connect to the neighbour, don't overlap it
        for (int y = a; y <= b; y++) row(SPEC_Y + y)[x] = C_TRACE;
        pixelBlend(x, SPEC_Y + a - 1, C_TRACE, 70);
    }
    // tuned frequency marker
    vlineBlend(tuned_x, SPEC_Y, SPEC_H, C_RED, 220);
    triangle(tuned_x - 5, SPEC_Y, tuned_x + 6, SPEC_Y, tuned_x, SPEC_Y + 6, C_RED);

    // status pills, top left
    {
        FpgaStatus fs = radio::status();
        int x = 30;
        if (!radio::linkOk())      pill(x, SPEC_Y + 4, "NO FPGA", C_RED, C_BG, &x);
        else if (fs.overrange)     pill(x, SPEC_Y + 4, "ADC OVL", C_RED, C_BG, &x);
        else if (fs.overflow)      pill(x, SPEC_Y + 4, "OVF", C_AMBER, C_BG, &x);
        if (st.test_tone)          pill(x, SPEC_Y + 4, "TEST", C_ACC, C_BG, &x);
        if (frontend::manual())    pill(x, SPEC_Y + 4, "FE MAN", C_AMBER, C_BG, &x);
        else if (frontend::present(0) || frontend::present(1)) {
            // AUTO off its defaults, on the board that is there
            char a[12];
            bool ag = frontend::autoGain();
            snprintf(a, sizeof(a), ag ? "ATT A %g" : "ATT %g", feAtt() * 0.5);
            if (feAtt() && frontend::present(1)) pill(x, SPEC_Y + 4, a, C_AMBER, C_BG, &x);
            if (frontend::present(0)) {
                bool hf = st.freq < ADC_FS / 2;
                if (hf && feHfa())  pill(x, SPEC_Y + 4, "HF AMP", C_ACC, C_BG, &x);
                if (!hf && !feLna())  pill(x, SPEC_Y + 4, "LNA OFF", C_AMBER, C_BG, &x);
            }
        }
        // the FT8 decoder runs in the background without UTC: it is still finding the slot timing
        if (ft8::active() && !ft8_view && !ft8::stats().phase_ok) pill(x, SPEC_Y + 4, "FT8 SYNC", C_AMBER, C_BG, &x);
        if (tune_lock) pill(x, SPEC_Y + 4, "LOCK", C_AMBER, C_BG, &x);
        if (scan_kind != SCAN_OFF)
            pill(x, SPEC_Y + 4, scan_hold ? (scan_kind == SCAN_MEM ? "SCAN MEM: HOLD" : "SCAN: HOLD")
                                          : (scan_kind == SCAN_MEM ? "SCAN MEM" : "SCAN"),
                 scan_hold ? C_GREEN : C_ACC, C_BG, &x);
        if (st.sql && !radio::squelchOpen()) pill(x, SPEC_Y + 4, "SQL", C_ITEM, C_DIM, &x);
        if (st.notch && radio::notches()) {
            char s[12];
            snprintf(s, sizeof(s), "NOTCH %d", radio::notches());
            pill(x, SPEC_Y + 4, s, C_ACC_DK, C_TEXT, &x);
        }
        if (st.mode == MODE_SAM && !ft8_view) {
            char s[20];
            if (radio::samLocked()) snprintf(s, sizeof(s), "LOCK %+d Hz", (int)lroundf(radio::samOffsetHz()));
            else strcpy(s, "NO LOCK");
            pill(x, SPEC_Y + 4, s, radio::samLocked() ? C_ACC_DK : C_ITEM, radio::samLocked() ? C_TEXT : C_DIM, &x);
        }
        if (st.mode == MODE_WFM && !ft8_view) {
            // RDS: station name and programme type as pills, the radiotext below them
            // (scrolls when it does not fit)
            rds::Info ri = rds::info();
            if (ri.ps[0]) {
                pill(x, SPEC_Y + 4, ri.ps, C_ACC_DK, C_TEXT, &x);
                if (ri.pty) pill(x, SPEC_Y + 4, rds::ptyName(ri.pty), C_ITEM, C_DIM, &x);
            } else if (ri.synced) {
                pill(x, SPEC_Y + 4, "RDS", C_ITEM, C_DIM, &x);
            }
            if (ri.rt[0]) {
                const int x0 = 30, w = LCD_W - 60, base = SPEC_Y + 34;
                if (textWidth(F_SMALL, ri.rt) <= w) {
                    text(F_SMALL, x0, base, ri.rt, C_TEXT);
                } else {
                    static char loop[2 * sizeof(ri.rt) + 8];
                    snprintf(loop, sizeof(loop), "%s    %s", ri.rt, ri.rt);
                    int len = strlen(ri.rt) + 4;
                    int start = (int)(millis() / 300 % len);
                    clip(x0, SPEC_Y + 20, w, 18);
                    text(F_SMALL, x0, base, loop + start, C_TEXT);
                    noClip();
                }
            }
        }
        if (view_zoom != 2 && !st.test_tone) {
            char s[16];
            sprintf(s, "%g kHz", PAN_FS / 1000 / view_zoom);
            pill(LCD_W - textWidth(F_SMALL, s) - 18, SPEC_Y + 4, s, C_ACC_DK, C_TEXT, nullptr);
        }
    }

    // load line (SCREEN -> INFO), bottom right of the spectrum
    if (show_info) {
        char s[96];
        float l0 = cpuload::load(0), l1 = cpuload::load(1);
        int k = snprintf(s, sizeof(s), "core0 %d%%  DSP %d%%  core1 %d%%  audio under %lu", (int)lroundf(l0 * 100),
                         (int)lroundf(radio::dspLoad() * 100), (int)lroundf(l1 * 100),
                         (unsigned long)radio::audioUnderruns());
        if (st.nb) {
            uint32_t imp, smp, ar;
            radio::blankerStats(imp, smp, ar);
            k += snprintf(s + k, sizeof(s) - k, "  NB %lu/s", (unsigned long)imp);
        }
        if (battery::present())
            snprintf(s + k, sizeof(s) - k, "  bat %.2f V %d%%%s", battery::volts(), battery::percent(),
                     battery::charging() ? " chg" : "");
        int tw = textWidth(F_TINY, s);
        fillBlend(LCD_W - tw - 12, SPEC_Y + SPEC_H - 13, tw + 12, 13, C_BG, 200);
        text(F_TINY, LCD_W - 6, SPEC_Y + SPEC_H - 4, s, l0 > 0.85f || l1 > 0.97f ? C_AMBER : C_TEXT, RIGHT);
    }

    // link diagnostics while the internal test tone is on
    if (st.test_tone) {
        radio::LinkDiag d = radio::linkDiag();
        char s[96];
        snprintf(s, sizeof(s), "ST %02X %02X %02X %02X %02X %02X  err %lu/%lu  IQ bad %.1f%%  |z| %.3f",
                 d.raw[0], d.raw[1], d.raw[2], d.raw[3], d.raw[4], d.raw[5], (unsigned long)d.st_errors,
                 (unsigned long)d.st_reads, d.iq_bad * 100, d.iq_mag);
        text(F_TINY, LCD_W - 6, SPEC_Y + 11, s, C_DIM, RIGHT);
    }

    // ---- frequency axis: only when it changed (or this buffer has something else there) ----
    const AxisKey ak = {c, (int16_t)view_zoom, (int16_t)px_lo, (int16_t)px_hi, (int16_t)AXIS_Y};
    if (!(axis_fb[fb_cur] == ak)) {
    clip(0, AXIS_Y, LCD_W, AXIS_H);
    fill(0, AXIS_Y, LCD_W, AXIS_H, C_WELL);
    for (double f = ceil(f_left / tick_step) * tick_step; f < f_left + LCD_W * hpp + lab_step; f += tick_step) {
        int x = (int)lround((f - f_left) / hpp);
        long k = lround(f / tick_step);
        if (k % 4 == 0) {
            char s[12];
            sprintf(s, lab_step < 10000 ? "%.3f" : "%.2f", f / 1e6);
            text(F_TINY, x, AXIS_Y + 11, s, C_DIM, CENTER);
        } else {
            vline(x, AXIS_Y, 3, C_FAINT);
        }
    }
    fillBlend(px_lo, AXIS_Y, px_hi - px_lo + 1, 2, C_AMBER, 200);
    }
    axis_fb[fb_cur] = pop == P_NONE ? ak : AXIS_NONE;   // a popup may cover it
    area_out.axis_new = !(axis_scr == ak);

    // ---- waterfall ----
    noClip();
    area_out.mark_x = tuned_x;
    area_out.band_x0 = px_lo;
    area_out.band_x1 = px_hi;
    area_out.direct = pop == P_NONE;
    wf_direct_fb[fb_cur] = area_out.direct;
    if (!area_out.direct) composeWaterfall(tuned_x, px_lo, px_hi);

    if (pop != P_NONE) drawPopup();
}

// Slide the spectrum history and the waterfall so that they stay aligned with
// frequency when the span centre moves (content at f is drawn at x = W/2 + (f-c)/Hz_per_px).
static void scrollToCenter(double center)
{
    if (shown_center < 0) { shown_center = center; return; }
    long k = lround((center - shown_center) / hzPerPx());   // content moves left by k px
    shown_center = center;
    if (k == 0) return;
    if (labs(k) >= LCD_W) {
        for (int x = 0; x < LCD_W; x++) line_db[x] = floor_db;
        for (int i = 0; i < LCD_W * WF_H; i++) wf_px[i] = palette[0];
        return;
    }
    int n = LCD_W - labs(k);
    if (k > 0) {
        memmove(line_db, line_db + k, n * sizeof(float));
        for (int x = n; x < LCD_W; x++) line_db[x] = floor_db;
        for (int r = 0; r < WF_H; r++) {
            uint16_t *rw = &wf_px[r * LCD_W];
            memmove(rw, rw + k, n * 2);
            for (int x = n; x < LCD_W; x++) rw[x] = palette[0];
        }
    } else {
        k = -k;
        memmove(line_db + k, line_db, n * sizeof(float));
        for (int x = 0; x < k; x++) line_db[x] = floor_db;
        for (int r = 0; r < WF_H; r++) {
            uint16_t *rw = &wf_px[r * LCD_W];
            memmove(rw + k, rw, n * 2);
            for (int x = 0; x < k; x++) rw[x] = palette[0];
        }
    }
}

static uint32_t spec_us = 0;   // last FFT + bin mapping time (log)
static bool processSpectrum()
{
    double cap_center;
    int cap_zoom;
    if (!radio::takeSpectrum(fft_buf, &cap_zoom, &cap_center)) return false;
    if (cap_zoom != view_zoom) return false;   // captured before a zoom change
    ringWritable();
    scrollToCenter(cap_center);
    uint32_t t0 = micros();
    const int n = SPEC_N;
    for (int i = 0; i < n; i++) {
        fft_buf[2 * i] *= window[i];
        fft_buf[2 * i + 1] *= window[i];
    }
#ifdef ESP_PLATFORM
    dsps_fft2r_fc32(fft_buf, n);   // esp-dsp (SIMD), ~5x faster than fft_complex
    dsps_bit_rev_fc32(fft_buf, n);
#else
    fft_complex(fft_buf, n);
#endif

    // middle SPEC_N bins (fftshift) -> pixels (max hold within a pixel) + smoothing
    float tmp[LCD_W];
    for (int x = 0; x < LCD_W; x++) {
        int b0 = x * SPEC_N / LCD_W, b1 = (x + 1) * SPEC_N / LCD_W;
        // bin_comp is the same for every bin: the strongest bin in power, one log per pixel
        float pmax = 0;
        for (int b = b0; b < b1; b++) {
            int k = (b - SPEC_N / 2) & (n - 1);
            float p = fft_buf[2 * k] * fft_buf[2 * k] + fft_buf[2 * k + 1] * fft_buf[2 * k + 1];
            pmax = std::max(pmax, p);
        }
        float best = b1 > b0 ? 10 * log10f(pmax + 1e-30f) + bin_comp[b0] : -200;
        line_db[x] += (best - line_db[x]) * 0.5f;
        tmp[x] = line_db[x];
    }
    spec_us = micros() - t0;
    // noise floor estimate: 20th percentile, slow tracking
    std::nth_element(tmp, tmp + LCD_W / 5, tmp + LCD_W);
    floor_db += (tmp[LCD_W / 5] - floor_db) * 0.05f;

    // spectra per second, for the history length shown on the PANORAMA page
    static uint32_t rate_t0 = 0, rate_n = 0;
    rate_n++;
    if (millis() - rate_t0 >= 2000) {
        if (rate_t0) spec_rate = rate_n * 1000.0f / (millis() - rate_t0);
        rate_t0 = millis();
        rate_n = 0;
    }

    // new waterfall line on top, the average of WF_AVG spectra
    for (int x = 0; x < LCD_W; x++) wf_acc[x] = wf_nacc ? wf_acc[x] + line_db[x] : line_db[x];
    if (++wf_nacc < WF_AVG[wf_speed]) return true;
    float k = 1.0f / wf_nacc;
    wf_nacc = 0;
    wf_top = (wf_top + WF_H - 1) % WF_H;
    uint16_t *rw = &wf_px[wf_top * LCD_W];
    const float lo = floor_db + wf_level, sc = 255.0f / wf_range;
    for (int x = 0; x < LCD_W; x++) {
        int cidx = (int)((wf_acc[x] * k - lo) * sc);
        rw[x] = palette[constrain(cidx, 0, 255)];
    }
    return true;
}

// ---------------- FT8 view ----------------
static void setFt8View(bool on)
{
    ft8_view = on;
    ft8::setActive(on);
    if (on) {
        radio::setMode(MODE_USB);
        const uint32_t *b = bandwidthPresets(MODE_USB);
        int wi = 0;
        for (int i = 0; b[i]; i++) if (b[i] > b[wi]) wi = i;
        radio::setBandwidthIndex(wi);   // widest, to hear the whole FT8 segment
        if (ft8BandIdx() < 0) {
            double f = radio::settings().freq;
            int best = 0;
            for (int i = 1; i < NFT8; i++)
                if (fabs(FT8_BANDS[i].freq - f) < fabs(FT8_BANDS[best].freq - f)) best = i;
            tuneTo(FT8_BANDS[best].freq);
        }
    }
    ft8_scroll = 0;
    markDirty();
    dirty |= D_ALL;
}

// new waterfall rows / decodes from the FT8 task
static bool pollFt8()
{
    bool changed = false;
    static uint8_t rows[8 * ft8::WF_W];
    int n;
    while ((n = ft8::wfRows(rows, 8, ft8_wf_seq)) > 0) {
        for (int r = 0; r < n; r++) {
            ft8_wf_top = (ft8_wf_top + F8_WF_H - 1) % F8_WF_H;
            uint16_t *dst = &ft8_wf[ft8_wf_top * LCD_W];
            const uint8_t *src = rows + r * ft8::WF_W;
            // 0.5 dB per step, noise floor at 50: show 2..34 dB above it
            for (int x = 0; x < LCD_W; x++) dst[x] = palette[constrain((src[x] - 54) * 4, 0, 255)];
        }
        changed = true;
    }
    uint32_t ser;
    ft8::messages(nullptr, 0, &ser);
    if (ser != ft8_msg_serial) {
        ft8_msg_serial = ser;
        ft8_scroll = 0;
        changed = true;
    }
    return changed;
}

static int ft8X(float f) { return (int)lroundf((f - ft8::WF_F0) * LCD_W / (ft8::WF_F1 - ft8::WF_F0)); }

static void drawFt8()
{
    static ft8::Msg msgs[64];
    int n = ft8::messages(msgs, 64, nullptr);
    bool tok = net::timeOk();

    // ---- waterfall ----
    int first = F8_WF_H - ft8_wf_top;
    memcpy(row(F8_WF_Y), &ft8_wf[ft8_wf_top * LCD_W], first * LCD_W * 2);
    if (ft8_wf_top) memcpy(row(F8_WF_Y + first), ft8_wf, ft8_wf_top * LCD_W * 2);

    // ---- axis strip: audio frequency, stations of the last slot, slot progress, UTC ----
    clip(0, F8_AX_Y, LCD_W, F8_AX_H);
    fill(0, F8_AX_Y, LCD_W, F8_AX_H, C_WELL);
    for (int f = 500; f <= 2500; f += 500) {
        char s[8];
        sprintf(s, "%d", f);
        text(F_TINY, ft8X(f), F8_AX_Y + 9, s, C_DIM, CENTER);
        vline(ft8X(f - 250), F8_AX_Y, 3, C_FAINT);
    }
    uint32_t last_slot = n ? msgs[n - 1].slot : 0;
    for (int i = 0; i < n; i++)
        if (msgs[i].slot == last_slot) {
            int x = ft8X(msgs[i].freq + 25);   // middle of the 50 Hz wide signal
            triangle(x - 3, F8_AX_Y, x + 4, F8_AX_Y, x, F8_AX_Y + 4, C_AMBER);
        }
    ft8::Stats fst = ft8::stats();
    if (fst.phase_ok) fill(0, F8_AX_Y + F8_AX_H - 2, fst.slot_pos_ms * LCD_W / 15000, 2, C_ACC);
    if (tok) {
        time_t t = time(nullptr);
        struct tm tmv;
        gmtime_r(&t, &tmv);
        char s[16];
        sprintf(s, "%02d:%02d:%02dZ", tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
        fill(LCD_W - 50, F8_AX_Y, 50, F8_AX_H - 2, C_WELL);
        text(F_TINY, LCD_W - 4, F8_AX_Y + 9, s, C_TEXT, RIGHT);
    }

    // ---- decode list, newest at the bottom ----
    clip(0, F8_LIST_Y, LCD_W, F8_LIST_H);
    fill(0, F8_LIST_Y, LCD_W, F8_LIST_H, C_BG);
    const int lines = F8_LIST_H / F8_LINE;
    ft8_scroll = std::min(ft8_scroll, std::max(0, n - lines));
    for (int l = lines - 1, i = n - 1 - ft8_scroll; l >= 0 && i >= 0; l--, i--) {
        const ft8::Msg &m = msgs[i];
        int y = F8_LIST_Y + l * F8_LINE;
        bool slot_start = i == 0 || msgs[i - 1].slot != m.slot;
        if (slot_start && l > 0) hline(0, y, LCD_W, C_LINE);
        char s[16];
        if ((slot_start || l == 0) && tok) {   // without UTC the slot clock is our own: no time shown
            time_t ts = m.slot;
            struct tm tmv;
            gmtime_r(&ts, &tmv);
            sprintf(s, "%02d%02d%02d", tmv.tm_hour, tmv.tm_min, tmv.tm_sec);
            text(F_TINY, 6, y + 12, s, C_FAINT);
        }
        sprintf(s, "%+d", m.snr);
        uint16_t sc = m.snr >= 0 ? C_GREEN : m.snr >= -12 ? C_TEXT : C_DIM;
        text(F_SMALL, 74, y + 12, s, sc, RIGHT);
        sprintf(s, "%u", m.freq);
        text(F_SMALL, 112, y + 12, s, C_DIM, RIGHT);
        bool cq = !strncmp(m.text, "CQ ", 3);
        text(F_MED, 124, y + 13, m.text, cq ? C_GREEN : C_TEXT);
    }
    if (!n) {
        const char *msg = fst.phase_ok ? "listening - decodes appear at the end of each 15 s slot"
                                       : "no UTC: finding the slot timing from the stations (up to 1 min)";
        textIn(F_MED, 0, F8_LIST_Y, LCD_W, F8_LIST_H, msg, fst.phase_ok ? C_DIM : C_AMBER);
    }
    if (ft8_scroll > 0) {
        char s[20];
        sprintf(s, "%d newer", ft8_scroll);
        pill(LCD_W - textWidth(F_SMALL, s) - 18, BTN_Y - 18, s, C_ACC_DK, C_TEXT, nullptr);
    }
    noClip();
}

// ---------------- buttons ----------------
static int pressed_btn = -1;

static void drawButtons()
{
    clip(0, BTN_Y, LCD_W, BTN_H);
    vgradient(0, BTN_Y, LCD_W, BTN_H, C_HDR_BOT, C_BG);
    hline(0, BTN_Y, LCD_W, C_LINE);
    RadioSettings st = radio::settings();
    char stp[8], val[16];
    fmtStep(stp, STEPS[step_idx]);
    const int sw = barSlotW();
    if (carousel) clip(CAR_AW, BTN_Y, LCD_W - 2 * CAR_AW, BTN_H);
    for (int i = 0; i < nbar; i++) {
        int x = barSlotX(i) + 3, y = BTN_Y + 4, w = sw - 6, h = BTN_H - 8;
        if (x + w < 0 || x >= LCD_W) continue;
        bool on = i == pressed_btn || i == pop_btn;
        panel(x, y, w, h, 0, on ? C_ACC_DK : C_BTN, on ? C_ACC : C_BTN_BD);
        const char *cap = KIND_NAME[bar[i]];
        uint16_t cc = C_DIM, vc = C_TEXT;
        val[0] = 0;
        auto lvl = [&](int v) { if (v) { sprintf(val, "%d", v); vc = C_ACC; } else strcpy(val, "OFF"); };
        switch (bar[i]) {
        case K_BAND:
            if (!ft8_view) strcpy(val, bandAt(st.freq) >= 0 ? BANDS[bandAt(st.freq)].name : "--");
            else strcpy(val, ft8BandIdx() >= 0 ? FT8_BANDS[ft8BandIdx()].name : "--");
            break;
        case K_MODE: strcpy(val, ft8_view ? "FT8" : modeName(st.mode)); break;
        case K_FILTER:
            fmtBw(val, st.bw_hz);
            if (st.nr || st.nb || st.ar || st.notch || st.sql) {
                // what is on, as fits the caption: "NR2 NB1 N SQ"
                static char nrnb[24];
                nrnb[0] = 0;
                auto add = [&](const char *p) {
                    char t[24];
                    snprintf(t, sizeof(t), "%s%s%s", nrnb, nrnb[0] ? " " : "", p);
                    if (textWidth(F_TINY, t) <= w - 6) strcpy(nrnb, t);
                };
                char p[8];
                if (st.nr) { snprintf(p, sizeof(p), "NR%d", st.nr); add(p); }
                if (st.nb) { snprintf(p, sizeof(p), "NB%d", st.nb); add(p); }
                if (st.ar) add("AR");
                if (st.notch) add("N");
                if (st.sql) add("SQ");
                cap = nrnb;
                cc = C_ACC;
            }
            break;
        case K_AGC: strcpy(val, agcName(st.agc)); break;
        case K_STEP: strcpy(val, stp); break;
        case K_VOL:
            if (radio::muted()) { strcpy(val, "MUTE"); vc = C_RED; }
            else sprintf(val, "%d", st.volume);
            break;
        case K_DOWN: case K_UP: {
            int cx = x + w / 2, cy = y + 24;
            if (bar[i] == K_DOWN) triangle(cx + 6, cy - 8, cx + 6, cy + 8, cx - 7, cy, C_TEXT);
            else                  triangle(cx - 6, cy - 8, cx - 6, cy + 8, cx + 7, cy, C_TEXT);
            char s[10];
            sprintf(s, "%c%s", bar[i] == K_DOWN ? '-' : '+', stp);
            text(F_TINY, cx, y + 11, s, tune_lock ? C_FAINT : C_DIM, CENTER);
            continue;
        }
        case K_REC: {
            rec::Status rs = rec::status();
            if (rs.audio) { unsigned t = rs.audio_ms / 1000; sprintf(val, "%u:%02u", t / 60, t % 60); vc = C_RED; }
            else strcpy(val, "OFF");
            break;
        }
        case K_SQL: lvl(st.sql); break;
        case K_MEM: {
            strcpy(val, "--");
            for (int k = 0; k < NMEM; k++)
                if (mem_ch[k].valid && fabs(mem_ch[k].freq - st.freq) < 1 && mem_ch[k].mode == st.mode) { sprintf(val, "%d", k + 1); vc = C_ACC; break; }
            break;
        }
        case K_SCAN:
            if (scan_kind != SCAN_OFF) { strcpy(val, "STOP"); vc = C_GREEN; }
            else strcpy(val, scan_last == SCAN_MEM ? "MEM" : "BAND");
            break;
        case K_NR: lvl(st.nr); break;
        case K_NB: lvl(st.nb); break;
        case K_NOTCH: if (st.notch) { strcpy(val, "ON"); vc = C_ACC; } else strcpy(val, "OFF"); break;
        case K_MUTE: if (radio::muted()) { strcpy(val, "ON"); vc = C_RED; } else strcpy(val, "OFF"); break;
        case K_SPAN: snprintf(val, sizeof(val), "%gk", PAN_FS / 1000 / view_zoom); break;
        case K_LEVELS: snprintf(val, sizeof(val), "%+d", wf_level); cap = "WF LEVEL"; break;
        case K_SHOT: strcpy(val, "SHOT"); cap = "SCREEN"; break;
        case K_LOCK: if (tune_lock) { strcpy(val, "ON"); vc = C_AMBER; } else strcpy(val, "OFF"); break;
        case K_ATT: {
            int a = feAtt();
            if (a) { snprintf(val, sizeof(val), "%g", a * 0.5); vc = C_ACC; } else strcpy(val, "0");
            if (frontend::autoGain()) cap = "ATT A";
            break;
        }
        case K_HFAMP: case K_LNA: {
            // the amplifier of the other path: faint, still switches
            bool on = bar[i] == K_HFAMP ? feHfa() : feLna();
            if (frontend::autoGain()) cap = bar[i] == K_HFAMP ? "HF AMP A" : "LNA A";
            bool here = (st.freq < ADC_FS / 2) == (bar[i] == K_HFAMP);
            strcpy(val, on ? "ON" : "OFF");
            vc = !here ? C_FAINT : on ? C_ACC : C_TEXT;
            if (!here) cc = C_FAINT;
            break;
        }
        }
        text(F_TINY, x + w / 2, y + 11, cap, cc, CENTER);
        const Font &vf = textWidth(F_VAL, val) <= w - 6 ? F_VAL : F_MED;
        text(vf, x + w / 2, y + 32, val, vc, CENTER);
        if (bar[i] == K_AGC && st.agc != AGC_OFF) {
            // how much of the available gain the AGC uses
            float g = constrain(radio::agcGainDb() / std::max(1, (int)st.agc_gain), 0.0f, 1.0f);
            fill(x + 8, y + h - 5, w - 16, 2, C_UNDER);
            fill(x + 8, y + h - 5, (int)((w - 16) * g), 2, C_GREEN);
        }
        if (bar[i] == K_VOL) {
            fill(x + 8, y + h - 5, w - 16, 2, C_UNDER);
            fill(x + 8, y + h - 5, (w - 16) * st.volume / 30, 2, C_ACC);
        }
    }
    if (carousel) {
        // borderless arrows: the bar scrolls; bright on the side with more buttons
        clip(0, BTN_Y, LCD_W, BTN_H);
        const int cy = BTN_Y + BTN_H / 2;
        triangle(CAR_AW - 3, cy - 8, CAR_AW - 3, cy + 8, 2, cy, car_off > 0 ? C_TEXT : C_FAINT);
        triangle(LCD_W - CAR_AW + 2, cy - 8, LCD_W - CAR_AW + 2, cy + 8, LCD_W - 3, cy, car_off < barMaxOff() ? C_TEXT : C_FAINT);
    }
    noClip();
}

// ---------------- input ----------------
static void takeScreenshot();

static void doButton(int i)
{
    if (i < 0 || i >= nbar) return;
    RadioSettings st = radio::settings();
    const int k = bar[i];
    Popup p = k == K_BAND || k == K_MEM ? P_BAND : k == K_MODE ? P_MODE : k == K_FILTER ? P_BW : k == K_AGC ? P_AGC
            : k == K_STEP ? P_STEP : k == K_VOL ? P_VOL : k == K_LEVELS ? P_WF : k == K_ATT ? P_ATT : P_NONE;
    if (p != P_NONE) {
        if (pop_btn == i) { closePopup(); return; }
        if (k == K_MEM) { band_tab = 1; mem_arm = 0; }
        if (k == K_LEVELS) wf_from_page = false;
        openPopup(p, i);
        return;
    }
    switch (k) {
    case K_DOWN: case K_UP:
        if (tune_lock) { showToast("LOCKED", C_AMBER); return; }
        tuneTo(snap(st.freq, STEPS[step_idx]) + (k == K_UP ? 1.0 : -1.0) * STEPS[step_idx]);
        break;
    case K_REC: rec::setAudio(!rec::status().audio); break;
    case K_SQL: if (st.sql) { sql_last = st.sql; radio::setSquelch(0); } else radio::setSquelch(sql_last); break;
    case K_SCAN: if (scan_kind != SCAN_OFF) scanStop(); else scanStart(scan_last); break;
    case K_NR: if (st.nr) { nr_last = st.nr; radio::setNr(0); } else radio::setNr(nr_last); break;
    case K_NB: if (st.nb) { nb_last = st.nb; radio::setNb(0); } else radio::setNb(nb_last); break;
    case K_NOTCH: radio::setNotch(!st.notch); break;
    case K_MUTE: radio::setMute(!radio::muted()); break;
    case K_SPAN: applyZoom(view_zoom >= 16 ? 1 : view_zoom * 2); break;   // 480 -> 240 -> ... -> 30 -> 480 kHz
    case K_SHOT: takeScreenshot(); break;
    case K_LOCK: tune_lock = !tune_lock; break;
    case K_HFAMP: feHand(); frontend::setHfAmp(!frontend::hfAmp()); break;
    case K_LNA: feHand(); frontend::setLna(!frontend::lna()); break;
    }
    markDirty();
    dirty |= D_BTN | D_AREA;
}

static int digitAt(int x)
{
    for (int i = 0; i < ndigits; i++)
        if (x >= digits[i].x0 && x < digits[i].x1) return i;
    return -1;
}

static void tapHeader(int x, int y)
{
    // a tap on a frequency digit makes it the tuning step (encoder, < > buttons; holding
    // the frequency opens the keypad); the menu icon and the S-meter open the settings
    if (x < MENU_X - 6) {
        int d = digitAt(x);
        if (d < 0) return;
        uint32_t want = 1;
        for (int k = 0; k < digits[d].pow10; k++) want *= 10;
        for (int i = 0; i < NSTEPS; i++)
            if (STEPS[i] == want) { step_idx = i; markDirty(); dirty |= D_HDR | D_BTN; }
    }
    else if (rec::active() && y > 40 && x < MENU_X + 30) { rec_from_hdr = true; openPopup(P_REC, -1); }   // the REC mark
    else openPopup(P_SETUP, -1);
}

enum Region { R_NONE, R_HEADER, R_AREA, R_BUTTONS, R_POPUP };
static Region t_region = R_NONE;
static bool t_down = false, t_drag = false, t_long = false;
static int t_digit = -1, t_steps = 0;   // header: digit being swiped, steps applied
static int t_x0, t_y0, t_btn = -1, t_scroll0 = 0, t_car0 = 0;
static bool t_acted = false;   // the pressed bar button has already acted (press, repeat or hold)
static double t_f0;
static uint32_t t_ms0, t_repeat;
static int inj_x, inj_y, inj_frames = 0;   // simulated tap from the serial console

static void pressButton(int b)
{
    t_region = R_BUTTONS;
    t_btn = b;
    t_car0 = car_off;
    t_acted = false;
    pressed_btn = b >= 0 ? b : -1;
    // without the carousel a button acts on press (VOL on release: holding it mutes);
    // with it on release, so that a swipe scrolls instead
    if (b >= 0 && !carousel && bar[b] != K_VOL) { doButton(b); t_acted = true; }
    t_repeat = millis() + 400;
    dirty |= D_BTN;
}

static void pollTouch()
{
    int x, y;
    bool down;
    if (inj_frames > 0) {
        down = --inj_frames > 0;
        x = inj_x;
        y = inj_y;
    } else {
        down = touch::read(x, y);
    }
    uint32_t now = millis();

    if (down && !t_down) {          // press
        t_down = true;
        t_drag = false;
        t_long = false;
        t_x0 = x;
        t_y0 = y;
        t_ms0 = now;
        t_f0 = radio::settings().freq;
        t_scroll0 = ft8_scroll;
        t_region = R_NONE;
        if (scan_kind != SCAN_OFF) { scanStop(); return; }   // any touch stops the scanner (and does nothing else)
        if (pop != P_NONE) {
            bool in_panel = x >= pop_x && x < pop_x + pop_w && y >= pop_y && y < pop_y + pop_h;
            if (in_panel) {
                t_region = R_POPUP;
                popupTouch(x, y, true);
            } else if (y >= BTN_Y) {
                int b = btnAt(x);
                if (b >= 0 && b == pop_btn) closePopup();
                else { closePopup(); pressButton(b); }
            } else if (pop == P_WF && wf_from_page) {
                openPopup(P_VIEW, -1);   // opened from PANORAMA: back there
            } else {
                closePopup();
            }
            return;
        }
        if (y < HDR_H) { t_region = R_HEADER; t_digit = digitAt(x); t_steps = 0; }
        else if (y < BTN_Y) t_region = R_AREA;
        else pressButton(btnAt(x));
    } else if (down && t_down) {    // hold / move
        if (t_region == R_AREA && ft8_view) {
            int dy = y - t_y0;
            if (!t_drag && abs(dy) > 6) t_drag = true;
            if (t_drag) { ft8_scroll = std::max(0, t_scroll0 + dy / F8_LINE); dirty |= D_AREA; }
        } else if (t_region == R_AREA) {
            int dx = x - t_x0;
            if (!t_drag && !t_long && abs(dx) > 6) t_drag = true;
            // free tune: the marker follows the finger; at the screen edge the
            // panorama scrolls instead (see radio::setFrequency)
            if (t_drag) { if (!tune_lock) tuneTo(t_f0 + dx * hzPerPx()); }
            else if (!t_long && now - t_ms0 > 700 && abs(y - t_y0) < 10) {
                t_long = true;   // holding the panorama opens the waterfall levels
                openPopup(P_WF, -1);
                wf_from_page = false;
            }
        } else if (t_region == R_POPUP) {
            popupTouch(x, y, false);
        } else if (t_region == R_HEADER) {
            // vertical swipe on a digit: up = +1, down = -1 in that position per 14 px
            int dy = t_y0 - y;
            if (!t_drag && abs(dy) > 8) t_drag = true;
            if (t_drag && t_digit >= 0 && !t_long && !tune_lock) {
                int steps = dy / 14;
                if (steps != t_steps) {
                    double d = pow(10, digits[t_digit].pow10);
                    tuneTo(radio::settings().freq + (steps - t_steps) * d);
                    t_steps = steps;
                }
            }
            if (!t_long && !t_drag && now - t_ms0 > 800 && abs(x - t_x0) < 10 && t_x0 < MENU_X - 6) {
                t_long = true;   // holding the frequency opens the keypad
                openPopup(P_KEYPAD, -1);
            }
        } else if (t_region == R_BUTTONS) {
            int dx = x - t_x0;
            if (carousel && !t_drag && !t_long && abs(dx) > 8 && barMaxOff() > 0) { t_drag = true; pressed_btn = -1; }
            if (t_drag) {
                car_off = constrain(t_car0 - dx, 0, barMaxOff());
                dirty |= D_BTN;
            } else if (t_btn >= 0 && bar[t_btn] == K_VOL && !t_long && now - t_ms0 > 600) {
                t_long = true;   // holding VOL toggles mute
                radio::setMute(!radio::muted());
                dirty |= D_BTN;
            } else if (t_btn >= 0 && (bar[t_btn] == K_DOWN || bar[t_btn] == K_UP) && now >= t_repeat) {
                doButton(t_btn);   // auto-repeat
                t_acted = true;
                t_repeat = now + 80;
            }
        }
    } else if (!down && t_down) {   // release
        t_down = false;
        if (t_region == R_AREA && !t_drag && !t_long && !ft8_view && !tune_lock) {
            RadioSettings st = radio::settings();
            double f = (shown_center >= 0 ? shown_center : st.center) + (t_x0 - LCD_W / 2) * hzPerPx();
            tuneTo(snap(f, st.mode == MODE_WFM ? 10000 : isAm(st.mode) ? 1000 : view_zoom >= 8 ? 10 : 100));
        } else if (t_region == R_HEADER && !t_long && !t_drag) {
            tapHeader(t_x0, t_y0);
        } else if (t_region == R_BUTTONS) {
            if (t_drag) car_off = constrain((car_off + CAR_SW / 2) / CAR_SW * CAR_SW, 0, barMaxOff());   // to a whole button
            else if (t_btn == -2) car_off = std::max(0, car_off - 6 * CAR_SW);                        // the arrows: a page
            else if (t_btn == -3) car_off = std::min(barMaxOff(), car_off + 6 * CAR_SW);
            else if (t_btn >= 0 && !t_acted && !t_long) doButton(t_btn);
            pressed_btn = -1;
            t_btn = -1;
            dirty |= D_BTN;
        }
        t_region = R_NONE;
    }
}

static void pollEncoder()
{
#if USE_ENCODER
    static int last_detent = 0;
    int c = enc_count / 4;
    if (c != last_detent) {
        int d = c - last_detent;
        last_detent = c;
        if (scan_kind != SCAN_OFF) { scanStop(); return; }
        RadioSettings st = radio::settings();
        if (pop == P_VOL || pop == P_AGC || pop == P_ATT) {
            sliderSet(sliderValue() + d * (pop == P_AGC ? 2 : 1));
            dirty |= D_AREA | D_BTN;
        } else if (!tune_lock) {
            tuneTo(snap(st.freq, STEPS[step_idx]) + (double)d * STEPS[step_idx]);
        }
    }
    static bool btn_prev = true;
    bool btn = digitalRead(PIN_ENC_BTN);
    if (!btn && btn_prev) { step_idx = (step_idx + 1) % NSTEPS; markDirty(); dirty |= D_HDR | D_BTN; }
    btn_prev = btn;
#endif
}

static void showToast(const char *t, uint16_t c)
{
    strncpy(toast, t, sizeof(toast) - 1);
    toast_c = c;
    toast_ms = millis();
    dirty |= D_HDR;
}

// the last frame complete: its waterfall rows may have been sent from the ring
static uint16_t *frontFrame()
{
    int f = fb_front == fbs[0] ? 0 : 1;
    if (wf_direct_fb[f] && !ft8_view) {
        cv::begin(fb_front, LCD_W, LCD_H);
        RadioSettings st = radio::settings();
        double c = shown_center >= 0 ? shown_center : st.center;
        int tx = LCD_W / 2 + (int)lround((st.freq - c) / hzPerPx());
        float lo, hi;
        passband(st, lo, hi);
        composeWaterfall(tx, tx + (int)floorf(lo / hzPerPx()), tx + (int)ceilf(hi / hzPerPx()));
        cv::begin(fb, LCD_W, LCD_H);
        wf_direct_fb[f] = false;
    }
    return fb_front;
}

static void takeScreenshot()
{
    // the frame buffer holds the last complete frame
    rec::Status rs = rec::status();
    strcpy(shot_prev, rs.last_shot);
    if (rec::screenshot(frontFrame(), LCD_W, LCD_H)) { shot_wait = 1; showToast("SHOT", C_TEXT); }
    else showToast("BUSY", C_AMBER);
}

// BOOT button (GPIO0, free after start-up): hold 0.8 s = screenshot to the card
static void pollBootButton()
{
    static uint32_t down_ms = 0;
    static bool fired = false;
    bool down = digitalRead(PIN_BOOT_BTN) == LOW;
    if (down) {
        if (!down_ms) down_ms = millis();
        if (!fired && millis() - down_ms > 800) { fired = true; takeScreenshot(); }
    } else {
        down_ms = 0;
        fired = false;
    }
    if (shot_wait) {
        rec::Status rs = rec::status();
        if (strcmp(rs.last_shot, shot_prev)) { shot_wait = 0; showToast("SAVED", C_GREEN); }
        else if (rs.error[0]) { shot_wait = 0; showToast("NO CARD", C_AMBER); }
    }
}

static void saveIfIdle()
{
    if (!dirty_since || millis() - dirty_since < 3000) return;
    dirty_since = 0;
    RadioSettings st = radio::settings();
    prefs.putDouble("freq", st.freq);
    prefs.putUChar("mode", st.mode);
    prefs.putUChar("bw", st.bw_idx);
    prefs.putULong("bwhz", st.bw_hz);
    prefs.putULong("shift", (uint32_t)(st.shift + 32768));   // stored offset: unsigned
    prefs.putUChar("vol", st.volume);
    prefs.putULong("stepv", STEPS[step_idx]);   // the value: the table may grow
    bandRemember();
    if (band_mem_dirty) { prefs.putBytes("bmem", band_mem, sizeof(band_mem)); band_mem_dirty = false; }
    if (mem_dirty) { prefs.putBytes("mch", mem_ch, sizeof(mem_ch)); mem_dirty = false; }
    prefs.putBytes("bar", bar, nbar);
    prefs.putBool("carousel", carousel);
    prefs.putUChar("agc", st.agc);
    prefs.putUChar("agcg", st.agc_gain);
    prefs.putUChar("nr", st.nr);
    prefs.putUChar("nb", st.nb);
    prefs.putBool("notch", st.notch);
    prefs.putBool("ar", st.ar);
    prefs.putUChar("sql", st.sql);
    prefs.putBool("ft8", ft8_view);
    prefs.putUChar("zoomv", view_zoom);
    prefs.putUChar("wfspd", wf_speed);
    prefs.putUChar("wflvl", wf_level - WF_LVL_MIN);   // stored offset: unsigned
    prefs.putUChar("wfrng", wf_range);
    prefs.putUChar("split", split_idx);
    prefs.putBool("info", show_info);
    prefs.putUChar("bright", bright_idx);
    prefs.putUChar("theme", theme_idx);
    prefs.putUChar("wfpal", wfpal_idx);
    prefs.putFloat("smcal", smeter_cal);
    prefs.putFloat("ppm", radio::ppm());
    prefs.putUChar("featt", frontend::autoAtt());
    prefs.putBool("fehfa", frontend::hfAmp());
    prefs.putBool("felna", frontend::lna());
    prefs.putBool("feagc", frontend::autoGain());
}

// what the header and the buttons show: redraw when it changes
struct Shown {
    double freq;
    uint8_t mode, bw, vol, agc, agc_gain, step, band, link, flags, test, ft8, nr, nb, ar, notch, sql;
    int8_t agc_bar;
    uint8_t mute, lock, scan, zoom, wflvl, mem, fe, feagc;
    uint16_t rec_s;
    uint32_t bw_hz;
    int16_t shift;
    bool operator!=(const Shown &o) const { return memcmp(this, &o, sizeof(*this)) != 0; }
};

static Shown currentShown()
{
    Shown s;
    memset(&s, 0, sizeof(s));
    RadioSettings st = radio::settings();
    FpgaStatus fs = radio::status();
    s.freq = st.freq;
    s.mode = st.mode;
    s.bw = st.bw_idx;
    s.bw_hz = st.bw_hz;
    s.shift = st.shift;
    s.vol = st.volume;
    s.agc = st.agc;
    s.agc_gain = st.agc_gain;
    s.nr = st.nr;
    s.nb = st.nb;
    s.ar = st.ar;
    s.notch = st.notch;
    s.sql = st.sql;
    s.step = step_idx;
    s.band = (uint8_t)bandAt(st.freq);
    s.link = radio::linkOk();
    s.flags = (fs.overrange ? 1 : 0) | (fs.overflow ? 2 : 0);
    s.test = st.test_tone;
    s.ft8 = ft8_view;
    s.agc_bar = (int8_t)(radio::agcGainDb() / 4);
    s.mute = radio::muted();
    s.lock = tune_lock;
    s.scan = scan_kind | (scan_last << 2) | (scan_hold << 4);
    s.zoom = view_zoom;
    s.wflvl = (uint8_t)wf_level;
    s.mem = mem_dirty;
    s.fe = feAtt() | feHfa() << 6 | feLna() << 7;
    s.feagc = frontend::autoGain();
    rec::Status rs = rec::status();
    s.rec_s = rs.audio ? rs.audio_ms / 1000 + 1 : 0;
    return s;
}

static void serialCommands()
{
    // t = toggle test tone, f<Hz> = tune, s = screenshot, T<x>,<y> = tap, D = 1 s log on/off
    while (Serial.available()) {
        static char cmd[80];
        static int n = 0;
        char c = Serial.read();
        if (c != '\n' && c != '\r') {
            if (n < (int)sizeof(cmd) - 1) cmd[n++] = c;
            continue;
        }
        cmd[n] = 0;
        if (n == 1 && cmd[0] == 'I') {
            // scan the touch I2C bus (looking for other chips, e.g. a charger)
            for (uint8_t a = 1; a < 127; a++) {
                Wire.beginTransmission(a);
                if (Wire.endTransmission() == 0) Serial.printf("i2c: 0x%02X\n", a);
            }
            Serial.println("i2c: scan done");
        } else if (cmd[0] == 'L' && (n == 1 || cmd[1] == ' ')) {
            rec::debugFile(n > 2 ? cmd + 2 : "");
        } else if (n == 2 && cmd[0] == 'U' && cmd[1] >= '1' && cmd[1] <= '3') {
            usb_test = USB_TEST_MAGIC | (cmd[1] - '0');
            Serial.println("USB mode test: rebooting");
            Serial.flush();
            delay(100);
            esp_restart();
        } else if (cmd[0] == 'D' && (n == 1 || (n == 2 && (cmd[1] == '0' || cmd[1] == '1')))) {
            debug_log = n == 1 ? !debug_log : cmd[1] == '1';
            prefs.putBool("dbg", debug_log);
            Serial.printf("1 s log %s\n", debug_log ? "on" : "off");
        } else if (n == 1 && cmd[0] == 'R') {
            // raw ADC codes (debug): RAW <n>, hex lines of 32 codes, END
            static uint16_t *raw = nullptr;
            if (!raw) raw = (uint16_t *)heap_caps_malloc(FPGA_RAW_N * 2, MALLOC_CAP_SPIRAM);
            if (raw && radio::captureRaw(raw, 500)) {
                Serial.printf("RAW %d\n", FPGA_RAW_N);
                char line[32 * 3 + 2];
                for (int i = 0; i < FPGA_RAW_N; i += 32) {
                    for (int k = 0; k < 32; k++) snprintf(line + 3 * k, 4, "%03X", raw[i + k]);
                    Serial.println(line);
                }
                Serial.println("END");
            } else {
                Serial.println("RAW failed");
            }
        } else if (n == 1 && cmd[0] == 'p') {
            takeScreenshot();
        } else if (n == 1 && cmd[0] == 't') {
            radio::setTestTone(!radio::settings().test_tone);
        } else if (n > 1 && cmd[0] == 'f') {
            tuneTo(atof(cmd + 1));
        } else if (n == 1 && cmd[0] == 's') {
            Serial.printf("SHOT %d %d\n", LCD_W, LCD_H);
            const uint8_t *p = (const uint8_t *)frontFrame();
            size_t left = LCD_W * LCD_H * 2;
            while (left) {
                size_t k = std::min<size_t>(left, 2048);
                k = Serial.write(p, k);
                p += k;
                left -= k;
            }
            Serial.println("\nEND");
        } else if (n > 1 && cmd[0] == 'c') {
            radio::setCtrlXor(strtoul(cmd + 1, nullptr, 16));
            Serial.printf("ctrl xor = %02lX\n", (unsigned long)radio::ctrlXor());
        } else if (cmd[0] == 'N') {
            // N<threshold>,<hold>: FPGA blanker set directly; N alone: back to the menu level
            int thr = 0, hold = 16;
            if (n > 1) sscanf(cmd + 1, "%d,%d", &thr, &hold);
            radio::setBlankerRaw(thr, hold);
            Serial.printf("blanker: %s thr %d hold %d\n", thr > 0 ? "raw" : "menu level", thr, hold);
        } else if (n > 1 && cmd[0] == 'u') {
            // set UTC from the host: u<unix seconds>[.fraction]
            double t = atof(cmd + 1);
            struct timeval tv = {(time_t)t, (suseconds_t)((t - (time_t)t) * 1e6)};
            settimeofday(&tv, nullptr);
            Serial.printf("time set %ld\n", (long)tv.tv_sec);
        } else if (n == 1 && cmd[0] == 'F') {
            ft8::setActive(!ft8::active());
            Serial.printf("ft8 %s\n", ft8::active() ? "on" : "off");
        } else if (n > 1 && cmd[0] == 'T') {
            if (sscanf(cmd + 1, "%d,%d", &inj_x, &inj_y) == 2) inj_frames = 4;
        }
        n = 0;
    }
}

static void debugLog()
{
    static uint32_t last_log = 0;
    if (millis() - last_log < 1000) return;
    last_log = millis();
    if (!debug_log) {
        memset(pf_us, 0, sizeof(pf_us));   // keep the per-second counters fresh for when it is back on
        pf_frames = 0;
        lcd::busyUs();
        return;
    }
    radio::LinkDiag d = radio::linkDiag();
    {
        static uint32_t pb = 0, pt = 0;
        uint32_t b, t;
        uint8_t r[12];
        fpga::debugInfo(b, t, r);
        Serial.printf("false_drdy %lu  ", (unsigned long)(t >> 16));
        t &= 0xFFFF;
        Serial.printf("blk/s %lu tmo/s %lu raw %02X%02X%02X %02X%02X%02X %02X%02X%02X %02X%02X%02X\n",
                      (unsigned long)(b - pb), (unsigned long)(t - pt), r[0], r[1], r[2], r[3], r[4], r[5], r[6],
                      r[7], r[8], r[9], r[10], r[11]);
        pb = b;
        pt = t;
    }
    {
        static uint32_t prev[5];
        // per second: cycles in each section, as % of one 240 MHz core
        float k = 100.0f / (getCpuFrequencyMhz() * 1e6f);
        Serial.printf("load core0 %.0f%% core1 %.0f%%  ", cpuload::load(0) * 100, cpuload::load(1) * 100);
        Serial.printf("cpu %u MHz prof nr %.1f%% nb %.1f%% ch %.1f%% demod %.1f%% total %.1f%%\n",
                      (unsigned)getCpuFrequencyMhz(), (g_prof[0] - prev[0]) * k, (g_prof[1] - prev[1]) * k,
                      (g_prof[2] - prev[2]) * k, (g_prof[3] - prev[3]) * k, (g_prof[4] - prev[4]) * k);
        memcpy(prev, g_prof, sizeof(prev));
    }
    Serial.printf("ST %02X %02X %02X %02X %02X %02X err %lu/%lu iq_bad %.1f%% |z| %.4f test=%d\n", d.raw[0],
                  d.raw[1], d.raw[2], d.raw[3], d.raw[4], d.raw[5], (unsigned long)d.st_errors,
                  (unsigned long)d.st_reads, d.iq_bad * 100, d.iq_mag, radio::settings().test_tone);
    {
        static uint32_t pg = 0;
        static uint32_t pb = 0;
        uint32_t fb, fw;
        int16_t st8[8];
        fpga::ffStats(fb, fw, st8);
        Serial.printf("phase glitches/s %lu  cut stream reads/s %lu\n", (unsigned long)(d.ph_glitch - pg),
                      (unsigned long)(fb - pb));
        pg = d.ph_glitch;
        pb = fb;
    }
    FpgaStatus fs = radio::status();
    RadioSettings st = radio::settings();
    Serial.printf("f=%.0f c=%.0f link=%d fifo=%u ovf=%d otr=%d drops=%lu dsp=%.0f%% sig=%.1f dBFS agc=%s %+.0f dB\n",
                  st.freq, st.center, radio::linkOk(), fs.level, fs.overflow, fs.overrange,
                  (unsigned long)radio::droppedBlocks(), radio::dspLoad() * 100, radio::signalDb(),
                  agcName(st.agc), radio::agcGainDb());
    {
        uint32_t imp, smp, ar;
        radio::blankerStats(imp, smp, ar);
        Serial.printf("sq metric %.1f dB  signal(2) %d  scan %d%s\n", radio::squelchMetric(), radio::signalPresent(2), scan_kind, scan_hold ? " hold" : "");
        Serial.printf("nr %d nb %d ar %d  nb impulses/s %lu blanked/s %lu  ar repaired/s %lu\n", st.nr, st.nb, st.ar,
                      (unsigned long)imp, (unsigned long)smp, (unsigned long)ar);
        if (rec::active()) {
            rec::Status rs = rec::status();
            Serial.printf("rec: audio %d %u B  iq %d %u B  dropped %u B  wmax %u ms\n", rs.audio, (unsigned)rs.audio_bytes,
                          rs.iq, (unsigned)rs.iq_bytes, (unsigned)rs.dropped, (unsigned)(rs.wmax_us / 1000));
        }
    }
    radio::AudioStats as = radio::audioStats();
    static uint32_t prev_imp = 0, prev_bursts = 0;
    Serial.printf("bursts/s %lu\n", (unsigned long)(as.bursts - prev_bursts));
    prev_bursts = as.bursts;
    Serial.printf("audio fill=%lu corr=%+.0f ppm under=%lu over=%lu i2s=%.0f iq=%.0f wmax=%lu us imp/s=%lu\n",
                  (unsigned long)as.fill, as.ppm, (unsigned long)as.underruns, (unsigned long)as.overruns,
                  as.i2s_hz, as.iq_hz, (unsigned long)as.gap_max_us, (unsigned long)(as.impulses - prev_imp));
    prev_imp = as.impulses;
    if (frontend::levelKnown())
        Serial.printf("adc: peak %.1f dBFS  near full scale %lu  front end gain %+.1f dB%s\n", frontend::levelPeakDb(),
                      (unsigned long)frontend::levelClip(), frontend::gainDb(), frontend::autoGain() ? "  AUTO GAIN" : "");
    Serial.printf("spectrum: span %g kHz fft %lu us  carrier %+.1f Hz %.0f dBFS  ppm %+.1f  smcal %+.1f\n", PAN_FS / 1000 / view_zoom,
                  (unsigned long)spec_us, radio::carrierOffsetHz(), radio::carrierDb(), radio::ppm(), smeter_cal);
    if (radio::settings().mode == MODE_WFM) {
        rds::Info ri = rds::info();
        Serial.printf("rds: sync %d PI %04X PTY %u PS '%s' RT '%s' blocks %lu ok %lu bad\n", ri.synced, ri.pi, ri.pty,
                      ri.ps, ri.rt, (unsigned long)ri.blocks_ok, (unsigned long)ri.blocks_bad);
    }
    {
        static uint32_t pt = 0;
        float dt = (millis() - pt) * 1000.0f;   // us since the last line
        pt = millis();
        Serial.printf("ui: %lu fps  spec %.1f%% hdr %.1f%% area %.1f%% btn %.1f%% wait %.1f%%  (%% of core 1)  lcd bus %.0f%%\n",
                      (unsigned long)pf_frames, pf_us[PF_SPEC] * 100 / dt, pf_us[PF_HDR] * 100 / dt,
                      pf_us[PF_AREA] * 100 / dt, pf_us[PF_BTN] * 100 / dt, pf_us[PF_FLUSH] * 100 / dt,
                      lcd::busyUs() * 100 / dt);
#if PIN_BAT_ADC >= 0
        Serial.printf("battery: GPIO%d %u mV -> %.2f V %d%%%s\n", PIN_BAT_ADC,
                      (unsigned)analogReadMilliVolts(PIN_BAT_ADC), battery::volts(), battery::percent(),
                      battery::charging() ? " charging" : "");
#endif
        Serial.printf("heap: internal free %u (min %u, largest block %u)  psram free %u\n",
                      (unsigned)heap_caps_get_free_size(MALLOC_CAP_INTERNAL),
                      (unsigned)heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL),
                      (unsigned)heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL),
                      (unsigned)heap_caps_get_free_size(MALLOC_CAP_SPIRAM));
        memset(pf_us, 0, sizeof(pf_us));
        pf_frames = 0;
    }
    double f27, fadc;
    radio::clockMHz(f27, fadc);
    {
        ft8::Stats fs = ft8::stats();
        Serial.printf("ft8: %s time=%s pos=%d.%d s slots=%lu decoded=%lu last=%lu ms floor=%.1f dt=%+d ms fixes=%lu (last %+d ms)\n",
                      ft8::active() ? "on" : "off", fs.time_ok ? "ok" : fs.phase_ok ? "unset, phase locked" : "unset, hunting",
                      fs.slot_pos_ms / 1000,
                      fs.slot_pos_ms / 100 % 10, (unsigned long)fs.slots, (unsigned long)fs.decoded,
                      (unsigned long)fs.last_ms, fs.floor_db, fs.dt_avg_ms, (unsigned long)fs.clock_fixes,
                      fs.last_fix_ms);
        static uint32_t ft8_serial = 0;
        static ft8::Msg msgs[64];
        uint32_t ser;
        int nm = ft8::messages(msgs, 64, &ser);
        if (ser != ft8_serial) {
            ft8_serial = ser;
            uint32_t last_slot = nm ? msgs[nm - 1].slot : 0;
            for (int i = 0; i < nm; i++) {
                if (msgs[i].slot != last_slot) continue;
                time_t ts = msgs[i].slot;
                struct tm tmv;
                gmtime_r(&ts, &tmv);
                Serial.printf("FT8 %02d%02d%02d %+3d %+4.1f %4u  %s\n", tmv.tm_hour, tmv.tm_min, tmv.tm_sec,
                              msgs[i].snr, msgs[i].dt10 / 10.0, msgs[i].freq, msgs[i].text);
            }
        }
    }
    Serial.printf("clocks: 27M xtal %.6f MHz (%+.0f ppm)  ADC %.6f MHz (%+.0f ppm vs %.2f)\n", f27,
                  (f27 / 27.0 - 1) * 1e6, fadc, (fadc / (ADC_FS / 1e6) - 1) * 1e6, ADC_FS / 1e6);
}

// ---------------- public ----------------
// Boot logo (logo_img.h): palette + (count, index) runs, on black.
static void drawLogo()
{
    fill(0, 0, LCD_W, LCD_H, 0);
    const int x0 = (LCD_W - LOGO_W) / 2, y0 = (LCD_H - LOGO_H) / 2 - 12;   // a little above the centre
    int p = 0;
    for (size_t i = 0; i + 1 < sizeof(LOGO_RLE); i += 2) {
        uint16_t c = LOGO_PAL[LOGO_RLE[i + 1]];
        for (int n = LOGO_RLE[i]; n > 0; n--, p++) row(y0 + p / LOGO_W)[x0 + p % LOGO_W] = c;
    }
}

static const uint32_t LOGO_MIN_MS = 3000;   // the logo stays at least this long

// Under the logo while it shows: what came up (FPGA link, SD card, battery).
static void drawBootStatus(bool final_)
{
    const int y = (LCD_H + LOGO_H) / 2 - 12 + 22, h = LCD_H - y;
    fill(0, y, LCD_W, h, 0);
    char s[96];
    int k;
    if (radio::linkOk()) k = snprintf(s, sizeof(s), "FPGA OK");
    else k = snprintf(s, sizeof(s), final_ ? "NO FPGA" : "FPGA...");
    rec::Status rs = rec::status();
    if (rs.card) k += snprintf(s + k, sizeof(s) - k, "   SD %.1f GB free", rs.free_bytes / 1e9);
    else k += snprintf(s + k, sizeof(s) - k, "   no SD card");
    if (battery::present() && k < (int)sizeof(s))
        snprintf(s + k, sizeof(s) - k, "   battery %.2f V %d%%", battery::volts(), battery::percent());
    text(F_SMALL, LCD_W / 2, y + 16, s, hex(0x8A97A8), CENTER);
    text(F_TINY, LCD_W / 2, y + 34, "firmware " __DATE__ "   -   enthru (Gleb Sushko)", hex(0x4A5568), CENTER);
    lcd::flush(fb, 0, y, LCD_W, h);
    lcd::waitAll();
}

bool begin()
{
    ledcSetup(BL_CH, BL_HZ, BL_BITS);
    ledcAttachPin(PIN_LCD_BL, BL_CH);
    setBacklight(0);
    if (!lcd::begin()) return false;
    for (auto &b : fbs) b = (uint16_t *)heap_caps_calloc(LCD_W * LCD_H, 2, MALLOC_CAP_SPIRAM);
    wf_px = (uint16_t *)heap_caps_calloc(LCD_W * WF_H_MAX, 2, MALLOC_CAP_SPIRAM);
    ft8_wf = (uint16_t *)heap_caps_calloc(LCD_W * F8_WF_H, 2, MALLOC_CAP_SPIRAM);
    if (!fbs[0] || !fbs[1] || !wf_px || !ft8_wf) return false;
    fb = fb_front = fbs[0];
    cv::begin(fb, LCD_W, LCD_H);
    drawLogo();
    lcd::flush(fb, 0, 0, LCD_W, LCD_H);
    lcd::waitAll();
    const uint32_t logo_ms = millis();
    {
        Preferences p;   // the radio settings are read further down; the backlight goes on now
        p.begin("radio", true);
        bright_idx = std::min<int>(p.getUChar("bright", NBRIGHT - 1), NBRIGHT - 1);
        p.end();
    }
    setBacklight(BRIGHT_PCT[bright_idx]);
    {
        Preferences p;
        p.begin("radio", true);
        theme_idx = std::min<int>(p.getUChar("theme", 0), NTHEMES - 1);
        wfpal_idx = std::min<int>(p.getUChar("wfpal", 0), NWFPAL - 1);
        p.end();
    }
    setThemeColors(theme_idx);
    buildTables();

    if (!touch::begin(LCD_W, LCD_H)) Serial.println("GT911 not found");
    pinMode(PIN_BOOT_BTN, INPUT_PULLUP);
    if (!rec::begin()) Serial.println("recorder init failed");
    cpuload::begin();
    battery::begin();

#if USE_ENCODER
    pinMode(PIN_ENC_A, INPUT_PULLUP);
    pinMode(PIN_ENC_B, INPUT_PULLUP);
    pinMode(PIN_ENC_BTN, INPUT_PULLUP);
    attachInterrupt(PIN_ENC_A, enc_isr, CHANGE);
    attachInterrupt(PIN_ENC_B, enc_isr, CHANGE);
#endif

    frontend::loadFilters();
    {
        Preferences p;
        p.begin("radio", true);
        frontend::setAutoAtt(p.getUChar("featt", 0));
        frontend::setHfAmp(p.getBool("fehfa", false));
        frontend::setLna(p.getBool("felna", true));
        frontend::setAutoGain(p.getBool("feagc", false));
        p.end();
    }
    prefs.begin("radio", false);
    RadioSettings st = {};
    st.freq = prefs.getDouble("freq", 7100000);
    st.center = st.freq;
    st.mode = (Mode)std::min<int>(prefs.getUChar("mode", MODE_LSB), MODE_COUNT - 1);
    st.bw_idx = prefs.getUChar("bw", 0);
    if (st.bw_idx >= bwCount(st.mode) && st.bw_idx != BW_CUSTOM) st.bw_idx = 0;
    {
        BwRange r = bandwidthRange(st.mode);
        uint32_t preset = bandwidthPresets(st.mode)[st.bw_idx == BW_CUSTOM ? 0 : st.bw_idx];
        st.bw_hz = prefs.getULong("bwhz", preset);
        if (st.bw_hz < r.lo || st.bw_hz > r.hi) { st.bw_hz = preset; if (st.bw_idx == BW_CUSTOM) st.bw_idx = 0; }
        // the index follows the stored width (the preset lists may have changed)
        st.bw_idx = BW_CUSTOM;
        for (int i = 0; bandwidthPresets(st.mode)[i]; i++) if (bandwidthPresets(st.mode)[i] == st.bw_hz) st.bw_idx = i;
        int sh = (int)prefs.getULong("shift", 32768) - 32768;
        st.shift = (int16_t)constrain(sh, -r.shift_max, r.shift_max);
    }
    st.volume = std::min<int>(prefs.getUChar("vol", 12), 30);
    st.agc = (Agc)std::min<int>(prefs.getUChar("agc", AGC_MED), AGC_COUNT - 1);
    st.agc_gain = std::min<int>(prefs.getUChar("agcg", 70), 100);
    st.nr = std::min<int>(prefs.getUChar("nr", 0), 3);
    st.nb = std::min<int>(prefs.getUChar("nb", 0), 3);
    st.notch = prefs.getBool("notch", false);
    st.ar = prefs.getBool("ar", false);
    st.sql = std::min<int>(prefs.getUChar("sql", 0), 3);
    st.test_tone = false;
    {
        // "stepv" holds the step itself; older firmware kept an index into a shorter table
        static const uint32_t OLD[] = {10, 100, 500, 1000, 5000, 9000, 10000, 100000};
        uint32_t v = prefs.getULong("stepv", 0);
        if (!v) v = OLD[std::min<int>(prefs.getUChar("step", 3), 7)];
        for (int i = 0; i < NSTEPS; i++) if (STEPS[i] == v) step_idx = i;
    }
    {
        // band memory and channels; records from before the width and shift get the preset's width
        auto load = [](const char *key, BandMem *dst, int n) {
            size_t len = prefs.getBytesLength(key);
            if (len == sizeof(BandMem) * n) { prefs.getBytes(key, dst, len); return; }
            if (len != sizeof(BandMemV1) * n) return;
            BandMemV1 old[NBANDS > NMEM ? NBANDS : NMEM];
            prefs.getBytes(key, old, len);
            for (int i = 0; i < n; i++) {
                const BandMemV1 &o = old[i];
                bool ok = o.valid && o.mode < MODE_COUNT && o.bw < bwCount((Mode)o.mode);
                dst[i] = ok ? BandMem{o.freq, o.mode, o.bw, 1, 0, (uint16_t)(bandwidthPresets((Mode)o.mode)[o.bw] / 10), 0} : BandMem{};
            }
        };
        load("bmem", band_mem, NBANDS);
        load("mch", mem_ch, NMEM);
    }
    carousel = prefs.getBool("carousel", false);
    {
        // the bar: kinds in range, no repeats, at most 8 without the carousel
        uint8_t b[NKIND];
        size_t n = prefs.getBytesLength("bar");
        if (n >= 1 && n <= (size_t)NKIND && prefs.getBytes("bar", b, n) == n) {
            int m = 0;
            for (size_t i = 0; i < n; i++) {
                bool dup = false;
                for (int j = 0; j < m; j++) dup |= b[j] == b[i];
                if (b[i] < NKIND && !dup) b[m++] = b[i];
            }
            if (!carousel && m > NBTN) m = NBTN;
            if (m) { memcpy(bar, b, m); nbar = m; }
        }
    }

    smeter_cal = prefs.getFloat("smcal", SMETER_CAL_DB);
    radio::setPpm(prefs.getFloat("ppm", 0));
#ifdef ESP_PLATFORM
    dsps_fft2r_init_fc32(nullptr, 1024);   // shared twiddle table (NR initialises it too: no-op then)
#endif
    if (!radio::begin(st)) Serial.println("radio init failed");
    {
        int z = prefs.getUChar("zoomv", 0);
        if (!z) z = 2 * prefs.getUChar("zoom", 1);   // saved before 480 kHz: x1..x8 of 240 kHz
        applyZoom(z);
    }
    wf_speed = std::min<int>(prefs.getUChar("wfspd", 0), NWFSPEED - 1);
    wf_level = constrain((int)prefs.getUChar("wflvl", 1 - WF_LVL_MIN) + WF_LVL_MIN, WF_LVL_MIN, WF_LVL_MAX);
    wf_range = constrain((int)prefs.getUChar("wfrng", 55), WF_RNG_MIN, WF_RNG_MAX);
    setSplit(prefs.getUChar("split", 0));
    show_info = prefs.getBool("info", false);
    debug_log = prefs.getBool("dbg", true);
    net::begin();
    if (prefs.getBool("ft8", false)) setFt8View(true);
    {
        // USB mode: from the settings, or a console test (U1 / U2) that reboots back after 120 s
        int m = prefs.getUChar("usb", 0);
        uint32_t test_s = 0;
        if ((usb_test & 0xFFFF0000) == USB_TEST_MAGIC) {
            m = usb_test & 3;
            test_s = 120;
            usb_test = 0;   // the next boot is a normal one
        }
        if (m) {
            Serial.printf("USB mode %d%s: the console is gone now\n", m, test_s ? " (test, 120 s)" : "");
            Serial.flush();
            Serial.setTxTimeoutMs(0);
            usbmode::begin((usbmode::Mode)m, test_s);
        }
    }
    // the rest of the start-up ran under the logo; show what came up until it goes
    for (uint32_t last = 0; millis() - logo_ms < LOGO_MIN_MS; delay(10)) {
        if (millis() - last >= 250) {
            last = millis();
            battery::update();
            drawBootStatus(millis() - logo_ms > LOGO_MIN_MS - 300);
        }
    }
    dirty = D_ALL;
    return true;
}

void loop()
{
    cpuload::update();
    battery::update();
    static int bat_shown = -1;
    if (battery::present() && (battery::percent() + 1000 * battery::charging() != bat_shown || battery::percent() < 10)) {
        bat_shown = battery::percent() + 1000 * battery::charging();
        dirty |= D_HDR;
    }
    pollTouch();
    pollEncoder();
    scanTick();
    serialCommands();
    net::loop();
    // spectra at a steady 30 per second: the waterfall speed and the trace smoothing
    // are set per spectrum, so they must not depend on how fast frames can be drawn
    static uint32_t spec_due = 0;
    if (pop == P_FE && millis() - fe_draw_ms > 250) {
        fe_draw_ms = millis();     // the state the board took and its answers
        dirty |= D_AREA;
    }
    if (pop == P_TEST) {
        // the panorama is hidden: spend the time on the ADC analysis instead
        if ((int32_t)(millis() - test_next_ms) >= 0) {
            static uint16_t *raw = nullptr;
            if (!raw) raw = (uint16_t *)heap_caps_malloc(FPGA_RAW_N * 2, MALLOC_CAP_SPIRAM);
            if (raw && radio::captureRaw(raw, 300)) {
                double f27, fadc;
                radio::clockMHz(f27, fadc);
                selftest::feed(raw, FPGA_RAW_N, fadc > 0 ? fadc * 1e6 : ADC_FS);
                dirty |= D_AREA;
            }
            test_next_ms = millis() + 400;
        }
    } else if ((int32_t)(micros() - spec_due) >= 0) {
        bool got_spec;
        { PfScope p(PF_SPEC); got_spec = processSpectrum(); }
        if (got_spec) {
            spec_due += SPEC_PERIOD_US;
            if ((int32_t)(micros() - spec_due) > (int32_t)SPEC_PERIOD_US) spec_due = micros();   // fell behind
            if (!ft8_view) dirty |= D_AREA;
        }
    }
    if (ft8_view && pollFt8()) dirty |= D_AREA;
    static uint32_t last_slow = 0;
    if (millis() - last_slow >= (pop == P_FPGA ? 200u : 500u) && (ft8_view || setupPage(pop) || pop == P_CAL || pop == P_REC || pop == P_VIEW || pop == P_FPGA)) {   // clock, slot progress, status
        last_slow = millis();
        dirty |= D_AREA;
    }
    pollBootButton();
    static uint32_t last_rec = 0;
    if ((rec::active() || toast_ms) && millis() - last_rec >= 500) {   // REC blink, toast
        last_rec = millis();
        dirty |= D_HDR;
    }
    if (pop == P_WIFI && wifi_scanning) {
        int n = net::scanResults(aps, 7);   // + OTHER: 4 rows fit
        if (n >= 0) {
            naps = n;
            wifi_scanning = false;
            openPopup(P_WIFI, -1);
        }
    }

    // header and buttons: on change; the meter at 10 Hz
    static Shown shown;
    Shown now_shown = currentShown();
    if (now_shown != shown) {
        if (now_shown.freq != shown.freq || now_shown.link != shown.link || now_shown.flags != shown.flags ||
            now_shown.test != shown.test)
            dirty |= D_AREA;   // marker / status pills
        shown = now_shown;
        dirty |= D_HDR | D_BTN;
    }
    static uint32_t last_meter = 0;
    if (millis() - last_meter >= 100) {
        last_meter = millis();
        float dbm = radio::signalDb() + smCal();
        meter_dbm += (dbm - meter_dbm) * (dbm > meter_dbm ? 0.6f : 0.25f);
        if (meter_dbm >= meter_peak) { meter_peak = meter_dbm; meter_peak_ms = millis(); }
        else if (millis() - meter_peak_ms > 1200) meter_peak -= 2;
        dirty |= D_METER;
    }

    // which regions this frame redraws
    int regs = 0;
    if (fullPage()) {
        if (dirty & (D_AREA | D_BTN)) regs = B_HDR | B_AREA | B_BTN;   // menu page over the whole screen
    } else {
        if (dirty & D_HDR) regs |= B_HDR;
        else if (dirty & D_METER) regs |= B_METER;
        if (pop == P_TEXT) {
            if (dirty & (D_AREA | D_BTN)) regs |= B_AREA | B_BTN;      // the keyboard covers the buttons too
        } else {
            if (dirty & D_AREA) regs |= B_AREA;
            if (dirty & D_BTN) regs |= B_BTN;
        }
    }
    if (regs) {
        frameBegin(regs);
        if (fullPage()) {
            drawPopup();
            areaOverdrawn();
            flush(0, LCD_H);
        } else {
            if (regs & B_HDR_L) {
                { PfScope p(PF_HDR); drawHeader(true); }
                flush(0, HDR_H);
            } else if (regs & B_METER) {
                { PfScope p(PF_HDR); drawHeader(false); }
                flushRect(HDR_SPLIT, 0, LCD_W - HDR_SPLIT, HDR_H);
            }
            if (pop == P_TEXT) {
                if (regs & B_AREA) { drawButtons(); drawArea(); areaOverdrawn(); flush(AREA_Y, LCD_H - AREA_Y); }
            } else {
                if (regs & B_AREA) {
                    { PfScope p(PF_AREA); drawArea(); }
                    pf_frames++;
                    if (area_out.direct) {
                        flush(SPEC_Y, SPEC_H);
                        if (area_out.axis_new) flush(AXIS_Y, AXIS_H);
                        axis_scr = axis_fb[fb_cur];
                        ring_ticket = fb_ticket[fb_cur] =
                            lcd::flushRing(wf_px, WF_H, wf_top, WF_Y, WF_H, area_out.mark_x, C_RED, 110,
                                                       area_out.band_x0, area_out.band_x1, C_AMBER, WF_BAND_A);
                    } else {
                        flush(AREA_Y, AREA_H);
                        axis_scr = axis_fb[fb_cur];
                    }
                }
                if (regs & B_BTN)  { { PfScope p(PF_BTN); drawButtons(); } flush(BTN_Y, BTN_H); }
            }
        }
        frameEnd();
    }
    dirty = 0;

    saveIfIdle();
    if (usbmode::active()) usbmode::loop(tuneTo, smCal());   // CAT
    else debugLog();                                            // the console shares the port
    delay(2);
}

} // namespace ui
