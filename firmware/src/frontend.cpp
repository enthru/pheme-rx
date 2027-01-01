#include "frontend.h"
#include "fpga_link.h"
#include "config.h"
#include <Arduino.h>
#include <Preferences.h>

namespace frontend {

const uint16_t BANK[8] = {R_F1, R_F2, R_F3, R_F4, R_F5, R_F6, R_F7, R_F8};

// default bank filters (hardware/rf_frontend/README.md), F1..F8
static const Filter DEFAULTS[8] = {
    { 50000000,  54000000, true},   // 6 m
    { 66000000,  74000000, true},   // 4 m, OIRT
    { 87500000, 108000000, true},   // FM broadcast
    {108000000, 118000000, true},   // VOR/ILS
    {118000000, 138000000, true},   // air, weather satellites
    {156000000, 162000000, true},   // marine
    {144000000, 148000000, true},   // 2 m SAW
    {243000000, 270000000, true},   // UHF SATCOM
};
// written by the UI task, read by the DSP task: a pass may see one field old
static Filter s_filt[8];
static bool s_loaded = false;

Filter filter(int place) { return s_loaded ? s_filt[place & 7] : DEFAULTS[place & 7]; }
Filter filterDefault(int place) { return DEFAULTS[place & 7]; }

void loadFilters()
{
    Preferences p;
    p.begin("frontend", true);
    for (int i = 0; i < 8; i++) {
        char k[4] = {'f', (char)('1' + i), 0};
        Filter f;
        if (p.getBytes(k, &f, sizeof(f)) != sizeof(f) || f.lo >= f.hi) f = DEFAULTS[i];
        s_filt[i] = f;
    }
    p.end();
    s_loaded = true;
}

void setFilter(int place, Filter f)
{
    place &= 7;
    if (!s_loaded) loadFilters();
    s_filt[place] = f;
    char k[4] = {'f', (char)('1' + place), 0};
    Preferences p;
    p.begin("frontend", false);
    if (f.lo == DEFAULTS[place].lo && f.hi == DEFAULTS[place].hi && f.fitted == DEFAULTS[place].fitted) p.remove(k);
    else p.putBytes(k, &f, sizeof(f));
    p.end();
}

static const uint8_t PCA_RELAYS = 0x20, PCA_ATT = 0x21;
// PCA9555 0x21 port 0: PE4312 serial lines
static const uint8_t ATT_DATA = 1 << 0, ATT_CLK = 1 << 1, ATT_LE = 1 << 2;

// AUTO's settings, UI -> DSP task: [5:0] attenuator, [8] HF amplifier, [9] LNA1
static volatile uint32_t s_user = 1u << 9;
void setAutoAtt(uint8_t att) { s_user = (s_user & ~63u) | (att > 63 ? 63 : att); }
uint8_t autoAtt() { return s_user & 63; }
void setHfAmp(bool on) { s_user = on ? (s_user | 1u << 8) : (s_user & ~(1u << 8)); }
bool hfAmp() { return s_user & 1u << 8; }
void setLna(bool on) { s_user = on ? (s_user | 1u << 9) : (s_user & ~(1u << 9)); }
bool lna() { return s_user & 1u << 9; }

State autoState(double hz)
{
    uint32_t u = s_user;
    State s = {0, (uint8_t)(u & 63)};
    if (hz < ADC_FS / 2) {
        if (hz >= 1.8e6) s.relays |= R_MW;
        if (u & 1u << 8) s.relays |= R_HFA;
        return s;
    }
    s.relays = R_VHF;
    if (u & 1u << 9) s.relays |= R_LNA1;
    if (hz < 86.0e6 || hz > 110.0e6) s.relays |= R_NOTCH;
    for (int i = 0; i < 8; i++) {
        Filter f = filter(i);
        if (f.fitted && hz >= f.lo && hz <= f.hi) { s.relays |= BANK[i]; break; }
    }
    return s;
}

// UI -> DSP task: one 32-bit word, [15:0] relays [21:16] att [24] manual
static volatile uint32_t s_req = 0;
static volatile uint32_t s_applied = 0;
static volatile bool s_present[2] = {false, false};
static volatile uint32_t s_errors = 0;

void setManual(bool on) { s_req = on ? (s_req | (1u << 24)) : (s_req & ~(1u << 24)); }
bool manual() { return s_req & (1u << 24); }
void setManualState(State s)
{
    s_req = (s_req & (1u << 24)) | s.relays | (uint32_t)(s.att & 63) << 16;
}
State manualState() { uint32_t r = s_req; return {(uint16_t)r, (uint8_t)((r >> 16) & 63)}; }
State applied() { uint32_t r = s_applied; return {(uint16_t)r, (uint8_t)((r >> 16) & 63)}; }
bool present(int chip) { return s_present[chip & 1]; }
uint32_t errors() { return s_errors; }

static void writeRelays(uint16_t r)
{
    const uint8_t cfg[4] = {(uint8_t)(PCA_RELAYS << 1), 0x06, 0x00, 0x00};   // both ports outputs
    const uint8_t out[4] = {(uint8_t)(PCA_RELAYS << 1), 0x02, (uint8_t)r, (uint8_t)(r >> 8)};
    fpga::i2cWrite(cfg, 4);
    fpga::i2cWrite(out, 4);
}

static void writeAtt(uint8_t att)
{
    // port 0 bits 0..2 outputs, the rest (EXT IO) inputs
    const uint8_t cfg[4] = {(uint8_t)(PCA_ATT << 1), 0x06, (uint8_t)~(ATT_DATA | ATT_CLK | ATT_LE), 0xFF};
    fpga::i2cWrite(cfg, 4);
    // one transaction: after the output register the PCA9555 takes port 0 / port 1
    // bytes in turn, each one on the pins at its ACK. PE4312: 6 bits, C16 first, on
    // the rising CLK edge, then an LE pulse latches them.
    uint8_t b[2 + 2 * 15];
    int n = 0;
    b[n++] = PCA_ATT << 1;
    b[n++] = 0x02;
    auto put = [&](uint8_t p0) { b[n++] = p0; b[n++] = 0; };
    for (int i = 5; i >= 0; i--) {
        uint8_t d = (att >> i) & 1 ? ATT_DATA : 0;
        put(d);
        put(d | ATT_CLK);
    }
    put(0);
    put(ATT_LE);
    put(0);
    fpga::i2cWrite(b, n);
}

void poll(double freq)
{
    enum { IDLE, WAIT_RELAYS, WAIT_ATT };
    static int phase = IDLE;
    static uint32_t t_sent = 0, t_full = 0;
    static State sending = {0, 0};
    static bool full = false;
    uint32_t now = millis();

    if (phase == IDLE) {
        uint32_t r = s_req;
        State want = (r & (1u << 24)) ? State{(uint16_t)r, (uint8_t)((r >> 16) & 63)} : autoState(freq);
        // once a second everything again: the board may have been power-cycled or plugged
        // in; in between only changes, to the chips that answer
        full = now - t_full >= 1000;
        State a = applied();
        bool diff = (s_present[0] && want.relays != a.relays) || (s_present[1] && want.att != a.att);
        if (!diff && !full) return;
        if (full) t_full = now;
        sending = want;
        writeRelays(want.relays);
        t_sent = now;
        phase = WAIT_RELAYS;
        return;
    }
    // ~0.4 ms per 4-byte transaction at 100 kHz; then look at the status
    if (now - t_sent < 2) return;
    FpgaStatus st;
    if (!fpga::readStatus(st)) return;        // the link is down: try again on the next pass
    if (st.i2c_busy) {
        if (now - t_sent < 50) return;
        s_errors++;                           // stuck: give up on this batch
        phase = IDLE;
        return;
    }
    bool ok = !st.i2c_nack && !st.i2c_overflow;
    if (!ok) s_errors++;
    if (phase == WAIT_RELAYS) {
        s_present[0] = ok;
        State a = applied();
        if (ok) s_applied = (s_applied & ~0xFFFFu) | sending.relays;
        if (!full && (sending.att == a.att || !s_present[1])) { phase = IDLE; return; }
        writeAtt(sending.att);
        t_sent = now;
        phase = WAIT_ATT;
        return;
    }
    s_present[1] = ok;
    if (ok) s_applied = (s_applied & 0xFFFFu) | (uint32_t)sending.att << 16;
    phase = IDLE;
}
}
