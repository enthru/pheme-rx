#include "frontend.h"
#include "fpga_link.h"
#include "config.h"
#include <Arduino.h>

namespace frontend {

const uint16_t BANK[8] = {R_F1, R_F2, R_F3, R_F4, R_F5, R_F6, R_F7, R_F8};

// default bank filters (hardware/rf_frontend/README.md): place -> band, Hz
static const struct { uint16_t bit; double lo, hi; } s_bands[] = {
    {R_F1,  50.0e6,  54.0e6},
    {R_F2,  66.0e6,  74.0e6},
    {R_F3,  87.5e6, 108.0e6},
    {R_F4, 108.0e6, 118.0e6},
    {R_F5, 118.0e6, 138.0e6},
    {R_F7, 144.0e6, 146.0e6},
    {R_F6, 156.0e6, 162.0e6},
    {R_F8, 243.0e6, 270.0e6},
};

static const uint8_t PCA_RELAYS = 0x20, PCA_ATT = 0x21;
// PCA9555 0x21 port 0: PE4312 serial lines
static const uint8_t ATT_DATA = 1 << 0, ATT_CLK = 1 << 1, ATT_LE = 1 << 2;

State autoState(double hz)
{
    State s = {0, 0};
    if (hz < ADC_FS / 2) {
        if (hz >= 1.8e6) s.relays |= R_MW;
        return s;
    }
    s.relays = R_VHF | R_LNA1;
    if (hz < 86.0e6 || hz > 110.0e6) s.relays |= R_NOTCH;
    for (auto &b : s_bands)
        if (hz >= b.lo && hz <= b.hi) { s.relays |= b.bit; break; }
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
