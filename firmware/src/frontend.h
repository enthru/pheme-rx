#pragma once
#include <stdint.h>
#include <stdbool.h>

// RF front-end board (hardware/rf_frontend): relays and the PE4312 attenuator behind
// two PCA9555 on the FPGA's I2C master. Without the board nothing answers and the
// receiver works as before; the board is looked for again every second.
namespace frontend {

// relay channels = PCA9555 0x20 port bits (port 0 = bits 0..7, port 1 = bits 8..15), 1 = on
enum : uint16_t {
    R_VHF   = 1u << 0,    // HF/VHF split relays + LNA2 power
    R_MW    = 1u << 1,    // 1.8 MHz high-pass (MW broadcast) in the HF path
    R_HFA   = 1u << 2,    // HF amplifier in the path (bypass relays + power)
    R_NOTCH = 1u << 3,    // FM broadcast notch in the VHF path
    R_F7    = 1u << 4,
    R_F1    = 1u << 5,
    R_F2    = 1u << 6,
    R_F3    = 1u << 7,
    R_F4    = 1u << 8,
    R_F5    = 1u << 9,
    R_F6    = 1u << 10,
    R_LNA1  = 1u << 11,   // VHF LNA1 in the path (bypass relays + power)
    R_F8    = 1u << 12,
    R_BANK  = R_F1 | R_F2 | R_F3 | R_F4 | R_F5 | R_F6 | R_F7 | R_F8,
};
extern const uint16_t BANK[8];   // F1..F8

// what is fitted on a bank place and the band AUTO picks it for (Hz); set on the
// FE FILTERS page and kept in NVS, the defaults are the README's filters
struct Filter {
    uint32_t lo, hi;
    bool fitted;
};
Filter filter(int place);        // place 0..7 = F1..F8
Filter filterDefault(int place);
void setFilter(int place, Filter f);   // saved
void loadFilters();              // from NVS, once at start

struct State {
    uint16_t relays;
    uint8_t  att;                // attenuator, 0.5 dB steps (0..63)
    bool operator==(const State &o) const { return relays == o.relays && att == o.att; }
    bool operator!=(const State &o) const { return !(*this == o); }
};

// AUTO's own settings (saved by the UI): the attenuator, the HF amplifier on the HF
// path, LNA1 on the VHF path
void setAutoAtt(uint8_t att);    // 0.5 dB steps (0..63)
uint8_t autoAtt();
void setHfAmp(bool on);          // default off
bool hfAmp();
void setLna(bool on);            // default on
bool lna();

// AUTO GAIN (saved by the UI, default off): in AUTO the attenuator and the amplifier of
// the path follow the ADC peak, each path (HF, VHF) keeps its own; the settings above
// stay as they were. autoGainOff() ends it and takes what it had set as the settings.
void setAutoGain(bool on);
bool autoGain();
void autoGainOff(double hz);

// the ADC level of the last window (FPGA peak detector; without it nothing is known)
bool levelKnown();
float levelPeakDb();             // largest |code|, dBFS
uint32_t levelClip();            // samples near full scale in the window

// nominal gains of the amplifiers (datasheet, the path around them not counted)
static const float G_HFA = 20, G_LNA1 = 24, G_LNA2 = 20;
// what the board adds in front of the ADC as it is set now, over no board: amplifiers
// minus the attenuator (only the chips that answered); the S-meter takes it off
float gainDb();

// what AUTO switches in for a frequency: path, notch, LNA1 when on, the fitted bank
// filter covering it (the lowest place when two cover it; none: no filter); on HF the
// MW high-pass above 1.8 MHz and the HF amplifier when on; the attenuator as set
State autoState(double hz);

// MANUAL: the relays and the attenuator as set here, AUTO stays out of it (not saved:
// a reboot comes back in AUTO)
void setManual(bool on);
bool manual();
void setManualState(State s);
State manualState();

State applied();                 // last state written to the board
bool present(int chip);          // 0 = PCA9555 0x20 (relays), 1 = 0x21 (attenuator) answered
uint32_t errors();               // batches with a NACK or a timeout since boot

// DSP task, every pass: writes the board when the state changes and once a second
void poll(double freq);
}
