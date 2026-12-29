#pragma once
// ADC self test on raw code captures (FPGA register 0x09 / SPI 0x22): data lines
// (stuck, shorted to a neighbour, a swapped pair), symmetry of the input, and the
// quality of a test tone. Pure computation: fed from the UI, testable on the host.
#include <stdint.h>

namespace selftest {

enum LineState : uint8_t { LINE_UNCHECKED, LINE_ACTIVE, LINE_OK };   // red, yellow, green

struct Result {
    uint32_t captures;          // fed since reset
    LineState line[12];         // D0..D11 (sticky since reset)
    // a pair of data lines that looks swapped (a tone is needed), -1 = none
    int8_t swap_a, swap_b;
    float swap_gain_db;         // SINAD gained by swapping them back
    // input symmetry (averaged over the recent captures)
    float dc;                   // working point, LSB from mid-scale
    float peak_pos, peak_neg;   // largest excursions above / below it, LSB
    float asym_pct;             // (pos - neg) / mean of the two, %
    float noise_lsb;            // rms without the tone (and its 2nd, 3rd harmonics)
    bool clip;                  // the last capture hit code 0 or 4095
    // the strongest tone, if there is one
    bool tone;
    double tone_hz;
    float tone_dbfs;            // amplitude relative to a full-scale sine
    float sinad_db, h2_dbc, h3_dbc;
};

void reset();
// n codes (12 bit, offset binary, the pins as captured), sampled at fs
void feed(const uint16_t *codes, int n, double fs);
const Result &result();

}
