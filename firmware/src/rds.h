#pragma once
// RDS decoder (WFM): the FPGA mixes the 57 kHz subcarrier down and delivers it as a
// complex 48 kS/s stream next to the audio. Here:
//   low-pass +-3.2 kHz, /4 -> 12 kS/s -> Costas loop (BPSK carrier) -> biphase matched
//   filter + symbol clock (1187.5 bit/s, early-late) -> differential decoding ->
//   block sync (26-bit blocks, offset words A B C C' D, single-bit correction) ->
//   groups 0A/0B (PS), 2A/2B (radiotext), 4A (clock time), PI and PTY.
#include <stdint.h>

namespace rds {

struct Info {
    bool     synced;        // block sync held
    uint16_t pi;            // programme identification, 0 = none yet
    uint8_t  pty;           // programme type 0..31
    char     ps[9];         // programme service name, 8 chars ("" until all four segments came)
    char     rt[65];        // radiotext, trailing spaces trimmed ("" = none)
    uint32_t blocks_ok, blocks_bad;   // since the last reset
};

void reset();                          // retune, mode change: forget the station
// n complex samples (interleaved), the RDS subcarrier at 0 Hz, 48 kS/s, any scale
void feed(const float *iq, int n);
Info info();                           // snapshot, safe from another task
// Clock time from group 4A: true once per new CT, utc = Unix seconds at the
// minute the group announced (RDS sends it at the start of that minute)
bool takeTime(int64_t &utc);
const char *ptyName(uint8_t pty);      // RDS (European) programme type, short

} // namespace rds
