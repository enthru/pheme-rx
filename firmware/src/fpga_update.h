#pragma once
// FPGA update from the microSD card: FPGA_UPDATE_FILE (the sdr_top.fs of the FPGA
// build, as it is) is checked, written into the Tang Nano's configuration flash
// through the FPGA (fpga::flashOpen) and read back. The FPGA keeps running the old
// design until it is powered off: a failed write can simply be repeated; if the
// power goes off with a broken image, only the USB cable to the Tang helps.
#include <stdint.h>

#define FPGA_UPDATE_FILE "/sdr_top.fs"

namespace fpgaupd {
enum Stage { IDLE, LOADING, ERASING, WRITING, VERIFYING, DONE, FAILED };
struct State {
    Stage    stage;
    uint32_t done, total;       // bytes of the current stage
    uint32_t jedec;             // flash ID (manufacturer, type, capacity), 0 until read
    bool     touched;           // the flash was erased: the image there is now broken until written
    char     msg[64];           // error, or the image size when done
};
bool start();                   // false if already running
State state();
bool busy();
}
