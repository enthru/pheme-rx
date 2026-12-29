#pragma once
// "To the computer" mode: the ESP32-S3's USB port becomes a composite device
//   - USB audio (UAC1, no driver needed): stereo 16 bit 48 kHz input ("microphone")
//       AUDIO mode: the demodulated audio (after the AGC, before the volume) on both channels
//       I/Q mode:   the receive channel, I left, Q right (for SDR programs)
//   - a serial port with CAT in the Kenwood TS-2000 protocol (FA, MD, IF, ID, SM, AG ...)
// or, in DISK mode, a card reader: the microSD card as a USB disk (mass storage). The
// receiver itself then leaves the card alone (no recording, no FPGA update).
// The same USB port carries the built-in USB-Serial-JTAG (flashing, console). While this
// mode runs, that is gone: switch the mode off in SETTINGS (reboots) to flash again, or
// hold BOOT while pressing RESET (ROM download mode).
#include <stdint.h>

namespace usbmode {
enum Mode : uint8_t { OFF = 0, AUDIO = 1, IQ = 2, DISK = 3 };

// Start the USB device (once, at boot). test_s > 0: reboot after that many seconds
// (console test without touching the screen).
bool begin(Mode m, uint32_t test_s = 0);
Mode mode();
void restart();                // esp_restart() that gives the port back to USB-Serial-JTAG
bool active();
bool hostConnected();          // configured by a host
bool streaming();              // the host is reading audio
bool diskOk();                 // DISK: the card is there and was initialised
uint32_t underruns();

// producer side, DSP task: n stereo frames (int16 L, R)
void push(const int16_t *lr, int n);

// CAT: called from the UI loop; tune() is how the UI moves the frequency
void loop(void (*tune)(double hz), float smeter_cal);
}
