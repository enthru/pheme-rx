#pragma once
// Recording to the microSD card of the display board (SDMMC, 1-bit):
//   audio: demodulated audio after the AGC (volume does not matter), WAV 16-bit mono 48 kHz
//   I/Q:   the receive channel, WAV 24-bit stereo 48 kHz (I left, Q right), with an
//          "auxi" chunk (centre frequency, start/stop time) as read by HDSDR, SDR# ...
//   screenshots: BMP 480x272, 16 bit
// Files go to /PHEME, named <UTC date>_<time>Z_<Hz>Hz_<kind>, e.g.
//   20261228_142501Z_14074000Hz_USB.wav, 20261228_142501Z_14073300Hz_IQ.wav
// The DSP task only copies into ring buffers in PSRAM; a writer task does the card I/O,
// so a slow card never stalls the radio (if a ring fills up, data is dropped and counted).
#include <stdint.h>

namespace rec {
bool begin();
// Start / stop a recording. Mounts the card on first use. false: no card / error
// (see status().error).
bool setAudio(bool on);
bool setIq(bool on);
// Screenshot of a 480x272 RGB565 frame (copied at once, written in the background).
bool screenshot(const uint16_t *fb, int w, int h);

struct Status {
    bool     card;              // mounted
    uint64_t free_bytes, total_bytes;
    bool     audio, iq;         // recording
    uint32_t audio_bytes, iq_bytes;
    uint32_t audio_ms, iq_ms;   // length of the current file
    uint32_t dropped;           // bytes lost because the card was too slow
    uint32_t wmax_us;           // longest single card write
    char     audio_name[64], iq_name[64];
    char     last_shot[64];
    char     error[48];
};
Status status();
bool active();                  // audio or I/Q recording
bool mountCard();               // for reading files (FPGA update); the card is at /sdcard, SD_MMC
void debugFile(const char *name);   // console: list /PHEME (empty name) or hex-dump a file

// producer side, DSP task
void pushAudio(const int16_t *mono, int n);
// iq: n interleaved I/Q pairs, full scale 1.0; center_hz: channel centre frequency
void pushIq(const float *iq, int n, double center_hz);
// mode name for audio file names ("USB", "AM", ...)
void setModeName(const char *m);
void setFrequency(double hz);   // tuned frequency for audio file names
}
