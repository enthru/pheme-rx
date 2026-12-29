#pragma once
#include <stdint.h>
#include "dsp.h"
#include "fpga_link.h"

#define SPEC_N 1024     // spectrum points across the screen
#define ZOOM_MAX 16     // panorama zoom 1..16: 480..30 kHz (FPGA decimation 128..2048)

#define BW_CUSTOM 0xFF

struct RadioSettings {
    double   freq;       // tuned frequency, Hz
    double   center;     // FPGA NCO frequency (centre of the 240 kHz span), Hz
    Mode     mode;
    uint8_t  bw_idx;     // index into bandwidthPresets(mode); BW_CUSTOM when bw_hz is none of them
    uint32_t bw_hz;      // channel filter width, Hz (bandwidthRange)
    int16_t  shift;      // passband shift, Hz (SSB, CW)
    uint8_t  volume;     // 0..30
    bool     test_tone;
    Agc      agc;        // AGC speed (AGC_OFF: fixed gain)
    uint8_t  agc_gain;   // AGC maximum gain / fixed gain, dB
    uint8_t  nr;         // noise reduction 0 (off)..3
    uint8_t  nb;         // wideband impulse blanker in the FPGA, 0 (off)..3
    bool     ar;         // second impulse blanker on the ESP32 (LPC/AR interpolation)
    bool     notch;      // automatic notch (SSB, AM)
    uint8_t  sql;        // squelch 0 (off)..3
};

namespace radio {
bool begin(const RadioSettings &initial);
RadioSettings settings();
void setFrequency(double hz);
// Set tuned frequency and span centre together (used when dragging the panorama).
void setTuning(double freq, double center);
void setMode(Mode m);
void setBandwidthIndex(uint8_t idx);   // a preset
void setBandwidthHz(uint32_t hz);       // any width in bandwidthRange (rounded to its step)
void setShift(int hz);                 // passband shift, limited per mode
void setVolume(int v);         // also clears mute
void setMute(bool on);        // speaker only: recording and USB audio are not muted
bool muted();
void setTestTone(bool on);
void setAgc(Agc a);
void setAgcGain(int db);
void setNr(int level);        // 0..3
void setNb(int level);        // 0..3, FPGA
void setAr(bool on);          // ESP32 AR blanker
// per second: FPGA blanker impulses and blanked ADC samples, AR repaired samples
void blankerStats(uint32_t &impulses, uint32_t &samples, uint32_t &ar_repaired);
void setNotch(bool on);
void setSquelch(int level);   // 0..3
int  notches();               // tones being notched now
bool samLocked();             // SAM: carrier PLL locked
float samOffsetHz();          // SAM: carrier offset from the tuned frequency
bool squelchOpen();
bool signalPresent(int level);
float squelchMetric();          // NFM: noise dB; else dB over the floor   // squelch level 1..3 would open now (scanner)
float agcGainDb();            // gain the AGC applies right now, dB
struct AudioStats {
    uint32_t fill;               // frames waiting in the audio ring (target 1536)
    float    ppm;                // resampler correction, FPGA vs ESP32 audio clock
    uint32_t underruns, overruns;
    double   i2s_hz, iq_hz;      // measured since the previous call (iq: channel, 48k)
    uint32_t gap_max_us;         // longest single i2s_write since the previous call
    uint32_t bursts;             // 1 ms blocks with a >3 dB broadband energy jump
    uint32_t impulses;           // I/Q samples with a jump >20 dB above the usual (diagnostics)
    float    imp_peak_db;        // largest such jump since the previous call, dB
};
AudioStats audioStats();   // for the 1 s log: resets the peaks and the rate measurement
uint32_t audioUnderruns();
// FPGA clocks measured against the ESP32 timer (MHz, 0 until known)
void clockMHz(double &f27, double &fadc);
void setCtrlXor(uint32_t bits);   // debug: flip CTRL bits (console command c<hex>)
uint32_t ctrlXor();
// debug/tuning: FPGA blanker threshold and hold set directly (thr 0 = back to the
// level from the menu)
void setBlankerRaw(int thr, int hold);
// debug: FPGA_RAW_N raw ADC codes into codes (done by the radio task); false on timeout
bool captureRaw(uint16_t *codes, uint32_t timeout_ms);
// FPGA update: the DSP task stops using the FPGA link (true once it has), and starts
// again with all registers rewritten (on = false)
bool pauseLink(bool on, uint32_t timeout_ms = 500);
float bandwidthHz();

// Panorama zoom (1, 2, 4, 8, 16): the screen shows PAN_FS / zoom (2 = 240 kHz). Changing it recentres
// the span on the tuned frequency; free tuning scrolls at 40 % of the shown span.
void setZoom(int z);
int zoom();
// Spectrum: returns true and fills SPEC_N complex samples when a fresh capture is
// ready; *zoom and *center are the zoom and span centre it was captured at.
bool takeSpectrum(float *dst, int *zoom, double *center);

float signalDb();
// Frequency calibration: ADC oscillator error in ppm (positive = runs fast);
// the NCOs are reprogrammed at once.
void setPpm(float ppm);
float ppm();
// Carrier offset in the channel, Hz, averaged over ~1 s: where the strongest
// signal within +-6 kHz of the tuned frequency sits relative to it (CW: relative to
// the pitch). NAN for the first second after a retune or a ppm change.
// For calibration against a known carrier. carrierDb: its level, dBFS.
float carrierOffsetHz();
float carrierDb();
FpgaStatus status();          // last status read (flags accumulate between reads)
bool linkOk();
uint32_t droppedBlocks();
float dspLoad();
struct LinkDiag {
    uint8_t  raw[6];         // last status bytes: expect A5 01 0x xx flags 00
    uint32_t st_reads, st_errors;
    float    iq_bad;         // test tone on: share of samples whose |z| is off by >20 %
    float    iq_mag;         // test tone on: rms |z| (expect ~0.22)
    uint32_t ph_glitch;      // test tone on: phase steps off by >0.2 rad (repeated/lost samples)
    int16_t  ph_pos[8];      // index in the block of the last glitches
    float    ph_step[8];     // their phase step / expected step
};
LinkDiag linkDiag();
}
