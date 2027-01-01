#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>

struct FpgaStatus {
    bool     valid;      // magic byte matched
    uint8_t  version;
    uint16_t level;      // panorama FIFO fill (I/Q pairs)
    uint8_t  ch_level;   // channel FIFO fill (saturates at 255)
    bool     pll_lock;
    bool     drdy;
    bool     overflow;   // a FIFO overflowed since last clear (channel or panorama)
    bool     ch_overflow;
    bool     overrange;  // ADC OTR seen since last clear
    bool     test_tone;
    bool     i2c_busy;   // I2C master: commands queued or the bus active
    bool     i2c_nack;   // a byte of the current batch was not acknowledged
    bool     i2c_overflow;
    uint8_t  raw[6];     // raw status bytes, for link diagnostics
};

// Quad-SPI link to the Tang Nano 20K DDC.
namespace fpga {
bool begin();
void writeReg(uint8_t addr, uint32_t value);
bool readStatus(FpgaStatus &st);
bool dataReady();
// Wait (up to timeout_ms) for DRDY and confirm over SPI that the channel FIFO holds
// a block; st gets the status read (with the panorama level). False on timeout.
bool waitChannel(uint32_t timeout_ms, FpgaStatus &st);
// Read FPGA_CH_BLOCK channel samples (48 kS/s), complex floats, full scale = 1.0:
// wide = after the CIC (blanker, FT8, recording), filt = the same samples through
// the channel FIR (demodulator)
void readChannel(float *wide, float *filt);
// WFM channel (FPGA register CH_MODE): the FPGA filters at 240 kS/s and demodulates;
// readChannel then returns {audio, carrier magnitude} in wide and the RDS subcarrier
// (mixed down from 57 kHz, complex) in filt, full scale 2^23 = 1.0
void setWfm(bool on);
// Channel FIR taps (h[k] multiplies x[n-k], Q1.15 << shift): written into the
// FPGA's shadow bank in one transaction, then swapped in between two samples
void writeTaps(const int16_t *re, const int16_t *im, int n, int shift);
// Panorama, FPGA_BLOCK pairs, split so the DSP can work meanwhile: startPan queues
// the DMA read, finishPan waits for it and converts. Any other call on the link
// first waits for a queued read to complete.
void startPan();
void finishPan(float *iq);
// NCO word for hz (any Nyquist zone); corrects for the ADC clock error set with setPpm (positive =
// the oscillator runs fast)
uint32_t frequencyWord(double hz);
void setPpm(float ppm);
// FPGA free-running cycle counters (24 bit): 27 MHz crystal and ADC clock
void ffStats(uint32_t &blocks, uint32_t &words, int16_t start[8]);
bool readClocks(uint32_t &c27, uint32_t &cadc);
// wideband impulse blanker: level 0 (off)..3 -> register; its counters (24 bit,
// wrapping): impulses and blanked ADC samples
void setBlanker(int level);
bool readBlanker(uint32_t &impulses, uint32_t &samples);
// ADC level over the last 68 ms window: largest |code| (0..2048), samples within 32
// codes of full scale, window counter. False with an FPGA that does not measure it.
struct AdcLevel { uint8_t seq; uint16_t peak; uint32_t clip; };
bool readLevel(AdcLevel &l);
// debug: FPGA_RAW_N consecutive raw ADC codes (12 bit, the pins as captured)
void readRaw(uint16_t *codes);
// debug: blocks read, timeouts, first 12 raw bytes of the last block
void debugInfo(uint32_t &blocks, uint32_t &timeouts, uint8_t raw[12]);
// Configuration flash of the Tang Nano (the FPGA bitstream), through the FPGA:
// flashOpen connects the link to the flash (FPGA register 0x7F), flashCmd sends one
// flash command (1-bit SPI: command, optional 24-bit address, then either up to 256
// bytes out or up to 256 bytes in), flashClose gives the link back. Nothing else may
// use the link in between (radio::pauseLink).
// I2C write transaction (address byte first, at most 96 bytes) queued in the FPGA's
// I2C master; check status i2c_busy / i2c_nack afterwards. A batch is everything
// queued while the master was idle: the NACK flag covers the whole batch.
void i2cWrite(const uint8_t *bytes, int n);
bool flashOpen();
bool flashCmd(uint8_t cmd, bool with_addr, uint32_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx);
void flashClose();
}
