#pragma once
// ---------------------------------------------------------------------------
// Pheme-RX hardware configuration
// ---------------------------------------------------------------------------

// ---- FPGA link (Tang Nano 20K), quad SPI on SPI3 ----
#define PIN_FPGA_SCK    9    // -> FPGA pin 76 (GPIO5 carries the board's battery divider)
#define PIN_FPGA_D0     6    // -> FPGA pin 42 (MOSI)
#define PIN_FPGA_D1     7    // -> FPGA pin 41 (MISO)
#define PIN_FPGA_D2     15   // -> FPGA pin 48
#define PIN_FPGA_D3     16   // -> FPGA pin 71
#define PIN_FPGA_CS     44   // -> FPGA pin 86 (U0RXD: an input at boot)
#define PIN_FPGA_DRDY   14   // <- FPGA pin 72
#define FPGA_SPI_HZ     10000000

// ---- optional rotary encoder (leave unconnected if not used) ----
#define USE_ENCODER     1
#define PIN_ENC_A       17
#define PIN_ENC_B       18
#define PIN_ENC_BTN     46

// ---- display: NV3041A over QSPI ----
#define PIN_LCD_CS      45
#define PIN_LCD_SCK     47
#define PIN_LCD_D0      21
#define PIN_LCD_D1      48
#define PIN_LCD_D2      40
#define PIN_LCD_D3      39
#define PIN_LCD_BL      1
#define LCD_W           480
#define LCD_H           272

// ---- touch: GT911 ----
#define PIN_TP_SDA      8
#define PIN_TP_SCL      4
#define PIN_TP_INT      3
#define PIN_TP_RST      38
#define TOUCH_SWAP_XY   0
#define TOUCH_FLIP_X    0
#define TOUCH_FLIP_Y    0

// ---- audio: on-board I2S amplifier ----
#define PIN_I2S_BCLK    42
#define PIN_I2S_LRCK    2
#define PIN_I2S_DOUT    41
// Amplifier enable (optional mod): GPIO43 -> NS4168 CTRL (U4 pin 1), 47k CTRL -> GND.
// Driven high (right channel) once I2S runs; while the ESP32 is off the 47k holds CTRL
// below 0.4 V (shutdown), so the IP5306's pulses on VOUT no longer click the speaker.
// Harmless without the mod. -1 = not used.
#define PIN_AMP_EN      43

// ---- microSD slot of the display board (SDMMC, 1-bit mode) ----
#define PIN_SD_CLK      12
#define PIN_SD_CMD      11   // SPI MOSI on the slot
#define PIN_SD_D0       13   // SPI MISO
#define PIN_SD_D3       10   // SPI CS: held high (SD mode)

// ---- board button (BOOT, GPIO0): long press = screenshot to the card ----
#define PIN_BOOT_BTN    0

// Battery gauge (battery.*): the board's own divider, BAT -> R26 -> R25 0R -> GPIO5,
// R27 100k to GND. The schematic says 33k for R26, but our board measures 1.70
// (4.194 V at U2, 2.46 V on the pin; measure at the board, not at the cell: holder
// wires can drop a few hundred mV). -1 turns the gauge off.
#define PIN_BAT_ADC     5
#define BAT_DIVIDER     1.70f

// ---- signal chain (must match the FPGA build) ----
#define ADC_FS          61440000.0     // external oscillator -> AD9226 CLK and FPGA pin 56
#define PAN_FS          480000.0       // panorama at zoom 1: ADC_FS / 128; zoom z (1..16) gives PAN_FS / z
#define FPGA_BLOCK      256            // panorama I/Q pairs per SPI read
#define FPGA_CH_BLOCK   64             // channel I/Q pairs per SPI read (= FPGA DRDY_LEVEL)
#define AUDIO_FS        48000          // receive channel from the FPGA: ADC_FS / 1280
#define FPGA_VERSION    0x08
#define FREQ_MIN        10000.0        // tuning range, Hz: above 30.72 MHz the higher Nyquist
#define FREQ_MAX        275000000.0    // zones (needs a band-pass filter for the zone instead of the LPF: RF front-end board)

// ---- S-meter calibration: dBm at the antenna = channel power in dBFS + this ----
// 0 dBFS (ADC full-scale sine, 2 Vpp = +10 dBm) shows up as about -7 dBFS in a
// channel, so with no gain in front of the AD9226 the offset is about +17 dB.
// Adjust with a signal generator (subtract the gain of any LNA).
#define SMETER_CAL_DB   17.0f

// ---- FPGA control register bits ----
#define FPGA_REG_NCO    0x01
#define FPGA_REG_CTRL   0x02
#define FPGA_REG_TEST   0x03
#define FPGA_REG_CH     0x04           // receive channel NCO
#define FPGA_REG_ZOOM   0x05           // panorama decimation 256 << n
#define FPGA_REG_FIR_CTRL 0x06         // channel FIR: tap address, shift, commit
#define FPGA_REG_FIR_TAP  0x07         // channel FIR taps, burst
#define FPGA_REG_NB     0x08           // wideband impulse blanker: threshold, hold
#define FPGA_REG_RAW    0x09           // debug: capture 4096 raw ADC codes (read with cmd 0x22)
#define FPGA_REG_CH_MODE 0x0A          // [0] WFM: channel at 240 kS/s, demodulated in the FPGA
#define FPGA_REG_I2C    0x0B           // I2C master command word (RF front-end board), see fpga/src/i2c_master.v
#define FPGA_REG_FLASH  0x7F           // FPGA_FLASH_MAGIC: link -> configuration flash; anything else: back
#define FPGA_FLASH_MAGIC 0x464C5348u   // "FLSH"
#define FPGA_FLASH_HZ   2000000        // SPI clock through the flash bridge
#define FPGA_RAW_N      4096
#define CTRL_BITREV     (1u << 0)      // AD9226 module wired with reversed bit order
#define CTRL_TESTTONE   (1u << 1)
#define CTRL_TWOS       (1u << 2)
#define CTRL_DITHER     (1u << 3)
#define CTRL_OTR_EN     (1u << 4)      // AD9226 OTR wired to FPGA pin 80
#define CTRL_CAPT_NEG   (1u << 5)      // capture ADC data on the falling clock edge
#define CTRL_LEDS_OFF   (1u << 6)      // Tang Nano LEDs off
#define CTRL_CLEAR      (1u << 7)

// Set CTRL_BITREV here if the module's D0 label turns out to be the MSB.
// Add CTRL_CAPT_NEG if the spectrum shows bit errors (spurs, clicks) with long wires.
#define FPGA_CTRL_DEFAULT  (CTRL_DITHER | CTRL_OTR_EN)
