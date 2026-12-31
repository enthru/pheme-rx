# Pheme-RX — a compact modular HF SDR receiver

<p align="center"><img src="logo.png" alt="Pheme-RX" width="480"></p>

**Tang Nano 20K + AD9226 + Guition JC4827W543 (ESP32-S3, 4.3" touch screen)**

📖 [User guide](user-guide.en.md) · [Technical description](technical.en.md) · [wiring diagram](wiring.svg) · [Русский](../README.md)

> This project was thrown together quickly, purely for fun, from modules that were already at hand, and its code was written with heavy use of LLMs. So no complaints about the circuit design or the code quality, please: they are what they are. For the best reception the receiver really needs an analog front end: band-pass filters per band and an LNA ([a separate board](../hardware/rf_frontend/README.en.md)), as well as good shielding of some modules and components. The quality of the digital lines from the ADC to the FPGA and of the clock line matters a lot.

A direct-sampling receiver for 0.01–30 MHz, and with a band-pass filter higher, in the upper Nyquist zones (up to 275 MHz: 6 m, FM broadcast, air band, 2 m, SATCOM). AM, SAM, LSB, USB, CW, NFM, WFM with RDS and an FT8 decoder, a panorama up to 480 kHz wide with waterfall, recording to microSD, USB sound card and CAT.

```
antenna ─► 30 MHz LPF ─► AD9226 (12 bit, 61.44 MS/s, external oscillator)
                              │ 12 bits parallel + CLK
                              ▼
  Tang Nano 20K:  impulse blanker ─┬─► NCO ─► mixer ─► CIC ─► FIR /2 ─► panorama 480…30 kS/s
                                   └─► NCO ─► mixer ─► CIC /1280 ─► channel FIR (127 taps) ─► channel 48 kS/s
                                                 WFM: CIC /256 ─► channel FIR ─► FM detector ─► audio 48 kS/s
                              │ quad SPI, 10 MHz, both streams ≈ 16 Mbit/s
                              ▼
  ESP32-S3:  channel ─► demodulator ─► notch ─► NR ─► AGC ─► I2S ─► speaker
             panorama ─► FFT 1024 ─► spectrum + waterfall (480×272)
```

This page is how to build and start it. How to use it is in the [user guide](user-guide.en.md); how it works inside, in the [technical description](technical.en.md).

## Why this way

* **61.44 MHz to the ADC** from an external low-noise oscillator, which clocks both the AD9226 and the FPGA (pin 56). Nyquist is 30.72 MHz, so almost all of HF fits; 10 m needs a steep low-pass filter.
* **A 240 kHz panorama** (61.44 MHz / 256) gives exactly 500 Hz per pixel on a 480-pixel screen. The audio channel is 61.44 MHz / 1280 = 48 kHz, also an integer ratio.
* **Quad SPI at 10 MHz** carries 40 Mbit/s; both streams (panorama and channel) take about 16 Mbit/s. The half period is 50 ns, so the ESP32's GPIO-matrix delays do not matter.

## What you need

| Item | Purpose |
|---|---|
| Sipeed **Tang Nano 20K** | FPGA: digital down-conversion |
| **AD9226** module (12 bit, up to 65 MS/s) | ADC |
| Guition **JC4827W543** (ESP32-S3, 4.3" screen) | demodulation, display, audio |
| **61.44 MHz crystal oscillator** with about 1 ps jitter | ADC and FPGA clock (see "Analog front end") |
| **30 MHz low-pass filter** (7th order, ready-made or home-built) | mandatory at the input |
| 4–8 Ω speaker, 1 W or more | audio |
| optional: 15–20 dB LNA, rotary encoder, 1S Li-ion cell, microSD card, band-pass filters | gain on the upper bands / in the higher Nyquist zones, tuning knob, battery operation, recording, filtering per band / Nyquist zone |
| optional: [front-end board](../hardware/rf_frontend/README.en.md) | attenuator, LPF and amplifier for HF, LNAs and 8 band-pass filters for VHF, switched over I2C |

## Wiring

![Wiring](wiring.svg)

Tang Nano 20K pinout, top view, USB on the left:

![Tang Nano 20K pinout](tang_pinout.en.svg)

All signals are 3.3 V, and all Tang Nano 20K header banks are 3.3 V too. **The grounds of all three boards must be connected. The quality of the ground wiring is important.**
5 V for the other boards when running from the battery can be taken from a pin of the converter (I soldered to capacitor C26).

### AD9226 → Tang Nano 20K

| AD9226 | Tang Nano 20K | Note |
|---|---|---|
| D11 (BIT1, MSB) | 73 | |
| D10 | 74 | |
| D9 | 75 | |
| D8 | 85 | a line of the Tang Nano's microSD slot: **keep the slot empty** |
| D7 | 77 | |
| D6 | 27 | |
| D5 | 28 | |
| D4 | 25 | on our module: the BIT9 pad |
| D3 | 26 | on our module: the BIT8 pad |
| D2 | 29 | |
| D1 | 30 | |
| D0 (BIT12, LSB) | 31 | |
| OTR | 80 | microSD slot line, keep the slot empty |
| CLK | 56 | from the 61.44 MHz oscillator; **the same wire goes to pin 56** of the Tang Nano |
| GND | GND | several wires, one next to CLK |
| +5V | 5V | module supply |

Keep the ADC wires as short as possible (≤ 10 cm), CLK above all. Run a separate GND wire next to CLK.

### Tang Nano 20K ↔ JC4827W543

| Signal | Tang Nano 20K | ESP32-S3 | Direction |
|---|---|---|---|
| SCK | 76 | **GPIO9** | ESP → FPGA |
| IO0 / MOSI | 42 | GPIO6 | both |
| IO1 / MISO | 41 | GPIO7 | FPGA → ESP |
| IO2 | 48 | GPIO15 | FPGA → ESP |
| IO3 | **71** | GPIO16 | FPGA → ESP |
| CS | 86 | **GPIO44** | ESP → FPGA |
| DRDY | 72 | GPIO14 | FPGA → ESP |
| GND | GND | GND | |
| 5V | 5V | 5V | needed for battery power: the display board powers the Tang Nano |

### Encoder (optional)

A → GPIO17, B → GPIO18, button → GPIO46, common → GND. Internal pull-ups. Without an encoder, just leave it out.

### Speaker

Into the speaker connector of the display board. The amplifier output is bridged: **never connect either speaker wire to GND.**

Optional, so that a switched-off board on battery does not click in the speaker: a wire from **GPIO43** (TX of the UART connector) to pin 1 of the amplifier U4 (CTRL), and a **47 kΩ** resistor from that pin to GND. The firmware turns the amplifier on itself; without the mod everything works as usual.

### Power and battery

* Each board can be powered from its own USB-C, or one from the other through the 5V pins.
* On the go: a 1S Li-ion cell on the display board's BAT connector (the board charges it from USB), everything else through a separate boost DC-DC. On battery the board is switched on with a short press of **SW1** next to the BAT connector.
* Switched off, the board still draws about 1.2 mA from the battery. If the receiver sits unused for long, unplug the cell or fit a switch in the BAT+ line.
* The battery gauge works out of the box: the battery voltage divider is already on the board, on GPIO5.

## Analog front end

* **A low-pass filter at about 30 MHz at the input is mandatory** for HF. Without it everything above 30.72 MHz folds into HF. The FM broadcast band is the worst: 100 MHz, for example, lands on 122.88 − 100 = 22.88 MHz.
* **Above 30.72 MHz** the receiver works in the higher Nyquist zones (a zone is a 30.72 MHz wide band: 30.72–61.44, 61.44–92.16, 92.16–122.88, 122.88–153.6 MHz). Instead of the LPF it needs a band-pass filter for its segment that suppresses everything else, HF included: otherwise HF and the segment land on top of each other. For example, 2 m (144–146 MHz) lands on 21.12–23.12 MHz, 6 m on 11.44–7.44 MHz. The FM broadcast band crosses the 92.16 MHz boundary and its halves overlap (90.0 MHz lands where 94.32 does): it needs two filters, 87.5–92 and 92.3–108 MHz. Nothing has to be set: the receiver accounts for the zone itself.
* The higher zones need a **low-noise 20–30 dB LNA** (after the filter): the AD9226's own noise is about −134 dBm/Hz, and on VHF the band noise does not cover it. The SNR limit from 1 ps of clock jitter is about 64 dB at 100 MHz and 61 dB at 145 MHz.
* For weak amateur signals a 15–20 dB wideband LNA after the LPF helps. With a long wire, broadcast and strong amateur stations are fine without it.
* **The 61.44 MHz clock must be clean, with minimal jitter.** Jitter turns into phase noise, the more so the higher the frequency: 1 ps limits the SNR at 30 MHz to about 74 dB, 3 ps to 65 dB, worse than the ADC itself. Use a crystal oscillator with about 1 ps of jitter or less, not a PLL or a divider from something noisy. Keep the wire from the oscillator to the AD9226 as short as possible, with GND next to it.
* The usual AD9226 module has an AD8138 differential driver with resistor-set gain and no separate LNA.
* USB traffic, microSD card access, screen drawing, the backlight PWM and running from the battery through the display board's built-in DC-DC can put interference on the spectrum. For example, an open volume pop-up gives a spur on 80 m. With an antenna most of this is buried in the band noise, but not necessarily all of it: some may need to be dealt with (for example, by shielding the modules or rearranging them in the case).

## Build and flash

### FPGA

```sh
cd fpga
make                    # with oss-cad-suite in PATH
# or without installing oss-cad-suite:
pip install yowasp-yosys yowasp-nextpnr-himbaechel-gowin apycula
make YOSYS=yowasp-yosys NEXTPNR=yowasp-nextpnr-himbaechel-gowin
make flash              # write to flash (make load: SRAM only, until power-off)
```

Needs `openFPGALoader`. The bitstream is `fpga/build/sdr_top.fs`. Building with Gowin EDA is in the [technical description](technical.en.md#61-fpga).

After that the FPGA can be updated without a computer: `sdr_top.fs` to the root of the microSD card, then SETTINGS → TOOLS → FPGA UPDATE ([user guide, section 9](user-guide.en.md#9-fpga-update-from-the-card)).

### ESP32-S3

```sh
cd firmware
pio run -t upload                      # PlatformIO, over the serial port
pio run -e jc4827w543-jtag -t upload   # over the built-in USB-JTAG when there is no port
```

## First start, step by step

1. **Flash the ESP32** with the FPGA disconnected. The interface comes up with a `NO FPGA` pill in the corner of the spectrum.
2. **Flash the Tang Nano 20K**, connect the 7 SPI wires + GND and the 61.44 MHz oscillator to pin 56: the whole FPGA runs on that clock. The `NO FPGA` pill disappears and LED0 on the Tang Nano blinks slowly.
3. **Turn on the FPGA test generator:** ≡ → TOOLS → TONE. A clean line must appear on the waterfall 30 kHz above the centre. The FPGA → SPI → DSP → display chain works without the ADC. It turns off the same way.
4. **Connect the AD9226**, with the same clock wire to its CLK input. Feed a tone of about −20 dBm into the input and open ≡ → TOOLS → SELF TEST: all lines D0…D11 should turn green (D9 and D10 only on a strong signal), with no "look swapped" line ([details](user-guide.en.md#8-adc-self-test)). Swapped lines are easiest to resolder. If the module's labels are reversed as a whole (D0 is the MSB), set `CTRL_BITREV` in `FPGA_CTRL_DEFAULT` (`firmware/src/config.h`).
5. **Connect the antenna through the LPF.** In the evening 41/49 m should be full of AM broadcast stations.
6. **Wi-Fi and time:** ≡ → WI-FI... → NETWORK..., pick a network and type the password. UTC is needed for recording file names; FT8 works without it too but starts faster with it.
7. **Calibration** (≡ → TOOLS → CALIBRATE): frequency from a known carrier with ZERO, S-meter from a generator with SET S9 ([details](user-guide.en.md#5-calibration)).

## Troubleshooting

| Symptom | What to check |
|---|---|
| `NO FPGA` stays | SPI wires (IO3 on 71, CS on GPIO44), common ground, FPGA flashed, 61.44 MHz clock on pin 56 |
| `ADC OVL` | the ADC is overloaded: add an attenuator |
| `OVF` | the ESP32 cannot keep up; see the log ([debugging](technical.en.md#7-debugging)) |
| noise instead of stations, SELF TEST red or "look swapped" | ADC data line soldering |
| displayed frequency does not match the air | FREQ calibration |

The full log and console commands are in the [technical description](technical.en.md#7-debugging).

## Third-party code

* [ft8_lib](https://github.com/kgoba/ft8_lib) (Kārlis Goba, MIT): the FT8 decoder, in `firmware/lib/ft8lib` with its licence; the waterfall builder is rewritten for complex input (`firmware/src/ft8_rx.cpp`). It contains KISS FFT (BSD). The test recordings for `firmware/test/ft8_host` come from there too and are fetched with `make -C firmware/test/ft8_host wav`.

## License

[MIT](../LICENSE): the code, diagrams and documentation may be used in any way, commercial projects included, on one condition: keep the author credit and the license text in copies. Third-party code (above) keeps its own licenses.
