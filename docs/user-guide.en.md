# Pheme-RX — user guide

[Build and first start](quickstart.en.md) · [Technical description](technical.en.md) · [Русская версия](user-guide.ru.md)

Everything you need to operate the receiver: screen, buttons, menus, modes, FT8, recording, working with a computer, calibration.

---

At power-up the logo shows for 3 seconds. The line under it: the FPGA link (`FPGA OK` or `NO FPGA`), the microSD card and its free space, the battery; below it the firmware build date and the author: enthru (Gleb Sushko).

## 1. Main screen

![Main screen](img/ui-main.png)

* **Header:** frequency (the last three digits smaller; from 100 MHz two, without the hertz units); the digit of the current step is underlined. The ≡ icon right of the frequency opens the settings.
* **Battery:** the icon above ≡. The fill shows the charge; amber below 20 %, red and blinking below 10 %; a bolt while charging (while it charges, the level reads high). Volts and percent show in the INFO line and at the bottom of SETTINGS.
* **S-meter:** segmented S1…S9+40 scale with peak hold, the reading in S units and dBm, the current AGC gain. Tapping the S-meter opens the settings.
* **Panorama** 240 kHz (the width can be changed to 480 / 120 / 60 / 30 kHz): spectrum, 20 dB / 20 kHz grid, highlighted filter passband, red tuning marker. Below the spectrum a frequency scale in MHz, then the waterfall.
* **Status pills** in the top left corner of the spectrum:
  * `NO FPGA` — no link to the FPGA or no 61.44 MHz clock;
  * `ADC OVL` — the ADC is overloaded, use an attenuator;
  * `OVF` — the ESP32 cannot keep up with the data;
  * `TEST` — the test generator is on.

  On the right, when the width is not 240 kHz: the width, e.g. `60 kHz`. Above the panorama in SAM: `LOCK ±N Hz` or `NO LOCK`; while the notch works, `NOTCH n`; while the squelch is closed, `SQL`; while the FT8 decoder runs in the background without UTC and is still finding the slot timing, `FT8 SYNC`. With the RF front-end board (10): `FE MAN` in manual mode, and in AUTO `ATT n` (the attenuator is not at 0 dB), `HF AMP` (the HF amplifier is on, on HF), `LNA OFF` (LNA1 is off, on VHF).
* **Buttons** at the bottom show their current value: BAND, MODE, FILTER, AGC (the bar shows how much gain the AGC is using), STEP, ◀ ▶, VOL. The set and order of the buttons are chosen in SETTINGS → BUTTONS (4.4).

### 1.1 Tuning

* **Range** 0.01–275 MHz. Above 30.72 MHz reception uses the higher Nyquist zones, which needs a band-pass filter for that segment instead of the 30 MHz LPF ([Analog front end](quickstart.en.md#analog-front-end)). Around 61.44, 92.16, 122.88, 153.6, 184.32, 215.04 and 245.76 MHz (±150 kHz) there is no reception: the zone boundaries are there.
* **Tap the panorama** to tune to a signal. In AM and SAM the frequency is rounded to 1 kHz, in WFM to 10 kHz.
* **Drag on the panorama** for free tuning: the marker follows your finger. Past ±96 kHz from the centre the marker stops at the screen edge and the panorama itself scrolls, with the waterfall shifting along.
* **Hold the panorama** (0.7 s) for the WATERFALL pop-up with the waterfall levels (see [4.2](#42-panorama-panorama)).
* **Tap a digit** of the frequency to make it the tuning step: the encoder and ◀ ▶ act on it, and it is underlined.
* **Hold the frequency** (0.8 s) for a keypad: type a number and press MHz or kHz (`7.074` MHz = `7074` kHz).

  ![Keypad](img/ui-keypad.png)
* **Swipe up or down on a digit** of the frequency to change that digit by ±1 per 14 pixels.
* **◀ ▶** step down or up, with auto-repeat.
* **Encoder:** one step per click. While the VOL or AGC pop-up is open, the encoder moves the slider.

If the new frequency is off screen (band change, keypad entry), the panorama recentres on it at once.

---

## 2. Buttons and pop-ups

BAND, MODE, FILTER, AGC, STEP and VOL open a pop-up over the panorama. A choice closes it; AGC and FILTER stay open so you can adjust the slider or switch NR and NB right away. Tapping outside closes the pop-up.

| BAND: bands | BAND: memory | AGC menu |
|---|---|---|
| ![](img/ui-band.png) | ![](img/ui-band-mem.png) | ![](img/ui-agc.png) |

* **BAND** has two tabs: BANDS and MEMORY (memory channels). On the right of the top row are the tab's buttons.

  **BANDS:** MW, 160, 80, 60, 49, 40, 41, 31, 30, 25, 20, 19, 17, 15, 12 m, CB, 10 m, 6 m, FM (100 MHz, WFM), 2 m. Each band remembers where you last were on it: frequency, mode and filter. Switching takes you back there; the first visit sets the default frequency and mode. The memory survives power-off. The BAND button shows the band the frequency is in, `--` outside all bands. In FT8 mode there are no tabs; the pop-up offers the FT8 frequencies (see section 3), which are not remembered.

  **SCAN** on the BANDS tab scans the band the frequency is in: steps up by STEP (at least 500 Hz, 100 kHz in WFM), from the top edge back to the bottom. Outside all bands it shows `NOT IN A BAND`.

  **MEMORY:** 16 channels, each holding a frequency, mode and filter; a button shows the frequency in kHz and the mode. A tap on an empty channel stores the current frequency in it. A tap on a filled one goes there and closes the pop-up. **STORE**, then a channel, overwrites it; **CLEAR**, then a channel, empties it. The channel you are on is highlighted. The channels survive power-off. **SCAN** cycles through the filled channels; it needs at least two (otherwise `STORE 2+ CHANNELS`).

  **Scanning** (both kinds): a `SCAN` or `SCAN MEM` pill above the panorama. A signal is judged as by the squelch (SQUELCH): at its level when it is on, at level 2 when it is off. On a signal the scanner stops and the pill turns green with `HOLD`. 2.5 s after the signal is gone it moves on. The first step goes at once, even if the current frequency has a signal. To stop: tap anywhere on the screen (the tap does nothing else) or turn the encoder. Without an antenna or with strong noise, raise the squelch level: the scanner then stops only on stronger signals.
* **MODE:** AM, SAM, LSB, USB, CW, NFM, WFM, FT8.
  * **WFM** — broadcast FM, mono: audio up to 15 kHz, 50 µs de-emphasis. The FPGA demodulates and the ESP32 gets the audio, so WFM has no NR, AR or I/Q stream (I/Q recording, USB I/Q). A 480 kHz panorama width suits it.
  * **RDS** in WFM: above the panorama the station name and programme type (pills), the radiotext below them (it scrolls if it does not fit). While the name is incomplete but blocks are coming in, the pill says `RDS`. If UTC is not set, the RDS clock sets it. RDS needs a noticeably stronger signal than clean audio does.
  * **SAM** is synchronous AM: the receiver locks to the carrier and the audio does not distort when the carrier fades selectively. It locks within ±1 kHz of the dial in a fraction of a second.
  * **CW:** 700 Hz pitch.
* **STEP:** 1, 10, 100, 500 Hz, 1, 5, 9, 10, 100 kHz, 1 MHz.
* **VOL:** volume 0–30. Holding VOL (0.6 s) toggles MUTE: only the speaker is muted, recording and USB audio go on. Moving the volume clears MUTE.
* **AGC:** OFF / FAST / MED / SLOW and the MAX GAIN slider.
  * FAST, MED, SLOW set how fast the gain returns after a loud signal: about 0.25 / 0.85 / 2.3 s after a 40 dB drop.
  * MAX GAIN (0–100 dB, default 70) caps the gain, i.e. how loud the noise is between signals. With OFF it is the fixed gain.

### 2.1 FILTER: bandwidth and noise reduction

| FILTER | NOISE |
|---|---|
| ![](img/ui-filter.png) | ![](img/ui-filter-noise.png) |

The pop-up has two tabs: FILTER (the passband) and NOISE. The FILTER button opens the tab that was open last.

**FILTER tab:**

* **PRESET**: ready widths: AM 6 / 9 / 12 / 16 / 4 kHz, SSB 2.4 / 2.7 / 3.0 / 1.8 kHz, CW 500 / 250 / 1000 Hz, NFM 12 / 16 / 8 kHz, WFM 180 / 150 / 120 kHz.
* **WIDTH**: any width with the slider: SSB 0.3–4 kHz in 50 Hz steps, CW 50–2000 Hz in 50 Hz steps, AM and SAM 2–16 kHz in 250 Hz steps, NFM 5–20 kHz in 500 Hz steps, WFM 50–200 kHz in 10 kHz steps. When the width equals a preset, that preset is highlighted.
* **SHIFT**: passband shift (IF shift), up to ±1500 Hz in SSB and ±1000 Hz in CW, in 50 Hz steps: the passband moves away from interference while the tuned frequency stays. Plus is up in frequency. **RESET**: no shift. AM, SAM, NFM and WFM have no shift.

The yellow band on the panorama and waterfall shows the passband with the shift and follows it live. A mode change selects the first preset and clears the shift. Memory channels and the band memory keep the width and shift. The narrowest CW widths are not exact: a 127-tap filter has gentle slopes, so 500 Hz is about 800 Hz wide at −6 dB.

**NOISE tab:** NR, NB and SQUELCH (levels OFF / 1 / 2 / 3), NOTCH (the button at the right of the NR row) and AR (the button at the right of the NB row). When any of them is on, the FILTER button shows which instead of its label, e.g. "NR2 NB1 AR N SQ".

* **NR, noise reduction.** Lowers the noise in the pauses by 9 / 13 / 15 dB (levels 1 / 2 / 3) without hurting intelligibility. Steady tones (carriers, whistles) are eventually treated as noise and lowered too.
* **NB, noise blanker** in the FPGA: blanks short strong impulses (sparking, nearby electronics) before any processing, so they leave no streaks on the waterfall either. It helps when the impulses are much stronger than the signal. How many impulses it blanks per second shows in the INFO line (`NB n/s`).
* **AR, second impulse blanker**, on the ESP32. It catches what NB misses: impulses next to a strong station and moderate ones. It repairs the signal instead of cutting a piece out. Off by default: it takes a noticeable share of the processor.
* **NOTCH, automatic notch** in SSB, AM and SAM. It finds steady tones (whistles, nearby carriers) by itself and removes them, up to three at once, drifting ones included. A tone is notched about a second after it appears; speech is left alone. Off in CW, where it would remove the signal itself.
* **SQUELCH** mutes the audio when there is no signal; recording and USB then get silence too.
  * NFM: levels 1 / 2 / 3 open at about 2.5 / 6 / 10 dB SNR.
  * SSB, CW, AM, WFM: opens when the signal is 6 / 10 / 15 dB over the noise. It does not close between syllables (600 ms hang, 300 ms in AM).

---

## 3. FT8

![FT8 screen](img/ui-ft8.png)

MODE → **FT8**. The receiver switches to USB with a 3 kHz bandwidth on the FT8 frequency of the nearest band. In this mode the BAND menu offers the FT8 frequencies: 1.840, 3.573, 5.357, 7.074, 10.136, 14.074, 18.100, 21.074, 24.915, 28.074 MHz.

The decoder runs on the ESP32-S3 itself. Volume, bandwidth and AGC do not affect it.

* **At the top**, a 200…3000 Hz waterfall of the last 6.7 s.
* **Below it**, a scale with markers for the stations of the last slot, a slot progress bar and a UTC clock.
* **Below that**, the decode list: slot time (only with UTC set), SNR, audio frequency, message; `CQ` in green. Newest at the bottom; drag up and down to scroll the history (64 messages).

**Time.** FT8 needs UTC better than 1 s. The receiver gets it over Wi-Fi (see 4.1): it connects, syncs the clock and switches Wi-Fi off so it does not radiate next to the antenna input; again once an hour. Between syncs the clock is trimmed from the decodes themselves: if all stations show the same offset of more than 0.25 s, the clock moves by it. The time can also come from RDS (WFM) or from a computer with the console command `u<unix time>` (see the [technical description, Debugging](technical.en.md#7-debugging)).

**Without UTC** FT8 is received too: the decoder only needs to know where the 15 s slots start, and it finds that from the stations themselves. After every slot without decodes it moves its slot start by 3.75 s, and within a minute the stations fall into its window; the first decodes set the slot start exactly and keep it there. While it searches, the FT8 window says `no UTC: finding the slot timing…` and the panorama shows an `FT8 SYNC` pill. Without UTC the list shows no slot times. After 2 minutes without decodes the search starts over.

---

## 4. Settings (SETTINGS)

| SETTINGS | TOOLS | USB |
|---|---|---|
| ![](img/ui-setup.png) | ![](img/ui-tools.png) | ![](img/ui-usb.png) |

The ≡ icon in the header or a tap on the S-meter opens **SETTINGS**. The menu takes the whole screen. At the top of the main page is the quick setting SPAN, which acts at once. Under the divider are the buttons that open pages of their own. ✕ in the corner and BACK go one level up: from a section page to SETTINGS, from CALIBRATE, SELF TEST, FPGA UPDATE and FRONT END to TOOLS, from FE FILTERS to FRONT END. ✕ on SETTINGS itself closes the menu.

* **SPAN**: the panorama width; a tap on the button opens the list 480 / 240 / 120 / 60 / 30 kHz, 240 by default. At 480 kHz one screen pixel is 1 kHz, so narrow signals (CW, FT8) are harder to see. A width change puts the panorama centre on the tuned frequency.
* **PANORAMA...**: waterfall and spectrum (4.2).
* **SCREEN...**: backlight, theme, load line (4.3).
* **BUTTONS...**: the bottom bar buttons and the carousel (4.4).
* **RECORD...**: recording to the card (6).
* **WI-FI...**: network and time (4.1).
* **USB...**: OFF / AUDIO+CAT / I/Q+CAT / DISK, working with a computer (7). Changing it reboots the board. Under the buttons: the USB state.
* **TOOLS...**: TONE (the FPGA test generator: a tone 30 kHz above the panorama centre), SELF TEST (8), CALIBRATE (5), FPGA UPDATE (9), FRONT END (10).
* At the bottom: Wi-Fi state, UTC time and battery.

### 4.1 Wi-Fi

| WI-FI | Networks | Keyboard |
|---|---|---|
| ![](img/ui-net.png) | ![](img/ui-wifi.png) | ![](img/ui-keyboard.png) |

SETTINGS → WI-FI... Under the buttons: the network, its state and UTC time.

* **ON/OFF:** with OFF the radio is never powered, neither hourly nor by hand. Choosing a network turns Wi-Fi back on.
* **NETWORK...:** up to 7 strongest networks with signal strength, and OTHER for a hidden one. The password is typed on the on-screen keyboard: ABC for capitals, 123 and #+= for digits and symbols.
* **SYNC TIME:** greyed out while Wi-Fi is off or no network is set.

### 4.2 Panorama (PANORAMA)

![Panorama](img/ui-view.png)

* **WATERFALL:** FAST / NORMAL / SLOW / V.SLOW: a new waterfall line per spectrum or the average of 2 / 4 / 8. FAST moves smoothly; the slower settings give more history and less noise. At the bottom: lines per second and how many seconds of history fit.
* **LEVELS:** the current waterfall levels. **ADJUST**, or holding the panorama (0.7 s), opens the WATERFALL pop-up over the spectrum. The waterfall below stays in sight and is not dimmed:

  ![Waterfall levels](img/ui-wf-levels.png)

  * **LEVEL** (−20…+30 dB): the lower shelf, how many dB above the noise the colour starts. Everything below it is black. Raised above the noise, it turns the background black.
  * **CONTRAST** (100…10 dB): the distance between the lower and the upper shelf, from black to white. The further right the slider, the narrower the gap and the stronger the contrast: with strong noise, stations just above it stand out against the background.

  A tap outside closes the pop-up: opened from PANORAMA, it returns to the page; opened by holding, to the panorama. New settings colour new lines; lines already drawn keep their colours. The values are saved. Defaults: +1 dB and 55 dB. The noise is tracked automatically, so the shelves follow it on a band change.
* **SPLIT** (spectrum : waterfall): 1 : 1 / 1 : 2 / 1 : 3.
* **COLORS:** waterfall palette: THEME (follows the screen theme), RGBY (classic: blue, green, yellow, red), TURBO, VIRIDIS, INFERNO, GRAY. The waterfall is cleared on a change.

### 4.3 Screen (SCREEN)

![Screen](img/ui-screen.png)

* **BRIGHTNESS:** backlight 10 / 25 / 50 / 100 %. Below 100 % the backlight runs on PWM and its switch may cause interference; at 100 % there is no PWM.
* **THEME:** colour theme: NIGHT (dark blue), LIGHT (light), PAPER (warm light, teal accent), EMBER (dark, amber accent). It changes the interface colours, and the waterfall palette when PANORAMA → COLORS is THEME; the waterfall is cleared on a change.
* **INFO:** a load line at the bottom right of the spectrum: core 0, DSP share, core 1, audio underruns, battery. Amber when core 0 is above 85 %.

### 4.4 Bottom buttons (BUTTONS)

| BUTTONS | Carousel |
|---|---|
| ![](img/ui-buttons.png) | ![](img/ui-carousel.png) |

SETTINGS → BUTTONS...: which buttons the bottom bar holds, and in what order.

* Under the CAROUSEL row are all the buttons. Those in the bar are highlighted, and the number before the name is their place. A tap on a highlighted one removes it from the bar; a tap on another appends it at the end. At least one button always stays.
* **CAROUSEL OFF**: at most 8 buttons, sharing the screen width equally. A button acts as soon as it is pressed.
* **CAROUSEL ON**: any number of buttons, 7 in sight. Swipe the bar sideways; it settles on a whole button. At the edges are borderless arrows: a bright one means there are more buttons on that side. A tap on an arrow pages by 6 buttons. A button acts on release (if the finger did not move). ◀ ▶ repeat while held, holding VOL mutes. Turning the carousel off keeps the first 8 buttons.
* **DEFAULT**: BAND, MODE, FILTER, AGC, STEP, ◀, ▶, VOL.

Buttons outside the default set:

* **REC**: start and stop audio recording to the card; the button shows the recording time.
* **SQL**: squelch on/off, back to the last level (2 by default).
* **MEM**: the BAND pop-up straight on the MEMORY tab; the button shows the channel you are on.
* **SCAN**: start and stop the scanner (the kind started last: BAND or MEM).
* **NR**, **NB**: on/off at the last level; **NOTCH**: on/off.
* **MUTE**: mute the speaker.
* **SPAN**: panorama width in a circle: 480 → 240 → 120 → 60 → 30 → 480 kHz.
* **LEVELS** (WF LEVEL on the button): the waterfall levels pop-up (4.2).
* **SHOT**: a screenshot to the card, like the BOOT button.
* **LOCK**: tuning lock: taps and drags on the panorama, digit swipes, ◀ ▶ and the encoder leave the frequency alone; a `LOCK` pill above the panorama. BAND, memory channels, the frequency keypad and the scanner still work.
* **ATT**: the attenuator window of the RF front-end board (10): **AUTO** (automatic gain, below), quick values 0, 6, 12, 20, 31.5 dB and a slider in 0.5 dB steps; the encoder changes it too. The button shows the attenuation in dB, captioned `ATT A` under AUTO.
* **HF AMP**, **LNA**: the HF amplifier and VHF LNA1 of the RF front-end board on/off. The button of the path you are not on is faint but still switches. Under AUTO the buttons show what the automatic chose, with an A; a press ends the automatic.

![](img/ui-att.png)

---

## 5. Calibration

![Calibration](img/ui-cal.png)

SETTINGS → TOOLS → CALIBRATE.

* **S-METER:** S-meter correction in dB, ±1 and ±0.1 buttons. Easiest is **SET S9**: feed −73 dBm from a generator at the tuned frequency and press it; the reading becomes S9. The line below shows the current reading.
* **FREQ:** the 61.44 MHz oscillator error in ppm (plus = fast), ±1 and ±0.1 buttons. With the correction the displayed frequency matches the air. Easiest is **ZERO**: tune exactly to a known carrier (e.g. RWM 4996 / 9996 / 14996 kHz, a broadcast station in AM or an FM station in WFM) and press it. The receiver measures where the carrier really is (over 1 s, within ±1.5 kHz) and recomputes the ppm. The line below shows the carrier offset in Hz; after ZERO it should be near 0.
* **PPM FROM CLOCK:** take the ppm from comparing the ADC clock with the ESP32's clock. Rough: the ESP32's own crystal is off by ±10–20 ppm.
* **BACK** returns to TOOLS.

---

## 6. Recording to the card

![Recording](img/ui-rec.png)

The microSD card (FAT32) goes into the slot of the **display board**. Never insert a card into the Tang Nano's slot: it carries ADC lines. The card can be inserted after power-up.

SETTINGS → RECORD...:

* **AUDIO** — the audio you hear (after AGC and NR, before the volume): WAV, 16 bit, mono, 48 kHz, about 5.8 MB a minute.
* **I/Q** — the complex stream ±24 kHz around the tuned frequency, for SDR programs: WAV, 24 bit, stereo (I left, Q right), 48 kHz, about 17 MB a minute. HDSDR, SDR# and SpectraVue read the frequency and time from the file. If you retune while recording, a new file with the new frequency starts after 0.5 s.
* The two recordings are independent and can run together. The lines show duration, size and file name; at the bottom, free space or an error.
* **REC** starts recording and the screen stays open, so the other recording can be started too. While recording, a red dot blinks under ≡ with the recording time (amber if data was lost). Tap it to open this screen, where STOP is; ✕ then closes it altogether.

If power is lost the file stays readable; only the last seconds are lost.

**Screenshot:** hold the board's BOOT button for about 1 s. SHOT appears under ≡, then SAVED or NO CARD.

**File names:** folder `/PHEME`, `20261228_142501Z_14074000Hz_USB.wav`, `..._IQ.wav`, `..._screen.bmp` (UTC date and time; without a set clock, `noclock_<seconds since power-up>_...`).

---

## 7. Working with a computer over USB

SETTINGS → USB: **AUDIO+CAT** or **I/Q+CAT**. The board reboots and its USB port becomes a "Pheme-RX" device:

* **Sound card** (no driver needed on Windows, Linux or macOS): input, stereo, 16 bit, 48 kHz.
  * AUDIO+CAT — the audio after AGC and NR, before the volume, on both channels: for WSJT-X, fldigi and the like;
  * I/Q+CAT — the complex stream ±24 kHz around the tuned frequency (I left, Q right): for SDR programs.
* **Serial port with CAT:** in WSJT-X, Hamlib or flrig choose the **Kenwood TS-2000**, any baud rate. Frequency, mode, S-meter, volume, bandwidth, NB and NR work. The TX command is accepted and ignored. Programs see SAM as AM and WFM as FM.

**DISK** — the receiver's microSD card shows up on the computer as an ordinary USB drive: take the recordings off it or put `sdr_top.fs` there for the FPGA update (9). The receiver itself leaves the card alone in this mode: recording and the FPGA update are not available. The USB page and the bottom of SETTINGS read `no card` if there is no card (insert it before switching the mode on). Eject the drive on the computer before switching back.

**Important:** the same port is used for flashing and the console. While a USB mode is on, they are gone. To flash the board: SETTINGS → USB → OFF, or hold BOOT and press RESET.

---

## 8. ADC self test

![](img/ui-selftest.png)

SETTINGS → TOOLS → SELF TEST checks after assembly that the ADC data lines are soldered right and that a sane signal reaches the input. Feed a tone into the input, e.g. −20 dBm. The audio keeps playing; the panorama stops. RESET clears the results.

* **DATA LINES** D11…D0:
  * red — the line never toggled: not soldered or floating;
  * amber — it toggles but never differed from a neighbour: possibly bridged to it;
  * green — fine.

  The colours accumulate while the page is open. D9 and D10 only differ from their neighbours on a strong signal (about −10 dBm); at −20 dBm they stay amber, which is normal. D11 (the MSB) turns green at once, even on noise with no signal: mid-scale is the 0x7FF ↔ 0x800 step, where D11 toggles and differs from D10. So a green D11 honestly means "the line is alive and not shorted to D10"; a swap of D11 with a neighbour is caught by the tone check.
* **Swapped pair:** if two lines are swapped, an amber line appears, e.g. "D4 and D3 look swapped…". Swap those two wires.
* **INPUT:** offset from mid-scale, peaks up and down, noise, CLIPPING when the input is overloaded.
* **TONE:** frequency and level of the tone, SINAD, 2nd and 3rd harmonics. Harmonics above −40 dBc are highlighted.

---

## 9. FPGA update from the card

| FPGA UPDATE | Done |
|---|---|
| ![](img/ui-fpga.png) | ![](img/ui-fpga-done.png) |

SETTINGS → TOOLS → FPGA UPDATE writes new FPGA firmware into the Tang Nano's flash from the microSD card, with no computer and no USB cable to the Tang.

1. Copy `fpga/build/sdr_top.fs` (the output of the FPGA build, as it is) to the root of the card. The file must be named `sdr_top.fs`.
2. Insert the card, open SETTINGS → TOOLS → FPGA UPDATE, press START, then SURE?.
3. The receiver reads the file, checks that it is a bitstream for the GW2AR-18, erases the flash, writes it and reads it back to check. All of it takes about half a minute, with no audio and no panorama meanwhile.
4. After "done", turn the receiver off and on: the FPGA loads the new firmware.

Until the power goes off the FPGA runs the old firmware. If the write failed ("failed"), just press START again. If the power goes off with a half-written flash, the FPGA does not start and has to be flashed over USB from a computer (`make flash`, see [building](quickstart.en.md#build-and-flash)).

Stop any recording to the card first. The very first time the FPGA is flashed over USB: only firmware that already has this feature can update itself from the card.

---

## 10. RF front-end board (FRONT END)

| AUTO | MANUAL |
|---|---|
| ![](img/ui-frontend.png) | ![](img/ui-frontend-manual.png) |

SETTINGS → TOOLS → FRONT END controls the [RF front-end board](../hardware/rf_frontend/README.en.md): the path relays, the bank filters and the attenuator. Without the board the receiver works as usual, and the title row reads "no answer".

* **AUTO** is the normal mode: the path and the filter follow the tuned frequency. Below 30.72 MHz: HF through the 30 MHz LPF, above 1.8 MHz also the MW broadcast high-pass. Above: VHF with the FM notch (except at 86–110 MHz) and the bank filter whose band holds the frequency (the bands are set on the FE FILTERS page, below). When two places cover the frequency, the lower number is taken. Outside these bands the bank is off. Three AUTO settings switch both here and with the bottom bar buttons ATT, HF AMP, LNA (4.4): **HF AMP**, the HF amplifier on the HF path (off by default); **LNA1**, LNA1 on the VHF path (on by default); **ATT**, the attenuator (0 dB by default). They are saved. The other buttons only show in AUTO what is on now.
* **AUTO GAIN** (the AUTO button in the ATT window): the attenuator and the amplifier of the path set themselves from the ADC level. Every 68 ms the FPGA measures the largest ADC code, which is the whole band of the path, not just the station tuned. A peak above −4 dBFS or samples at full scale: the amplifier goes off at once; if that is not enough, the attenuator adds at least 6 dB (10 dB when clipping), aiming at a peak near −12 dBFS. A peak below −26 dBFS for more than 3 s: the attenuation comes out, to the same −12 dBFS, and once it is at zero the amplifier comes on if the peak would still be below −12 dBFS with it. After each step two windows are skipped. HF and VHF keep their own. Any change of ATT, HF AMP or LNA1 by hand ends AUTO GAIN and keeps what it had chosen. The panorama then shows `ATT A n`. AUTO GAIN is saved.
* The **S-meter** takes the board into account: its gain comes off the reading: LNA2 on VHF, the amplifiers that are on (nominal: HF amplifier 20 dB, LNA1 24 dB, LNA2 20 dB), less the attenuator. So the reading does not jump when they switch. The S-METER correction (5) is calibrated with or without the board: SET S9 takes the present gain into account.
* **MANUAL** is for measurements (e.g. the response of a path on a VNA): every relay and the attenuator switch separately, starting from what AUTO had set. The bank filters switch independently: two filters that are on sit in series. HF PATH and VHF PATH are the path split relays, MW HPF the 1.8 MHz high-pass, HF AMP the HF amplifier, FM NOTCH the notch, LNA1 the first VHF LNA (the second one comes on with the VHF path). ATT: −1 / −0.5 / +0.5 / +1 dB, a tap on the value sets 0 dB.
* Manual mode stays after the page is closed, and the panorama then shows **FE MAN**. After a reboot the receiver is in AUTO again.
* In the title row: what the board took: the relay registers of PCA9555 0x20 (port 0, port 1, hex) and the attenuator code at 0x21 (0.5 dB steps), or "no answer" if a chip did not answer. The board is polled once a second, so it can be plugged in while running.
* **FILTERS...** opens FE FILTERS.

### FE FILTERS

| Place F4 | Entering an edge |
|---|---|
| ![](img/ui-fe-filters.png) | ![](img/ui-fe-filters-keypad.png) |

Which filter sits on each bank place F1…F8 and for which band AUTO switches it in. Needed when a place holds a filter for another band or is left empty.

* **PLACE**: the place F1…F8, its settings below.
* **FROM**, **TO**: the band edges. A tap opens the keypad: the number, then MHz or kHz. Edges from 30.72 to 400 MHz, FROM below TO; otherwise the value is not stored and the reason shows on the right. The defaults are to the right of the buttons.
* **SLOT**: FITTED: the filter is there; EMPTY: the place is empty, AUTO never picks it and the bank is off on its frequencies.
* When the band of the place overlaps the band of another fitted place, the right side says which one AUTO picks (the lower number). A shared edge is no overlap.
* **DEFAULT F*n*** puts the place back to its defaults, **ALL DEFAULT** all eight, on the second tap (SURE?).

Defaults: F1 50–54, F2 66–74, F3 87.5–108, F4 108–118, F5 118–138, F6 156–162, F7 144–148, F8 243–270 MHz, all FITTED. The settings are kept in flash and saved at once.

---

## 11. What is saved

Frequency, mode, bandwidth, volume, step, band memory and memory channels, the bottom bar buttons and carousel, AGC, NR, NB, AR, notch, squelch, panorama view, waterfall palette, panorama width, brightness, theme, calibration, the attenuator and amplifiers of the RF front-end board, the Wi-Fi network and the USB mode are saved to flash 3 s after the last change and restored at power-up.
