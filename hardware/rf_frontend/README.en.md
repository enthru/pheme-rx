# Pheme-RX analog front-end board

📖 [Русский](README.md) · [Main quick start](../../docs/quickstart.en.md)

A separate board between the antenna and the AD9226 module: step attenuator, 30 MHz LPF and amplifier for HF, entry HPF, FM notch, two LNAs and a bank of 8 band-pass filters for VHF. Everything is switched by relays over I2C from the Tang Nano 20K. The receiver also works without it, with a single 30 MHz LPF at the input (see the main quick start).

Revision: **draft**. KiCad 10 project, 4 layers, 80×65 mm, parts on both sides.

```
SMA ANT ─► DC block ─► PE4312 0…31.5 dB ─► HF/VHF relay
                                             │
  HF:  ─► [HPF 1.8 MHz, bypass] ─► LPF 30 MHz (elliptic, 9th order) ─► [PHA-13LN+ ~20 dB, bypass] ─┐
                                                                                                  │
  VHF: ─► HPF 46 MHz ─► [notch 87.5–108, bypass] ─► [LNA1 PGA-103+ ~22–26 dB, bypass]              │
          ─► bank F1…F8: 6 m | 4 m | FM | VOR | air | marine | 2 m SAW | SATCOM | no filter       │
          ─► LNA2 PHA-1+ ~20 dB ─────────────────────────────────────────────────────────────────┤
                                                                                     HF/VHF relay ┘
                                                                                          ─► DC block ─► SMA ADC
```

## Bands

| Band | MHz | Path | Nyquist zone overlap at 61.44 MHz |
|---|---|---|---|
| LW, MW, HF | 0.01–30 | 30 MHz LPF, amplifier with bypass, MW broadcast HPF | — |
| 6 m | 50–54 | band-pass | — |
| 4 m and OIRT FM | 66–74 | band-pass | — |
| FM broadcast | 87.5–108 | band-pass | stations whose frequencies add up to 184.32 MHz land on each other (87.5–96.8) |
| VOR/ILS | 108–118 | band-pass + FM notch | lands on air band 127.8–137.8 (sum 245.76); the top of FM leaks in at 108–110 |
| Air band, NOAA, Meteor | 118–138 | band-pass | 118–127.8 lands on itself, 127.8–137.8 on VOR |
| 2 m | 144–148 | SAW TA2675A | — |
| Marine | 156–162 | band-pass | — |
| UHF SATCOM | 243–270 | band-pass | 243–248.5 lands on itself, clean from ~251 MHz |
| anything else | 46–400 | "no filter" (all bank relays off) | all zones land on each other |

Overlaps are a property of direct sampling at 61.44 MHz: the ADC folds any frequency f into the first zone, and two frequencies on either side of a zone boundary (a multiple of 30.72 MHz) end up in the same place. A band-pass filter suppresses the other zones, while pairs inside one passband both get through. The filters reject 30–100 dB out of band; on VHF the capacitance between relay contacts limits this to about 40–45 dB.

## Control

I2C, 3.3 V, 4.7 kΩ pull-ups on the board. Two PCA9555 with their pins used as outputs. At power-up the PCA9555 pins are inputs and 10 kΩ resistors hold the driver inputs low: all relays are off, the signal goes along the HF path through the LPF without the amplifier, the attenuator is at 0 dB.

**PCA9555 0x20** (relay channels, 1 = on):

| Bit | Port 0 | Port 1 |
|---|---|---|
| 0 | VHF (HF/VHF relays + LNA2 supply) | VOR/ILS |
| 1 | MW broadcast HPF | air band |
| 2 | HF amplifier (bypass relays + supply) | marine |
| 3 | FM notch | LNA1 (bypass relays + supply) |
| 4 | 2 m SAW | SATCOM |
| 5 | 6 m | EXT_O1 |
| 6 | 4 m | EXT_O2 |
| 7 | FM broadcast | EXT_O3 |

Turn on one bank relay at a time: the relays form a chain, and a relay that is off routes the signal past its filter.

The silkscreen marks the bank filters by number only, so any place can take a filter for another band. Default values:

| Place | Filter | Bit |
|---|---|---|
| F1 | 6 m, 50–54 MHz | 0x20 P0.5 |
| F2 | 4 m and OIRT, 66–74 MHz | 0x20 P0.6 |
| F3 | FM broadcast, 87.5–108 MHz | 0x20 P0.7 |
| F4 | VOR/ILS, 108–118 MHz | 0x20 P1.0 |
| F5 | air band, 118–138 MHz | 0x20 P1.1 |
| F6 | marine, 156–162 MHz | 0x20 P1.2 |
| F7 | 2 m, SAW TA2675A | 0x20 P0.4 |
| F8 | SATCOM, 243–270 MHz | 0x20 P1.4 |

**PCA9555 0x21**: P0.0 — DATA, P0.1 — CLK, P0.2 — LE of the PE4312 attenuator (serial mode, 6 bits, MSB C16 first, then an LE pulse). The other 13 lines go to the EXT IO 2×8 header together with +3.3 V and ground.

EXT_O1…3 are spare driver outputs (open drain, up to 500 mA, clamp diodes to +5 V) for external relays.

## Connections and power

| Pad | Goes to |
|---|---|
| +5V, GND | 5 V supply |
| SCL, SDA | Tang Nano 20K: SCL to pin 52, SDA to pin 53 |
| INT1, INT2 | PCA9555 interrupts, optional |
| SMA ANT | antenna |
| SMA ADC | AD9226 module input |

Current: logic about 5 mA, relays 23 mA each, PHA-13LN+ about 140 mA, PGA-103+ about 100 mA, PHA-1+ about 145 mA. An amplifier is powered together with its path. Worst case is VHF with both LNAs and the notch: about 0.39 A. The 4.5 V relay coils pull in from 3.6 V and the TBD62083 drivers drop almost nothing, so the board works with the supply sagging down to ~3.9 V.

## Main parts

| Part | Qty | Note |
|---|---|---|
| PE4312C-Z | 1 | attenuator, QFN-20 4×4 |
| PCA9555PW | 2 | TSSOP-24 |
| TBD62083AFWG,EL | 2 | SOIC-18W; ULN2803ADWR with the same pinout also fits |
| Omron G6K-2F-Y DC4.5 | 16 | 15 without the MW broadcast HPF |
| Mini-Circuits PHA-13LN+ | 1 | HF amplifier |
| Mini-Circuits PGA-103+ | 1 | LNA1 |
| Mini-Circuits PHA-1+ | 1 | LNA2 |
| Tai-Saw TA2675A | 1 | SAW 144–148 MHz |
| AO3401A | 3 | amplifier supply switches |
| AP2112K-3.3 | 1 | 3.3 V |
| Molex 73251-1153 | 2 | edge-mount SMA |

Filter inductors are high-Q wire-wound parts: 0805 (e.g. Coilcraft 0805HP) on VHF and in the LPF, 1210 in the 1.8 MHz HPF. Filter capacitors are C0G/NP0, 0402 (0603 in the 1.8 MHz HPF): 0402 has less parasitic inductance, and the bank filters fit a 12×10 mm cell. Optional: the MW broadcast HPF (without it a 0 Ω jumper replaces the relay), the 4 m filter, input protection diodes.

## Board

![Top](img/top.png)
![Bottom](img/bottom.png)

4 layers, 80×65 mm, 1.6 mm thick (for the 73251-1153 edge-mount SMA). Layers:

| Layer | What |
|---|---|
| F.Cu (top) | the whole RF path: attenuator, filters, amplifiers, SMA; expanders and the 3.3 V regulator |
| In1.Cu | solid ground, reference plane for the top RF lines |
| In2.Cu | ground, control and power |
| B.Cu (bottom) | relays, drivers, amplifier supply parts |

RF lines are 0.36 mm microstrips over In1: 50 Ω with 0.21 mm prepreg (JLC04161H-7628 stackup, εr ≈ 4.4). RF nets run on the outer layers only, and every grounded filter pin has its own via to ground. The relays sit on the back side right under their filters.

Reference designators of passives are on the fab layer; the silkscreen carries the filter numbers F1…F8 and the designators of ICs, relays and connectors. For soldering use the assembly drawing `fab/assembly.pdf`.

### Assembly at JLCPCB

`fab/jlcpcb/` holds the files for factory assembly: everything except the relays, the SAW filter, the SMA and the pin headers. `hand_solder.csv` lists those with quantities; they are soldered by hand afterwards.

* Every line has an `LCSC Part #`, all in stock at JLCPCB itself (assembly takes from JLCPCB's own stock, not LCSC's; a part it lacks is pre-ordered, a few days longer):
  * inductors, all wire-wound; ±2 % on the VHF filters (except 16, 51, 330 and 680 nH: ±5 %), the 1210 ones of the 1.8 MHz high-pass are TDK NLV32 (Q ≥ 30 at 7.96 MHz);
  * filter capacitors below 10 pF: Murata GJM15 in 0.1 pF steps, ±0.05 pF (some values ±0.1 pF, 3.2 pF is a CQ0402);
  * the other filter capacitors: C0G ±1–2 % (130 pF, 1.3, 5.6 and 7.5 nF: ±5 %);
  * decoupling, resistors, ferrite beads: JLCPCB basic parts; ICs and transistors by manufacturer part number, which is also the Comment.

  `tools/lcsc.py` picks them; run it again before an order, stock changes. `bom_lc.csv` lists the same inductors and capacitors in its Part and LCSC columns.
* There are parts on both sides: the bottom carries the drivers, the amplifier supply parts and whatever sits near the relays. Double-sided assembly costs more. `fab/jlcpcb_top/` is the same set of files for the top side only: the factory fits the whole RF path (all 0402 parts and filter inductors, the amplifiers, the attenuator, the expanders), and the bottom is soldered by hand. That is 55 parts, 16 of them relays; 0603 the smallest: relays, drivers, transistors, chokes and the amplifier supply parts. `hand_solder.csv` there lists them by side.
* JLCPCB places a part by its own footprint (from EasyEDA), whose zero rotation and origin may differ from KiCad's. `tools/lcsc.py` matches the pads of both by number and records the rotation and offset, `outputs.py` recomputes `cpl_jlcpcb.csv` from them, so JLCPCB's pads land on ours (SOT-89, QFN, TSSOP, SOT-23). This is done for the top side; parts on the bottom (in `fab/jlcpcb/`) keep KiCad's angles: check their orientation in JLCPCB's preview.


## Files

| File | What |
|---|---|
| `rf_frontend.kicad_pro`, `*.kicad_sch` | KiCad project: input and HF, VHF, filter bank, control |
| `rf_frontend.pdf` | schematic as PDF |
| `rf_frontend.kicad_pcb` | board |
| `rf_frontend_pcb.pdf` | board copper layers |
| `fab/rf_frontend_gerber.zip` | Gerbers and drill files for the factory |
| `fab/bom_full.csv` | full bill of materials, DNP included |
| `fab/bom_lc.csv` | only the fitted capacitors and inductors, by value and package, for ordering |
| `fab/bom_mouser.csv` | a Mouser order (upload to their BOM Tool, columns Mfr. Part Number and Quantity): part numbers Mouser carries, passives rounded up to tens; quantities for one board (`MOUSER_BOARDS` in `tools/outputs.py`). Without the relays, connectors, SAW filter, PHA-1+, PGA-103+ and PCA9555: those are bought elsewhere (`MOUSER_SKIP`) |
| `fab/jlcpcb/bom_jlcpcb.csv`, `fab/jlcpcb/cpl_jlcpcb.csv` | BOM and placement for JLCPCB assembly |
| `fab/jlcpcb/hand_solder.csv` | what JLCPCB does not fit and is soldered by hand |
| `fab/jlcpcb_top/` | the same for assembly of the top side only |
| `fab/positions.csv`, `fab/assembly.pdf` | coordinates of all parts, assembly drawing |
| `rf_frontend.kicad_sym`, `rf_frontend.pretty/` | symbols for PE4312, TA2675A, MMIC and the TA2675A footprint |
| `tools/filters.py` | LC filter synthesis against a mask, snapping to standard values, simulation with inductor Q; values in `tools/values/`, plots in `tools/plots/`; `--check name 7.4p=7.5p 16n=15n`: a filter against its mask with capacitors (p) and inductors (n) swapped |
| `tools/gen_sch.py` | schematic generator from the description and the filter values |
| `tools/gen_pcb.py` | placement: filter chains, blocks, relays under their filters; tracks inside the filters and ground vias |
| `tools/route.py` | net classes, ground pours, routing of the rest with freerouting (needs Java 25) |
| `tools/outputs.py` | Gerbers, BOM, positions, PDFs and renders |
| `tools/lcsc.py` | picks every assembled part at LCSC, checking JLCPCB's stock → `tools/lcsc.json`, from there the numbers go into the BOMs |

The schematic and the board are generated by scripts: `gen_sch.py` rewrites the schematic, `gen_pcb.py` and `route.py` rewrite the whole board, hand edits included. The project is KiCad 10; older versions cannot open it.
