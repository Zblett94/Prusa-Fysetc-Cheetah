# Prusa MK3S firmware for the FYSETC Cheetah V3.0 (32-bit)

This is [Prusa-Firmware 3.14.1](https://github.com/prusa3d/Prusa-Firmware/releases/tag/v3.14.1)
for the **Original Prusa i3 MK3S**, ported from the 8-bit EINSy RAMBo (ATmega2560)
to the 32-bit **FYSETC Cheetah V3.0** (STM32F446RC, TMC2209 drivers), with the input
shaper and pressure advance of the MK3.5.

> **Status**
>
> - **FYSETC Cheetah V3.0: tested on a real MK3S.** This is the main target of the project.
>   Tested on the printer so far:
>   - prints from OctoPrint (Raspberry Pi, also with SimplyPrint on top) over USB, sliced
>     in PrusaSlicer with the stock **Original Prusa MK3.5S** profile, including its
>     bed leveling (`G29`) before the print;
>   - filament runout during a USB print: the print pauses, asks for new filament and
>     resumes where it stopped;
>   - flashing over USB (DFU) from a Mac or a Raspberry Pi; calibration and Live Z are kept.
> - **MMU2S / MMU3: under development, not yet tested on a printer.** The code and
>   the wiring are there (see [docs/WIRING_CHEETAH.md](docs/WIRING_CHEETAH.md)), but
>   do not rely on it yet.
> - **BigTreeTech SKR Mini E3 V3.0: not tested on hardware.** It builds and passes
>   the emulator tests only. See [SKR Mini E3 V3.0 (untested)](#skr-mini-e3-v30-untested).
>
> It is still early: keep a hand on the power switch for the first homing and the
> first heat-up, expect to tune the StallGuard thresholds, and raise the speeds step
> by step. Reports from other printers are welcome (GitHub issues).

| Board | MCU | Build | Display | Notes |
|---|---|---|---|---|
| **FYSETC Cheetah V3.0** (tested) | STM32F446RC (256 KiB) | `pio run -e MK3S_CHEETAH_V3` | original MK3S LCD on EXP1/EXP2, no custom cable | English only; MMU on the Pi header (under development); no power panic, no fan check. [Wiring and flashing](docs/WIRING_CHEETAH.md); optional [input shaper measurement](docs/SHAKER.md) and [motor chopper tuning](docs/CHOPPER.md) and [phase correction](docs/PHASE.md) (new, not yet tried on a printer) with an external accelerometer |
| BigTreeTech SKR Mini E3 V3.0 (untested) | STM32G0B1 (512 KiB) | `pio run -e MK3S_SKR_MINI_E3_V3` | color TFT (default), Ender-3 LCD or MK3S LCD | all features, 14 languages. [Wiring](docs/WIRING.md) |

The printer logic is Prusa's own code, not a reimplementation: the same G-code
handling and planner, mesh bed leveling (G80) with the
P.I.N.D.A., XYZ calibration, PINDA temperature calibration, thermal model, LCD menus
and wizard, self test, filament sensor, Live Z / steel sheets, statistics and so on.
What changed is the hardware layer underneath it (`Firmware/hal_stm32`), which
reproduces the timers, ADC, EEPROM, serial lines and stepper drivers of the EINSy on
the STM32. See [docs/PORTING.md](docs/PORTING.md) for the details.
Input shaper and pressure advance can be tuned from the LCD: [docs/TUNING.md](docs/TUNING.md).

The stepper interrupt is the one part that is new: a motion engine
(`Firmware/motion`) with the **input shaper and pressure advance of the Original Prusa
MK3.5** (Prusa-Firmware-Buddy), which is the same mechanics as the MK3S on a 32-bit
board. It uses the MK3.5 default input shaper profile and allows the MK3.5 speeds and
accelerations, see [Input shaping and MK3.5 speeds](#input-shaping-and-mk35-speeds).

## FYSETC Cheetah V3.0

Everything for this board is in [docs/WIRING_CHEETAH.md](docs/WIRING_CHEETAH.md):
what works and what does not, the wiring, the jumpers and how to flash it.

### Build

With [PlatformIO](https://platformio.org/) (command line or the VS Code extension):

```
pio run -e MK3S_CHEETAH_V3
```

### Flash

Over USB in the DFU mode of the STM32 (BT0 jumper to 3V3), with `dfu-util` or
STM32CubeProgrammer. Flash `firmware_0x08000000.bin` and `firmware_0x0800C000.bin`
(or `firmware.hex`) from `.pio/build/MK3S_CHEETAH_V3/`, **not** `firmware.bin` (it
would erase the settings). Then put BT0 back to GND. Step by step:
[docs/WIRING_CHEETAH.md](docs/WIRING_CHEETAH.md#flashing).

On the first start the settings are empty: the printer starts like a new MK3S, run the
**Wizard** (self test, XYZ calibration, first layer calibration).

### Connect (OctoPrint, PrusaSlicer)

The board's USB port is a native USB serial port: it shows up as `/dev/ttyACM0` on a
Raspberry Pi (any baud rate works, use 115200). Use a USB **data** cable: with a
charge-only cable the board powers up but the Pi does not see it. Turn the 12/24 V
supply on before connecting, the stepper drivers do not run from USB power alone.
The Raspberry Pi header of the Cheetah is used for the MMU, not for OctoPrint.

In PrusaSlicer use the **Original Prusa MK3.5 & MK3.5S** profile with binary G-code
switched off, see [PrusaSlicer](#input-shaping-and-mk35-speeds) below.

A pause during a USB print (filament runout, M600, M601) makes the printer ask the host to
resend the lines it had not executed yet. The firmware keeps at most 32 host lines
unexecuted, well within OctoPrint's history of 50 lines, so the print resumes. The IR
filament sensor has to report a change for 100 ms before a runout counts (electrical noise
on its wire is ignored).

## SKR Mini E3 V3.0 (untested)

> The SKR Mini E3 V3.0 version builds and passes the emulator tests (start-up, moves,
> input shaping, pressure advance, endstops, heating, languages), but it **has not
> been run on a real printer**. Everything below is untested on hardware.

### Build

```
pio run -e MK3S_SKR_MINI_E3_V3
```

The result is `.pio/build/MK3S_SKR_MINI_E3_V3/firmware.bin`. Every push to GitHub
also builds it (Actions tab, artifact `firmware-MK3S_SKR_MINI_E3_V3`).

The translations (`lang/po`) are added to `firmware.bin` after linking by
`buildroot/scripts/lang.py`, which needs the Python packages `polib` and `pyelftools`
(installed automatically if missing). Flash `firmware.bin`, not `firmware.elf`: only
the `.bin` contains the language tables.

### Install

1. Copy `firmware.bin` to the root of a FAT32 micro-SD card.
2. Put the card into the SKR Mini E3 V3 and power the board. The BigTreeTech
   bootloader flashes the file and renames it to `FIRMWARE.CUR`.
3. Connect over USB at 115200 Bd (any baud rate works, it is a USB CDC port).

On the first start the settings EEPROM of the board is erased if it contains the
settings of another firmware, the printer then starts like a new MK3S: run the
**Wizard** (self test, XYZ calibration, first layer calibration).

### Wiring

See [docs/WIRING.md](docs/WIRING.md) and the [wiring picture](docs/wiring.png). In short: motors, heaters and thermistors go to
the usual headers, the P.I.N.D.A. to the Z-PROBE header (its thermistor to the SERVOS
pin with a 4.7 kΩ pull-up), the IR filament sensor to E0-STOP (5 V sensor signals through
a Schottky diode), the 5 V fans with + to 5 V and − to FAN0/FAN1 − (the SKR fan outputs
are 24 V), the TMC2209 DIAG jumpers X/Y/Z must be installed, and the display is a **480x320 color TFT** (ST7796S, SPI) with a
KY-040 encoder and a buzzer, wired to EXP1 and three spare headers. The Creality
Ender-3 LCD (`-DLCD_ENDER3`, plug and play) and the original MK3S LCD (`-DLCD_MK3S`,
custom harness) are build options.

![status screen on the color TFT](docs/tft_status_printing.png)

### Feature status (SKR Mini E3 V3)

| Prusa MK3S feature | On the SKR Mini E3 V3 |
|---|---|
| G-code, planner, arcs, MBL (G80), XYZ calibration (G45/M45), Z calibration, PINDA temp. calibration (G76), Live Z, steel sheets | Prusa code unchanged |
| Input shaper (MK3.5) | **new**: MZV X 50.7 Hz / Y 40.6 Hz (MK3.5 defaults), Y lowered with the bed weight (M74); M593 to change |
| Pressure advance (MK3.5, M572) | **new**, replaces Linear Advance 1.5; M900 K values are used as the pressure advance |
| Speeds / accelerations | MK3.5 limits: up to 300 mm/s and 7000 mm/s² on X/Y (M203/M201), MK3.5 defaults and jerk |
| LCD menus, wizard, self test, statistics, fail stats | unchanged menus on a 480x320 color TFT with a graphical status screen; or as 20x4 text on the Creality Ender-3 display (`-DLCD_ENDER3`) or the original MK3S LCD (`-DLCD_MK3S`) |
| Print from SD | on-board micro-SD slot |
| Print over USB (PrusaSlicer, OctoPrint, M862 checks) | native USB, reports as MK3S |
| Thermal model, temperature runaway, min/max temp protection | unchanged; "ambient" is the STM32 temperature sensor instead of the EINSy board thermistor |
| Sensorless homing | TMC2209 StallGuard4, sensitivity in Calibration > Homing sensitivity. X/Y print in spreadCycle (full torque for the MK3.5 speeds) and use stealthChop only while homing, because StallGuard4 works only there. **No crash detection, no belt test.** See [docs/PORTING.md](docs/PORTING.md) |
| Speed mode | **new**: files sliced for the stock MK3S run faster, up to 300 mm/s and 7000 mm/s². See [docs/SPEED.md](docs/SPEED.md) |
| Normal / Stealth mode, motor currents (M911-M913), microstepping (M350) | yes, currents converted for the 0.11 Ω sense resistors |
| IR filament sensor, runout, autoload | yes (digital input) |
| Fan check, Noctua/alt-fan detection | yes, needs the tach wires (see wiring) |
| Power panic recovery | yes, needs a power-fail signal on PWR-DET |
| MMU2S / MMU3 | under development, untested: on the TFT header (no reset wire, reset over serial) |
| Quiet heatbed PWM | same automaton on a hardware timer |
| Languages | all 14 languages of the Prusa release (en, cs, de, es, fr, it, pl, nl, ro, hu, hr, sk, sv, no), stored in the internal flash and selectable directly from the menu |
| Crash dumps (D20-D22), memory dump menu | **no** (needs the external SPI flash) |
| TMC2130 linearity correction | **no** (the TMC2209 has no programmable wave table) |
| LCD backlight dimming, PSU/bed voltage readout, Raspberry Pi port, MMU reset wire | **no** (not available on the board) |
| Firmware update over USB (PrusaSlicer) | **no**, use the SD card bootloader |

## Input shaping and MK3.5 speeds

The motion engine applies the input shaper of the MK3.5 to X and Y, and pressure
advance to the extruder. Its defaults are those of the MK3.5:

| Setting | Default | G-code |
|---|---|---|
| X shaper | MZV, 50.7 Hz, damping 0.1 | `M593 X F50.7 T2 D0.1` |
| Y shaper | MZV, 40.6 Hz, damping 0.1 | `M593 Y F40.6 T2 D0.1` |
| Y weight adjust | -20 Hz at 800 g on the bed | `M593 A-20 M800`, `M74 W<grams>` |
| Pressure advance | off | `M572 S<seconds> W<smooth time>`, or `M900 K<value>` |
| Max. feedrate X/Y | 200 mm/s (limit 300) | `M203` |
| Max. acceleration X/Y | 1250 mm/s² (limit 7000) | `M201`, `M204` |

`M593` without parameters prints the settings and the motion engine statistics,
`M593 W` stores the input shaper settings in the EEPROM, `M593 X F0` disables the
shaper of an axis.

**PrusaSlicer:** use the **Original Prusa MK3.5 & MK3.5S** printer profile (with or
without MMU3) and its print and filament profiles as they are. One setting must be
changed: *Printer Settings > General > Firmware > Supports binary G-code* **off** (this
firmware reads text G-code only; the MK3.5 profiles write binary `.bgcode` by default).
The MK3.5 G-code is translated:

| MK3.5 G-code | Here |
|---|---|
| `M862.3 P "MK3.5"`, `M862.5 P2`, `M862.6`, `M115 U6.x` | accepted (no model, level or firmware version prompts) |
| `M555` (print area) | stored for G29; restores the stored input shaper and pressure advance (the MK3.5 end G-code switches both off) |
| `G28` | homing only (the plain MK3S `G28` would also level the whole bed) |
| `G29 P1`, `G29 P1 X Y W H C`, `G29 P3.x`, `G29 A` | collects the print and purge areas, then `G80` over them |
| `M486` (object labels) | ignored |
| `M572 S` (filament pressure advance) | ignored by default: the LCD value is used (Settings > Input shaper, PA > PA from G-code) |
| `M593`, `M74`, per layer `M201` | as on the MK3.5 |

The MK3S profiles work as before (`G28 W`, `G80`; `M900 K` is pressure advance, ignored like `M572 S` unless PA from G-code is on).

X/Y print in spreadCycle like on the MK3.5: stealthChop, the only mode in which the
TMC2209 detects stalls, shifted layers at these speeds. There is therefore no crash
detection. The Stealth mode (Settings > Mode) uses stealthChop, capped at 100 mm/s and 2000 mm/s² on X/Y
(less torque than spreadCycle: no lost steps).

The input shaper frequencies of the MK3.5 were measured by Prusa on the MK3.5 / MK3S
mechanics. Belts, frame and bed weight make them differ slightly between printers;
they can be changed with M593 (measure the resonance with an external accelerometer: docs/SHAKER.md).

## Repository layout

| Path | Content |
|---|---|
| `Firmware/` | Prusa-Firmware sources (the first commit is the unmodified v3.14.1) |
| `Firmware/hal_stm32/` | STM32 hardware abstraction layer |
| `Firmware/motion/` | motion engine: input shaper, pressure advance, step generation |
| `Firmware/pins_FYSETC_CHEETAH_V3.h`, `Firmware/variants/MK3S-CHEETAH_V3.h` | Cheetah V3 pin map and printer configuration |
| `Firmware/pins_SKR_MINI_E3_V3.h`, `Firmware/variants/MK3S-SKR_MINI_E3_V3.h` | SKR Mini E3 V3 pin map and printer configuration (hardware related changes marked `SKR:`) |
| `buildroot/` | PlatformIO board definition, STM32 variant (from Marlin), build scripts |
| `lang/` | Prusa translations (`po/`) and language table tools |
| `test/renode/` | emulator test harness (see [docs/PORTING.md](docs/PORTING.md)) |
| `test/motion/` | host unit test of the motion engine against an exact model |
| `docs/` | wiring and porting notes |
| `README_PRUSA.md` | the original Prusa-Firmware README |

## License

GPL v3, like Prusa-Firmware (see `LICENSE`). The STM32 board definition and variant
files are taken from [Marlin](https://github.com/MarlinFirmware/Marlin) (GPL v3) and
STMicroelectronics (BSD 3-clause). "Original Prusa" and "Prusa" are trademarks of
Prusa Research; this project is not affiliated with Prusa Research, FYSETC or BigTreeTech.
