# Input shaping and Speed mode for the stock MK3S/MK3S+ (Einsy RAMBo)

A patch for the unmodified Prusa Firmware 3.14.1. It is separate from the Cheetah firmware in the
rest of this repository; the Cheetah images do not run on an Einsy and the other way round.

**State: tested in a simulator only. It has not run on a real printer.**

## What changes

- Input shaper for X and Y with ZV, ZVD, MZV and EI, set in **Calibration > Input shaper** or with
  `M593`. It is **on by default** with the MK3.5 values: MZV, X 50.7 Hz, Y 40.6 Hz, damping 0.1.
- **Speed mode** in Settings > Mode: files sliced with the standard MK3S profiles run faster. Off by
  default, see below.
- `M201`/`M203` accept up to 4000 mm/s² and 250 mm/s for X/Y in normal mode (stock: 2500 and 200).
  The default values stay as they are.
- English only. The multi-language build does not fit (3.6 KB too large).

Menus, calibration, MMU, crash detection and power panic are the stock ones. Homing and probing use
the stock step routine.

## Install

1. Write down your live Z and print a stock file, to compare with later.
2. Flash the `.hex` with PrusaSlicer: Configuration > Flash Printer Firmware, over USB.
3. Go back at any time by flashing the stock 3.14.1 `.hex` from Prusa the same way.

## First tests

Stay next to the printer, with the power switch in reach.

1. Home, run the self test, then switch both shapers to "Off" in Calibration > Input shaper and print
   something small.
2. Choose "Shaper defaults" in the same menu. The values were measured by Prusa on the MK3.5; your
   printer may differ.
3. Print the same file again. `M593` alone shows the settings and whether shaping is on. "Waits for
   G28 and G80" is normal until the printer was homed and the bed probed.
4. "Underruns" should stay 0. A higher number means the processor was too slow for a moment and the
   motion paused for a fraction of a millisecond; please note the file.
5. Then try the Speed mode with the same file, first with Speed accel 2000, and raise it in steps.

## Menu

Calibration > Input shaper, hidden while printing. Changes are stored at once.

| Item | Function |
|---|---|
| X shaper, Y shaper | click for the next type: ZV, ZVD, MZV, EI, Off |
| X freq., Y freq. | turn to change by 0.1 Hz, faster when turned fast; click to store |
| Shaper defaults | back to the MK3.5 values |

## Speed mode

**Settings > Mode** (also in *Tune* during a print) steps through Normal, **Speed** and Stealth.
Nothing changes in the slicer. With PrusaSlicer's "0.20mm SPEED @MK3" and the default settings:

| | File | Speed mode |
|---|---|---|
| Inner / outer walls | 60 / 35 mm/s | 120 / 70 mm/s |
| Top layer, gap fill, supports | 50 / 40 / 50 mm/s | 100 / 80 / 100 mm/s |
| Bridges | 25 mm/s | 50 mm/s |
| Infill | flow limit of the filament | the same |
| Travel | 180 mm/s | 250 mm/s |
| Acceleration, walls / rest | 800 / 1000 mm/s² | 2560 / 3200 mm/s² |

Linear Advance limits the acceleration of printing moves as on the stock printer: with K 0.05 (PLA) to
about 2650 mm/s², with K 0.08 (PETG) to about 1650 mm/s² (0.45 x 0.2 mm lines).

As sliced:

- the **first layer** (the second one has the higher acceleration only),
- everything that would need more **filament flow** than the fastest move of the file so far; PrusaSlicer
  keeps all moves below the maximum of the filament. Flexible filament prints as sliced, files without
  fast infill gain little. Every MMU filament has its own limit,
- **small layers**: judged by the layer before, a layer is not planned shorter than 10 s,
- **MMU tool changes** (between `M220 B` and `M220 R`),
- files which set higher limits than those of the stock MK3S (200 mm/s, 1250 mm/s²).

The remaining time on the LCD is corrected: after the first layer the printer compares the time of the
slicer (`M73`) with the clock. It needs some minutes to settle; until then the time is too long. OctoPrint
and the serial output still show the time of the slicer.

With Mode at Speed two more items appear below it. They are stored and may be changed during a print:

| Item | Meaning |
|---|---|
| Speed boost | highest factor of the speeds: 150, 200 (default), 250 or 300 % |
| Speed accel | what 1250 mm/s² in the file becomes: 2000 to 4000 (default) mm/s² |

If layers shift, corners ring or crash detection reports crashes that did not happen, lower Speed accel
first. The remaining time comes from the slicer and is too long.

`M976` reports the state; `M976 S1` / `S0` switches the mode, `P` (100 to 300) and `A` (1250 to 4000) set
the values.

## M593

Changes are stored with `M500`. `M502` loads the MK3.5 values.

| Parameter | Meaning |
|---|---|
| `X`, `Y` | axis, both if none is given |
| `F` | frequency in Hz (10 to 200), 0 = off (the frequency is kept) |
| `D` | damping ratio, 0 to 0.5 (0.1 is a good start) |
| `T` | 0 = ZV, 1 = ZVD, 2 = MZV, 3 = EI |

Too low a frequency for the type is refused: the filter covers at most about 30 ms.

To find the frequency print a ringing tower with shaping off: frequency = speed (mm/s) / distance
between two ripples (mm).

## How it works

`input_shaper.cpp` follows the trapezoids of the planner in slots of 1.024 ms, filters the distances
and hands the step interrupt the number and timing of the steps of a slot. Eight slots are computed
ahead. The filter needs 256 bytes whatever the speed is. All axes are delayed alike; Z and E
(with Linear Advance) use the filter of Y.

## Simulator results

ATmega2560 in simavr running the complete firmware:

| | Stock | With shaper |
|---|---|---|
| Flash (of 253,952 bytes) | 230,744 | 246,462 |
| Static RAM (of 8,192 bytes) | 5,665 | 6,330 |
| Residual vibration after a stop, 2500 mm/s² | 53 to 79 µm | ZV 9 to 21 µm, EI 7 to 16 µm |

The vibration figures are calculated for ideal 45 Hz (X) and 38 Hz (Y) resonances, also with the
real one 10 % off.

- No underruns, including 250 mm/s on X and Y at once with 4000 mm/s².
- The physical steps matched the commanded position exactly in every finished run.
- Crash detection and power panic were triggered during fast shaped moves: the printer stopped at
  once, the position stayed exact, and power panic took as long as without shaping.
- Speed mode: a test layer with walls, circles and infill (`test/speed.py`) took 13.8 s instead of
  23.6 s, also without underruns and with exact positions.
- Steps are even at low speed (`test/slow.gcode`, `test/jit.py`). Builds up to test3 made a step up to
  1 ms early, about 25 times per second at 10 mm/s: motors ticked or buzzed. Fixed in test4.
- Files with very many short segments print about 3 to 7 % slower than stock, because the processor has
  less time to plan.

Known limits:

- Whether crash detection gives false alarms at the higher acceleration cannot be simulated.
- After a detected crash or power failure up to about 1 mm of the line may be missing, as the
  planner is slightly ahead of the motors.
- About 600 bytes less memory are left for the stack than stock (1,876 instead of 2,527). The
  tests used at most 770. The SD card and the MMU were not part of the tests.

## Build

```bash
git clone --branch v3.14.1 https://github.com/prusa3d/Prusa-Firmware.git
```

```bash
cd Prusa-Firmware && git apply /path/to/input-shaper-3.14.1.patch
```

Then build the target `MK3S_ENGLISH` as described in Prusa's README.

`test/sim.c` is the simulator (needs simavr), `ana.py` and `vib.py` evaluate its step trace.
