# Input shaping for the stock MK3S/MK3S+ (Einsy RAMBo)

A patch for the unmodified Prusa Firmware 3.14.1. It is separate from the Cheetah firmware in the
rest of this repository; the Cheetah images do not run on an Einsy and the other way round.

**State: tested in a simulator only. It has not run on a real printer.**

## What changes

- Input shaper for X and Y with ZV, ZVD, MZV and EI, set in **Calibration > Input shaper** or with
  `M593`. It is **on by default** with the MK3.5 values: MZV, X 50.7 Hz, Y 40.6 Hz, damping 0.1.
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
5. Then raise the acceleration in steps (e.g. 1250, 2000, 3000, 4000).

## Menu

Calibration > Input shaper, hidden while printing. Changes are stored at once.

| Item | Function |
|---|---|
| X shaper, Y shaper | click for the next type: ZV, ZVD, MZV, EI, Off |
| X freq., Y freq. | turn to change by 0.1 Hz, faster when turned fast; click to store |
| Shaper defaults | back to the MK3.5 values |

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
| Flash (of 253,952 bytes) | 230,744 | 241,470 |
| Static RAM (of 8,192 bytes) | 5,665 | 6,275 |
| Residual vibration after a stop, 2500 mm/s² | 53 to 79 µm | ZV 9 to 21 µm, EI 7 to 16 µm |

The vibration figures are calculated for ideal 45 Hz (X) and 38 Hz (Y) resonances, also with the
real one 10 % off.

- No underruns, including 250 mm/s on X and Y at once with 4000 mm/s².
- The physical steps matched the commanded position exactly in every finished run.
- Crash detection and power panic were triggered during fast shaped moves: the printer stopped at
  once, the position stayed exact, and power panic took as long as without shaping.
- Files with very many short segments print 3 to 5 % slower than stock, because the processor has
  less time to plan.

Known limits:

- After a detected crash or power failure up to about 1 mm of the line may be missing, as the
  planner is slightly ahead of the motors.
- About 600 bytes less memory are left for the stack than stock (1,917 instead of 2,527). The
  tests used at most 770. The SD card, the LCD menus and the MMU were not part of the tests.

## Build

```bash
git clone --branch v3.14.1 https://github.com/prusa3d/Prusa-Firmware.git
```

```bash
cd Prusa-Firmware && git apply /path/to/input-shaper-3.14.1.patch
```

Then build the target `MK3S_ENGLISH` as described in Prusa's README.

`test/sim.c` is the simulator (needs simavr), `ana.py` and `vib.py` evaluate its step trace.
