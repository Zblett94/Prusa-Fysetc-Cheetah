# Speed mode

**Settings > Mode** (also in *Tune* during a print) steps through Normal, **Speed** and Stealth.
In Speed mode a file sliced with the standard MK3S profiles of PrusaSlicer runs faster, up to
the limits of this firmware (300 mm/s, 7000 mm/s² on X/Y). Nothing changes in the slicer.

Not tested on a printer yet. Stay with the first print, and use the 0.20mm SPEED profile with PLA.

## What it does

| | File (0.20mm SPEED @MK3) | Speed mode, defaults |
|---|---|---|
| Inner / outer walls | 60 / 35 mm/s | 120 / 70 mm/s |
| Top layer, gap fill, supports | 50 / 40 / 50 mm/s | 100 / 80 / 100 mm/s |
| Bridges | 25 mm/s | 50 mm/s |
| Infill | flow limit of the filament | the same: it is at the limit already |
| Travel | 180 mm/s | 300 mm/s |
| Acceleration, walls / rest | 800 / 1000 mm/s² | 4480 / 5600 mm/s² |

Input shaper and pressure advance stay as set.

## What it leaves alone

- **First layer**: speed and acceleration as sliced. The second layer has the higher
  acceleration only.
- **Filament flow**: the highest flow the file itself uses is the limit. PrusaSlicer keeps every
  move below the maximum flow of the filament, and the infill of the SPEED profiles reaches it.
  So PETG gets less than PLA, and flexible filament prints as sliced. Files without fast infill
  (vase, 0 % infill) gain little. With an MMU every filament has its own limit.
- **Small layers**: a layer is not planned shorter than 15 s, judged by the layer before it, so
  that it can cool.
- **MMU tool changes** (ramming, purging): as sliced.
- **Files for a fast printer**: if the file sets limits above those of the stock MK3S (200 mm/s,
  1250 mm/s²), its speeds are used as they are.
- **Stealth mode**, moves outside of a print, homing, calibration.

## Settings

With Mode at Speed, two more items appear below it. They may be changed during a print and are stored.

| Item | Meaning |
|---|---|
| Speed boost | highest factor of the speeds: 150, 200 (default), 250 or 300 % |
| Speed accel | what 1250 mm/s² in the file becomes: 2000 to 7000 (default) mm/s² |

If layers shift, corners ring or the walls look rough, lower *Speed accel* first: Prusa's own profile
for the MK3.5, which has the same mechanics, prints with at most 4000 mm/s².

`M976` reports the state, for example `Speed mode on, P200 A7000, layer 2.00, flow limit 15.0 mm3/s`
(`layer`: the factor the cooling time allows). `M976 S1` / `S0` switches the mode, `P` (100 to 300)
and `A` (1250 to 7000) set the values.

The remaining time on the display and in OctoPrint comes from the slicer, so it is too long.

## Tests

`test/motion/run.sh` checks the rules above on the PC, `test/renode/speed_test.sh` the firmware in the
emulator.
