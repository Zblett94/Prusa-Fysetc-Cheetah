# Phase correction of the X and Y motors (M970, M971)

The firmware for the FYSETC Cheetah can shift the steps of the X and Y motors in time so that the
motors turn more evenly: less motor ripple, i.e. fewer fine vertical lines (VFA) and less noise.
It is **off** until it was measured on the printer and switched on.

> Status: tested in host tests, in the emulator (`test/renode/phase_test.sh`) and with a simulated
> printer and sensor. **It has not run on a real printer yet.** Stay next to the printer.

What to expect: the similar Klipper plugin
([klipper-phase-correction](https://github.com/tetsu97/klipper-phase-correction)) reports 57 to 89 %
less *motor* ripple with TMC2209 drivers, but only 7 to 14 % less vibration in total. Lines from the
belt teeth (2 mm apart) or the bearings stay.

## How it works

A stepper motor does not follow its steps exactly: the error repeats every 4 full steps (0.64 mm on X
and Y of the MK3S) and contains the harmonics 1, 2 and 4. Prusa's phase stepping corrects it with the
coil currents. The TMC2209 has a fixed current table, so here every step is made a little earlier or
later: the commanded position gets the inverse error, usually a few um, 20 um at most.

* No step is added or lost, the position after every move is exact.
* Off below 2 mm/s, full from 10 mm/s; it fades out above the highest measured speed (at 1.5 times).
* The electrical angle of the motor is read from the driver when the axis is homed. Before homing,
  after a driver reset or xyz calibration the correction is off.
* It is also off in Stealth mode, and when motor current or chopper differ from the measurement.
* Off means: the same steps as without it. Works together with input shaper and pressure advance.

## Measure

Sensor, wiring, laptop or Pi: exactly as for the [chopper tuner](CHOPPER.md#setup). Keep
`tools/phase`, `tools/chopper` and `tools/shaker` side by side.

1. **First** choose the motor current and the chopper setting. A later change switches the
   correction off and needs a new measurement.
2. Disconnect OctoPrint, mode Normal, heaters off. Home the printer, **then** mount the sensor (X: on
   the nozzle carriage, Y: on the bed), its cable free over the whole travel. The motors must stay on
   until the start: when the printer forgot its position, it wants to be homed again.
3. Start it, about 21 minutes per axis:

   ```
   python3 tools/phase/phase_tune.py X --dry-run
   python3 tools/phase/phase_tune.py X
   ```

4. It keeps the correction only if on is clearly better than off, and not worse at any speed that
   matters. Otherwise, after an error or Ctrl-C the previous state is restored. Nothing is stored.
5. Take the sensor off, home, compare a test print. To keep the correction: `M970 W`.

## G-codes

| Command | |
|---|---|
| `M970` | report: on, or off with the reason, and the coefficients |
| `M970 X1 Y1`, `M970 X0 Y0` | on, off |
| `M970 W` | store the present state and coefficients |
| `M971 X S0 V40 D0 A60:10 B40:20 C20:30` | coefficients: speed point 0 to 5, its speed in mm/s, direction (1 = negative), harmonics 1, 2, 4 as amplitude (1/20 electrical degree) : phase (1/256 turn) |
| `M971 X R` | remove the coefficients of the axis and switch it off |

`M970 X0 Y0` followed by `M970 W` switches it off for good.
