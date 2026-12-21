# Tuning the X / Y motor chopper with an accelerometer

`tools/chopper/chopper_tune.py` runs on a Raspberry Pi or a laptop. It moves X or Y at constant speeds,
measures the vibration with an accelerometer and compares chopper (spreadCycle) settings with
the current one. The printer needs **no new firmware**.

> Status: tested with a simulated printer and sensor only (`tools/chopper/test_chopper_tune.py`).
> It has not run on a real printer yet. Stay next to the printer.

What to expect: less motor ripple can mean finer walls, but it does not have to. The MK3S motors
run at a low current here, where the difference between settings may be small. "Keep the current
setting" is a normal result.

## Setup

Sensor: an ADXL345 on the Pi's SPI pins (wiring: [SHAKER.md](SHAKER.md#wiring-raspberry-pi-3b-spi0-40-pin-header)),
or a BTT S2DW flashed with `s2dw_usb.uf2` ([SHAKER.md](SHAKER.md#laptop--btt-s2dw-no-raspberry-pi-no-klipper)).

```
sudo apt install python3-numpy python3-serial python3-spidev
python3 tools/shaker/adxl345_pi.py --test
```

Keep `tools/chopper` and `tools/shaker` side by side: the tuner uses the sensor code of the shaker.

### Laptop instead of the Pi (macOS, Linux, Windows)

Printer and S2DW (flashed with `s2dw_usb.uf2`) both plugged into the laptop, as for the
[input shaper](SHAKER.md#laptop--btt-s2dw-no-raspberry-pi-no-klipper). The ports are found by themselves.

```
python3 -m pip install numpy pyserial
python3 tools/shaker/laptop_s2dw.py --test
```

## Run

1. Disconnect OctoPrint from the printer; on a laptop, unplug the printer from the Pi and plug it into the
   laptop, and close the slicer.
2. Mode Normal, nothing printing, heaters off.
3. **Home the printer first, then mount the sensor.** Homing Z with a sensor below the nozzle
   would press it into the bed. X: on the nozzle carriage. Y: on the bed. Fix it rigidly and leave
   the cable free over the whole travel (X 30..220 mm, Y 15..195 mm, nozzle 50 mm up).
4. See the plan, then start:

   ```
   python3 tools/chopper/chopper_tune.py X --dry-run
   python3 tools/chopper/chopper_tune.py X
   ```

   An S2DW is used if one is plugged in, else the ADXL345. If Settings > Motor current shows another chopper preset than
   Default, name it: `--current quiet` (or `quieter`, `lowfreq`, or the four numbers).
5. It takes about 13 minutes per axis. Ctrl-C stops it after the move that is running; the
   current setting is restored. In an emergency switch the printer off.
6. Take the sensor off, home the printer. Then the same with `Y` and the sensor on the bed.

## Result

The program recommends a setting only if it was better by more than the scatter over all rounds,
not worse than 10 % at any speed or direction, and without clicks. It prints a line such as

    TMC_SET_CHOP_X 3 5 3 2

The numbers are the register values TOFF, HSTRT, HEND, TBL. Send the line to try it (it lasts until
the next restart), listen to the motor, and compare a test print. To keep it, put the line into
the start G-code. Without it the printer uses the preset of Settings > Motor current.

`chopper_<axis>_<date>.json` contains every measurement.

* **motor ripple**: the vibration at the frequencies of the motor (once, twice and four times per
  0.64 mm), as displacement in um. This is what leaves fine vertical lines 0.64 mm apart.
* **all vibration**: everything the sensor sees, also belts and bearings.
* The accelerometer does not hear the chopper itself. Settings with an estimated chopper
  frequency below 30 kHz are not tried, but listen anyway.

After changing the motor current, repeat the measurement.

The method follows [chopper-autotune](https://github.com/anton-vinogradov/chopper-autotune) for Klipper.
