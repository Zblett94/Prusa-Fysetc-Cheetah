#!/bin/sh
# Phase correction: refused until the axis was homed, angle reference and direction found while
# homing (the stall inputs are held active, so every homing move ends at once), exact end
# position with the correction running, off in Stealth mode and after a chopper change.
# Needs the Cheetah build (RENODE_BOARD=cheetah).
set -e
cd "$(dirname "$0")"
exec python3 run.py --board cheetah --boot 8 --wait 0.3 --quantum 0.0001 \
  --expect 'phase correction X: off, home first' \
  --expect 'M971 X S0 V40 D0 A60:10 B40:20 C20:30' \
  --expect 'correction too large' \
  --expect 'phase correction X: on\s+echo:M971 X S0 V40 D0 A60:10 B40:20 C20:30' \
  --expect 'phase correction Y: on\s' \
  --expect 'X:50\.00 Y:60\.00 .*Count X: 50\.00 Y:60\.00' \
  --expect 'motion: \d+ blocks, \d+ planner underruns, 0 step underruns' \
  --expect 'phase correction X: off, motor current or chopper changed' \
  --expect 'phase correction X: off, Stealth mode' \
  --forbid 'no angle reference' \
  "M971 X S0 V40 D0 A60:10 B40:20 C20:30" "M971 X S0 D1 A60:110 B40:20 C20:30" \
  "M971 X S1 V120 D0 A50:10 B40:20 C20:30" "M971 X S1 D0 A250:10" \
  "M971 Y S0 V60 D0 A80:10" "M970 X1 Y1" \
  "!gpioPortA OnGPIO 2 true" "!gpioPortA OnGPIO 3 true" "G28 X" "@4" "G28 Y" "@4" \
  "!gpioPortA OnGPIO 2 false" "!gpioPortA OnGPIO 3 false" "M970 W" \
  "G1 X150 Y100 F9000" "G1 X50 Y60 F4800" "M400" "@2" "M114" "M593" \
  "TMC_SET_CHOP_X 3 3 1 2" "M970" "TMC_SET_CHOP_X 3 5 1 2" "M915" "@1" "M970"
