#!/bin/sh
# Speed mode (M976): a file with the limits of the stock MK3S runs with up to 300 mm/s and higher
# acceleration after the first layers, and ends exactly at the target. As sliced: MMU tool changes
# (M220 B ... M220 R), files with higher limits, Stealth mode.
# Needs the Cheetah build (RENODE_BOARD=cheetah). About 2 minutes.
set -e
cd "$(dirname "$0")"
exec python3 run.py --board cheetah --boot 7 --wait 0.05 --quantum 0.0001 \
  --expect 'Speed mode waits \(first layer\), P200 A7000' \
  --expect 'Speed mode on, P200 A7000, layer 1.00, flow limit 15.0 mm3/s' \
  --expect 'E:7\.90 Count X: (6[5-9]|7\d)\.\d+ Y:100\.00' \
  --expect 'X:10\.00 Y:100\.00 Z:0\.60 E:7\.90 Count X: (2\d|3[0-5])\.' \
  --expect 'X:10\.00 Y:100\.00 Z:0\.60 E:7\.90 Count X: 10\.00 Y:100\.00 Z:0\.60 E:7\.90' \
  --expect 'X:30\.00 Y:100\.00 Z:0\.60 E:9\.00 Count X: 30\.00 Y:100\.00 Z:0\.60 E:9\.00' \
  --expect 'Speed mode waits \(tool change\)' \
  --expect 'waits \(file has higher limits than a stock MK3S\)' \
  --expect 'value out of range' \
  --expect 'Speed mode waits \(Stealth mode\), P150 A5000' \
  --expect 'motion: \d+ blocks, \d+ planner underruns, 0 step underruns' \
  "M976 S1 P200 A7000" "M302" "M201 X1000 Y1000 Z200 E5000" "M203 X200 Y200 Z12 E120" \
  "M204 P1250 R1250 T1250" "M205 X8 Y8" "M83" "G92 X10 Y100 Z0.2 E0" \
  "G1 X12 E0.1 F1200" "G1 Z0.4 F720" "M976" "M204 S1000" "M220 S999" "G1 X40 E1 F48" "@3" "M220 S100" \
  "G1 X140 E3.4 F11040" "M400" "G1 Z0.6 F720" "G1 X10 F10800" "M400" "@1.6" "M976" \
  "G1 X110 E3.4 F3600" "@0.5" "M114" "M400" "@1" "G1 X10 F10800" "@0.25" "M114" "M400" "@0.5" "M114" \
  "G3 X30 Y100 I10 J0 E1.1 F3600" "M400" "@0.5" "M114" \
  "M220 B" "M976" "M220 R" "M201 X7000 Y7000" "M976" "M201 X1000 Y1000" "M976 P900" "M976 P150 A5000" \
  "M593" "M915" "@1" "M976" "@0.3"
