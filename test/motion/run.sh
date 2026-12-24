#!/bin/sh
# Build and run the host unit tests of the motion engine and the Speed mode
set -e
cd "$(dirname "$0")"
c++ -std=gnu++17 -O2 -Wall -Wextra -fsingle-precision-constant -DMOTION_CORE_TEST -DMOTION_PHASE_CORRECTION -o test_motion \
    test_motion.cpp ../../Firmware/motion/motion_core.cpp ../../Firmware/motion/input_shaper.cpp
c++ -std=gnu++17 -O2 -Wall -Wextra -fsingle-precision-constant -DMOTION_CORE_TEST -o test_speed_mode \
    test_speed_mode.cpp ../../Firmware/motion/speed_mode_core.cpp
./test_speed_mode
exec ./test_motion
