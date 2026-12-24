//! @file
//! STM32 port: Speed mode (Settings > Mode). Files sliced with the standard MK3S profiles run
//! faster, up to the limits of this printer. See docs/SPEED.md.
#pragma once
#include <stdint.h>

void speed_mode_init();               //!< settings from the EEPROM
bool speed_mode_selected();
void speed_mode_select(bool on);      //!< stored
uint16_t speed_mode_boost();          //!< percent
void speed_mode_next_boost();
uint16_t speed_mode_accel();          //!< mm/s^2 for what the file prints with 1250
void speed_mode_next_accel();
void speed_mode_reset();              //!< homing: a new print starts
void speed_mode_hold(bool on);        //!< M220 B / M220 R around an MMU tool change
//! G0/G1/G2/G3 with X or Y: factor of the speed. The planner uses the higher limits until speed_mode_end()
//! @param length mm
float speed_mode_begin(float length);
void speed_mode_end();
//! Current move: factor of the acceleration, 0 = not a fast move
float speed_mode_accel_factor();
void gcode_M976();
