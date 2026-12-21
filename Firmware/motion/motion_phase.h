//! @file
//! @brief Phase correction of the X and Y motors: settings, EEPROM and the angle reference
//!
//! The step timing itself is in motion_core.cpp. Here: when it may run. It needs the electrical
//! angle of the motor, read from the driver (MSCNT) twice after homing the axis, before and
//! after the last short move: the difference also proves the reading and gives the direction.
//! M970 / M971, see docs/PHASE.md.
#pragma once
#include <stdint.h>

#ifdef MOTION_PHASE_CORRECTION
void motion_phase_init();                    //!< load the profile from the EEPROM
void motion_phase_update();                  //!< driver settings changed: may the correction run?
void motion_phase_invalidate(uint8_t axis);  //!< the motor was stepped or reset behind the engine's back
void motion_phase_home_ref(uint8_t axis, bool second); //!< at rest, before / after the last homing move
void gcode_M970();
void gcode_M971();
#else
inline void motion_phase_init() {}
inline void motion_phase_update() {}
inline void motion_phase_invalidate(uint8_t) {}
inline void motion_phase_home_ref(uint8_t, bool) {}
#endif
