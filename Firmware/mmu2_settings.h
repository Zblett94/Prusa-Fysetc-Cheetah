//! @file
//! STM32 port: MMU distances and the extruder speed limit of the MMU sequences, adjustable on
//! the LCD (Settings > MMU settings) and stored in the EEPROM (EEPROM_MMU_SETTINGS).
//! Without MMU_SETTINGS_MENU the getters return the compile time values of the MMU config.
#pragma once
#include <stdint.h>

namespace MMU2 {

enum class Setting : uint8_t {
    FSensorToGears = 0, //!< filament sensor to the extruder gears (MMU2_FILAMENT_SENSOR_POSITION)
    PastGears,          //!< the MMU pushes this far past the gears (MMU2_LOAD_DISTANCE_PAST_GEARS)
    GearsToHeatbreak,   //!< extruder PTFE tube: gears to the heatbreak (MMU2_EXTRUDER_PTFE_LENGTH)
    Heatbreak,          //!< heatbreak to the nozzle (MMU2_EXTRUDER_HEATBREAK_LENGTH)
    MaxFeedRate,        //!< speed limit of every extruder move of the MMU code, mm/s
    Count
};

float setting(Setting s);
float setting_default(Setting s);
float setting_min(Setting s);
float setting_max(Setting s);
//! store a value (clamped to its range); the extra load distance is sent to the MMU at once
void setting_set(Setting s, float v);
void settings_defaults();
//! read the stored values (at start-up, before the MMU connects)
void settings_load();

//! extra load distance sent to the MMU (register 0x0b): FSensorToGears + PastGears
uint8_t tool_change_load_length();
//! length of the load check (forward and back): gears to the nozzle minus 5 mm, as the MK3S
float check_filament_presence_length();

} // namespace MMU2
