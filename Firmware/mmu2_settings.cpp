//! @file
//! STM32 port: MMU distances and the MMU extruder speed limit, adjustable on the LCD
//! (Settings > MMU settings), stored in the EEPROM: magic + 5 x uint16 (tenths of mm or mm/s).
#include "mmu2_settings.h"
#include "mmu2_config.h"
#include "Marlin.h"
#include "eeprom.h"
#include "cmdqueue.h"
#include "mmu2.h"
#include <stdio.h>

namespace MMU2 {

#ifndef MMU2_EXTRUDER_MAX_FEED_RATE
#define MMU2_MAX_FEED_RATE_DEFAULT 120.0F // no limit below the E feed rate limit
#else
#define MMU2_MAX_FEED_RATE_DEFAULT MMU2_EXTRUDER_MAX_FEED_RATE
#endif

static const float defaults[] = {
    MMU2_FILAMENT_SENSOR_POSITION, MMU2_LOAD_DISTANCE_PAST_GEARS, MMU2_EXTRUDER_PTFE_LENGTH,
    MMU2_EXTRUDER_HEATBREAK_LENGTH, MMU2_MAX_FEED_RATE_DEFAULT };
static const float mins[] = { 0, 0, 10, 5, 10 };
static const float maxs[] = { 60, 30, 100, 40, 120 };
static_assert(sizeof(defaults) / sizeof(defaults[0]) == (uint8_t)Setting::Count, "one default per setting");

static float values[(uint8_t)Setting::Count] = {
    MMU2_FILAMENT_SENSOR_POSITION, MMU2_LOAD_DISTANCE_PAST_GEARS, MMU2_EXTRUDER_PTFE_LENGTH,
    MMU2_EXTRUDER_HEATBREAK_LENGTH, MMU2_MAX_FEED_RATE_DEFAULT };

float setting(Setting s) { return values[(uint8_t)s]; }
float setting_default(Setting s) { return defaults[(uint8_t)s]; }
float setting_min(Setting s) { return mins[(uint8_t)s]; }
float setting_max(Setting s) { return maxs[(uint8_t)s]; }

uint8_t tool_change_load_length() {
    const float v = setting(Setting::FSensorToGears) + setting(Setting::PastGears) + 0.5F;
    return v < 0 ? 0 : v > 255 ? 255 : (uint8_t)v;
}

float check_filament_presence_length() {
    return setting(Setting::GearsToHeatbreak) + setting(Setting::Heatbreak) + MMU2_VERIFY_LOAD_TO_NOZZLE_TWEAK
        + setting(Setting::FSensorToGears);
}

#ifdef MMU_SETTINGS_MENU
#define MMU_SETTINGS_MAGIC 0x5D

static uint16_t *slot(Setting s) { return (uint16_t *)(EEPROM_MMU_SETTINGS + 1 + 2 * (uint8_t)s); }

//! the MMU logic layer keeps the extra load distance and sends it to the MMU when they connect;
//! while the MMU runs, M708 writes it at once (and updates the logic layer)
static void apply_extra_load_distance() {
    mmu2.PlanExtraLoadDistance(tool_change_load_length());
    if (mmu2.Enabled()) {
        char cmd[24];
        snprintf(cmd, sizeof(cmd), "M708 A0x0b X%u", tool_change_load_length());
        enquecommand(cmd);
    }
}

void settings_load() {
    if (eeprom_read_byte((uint8_t *)EEPROM_MMU_SETTINGS) == MMU_SETTINGS_MAGIC) {
        for (uint8_t i = 0; i < (uint8_t)Setting::Count; i++) {
            const float v = eeprom_read_word(slot((Setting)i)) * 0.1F;
            if (v >= mins[i] && v <= maxs[i]) values[i] = v;
        }
    }
    mmu2.PlanExtraLoadDistance(tool_change_load_length());
}

void setting_set(Setting s, float v) {
    const uint8_t i = (uint8_t)s;
    if (v < mins[i]) v = mins[i];
    if (v > maxs[i]) v = maxs[i];
    values[i] = v;
    if (eeprom_read_byte((uint8_t *)EEPROM_MMU_SETTINGS) != MMU_SETTINGS_MAGIC) { // first change: store all
        for (uint8_t k = 0; k < (uint8_t)Setting::Count; k++)
            eeprom_update_word(slot((Setting)k), (uint16_t)(values[k] * 10.0F + 0.5F));
        eeprom_update_byte((uint8_t *)EEPROM_MMU_SETTINGS, MMU_SETTINGS_MAGIC);
    } else {
        eeprom_update_word(slot(s), (uint16_t)(v * 10.0F + 0.5F));
    }
    if (s == Setting::FSensorToGears || s == Setting::PastGears) apply_extra_load_distance();
}

void settings_defaults() {
    for (uint8_t i = 0; i < (uint8_t)Setting::Count; i++) values[i] = defaults[i];
    eeprom_update_byte((uint8_t *)EEPROM_MMU_SETTINGS, 0xFF);
    apply_extra_load_distance();
}
#else
void settings_load() {}
void setting_set(Setting, float) {}
void settings_defaults() {}
#endif

} // namespace MMU2
