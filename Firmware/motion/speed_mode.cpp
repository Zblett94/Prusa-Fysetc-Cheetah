#include "../Marlin.h"
#ifdef MOTION_ENGINE
#include "speed_mode.h"
#include "speed_mode_core.h"
#include "../cmdqueue.h"
#include "../eeprom.h"
#include "../planner.h"
#include "../tmc2130.h"
#include "../mmu2.h"

namespace {

// limits of the stock MK3S: a file with higher ones was sliced for a fast printer
constexpr float STOCK_ACCEL = 1250;
constexpr float STOCK_FEEDRATE = 200;
constexpr uint16_t BOOST_MIN = 150, BOOST_MAX = 300, BOOST_DEFAULT = 200, BOOST_STEP = 50;
constexpr uint16_t ACCEL_MIN = 2000, ACCEL_MAX = NORMAL_MAX_ACCEL_XY, ACCEL_STEP = 1000;

speed_mode::Core core;
bool selected;
uint16_t boost = BOOST_DEFAULT;
uint16_t accel = ACCEL_MAX;
float accel_factor; // of the move being planned, 0 = normal

bool stock_file() {
    return cs.max_acceleration_mm_per_s2_normal[X_AXIS] <= STOCK_ACCEL && cs.max_acceleration_mm_per_s2_normal[Y_AXIS] <= STOCK_ACCEL
        && cs.max_feedrate_normal[X_AXIS] <= STOCK_FEEDRATE && cs.max_feedrate_normal[Y_AXIS] <= STOCK_FEEDRATE;
}

uint8_t tool() { return MMU2::mmu2.Enabled() ? MMU2::mmu2.get_current_tool() : 0; }

bool set_boost(uint16_t v) {
    if (v < 100 || v > BOOST_MAX) return false;
    boost = v;
    eeprom_update_byte((uint8_t *)EEPROM_SPEED_MODE_BOOST, v / 10);
    return true;
}

bool set_accel(uint16_t v) {
    if (v < STOCK_ACCEL || v > ACCEL_MAX) return false;
    accel = v / 100 * 100;
    eeprom_update_byte((uint8_t *)EEPROM_SPEED_MODE_ACCEL, v / 100);
    return true;
}

} // namespace

void speed_mode_init() {
    selected = eeprom_read_byte((uint8_t *)EEPROM_SPEED_MODE) == 1;
    const uint16_t b = eeprom_read_byte((uint8_t *)EEPROM_SPEED_MODE_BOOST) * 10;
    const uint16_t a = eeprom_read_byte((uint8_t *)EEPROM_SPEED_MODE_ACCEL) * 100;
    boost = b >= 100 && b <= BOOST_MAX ? b : BOOST_DEFAULT;
    accel = a >= 1200 && a <= ACCEL_MAX ? a : ACCEL_MAX;
}

bool speed_mode_selected() { return selected; }
void speed_mode_select(bool on) {
    selected = on;
    eeprom_update_byte((uint8_t *)EEPROM_SPEED_MODE, on);
}

uint16_t speed_mode_boost() { return boost; }
void speed_mode_next_boost() { set_boost(boost >= BOOST_MAX ? BOOST_MIN : boost / BOOST_STEP * BOOST_STEP + BOOST_STEP); }
uint16_t speed_mode_accel() { return accel; }
void speed_mode_next_accel() { set_accel(accel >= ACCEL_MAX ? ACCEL_MIN : accel / ACCEL_STEP * ACCEL_STEP + ACCEL_STEP); }

void speed_mode_reset() { core.reset(); }
void speed_mode_hold(bool on) { core.hold(on); }

float speed_mode_begin(float length) {
    accel_factor = 0;
    if (!printJobOngoing()) return 1.f;
    // also while the mode is off: it can be switched on during a print
    const float dz = destination[Z_AXIS] - current_position[Z_AXIS];
    const float f = core.factor({ sqrtf(length * length + dz * dz), destination[Z_AXIS],
        destination[E_AXIS] - current_position[E_AXIS], feedrate * (1.f / 60.f), tool() }, boost * 0.01f);
    if (!selected || tmc2130_mode != TMC2130_MODE_NORMAL || !core.fast() || !stock_file()) return 1.f;
    accel_factor = accel * (1.f / STOCK_ACCEL);
    return f;
}

void speed_mode_end() { accel_factor = 0; }
float speed_mode_accel_factor() { return accel_factor; }

//! ### M976 - Speed mode (STM32 port)
//! `M976 [S<0|1>] [P<percent>] [A<mm/s^2>]`: off / on, highest speed factor (100 to 300 %), acceleration of
//! moves which the file prints with 1250 mm/s^2 (1250 to 7000). Stored. Reports the state.
void gcode_M976() {
    bool ok = true;
    if (code_seen('S')) speed_mode_select(code_value_uint8() != 0);
    if (code_seen('P')) ok &= set_boost(constrain(code_value(), 0.f, 999.f));
    if (code_seen('A')) ok &= set_accel(constrain(code_value(), 0.f, 60000.f));
    if (!ok) SERIAL_ECHOLNPGM("?M976: value out of range (P 100-300, A 1250-7000)");
    const char *state = PSTR("on");
    if (!selected) state = PSTR("off");
    else if (tmc2130_mode != TMC2130_MODE_NORMAL) state = PSTR("waits (Stealth mode)");
    else if (!stock_file()) state = PSTR("waits (file has higher limits than a stock MK3S)");
    else if (core.on_hold()) state = PSTR("waits (tool change)");
    else if (!core.fast()) state = PSTR("waits (first layer)");
    printf_P(PSTR("echo:Speed mode %s, P%u A%u, layer %.2f, flow limit %.1f mm3/s\n"), state, boost, accel,
        (double)core.layer_factor(), (double)(core.max_flow(tool()) * 2.405f));
}
#endif // MOTION_ENGINE
