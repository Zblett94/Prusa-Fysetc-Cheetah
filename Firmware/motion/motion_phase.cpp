//! @file
//! @brief Phase correction settings, see motion_phase.h
#include "../Marlin.h"
#include "../cmdqueue.h"
#include "../eeprom.h"
#include "../tmc2130.h"
#include "motion.h"
#include "motion_core.h"
#include "motion_phase.h"

#ifdef MOTION_PHASE_CORRECTION
#include <math.h>

using namespace motion;

namespace {

//! Profile of one axis, also the EEPROM image
struct __attribute__((packed)) Profile {
    uint8_t enabled;
    uint16_t current;   //!< driver settings the coefficients were measured with
    uint16_t chopper;
    PhaseNode node[PHASE_NODES];
};
struct __attribute__((packed)) Stored {
    uint8_t magic;
    uint8_t checksum;
    Profile axis[PHASE_AXES];
};
static_assert(sizeof(Stored) <= EEPROM_PHASE_CORRECTION_SIZE, "phase correction EEPROM area too small");
constexpr uint8_t STORED_MAGIC = 0x5A;

Profile prof[PHASE_AXES];
bool tables_ok[PHASE_AXES];            // coefficients accepted by the engine
volatile bool have_ref[PHASE_AXES];    // electrical angle known
int8_t sense[PHASE_AXES] = { 1, 1 };   // electrical angle per positive step
uint16_t ref_mscnt;
int32_t ref_pos;

uint16_t chopper_of(uint8_t axis) {
    const tmc2130_chopper_config_t &c = tmc2130_chopper_config[axis];
    return uint16_t(c.toff | (c.hstr << 4) | (c.hend << 7) | (c.tbl << 11));
}

uint8_t checksum(const Stored &s) {
    uint8_t sum = 0x31;
    const uint8_t *p = reinterpret_cast<const uint8_t *>(s.axis);
    for (uint8_t i = 0; i < sizeof(s.axis); ++i) sum = uint8_t((sum << 1 | sum >> 7) ^ p[i]);
    return sum;
}

//! nullptr: the correction may run
const char *why_not(uint8_t axis) {
    const Profile &p = prof[axis];
    if (!p.enabled) return PSTR("disabled");
    if (!p.node[0].speed) return PSTR("no coefficients");
    if (!tables_ok[axis]) return PSTR("bad coefficients");
    if (tmc2130_get_res(axis) != 16) return PSTR("not 16 microsteps");
    if (tmc2130_mode != TMC2130_MODE_NORMAL) return PSTR("Stealth mode");
    if (p.current != tmc2130_get_xy_current(axis) || p.chopper != chopper_of(axis))
        return PSTR("motor current or chopper changed");
    if (!have_ref[axis]) return PSTR("home first");
    return nullptr;
}

//! Only while the motors rest
void build(uint8_t axis) {
    enable_phase_correction(axis, false);
    tables_ok[axis] = set_phase_profile(axis, prof[axis].node, cs.axis_steps_per_mm[axis], sense[axis]);
}

void report(uint8_t axis) {
    const Profile &p = prof[axis];
    const char *why = why_not(axis);
    SERIAL_ECHO_START;
    printf_P(PSTR("phase correction %c: %s%s\n"), 'X' + axis, why ? "off, " : "on", why ? why : "");
    for (uint8_t n = 0; n < PHASE_NODES && p.node[n].speed; ++n)
        for (uint8_t d = 0; d < 2; ++d) {
            SERIAL_ECHO_START;
            printf_P(PSTR("M971 %c S%u V%u D%u"), 'X' + axis, n, p.node[n].speed, d);
            for (uint8_t h = 0; h < PHASE_HARMONICS; ++h)
                printf_P(PSTR(" %c%u:%u"), 'A' + h, p.node[n].c[d][h].amp, p.node[n].c[d][h].phase);
            printf_P(PSTR("\n"));
        }
}

} // namespace

void motion_phase_init() {
    Stored s;
    eeprom_read_block(&s, (const void *)EEPROM_PHASE_CORRECTION, sizeof(s));
    if (s.magic == STORED_MAGIC && s.checksum == checksum(s)) memcpy(prof, s.axis, sizeof(prof));
    for (uint8_t axis = 0; axis < PHASE_AXES; ++axis) build(axis);
}

void motion_phase_update() {
    for (uint8_t axis = 0; axis < PHASE_AXES; ++axis)
        enable_phase_correction(axis, !why_not(axis));
}

void motion_phase_invalidate(uint8_t axis) {
    if (axis >= PHASE_AXES) return;
    have_ref[axis] = false;
    enable_phase_correction(axis, false);
}

void motion_phase_home_ref(uint8_t axis, bool second) {
    if (axis >= PHASE_AXES || tmc2130_get_res(axis) != 16) return;
    motion_wait_idle();
    const uint16_t m = tmc2130_rd_MSCNT(axis);
    const int32_t pos = motion_engine_position(axis);
    if (second) {
        const uint8_t steps = uint8_t(pos - ref_pos) & (PHASE_PERIOD - 1);
        const uint8_t turned = uint8_t((m - ref_mscnt) >> 4) & (PHASE_PERIOD - 1);
        // (half a period or none does not show the direction)
        const bool up = turned == steps, down = turned == (uint8_t(-steps) & (PHASE_PERIOD - 1));
        if (up != down && !((m - ref_mscnt) & 15)) {
            const int8_t s = up ? 1 : -1;
            if (s != sense[axis]) {
                sense[axis] = s;
                build(axis);
            }
            set_phase_reference(axis, pos, uint8_t(m >> 4), s);
            have_ref[axis] = true;
        } else if (prof[axis].enabled) {
            SERIAL_ECHO_START;
            printf_P(PSTR("phase correction %c: no angle reference (%u steps, MSCNT %u to %u)\n"), 'X' + axis, steps, ref_mscnt, m);
        }
        motion_phase_update();
    }
    ref_mscnt = m;
    ref_pos = pos;
}

/**
 * M970: Phase correction of the X and Y motors
 *  X<0|1> Y<0|1>  disable / enable
 *  W              store the coefficients and the state in the EEPROM
 * Without parameters: report. The coefficients are measured by tools/phase/phase_tune.py.
 */
void gcode_M970() {
    bool changed = false;
    for (uint8_t axis = 0; axis < PHASE_AXES; ++axis)
        if (code_seen('X' + axis)) {
            const uint8_t on = code_value_uint8() != 0;
            if (!changed) motion_wait_idle();
            changed = true;
            prof[axis].enabled = on;
        }
    const bool store = code_seen('W');
    if (changed) motion_phase_update();
    if (store) {
        Stored s;
        s.magic = STORED_MAGIC;
        memcpy(s.axis, prof, sizeof(prof));
        s.checksum = checksum(s);
        eeprom_update_block(&s, (void *)EEPROM_PHASE_CORRECTION, sizeof(s));
    }
    for (uint8_t axis = 0; axis < PHASE_AXES; ++axis) report(axis);
}

/**
 * M971: Coefficients of the phase correction
 *  X | Y          axis; alone with R: remove all coefficients of the axis
 *  S<0..5>        speed point, V<mm/s> its speed (0: this point and the ones above are removed)
 *  D<0|1>         direction, 1 = negative
 *  A<amp>:<phase> B<amp>:<phase> C<amp>:<phase>  harmonics 1, 2, 4: amplitude in 1/20
 *                 electrical degrees, phase in 1/256 turn
 * The present motor current and chopper setting are remembered with them. Not stored: M970 W.
 */
void gcode_M971() {
    const bool x = code_seen('X'), y = code_seen('Y');
    if (x == y) { SERIAL_ECHOLNPGM("?M971 needs X or Y"); return; }
    const uint8_t axis = y;
    Profile p = prof[axis];
    if (code_seen('R')) {
        memset(p.node, 0, sizeof(p.node));
        p.enabled = 0;
    } else {
        const long n = code_seen('S') ? code_value_long() : -1;
        const long d = code_seen('D') ? code_value_long() : 0;
        if (n < 0 || n >= PHASE_NODES || d < 0 || d > 1) { SERIAL_ECHOLNPGM("?M971 S or D out of range"); return; }
        PhaseNode &node = p.node[n];
        if (code_seen('V')) {
            const long v = code_value_long();
            if (v < 0 || v > 250) { SERIAL_ECHOLNPGM("?M971 V out of range"); return; }
            node.speed = uint8_t(v);
            if (!v) memset(&node, 0, sizeof(PhaseNode) * size_t(PHASE_NODES - n));
        }
        for (uint8_t h = 0; h < PHASE_HARMONICS; ++h) {
            if (!code_seen('A' + h)) continue;
            char *end;
            const long amp = strtol(strchr_pointer + 1, &end, 10);
            const long ph = *end == ':' ? strtol(end + 1, &end, 10) : -1;
            if (amp < 0 || amp > 255 || ph < 0 || ph > 255) { SERIAL_ECHOLNPGM("?M971 amplitude:phase out of range"); return; }
            node.c[d][h].amp = uint8_t(amp);
            node.c[d][h].phase = uint8_t(ph);
        }
        if (!phase_node_ok(node)) { SERIAL_ECHOLNPGM("?M971 correction too large"); return; }
    }
    p.current = tmc2130_get_xy_current(axis);
    p.chopper = chopper_of(axis);
    motion_wait_idle();
    prof[axis] = p;
    build(axis);
    motion_phase_update();
}
#endif // MOTION_PHASE_CORRECTION
