#if defined(STM32G0xx) || defined(STM32F4xx) || defined(MOTION_CORE_TEST)
#include "speed_mode_core.h"
#include <math.h>

namespace speed_mode {

void Core::reset() { *this = Core(); }

float Core::factor(const Move &m, float boost) {
    if (held || !(m.length > 0.f) || !(m.feedrate > 0.f)) return 1.f;
    const bool extruding = m.e > 0.f;
    if (extruding && fabsf(m.z - layer_z) > 0.03f) {
        // The slicer slows small layers down so that they can cool. The previous layer tells
        // how much time there is to gain; the first layer is slow and tells nothing.
        layer_boost = layer_z > first_layer_max_z ? fmaxf(layer_time / min_layer_time, 1.f) : 1.f;
        layer_time = 0;
        layer_z = m.z;
    }
    layer_time += m.length / m.feedrate;
    if (layer_z <= first_layer_max_z) {
        if (extruding) // purge lines before the first layer do not count
            for (float &f : flow) f = 0;
        return 1.f;
    }
    if (m.e < 0.f) return 1.f; // wipe while retracting
    float f = fminf(boost, layer_boost);
    if (extruding) {
        // The slicer keeps all moves below the maximum volumetric speed of the filament, and the
        // infill of the MK3S SPEED profiles reaches it: never more than the file itself asked for.
        const uint8_t t = m.tool < tools ? m.tool : 0;
        const float now = m.e * m.feedrate / m.length;
        if (now > flow[t] && m.length >= min_learn_length) flow[t] = now;
        f = fminf(f, flow[t] / now);
    }
    return fmaxf(f, 1.f);
}

} // namespace speed_mode
#endif
