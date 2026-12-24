// Host test of the Speed mode (Firmware/motion/speed_mode_core.cpp)
#include "../../Firmware/motion/speed_mode_core.h"
#include <math.h>
#include <stdio.h>
using speed_mode::Core; using speed_mode::Move;
static int failed;
static void check(const char *what, float got, float want) {
    const bool ok = fabsf(got - want) < 0.02f * fmaxf(1.f, fabsf(want));
    printf("%s %-58s %.3f (%.3f)\n", ok ? "ok  " : "FAIL", what, got, want);
    if (!ok) failed++;
}
static const float E = 0.0339f;  // filament mm per mm: 0.45 x 0.2 mm line
static float line(Core &c, float z, float v, float len, float e = E, float boost = 2, uint8_t t = 0) {
    return c.factor({ len, z, e * len, v, t }, boost);
}
static void layer(Core &c, float z, float walls, float infill, float v_infill) {
    line(c, z, 60, walls); line(c, z, v_infill, infill);
}
int main() {
    const float pla = 184;      // mm/s: infill of the 0.20mm SPEED profile at 15 mm3/s
    Core c;
    check("purge line at Z 0.4 as sliced", line(c, 0.4f, 17.9f, 50, 0.58f), 1);
    check("first layer as sliced", line(c, 0.2f, 20, 1000), 1);
    check("purge line forgotten", c.max_flow(0), 0);
    check("first layer: normal acceleration", c.fast(), 0);
    check("second layer: speed as sliced", line(c, 0.4f, 60, 1500), 1);
    check("second layer: higher acceleration", c.fast(), 1);
    line(c, 0.4f, pla, 4000);
    check("flow of the file (mm/s of filament)", c.max_flow(0), pla * E);
    check("walls 60 mm/s x2", line(c, 0.6f, 60, 1500), 2);
    check("outer wall 35 mm/s x2", line(c, 0.6f, 35, 1000), 2);
    check("walls x4 stop at the flow of the infill", line(c, 0.6f, 60, 100, E, 4), pla / 60);
    check("infill at the flow limit already", line(c, 0.6f, pla, 3000), 1);
    check("travel", line(c, 0.6f, 180, 50, 0), 2);
    check("wipe while retracting", line(c, 0.6f, 100, 3, -0.2f), 1);
    // cooling: 20 s layers may only get 20 / 15 faster, layers which the slicer slowed down not at all
    line(c, 0.8f, 50, 1000);
    check("layer after one of 20 s", line(c, 1.0f, 50, 600), 20 / 15.f);
    check("layer after one of 12 s", line(c, 1.2f, 50, 600), 1);
    check("travel in a small layer", line(c, 1.2f, 180, 10, 0), 1);
    // tool change
    layer(c, 1.4f, 1500, 4000, pla); line(c, 1.6f, 60, 100);
    c.hold(true);
    check("ramming as sliced", line(c, 1.6f, 30, 50, 0.3f), 1);
    check("tool change: normal acceleration", c.fast(), 0);
    c.hold(false);
    check("ramming does not raise the flow limit", c.max_flow(0), pla * E);
    // another filament (flexible, 1.2 mm3/s): all moves are at its limit already
    check("tool 2: nothing known yet", line(c, 1.6f, 14.7f, 100, E, 2, 2), 1);
    check("tool 2: flexible filament never faster", line(c, 1.6f, 14.7f, 100, E, 2, 2), 1);
    c.reset();
    check("resumed print starts as sliced", line(c, 20, 60, 100), 1);
    printf("%d failed\n", failed);
    return failed != 0;
}
