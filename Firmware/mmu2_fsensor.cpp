#include "mmu2_fsensor.h"
#include "mmu2_config.h"
#include "Filament_sensor.h"
#ifdef MMU2_FSENSOR_DEBOUNCE_MS
#include "Timer.h"
#endif

namespace MMU2 {

FilamentState WhereIsFilament(){
#ifdef MMU2_FSENSOR_DEBOUNCE_MS
    // STM32 port: the MMU decides from this state (unload check after 40 mm, error recovery,
    // whether the selector may move). "Filament present" is reported at once, "no filament"
    // only when the sensor reads it for MMU2_FSENSOR_DEBOUNCE_MS without a break: a flicker
    // of the sensor must never tell the MMU that the extruder is free.
    static bool present = false;
    static ShortTimer offTimer;
    if (fsensor.getFilamentPresent()) {
        offTimer.stop();
        present = true;
    } else if (present) {
        if (!offTimer.running()) {
            offTimer.start();
        } else if (offTimer.expired(MMU2_FSENSOR_DEBOUNCE_MS)) {
            present = false;
        }
    }
    return present ? FilamentState::AT_FSENSOR : FilamentState::NOT_PRESENT;
#else
    return fsensor.getFilamentPresent() ? FilamentState::AT_FSENSOR : FilamentState::NOT_PRESENT;
#endif
}

} // namespace MMU2
