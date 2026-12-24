//! @file
//! Speed mode: how much faster a move of a G-code sliced for the stock MK3S may run.
//! No dependency on the rest of the firmware (host test: test/motion/test_speed_mode.cpp).
#pragma once
#include <stdint.h>

namespace speed_mode {

constexpr uint8_t tools = 5;
constexpr float first_layer_max_z = 0.36f; //!< mm, moves up to here are the first layer
constexpr float min_layer_time = 15.f;     //!< s, cooling: layers are not made shorter than this
constexpr float min_learn_length = 2.f;    //!< mm, shorter moves are too coarsely rounded to tell the flow

struct Move {
    float length;   //!< mm in XY(Z), arcs along the arc
    float z;        //!< mm, G-code height at the end of the move
    float e;        //!< mm of filament
    float feedrate; //!< mm/s of the G-code
    uint8_t tool;
};

class Core {
public:
    void reset();               //!< new print
    void hold(bool on) { held = on; } //!< MMU tool change: ramming and purging as sliced
    //! Speed factor (>= 1) of the move and update of what is known about the print.
    //! @param boost highest factor
    float factor(const Move &m, float boost);
    //! The move just passed to factor() may use the higher acceleration
    bool fast() const { return !held && layer_z > first_layer_max_z; }
    float max_flow(uint8_t tool) const { return flow[tool < tools ? tool : 0]; } //!< mm of filament per s
    float layer_factor() const { return layer_boost; }
    bool on_hold() const { return held; }

private:
    float flow[tools] = {};
    float layer_z = 0;
    float layer_time = 0;    //!< s, at the speeds of the G-code, without acceleration (as the slicer counts)
    float layer_boost = 1;   //!< limit from the duration of the previous layer
    bool held = false;
};

} // namespace speed_mode
