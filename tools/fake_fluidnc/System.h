#pragma once
#include <cstdint>
#include "Config.h"
#include "State.h"
inline int32_t fake_axis_steps[MAX_N_AXIS] = {};
/* Вызывается сразу после чтения: так тест вклинивает главную задачу между опросом и регулятором */
inline void (*fake_after_axis_steps)() = nullptr;
inline int32_t get_axis_steps(axis_t axis) {
    const int32_t steps = fake_axis_steps[axis];
    if (fake_after_axis_steps) {
        fake_after_axis_steps();
    }
    return steps;
}
struct fake_system {
    bool aborted = false;
    bool  abort() const { return aborted; }
    State state() const { return fake_state_now(); }
};
#define sys fake_sys
inline fake_system sys;
