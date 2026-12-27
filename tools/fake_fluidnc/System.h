#pragma once
#include <cstdint>
#include "Config.h"
inline int32_t fake_axis_steps[MAX_N_AXIS] = {};
inline int32_t get_axis_steps(axis_t axis) { return fake_axis_steps[axis]; }
struct fake_system {
    bool aborted = false;
    bool abort() const { return aborted; }
};
inline fake_system sys;
