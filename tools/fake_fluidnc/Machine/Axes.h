#pragma once
#include "Config.h"
namespace Machine {
    struct Axis {
        float _stepsPerMm = 80.0f;
    };
    struct Axes {
        static inline Axis*  _axis[MAX_N_AXIS] = {};
        static inline axis_t _numberAxis       = X_AXIS;

        static const char* axisName(axis_t a) {
            static const char* names[] = { "X", "Y", "Z", "A", "B", "C" };
            return names[a];
        }
    };
}
