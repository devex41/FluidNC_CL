#pragma once
#include "Config.h"
namespace Machine {
    struct Axis {
        float _stepsPerMm = 80.0f;
    };
    struct Axes {
        static inline Axis*  _axis[MAX_N_AXIS] = {};
#ifdef FAKE_WITH_STEPPER
        static axis_t _numberAxis; /* определена в tools/core_model/core_model.cpp */
#else
        static inline axis_t _numberAxis = X_AXIS;
#endif
        static inline bool   disabled          = false;

        static const char* axisName(axis_t a) {
            static const char* names[] = { "X", "Y", "Z", "A", "B", "C" };
            return names[a];
        }
    };
}
