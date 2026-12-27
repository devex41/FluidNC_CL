#pragma once
#include "Config.h"
namespace Machine {
    struct Axes {
        static const char* axisName(axis_t a) {
            static const char* names[] = { "X", "Y", "Z", "A", "B", "C" };
            return names[a];
        }
    };
}
