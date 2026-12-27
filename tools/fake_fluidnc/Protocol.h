#pragma once
#include "State.h"
inline void (*fake_realtime_hook)() = nullptr;
inline void protocol_execute_realtime() {
    if (fake_jog_polls > 0) {
        fake_jog_polls--;
        if (fake_realtime_hook) {
            fake_realtime_hook();
        }
    }
}
