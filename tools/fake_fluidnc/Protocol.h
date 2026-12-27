#pragma once
#include <vector>
#include "Event.h"
#include "State.h"
/* Очередь событий главной задачи: тест сам вызывает fake_run_events() */
inline std::vector<const Event*> fake_events;
inline void                      protocol_send_event(const Event* e) { fake_events.push_back(e); }
inline void                      fake_run_events() {
    const auto events = fake_events;
    fake_events.clear();
    for (const Event* e : events) {
        e->run();
    }
}
inline void (*fake_realtime_hook)() = nullptr;
inline void protocol_execute_realtime() {
    if (fake_jog_polls > 0) {
        fake_jog_polls--;
        if (fake_realtime_hook) {
            fake_realtime_hook();
        }
    }
}
