#pragma once
#include <vector>
enum class ExecAlarm { EncoderFault = 19 };
inline std::vector<ExecAlarm> fake_critical;
inline void (*fake_critical_hook)() = nullptr;
inline void mc_critical(ExecAlarm alarm) {
    fake_critical.push_back(alarm);
    if (fake_critical_hook) {
        fake_critical_hook();
    }
}
