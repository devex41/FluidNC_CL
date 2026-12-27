#pragma once
/* Нужен заголовку FluidNC/capture/arduino/Arduino.h; в тестах не используется */
#include <cstdint>
class IPAddress {
public:
    IPAddress(uint32_t = 0) {}
    operator uint32_t() const { return 0; }
};
