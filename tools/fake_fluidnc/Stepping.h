#pragma once
/*
 * Поля и имена как в FluidNC/src/Stepping.h. Определений здесь нет: их даёт либо fake_stepping.h (тесты модуля без
 * степпера), либо настоящий Stepping.cpp (tools/host_correction_test.cpp).
 */
#include <cstdint>
#include "Config.h"

typedef uint_fast16_t AxisMask;
#define bitnum_to_mask(n) (1 << static_cast<unsigned int>(n))
#define set_bitnum(target, num) (target) |= bitnum_to_mask(num)
#define bitnum_is_true(target, num) ((target & bitnum_to_mask(num)) != 0)

typedef struct step_engine {
    const char* name;
} step_engine_t;

namespace Machine {
    struct Stepping {
        static step_engine_t*    _engine;
        static uint32_t          _idleMsecs;
        static volatile AxisMask correction_mask;
        static volatile int32_t  correction_target[];
        static volatile int32_t  correction_done[];
        static volatile uint32_t correction_added[];
        static volatile uint32_t correction_skipped[];
        static volatile AxisMask moving_mask;
        static volatile AxisMask moving_dir_mask;
        static volatile uint32_t homed_count[];
    };
}
