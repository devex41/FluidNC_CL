#pragma once
/* Определения полей Stepping для тестов без степпера. Включать только в один .cpp программы. */
#include "Stepping.h"
static step_engine_t fake_engine = { "I2S" };
namespace Machine {
    step_engine_t*    Stepping::_engine                        = &fake_engine;
    uint32_t          Stepping::_idleMsecs                     = 255;
    volatile AxisMask Stepping::correction_mask                = 0;
    volatile int32_t  Stepping::correction_target[MAX_N_AXIS]  = {};
    volatile int32_t  Stepping::correction_done[MAX_N_AXIS]    = {};
    volatile uint32_t Stepping::correction_added[MAX_N_AXIS]   = {};
    volatile uint32_t Stepping::correction_skipped[MAX_N_AXIS] = {};
    volatile AxisMask Stepping::moving_mask                    = 0;
    volatile AxisMask Stepping::moving_dir_mask                = 0;
    volatile uint32_t Stepping::homed_count[MAX_N_AXIS]        = {};
}
