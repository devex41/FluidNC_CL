// Собирается с настоящими заголовками FluidNC; см. core_model.h
#include "core_model.h"

#include <algorithm>
#include <cmath>
#include <deque>

#include "Driver/step_engine.h"
#include "Machine/MachineConfig.h"
#include "Planner.h"
#include "Protocol.h"
#include "Spindles/Spindle.h"
#include "Stepper.h"
#include "Stepping.h"
#include "System.h"
#include "string_util.h"

using namespace Machine;

// ---------------- то, что нужно Stepper.cpp и Stepping.cpp от остального FluidNC ----------------
axis_t Axes::_numberAxis = Z_AXIS;
void   Axes::set_disable(bool, bool) {}
bool   atMsgLevel(MsgLevel) {
    return false;
}
static char dummy_channel[8];
LogStream::LogStream(MsgLevel level, const char*) : _channel(*reinterpret_cast<Channel*>(dummy_channel)), _line(nullptr), _level(level) {}
LogStream::LogStream(Channel& channel, const char*) : _channel(channel), _line(nullptr), _level(MsgLevelNone) {}
LogStream::~LogStream() {}
size_t LogStream::write(uint8_t) {
    return 1;
}
namespace string_util {
    bool starts_with_ignore_case(std::string_view, std::string_view) {
        return true;
    }
}
size_t Print::print(const char*) {
    return 0;
}
size_t Print::print(char) {
    return 0;
}
size_t Print::print(unsigned int, int) {
    return 0;
}
size_t Print::write(const uint8_t*, size_t n) {
    return n;
}

system_t sys;
bool     state_is(State s) {
    return sys.state() == s;
}
void protocol_disable_steppers() {}
void protocol_cancel_disable_steppers() {}

const NoArgEvent cycleStopEvent { nullptr };
static bool      cycle_stopped = false;
void             protocol_send_event_from_ISR(const Event* e, void*) {
    cycle_stopped = cycle_stopped || e == &cycleStopEvent;
}

namespace Spindles {
    void     Spindle::init_atc() {}
    void     Spindle::afterParse() {}
    uint32_t Spindle::mapSpeed(SpindleState, SpindleSpeed) {
        return 0;
    }
    bool Spindle::isRateAdjusted() {
        return false;
    }
    bool Spindle::tool_change(uint32_t, bool, bool, Channel*) {
        return true;
    }
}
class NoSpindle : public Spindles::Spindle {
public:
    NoSpindle() : Spindle("NoSpindle") {}
    void       init() override {}
    void       setState(SpindleState, uint32_t) override {}
    void       config_message() override {}
    void       setSpeedfromISR(uint32_t) override {}
    IsrSpeedFn isr_speed_fn() override { return nullptr; }
};
Spindles::Spindle*             spindle              = nullptr;
decltype(spindle_isr_speed_fn) spindle_isr_speed_fn = nullptr;

// ---------------- планировщик ----------------
static std::deque<plan_block_t> blocks;

plan_block_t* plan_get_current_block() {
    return blocks.empty() ? nullptr : &blocks.front();
}
plan_block_t* plan_get_system_motion_block() {
    return nullptr;
}
void plan_discard_current_block() {
    blocks.pop_front();
}
float plan_get_exec_block_exit_speed_sqr() {
    return 0;
}
float plan_compute_profile_nominal_speed(plan_block_t* b) {
    return b->programmed_rate;
}

// ---------------- движок ----------------
namespace core_model {
    static const int64_t  FRAME_US = 2, FIFO_US = 40;
    static const uint32_t PULSE_FRAMES = 5;  // pulse_us: 10

    int32_t motor[2];
    int64_t pulses[2];
    int     dir_changes[2];
    int     violations;
    int64_t min_pulse_gap_us = INT64_MAX;

    static float    steps_per_mm[2];
    static uint32_t delay_frames;
    static int64_t  tick_us;
    static bool     dir_negative[2], pulse_now[2];
    static int64_t  last_pulse_us[2] = { INT64_MIN / 2, INT64_MIN / 2 };
    struct Out {
        int64_t t;
        int     axis, d;
    };
    static std::deque<Out> fifo;

    static uint32_t e_init(uint32_t, uint32_t pulse_us, uint32_t& frequency, bool (*)(void)) {
        frequency = 20000000;
        return pulse_us;
    }
    static uint32_t e_init_step_pin(pinnum_t pin, bool) {
        return pin;
    }
    static void e_set_dir_pin(pinnum_t pin, bool level) {
        const int axis = pin - 10;
        if (dir_negative[axis] != level) {
            dir_negative[axis] = level;
            dir_changes[axis]++;
        }
    }
    static void e_nop() {}
    static void e_start_step() {
        pulse_now[0] = pulse_now[1] = false;
    }
    static void e_set_step_pin(pinnum_t pin, bool level) {
        pulse_now[pin - 20] = level;
    }
    static bool e_start_unstep() {
        return true;
    }
    static uint32_t e_max() {
        return 1000000 / (2 * PULSE_FRAMES * FRAME_US);
    }
    static void e_set_timer_ticks(uint32_t ticks) {
        if (ticks) {
            delay_frames = ticks / 40;
        }
    }
    static step_engine_t engine = { "I2S",          e_init, e_init_step_pin, e_set_dir_pin,     e_nop, e_start_step, e_set_step_pin, e_nop,
                                    e_start_unstep, e_nop,  e_max,           e_set_timer_ticks, e_nop, e_nop,        nullptr };

    void init(float x_steps_per_mm, float y_steps_per_mm) {
        static NoSpindle no_spindle;
        spindle               = &no_spindle;
        steps_per_mm[0]       = x_steps_per_mm;
        steps_per_mm[1]       = y_steps_per_mm;
        Stepping::_engine     = &engine;
        Stepping::_pulseUsecs = 10;
        Stepping::init();
        for (int i = 0; i < 2; i++) {
            Stepping::assignMotor(axis_t(i), 0, 20 + i, false, 10 + i, false);
        }
        e_set_timer_ticks(100);  // как в init_engine
        reset();
    }

    void move(int32_t dx, int32_t dy, float feed, float accel) {
        plan_block_t  b    = {};
        const int32_t d[2] = { dx, dy };
        float         mm   = 0;
        for (int i = 0; i < 2; i++) {
            b.steps[i]         = abs(d[i]);
            b.step_event_count = std::max(b.step_event_count, b.steps[i]);
            if (d[i] < 0) {
                set_bitnum(b.direction_bits, i);
            }
            mm += (d[i] / steps_per_mm[i]) * (d[i] / steps_per_mm[i]);
        }
        b.millimeters     = sqrtf(mm);
        b.programmed_rate = feed;
        b.acceleration    = accel * 3600;
        blocks.push_back(b);
    }

    bool held() {
        return sys.state() == State::Hold;
    }
    bool moving() {
        return sys.state() != State::Idle || !blocks.empty();
    }

    void feed_hold() {
        sys.step_control = {};
        Stepper::update_plan_block_parameters();
        sys.step_control.executeHold = true;
        sys.set_state(State::Hold);
    }
    void resume() {
        sys.step_control = {};
        sys.set_state(State::Idle);
    }
    void reset() {
        Stepper::reset();
        blocks.clear();
        cycle_stopped = false;
        sys.set_state(State::Idle);
    }

    static void main_task() {
        if (cycle_stopped) {
            cycle_stopped = false;
            if (sys.state() == State::Hold) {
                // протокол после торможения: plan_cycle_reinitialize() и готовность к продолжению
                Stepper::update_plan_block_parameters();
                sys.step_control.executeHold = false;
            } else {
                sys.set_state(State::Idle);
            }
        }
        if (sys.state() == State::Idle && !blocks.empty()) {
            sys.step_control = {};
            sys.set_state(State::Cycle);
            Stepper::prep_buffer();
            Stepper::wake_up();
        } else if (sys.state() == State::Cycle || (sys.state() == State::Hold && sys.step_control.executeHold)) {
            Stepper::prep_buffer();
        }
    }

    void run_until(int64_t t_us) {
        main_task();
        while (tick_us <= t_us) {
            pulse_now[0] = pulse_now[1] = false;
            Stepper::pulse_func();
            const bool pulse = pulse_now[0] || pulse_now[1];
            for (int i = 0; i < 2; i++) {
                if (!pulse_now[i]) {
                    continue;
                }
                const int64_t gap = tick_us - last_pulse_us[i];
                min_pulse_gap_us  = std::min(min_pulse_gap_us, gap);
                violations += gap < int64_t(2 * PULSE_FRAMES * FRAME_US);
                last_pulse_us[i] = tick_us;
                pulses[i]++;
                fifo.push_back({ tick_us + FIFO_US, i, dir_negative[i] ? -1 : 1 });
            }
            // В i2s_isr пауза считается беззнаковым вычитанием: такт короче импульса завесил бы движок
            violations += pulse && delay_frames < PULSE_FRAMES;
            tick_us += std::max<uint32_t>(delay_frames, 1) * FRAME_US;
        }
        while (!fifo.empty() && fifo.front().t <= t_us) {
            motor[fifo.front().axis] += fifo.front().d;
            fifo.pop_front();
        }
    }

    int32_t axis_steps(int axis) {
        return Stepping::getSteps(axis_t(axis));
    }
    void set_axis_steps(int axis, int32_t steps) {
        Stepping::setSteps(axis_t(axis), steps);
    }
    void homed(int axis) {
        Stepping::note_homed(bitnum_to_mask(axis));
    }
    void set_tick_period(uint32_t timer_ticks) {
        Stepping::setTimerPeriod(timer_ticks);
    }
    void limit(int axis, bool on) {
        on ? Stepping::limit(axis_t(axis), 0) : Stepping::unlimit(axis_t(axis), 0);
    }
}
