#pragma once
/*
 * Настоящие Stepping.cpp и Stepper.cpp на ПК с моделью движка I2S (FluidNC/esp32/esp32/i2s_engine.cpp).
 *
 * Модель движка повторяет счёт кадров i2s_isr: импульс, пауза, вызов pulse_func, причём и в остановке. Импульсы
 * доходят до мотора через 40 мкс (расчётная задержка FIFO). Планировщик упрощён: каждое перемещение начинается и
 * заканчивается остановкой. Оси X и Y.
 */
#include <cstdint>

namespace core_model {
    void init(float x_steps_per_mm, float y_steps_per_mm);

    // Перемещение в шагах; ставится в очередь
    void move(int32_t dx, int32_t dy, float feed_mm_min, float accel_mm_s2);
    bool moving();
    bool held();
    void feed_hold();  // плавная остановка; дальше resume()
    void resume();
    void reset();  // мгновенная остановка, очередь стирается (Stepper::reset)

    // Выполнить прерывания до момента t_us; один раз за вызов работает главная задача (prep_buffer)
    void run_until(int64_t t_us);

    extern int32_t motor[2];   // выданные импульсы, уже дошедшие до мотора
    extern int64_t pulses[2];  // всего импульсов
    extern int     dir_changes[2];
    extern int violations;  // импульс не помещается в такт, слишком частые импульсы, DIR без паузы
    extern int64_t min_pulse_gap_us;

    int32_t axis_steps(int axis);
    void    set_axis_steps(int axis, int32_t steps);
    void    homed(int axis);
    void    limit(int axis, bool on);
    void    set_tick_period(uint32_t timer_ticks);  // какой такт оставил последний сегмент
}
