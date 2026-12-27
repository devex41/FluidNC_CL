#pragma once
/*
 * LinearEncoder - квадратурная оптическая линейка на ESP32.
 *
 * Счёт x4 ведёт аппаратный PCNT (новый драйвер driver/pulse_cnt.h, ESP-IDF 5.x), периодический
 * esp_timer (диспетчеризация в задачу) переносит приращения в 32-битное положение и считает скорость.
 * Аппаратные таймеры групп (TIMERG0/1) не используются - шаговому таймеру FluidNC ничего не мешает.
 *
 * Два способа читать положение:
 *   counts()    - значение последнего опроса: без блокировок, можно из прерывания, возраст до периода опроса;
 *   counts_now() - свежее чтение счётчика: только из задачи (не из ISR), не зависит от периода опроса.
 *
 * Пример:
 *     static LinearEncoder x;
 *     LinearEncoderConfig cfg;
 *     cfg.pin_a = 32;  cfg.pin_b = 33;
 *     x.begin(cfg);
 *     float pos_mm = x.counts_to_mm(x.counts_now());
 */
#include <stdint.h>
#include "driver/pulse_cnt.h"
#include "esp_err.h"
#include "linear_encoder_accuracy.h"
#include "linear_encoder_capture.h"
#include "linear_encoder_tracker.h"

/* ------- Общие настройки (-D...) ------- */
#ifndef LE_SAMPLE_PERIOD_US
#define LE_SAMPLE_PERIOD_US 500 /* период опроса по умолчанию; меняется set_sample_period_us() */
#endif
#define LE_MIN_PERIOD_US 250    /* короче нельзя: один опрос занимает около 60 мкс CPU0 */
#ifndef LE_MAX_ENCODERS
#define LE_MAX_ENCODERS 4
#endif
#define LE_PCNT_LIMIT 30000     /* пределы счётчика PCNT: +-30000 */
static_assert(LE_SAMPLE_PERIOD_US >= LE_MIN_PERIOD_US, "LE_SAMPLE_PERIOD_US is below LE_MIN_PERIOD_US");

struct LinearEncoderConfig
{
    int pin_a = -1;
    int pin_b = -1;
    float um_per_count = 1.0f;        /* цена одного отсчёта ПОСЛЕ декодирования x4, мкм */
    bool invert = false;              /* инвертировать направление */
    bool pullup = true;               /* внутренняя подтяжка к 3.3 В (прежний драйвер включал её всегда) */
    uint32_t glitch_ns = 100;         /* аппаратный фильтр помех, 0 - выключен, максимум 12700 нс */
    uint32_t speed_window_us = 20000; /* окно усреднения скорости, мкс */
};

/* Диагностика опроса: по ней решать, хватает ли esp_timer. */
struct LinearEncoderSamplerStats
{
    uint32_t ticks;     /* число опросов */
    uint32_t min_dt_us; /* интервалы между опросами */
    uint32_t avg_dt_us;
    uint32_t max_dt_us;
    uint32_t late;      /* интервалов длиннее двух периодов */
    uint32_t max_cb_us; /* самая долгая обработка опроса */
};

/* Задание для замера точности. Вызывается из задачи опроса под спинлоком: только прочитать переменную. */
typedef int32_t (*LeReferenceFn)(int arg);

class LinearEncoder
{
public:
    /* Согласованный снимок состояния на момент последнего опроса. */
    struct Snapshot
    {
        int32_t counts;         /* положение, отсчётов (относительно zero()) */
        int32_t window_dcounts; /* приращение за окно скорости */
        uint32_t window_dt_us;  /* фактическая длительность окна, мкс */
        uint32_t t_us;          /* метка времени опроса (esp_timer, мкс, переполняется за 71 мин) */
    };

    esp_err_t begin(const LinearEncoderConfig &cfg);
    void end();
    bool running() const { return _running; }

    /* ---- положение ---- */
    int32_t counts() const { return (int32_t)((uint32_t)_pos_raw - (uint32_t)_origin); } /* ISR-safe */
    int32_t counts_now() const;                                                           /* не из ISR */
    float position_um() const { return (float)counts() * _cfg.um_per_count; }
    float position_mm() const { return position_um() * 0.001f; }
    void zero() { set_position_counts(0); }  /* не из ISR */
    void set_position_counts(int32_t c);     /* не из ISR */

    /* ---- скорость ---- */
    Snapshot snapshot() const; /* не из ISR */
    float speed_um_per_s(const Snapshot &s) const;
    float speed_mm_per_s(const Snapshot &s) const { return speed_um_per_s(s) * 0.001f; }
    float speed_um_per_s() const { return speed_um_per_s(snapshot()); }
    float speed_mm_per_s() const { return speed_um_per_s() * 0.001f; }

    /* ---- запись каждого опроса (резонансы); буфер принадлежит вызывающему ---- */
    /* Начать запись, когда положение уйдёт на trigger_counts (0 - со следующего опроса). */
    esp_err_t start_capture(LeSample *buf, uint32_t capacity, int32_t trigger_counts, uint32_t pretrigger);
    void stop_capture(); /* после возврата буфер больше не пишется */
    bool capture_triggered() const;
    bool capture_done() const;
    const LeCapture &capture() const { return _cap; } /* читать только после capture_done() */
    int32_t capture_start_counts() const;               /* положение первого отсчёта относительно zero() */

    /* ---- ошибка "задание - линейка" на каждом опросе ---- */
    /* ref(arg) читается в тот же момент, что и счётчик. Повторный вызов начинает замер заново. */
    /* graph (необязателен) пишется на каждом опросе; читать и менять его - только после stop_accuracy(). */
    esp_err_t start_accuracy(LeReferenceFn ref, int arg, double ref_um_per_unit, LeGraph *graph = nullptr);
    /* Добавить последний отсчёт и забрать итог; false - замер не шёл. */
    bool stop_accuracy(LeAccuracy &result);
    bool accuracy_active() const { return _acc.active; } /* из той же задачи, что start/stop */

    /* Наибольшее приращение между опросами с begin(); потеря счёта - от LE_PCNT_LIMIT/2. */
    int32_t max_step_counts() const;

    /* ---- задание вместе с положением на каждом опросе (для регулятора) ---- */
    struct Sample
    {
        int32_t ref;   /* ref(arg), прочитанное сразу после счётчика */
        int32_t pos;   /* положение от begin(), отсчёты; zero() на него не влияет */
        uint32_t t_us;
    };
    /* С этого момента ref(arg) читается на каждом опросе. Замер точности берёт то же задание. */
    void set_reference(LeReferenceFn ref, int arg);
    Sample sample() const; /* последний опрос; не из ISR */

    /* ---- преобразования ---- */
    float counts_to_mm(int32_t c) const { return (float)c * _cfg.um_per_count * 0.001f; }
    int32_t mm_to_counts(float mm) const { return (int32_t)(mm * 1000.0f / _cfg.um_per_count + (mm >= 0 ? 0.5f : -0.5f)); }
    float um_per_count() const { return _cfg.um_per_count; }

    /* ---- общий опрос всех энкодеров ---- */
    static esp_err_t set_sample_period_us(uint32_t period_us); /* >= LE_MIN_PERIOD_US, можно на ходу */
    static uint32_t sample_period_us();
    static LinearEncoderSamplerStats sampler_stats(bool reset);
    /* Вызывается из задачи опроса после чтения всех энкодеров, вне спинлока; nullptr - выключить. */
    static void set_sample_hook(void (*hook)());

private:
    static void sampler_callback(void *);
    void release(); /* освобождает ресурсы PCNT */

    LinearEncoderConfig _cfg;
    bool _running = false;
    EncoderTracker _trk; /* под общим спинлоком */
    LeCapture _cap;      /* под общим спинлоком, после done() только чтение */
    uint32_t _t_us = 0;  /* время последнего опроса, под спинлоком */
    LeAccuracy _acc;     /* под общим спинлоком */
    LeReferenceFn _ref = nullptr;
    int _ref_arg = 0;
    int32_t _ref_raw = 0; /* задание на момент последнего опроса, под спинлоком */

    pcnt_unit_handle_t _unit = nullptr;
    pcnt_channel_handle_t _chan[2] = {nullptr, nullptr};

    volatile int32_t _pos_raw = 0; /* положение от старта на момент опроса */
    volatile int32_t _origin = 0;  /* смещение нуля */
};
