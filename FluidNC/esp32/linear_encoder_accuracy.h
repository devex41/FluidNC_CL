#pragma once
/*
 * Ошибка "задание - линейка" за время замера. Чистый алгоритм без зависимостей от ESP (тест на ПК).
 *
 * Задание - счётчик в своих единицах (во FluidNC - шаги оси), линейка - отсчёты энкодера.
 * Оба берутся относительно начала замера. Счёт целочисленный: push() вызывается под спинлоком.
 */
#include <stdint.h>
#include "linear_encoder_graph.h"

struct LeAccuracy
{
    bool     active      = false;
    int64_t  ref_scale   = 0; /* нм на единицу задания, Q16 */
    int64_t  pos_scale   = 0; /* нм на отсчёт линейки, Q16 */
    int32_t  ref0        = 0; /* начало замера */
    int32_t  pos0        = 0;
    int32_t  ref_last    = 0; /* последний опрос */
    int32_t  pos_last    = 0;
    int32_t  ref_at_max  = 0; /* задание в момент максимума */
    int64_t  max_err_nm  = 0; /* наибольшая по модулю ошибка, со знаком */
    uint64_t sum_abs_nm  = 0;
    uint32_t samples     = 0;
    uint64_t time_us     = 0;
    uint32_t max_gap_us  = 0; /* самый длинный интервал между отсчётами */
    uint32_t t_last_us   = 0;
    LeGraph *graph       = nullptr; /* график ошибки, если нужен */

    static int64_t scale_q16(double um_per_unit) { return (int64_t)(um_per_unit * 1000.0 * 65536.0 + 0.5); }

    void start(int32_t ref, int32_t pos, uint32_t t_us, int64_t ref_scale_q16, int64_t pos_scale_q16, LeGraph *g = nullptr)
    {
        *this      = LeAccuracy();
        ref_scale  = ref_scale_q16;
        pos_scale  = pos_scale_q16;
        ref0 = ref_last = ref_at_max = ref;
        pos0 = pos_last = pos;
        t_last_us  = t_us;
        active     = true;
        graph      = g;
        if (graph) {
            graph->reset();
            graph->push(0, ref, 0);
        }
    }

    void push(int32_t ref, int32_t pos, uint32_t t_us)
    {
        if (!active) return;
        /* разности по модулю 2^32: переполнение счётчиков безопасно */
        const int32_t d_ref = (int32_t)((uint32_t)ref - (uint32_t)ref0);
        const int32_t d_pos = (int32_t)((uint32_t)pos - (uint32_t)pos0);
        const int64_t err   = (d_ref * ref_scale - d_pos * pos_scale) / 65536;
        const int64_t abs_err = err < 0 ? -err : err;

        sum_abs_nm += (uint64_t)abs_err;
        samples++;
        if (abs_err > (max_err_nm < 0 ? -max_err_nm : max_err_nm)) {
            max_err_nm = err;
            ref_at_max = ref;
        }
        const uint32_t gap = t_us - t_last_us;
        time_us += gap;
        if (gap > max_gap_us) max_gap_us = gap;
        t_last_us = t_us;
        ref_last  = ref;
        pos_last  = pos;
        if (graph) graph->push(time_us, ref, err);
    }

    float max_err_um() const { return (float)max_err_nm * 0.001f; }
    float avg_abs_um() const { return samples ? (float)(sum_abs_nm / samples) * 0.001f : 0.0f; }
};
