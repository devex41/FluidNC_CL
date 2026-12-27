#pragma once
/*
 * График ошибки "задание - линейка" в ОЗУ. Чистый алгоритм без зависимостей от ESP (тест на ПК).
 *
 * Точка - опрос с наибольшей по модулю ошибкой за окно времени (сначала 10 мс): задание (int32) и ошибка
 * в мкм (int16), всего 6 байт. Когда буфер заполнен, соседние точки объединяются попарно (остаётся большая
 * ошибка), а окно удваивается, поэтому помещается замер любой длины и максимум не теряется.
 * Прореживание идёт порциями: push() вызывается под спинлоком.
 */
#include <stdint.h>

class LeGraph
{
public:
    static constexpr uint32_t BYTES_PER_POINT = 6;
    static constexpr uint32_t WINDOW_US       = 10000;
    static constexpr uint32_t COMPACT_STEP    = 16; /* пар за один push() */

    /* mem выровнен на 4 байта; память принадлежит вызывающему. Ни push(), ни чтение в это время не идут. */
    void attach(void *mem, uint32_t bytes)
    {
        _cap = mem ? (bytes / BYTES_PER_POINT) & ~1u : 0;
        _ref = (int32_t *)mem;
        _err = mem ? (int16_t *)(_ref + _cap) : nullptr;
        reset();
    }
    void detach() { attach(nullptr, 0); }

    void reset()
    {
        _n         = 0;
        _window_us = WINDOW_US;
        _merged = _merge_end = 0;
        _open     = false;
        _open_ref = 0;
        _open_err = 0;
    }

    /* t_us - время от начала замера, не убывает */
    void push(uint64_t t_us, int32_t ref, int64_t err_nm)
    {
        if (!_cap) return;
        compact(COMPACT_STEP);
        while (t_us >= (uint64_t)(_n + 1) * _window_us) commit();
        const int16_t err = to_um(err_nm);
        if (!_open || magnitude(err) > magnitude(_open_err)) {
            _open_ref = ref;
            _open_err = err;
            _open     = true;
        }
    }

    /* Закрыть последнее окно, доделать прореживание и заполнить пустые точки; после этого их можно читать. */
    void finish()
    {
        if (!_cap) return;
        if (_open) commit();
        compact(_cap);
        /* окно без опросов (задержка дольше окна) повторяет предыдущую точку; первая пустой не бывает */
        for (uint32_t i = 1; i < _n; i++) {
            if (_err[i] == EMPTY) {
                _ref[i] = _ref[i - 1];
                _err[i] = _err[i - 1];
            }
        }
    }

    uint32_t capacity() const { return _cap; }
    uint32_t size() const { return _n; }
    uint32_t window_us() const { return _window_us; } /* точка i начинается в i * window_us() */
    int32_t ref(uint32_t i) const { return _ref[i]; }
    int16_t err_um(uint32_t i) const { return _err[i]; }

private:
    static constexpr int16_t EMPTY = INT16_MIN; /* окно без опросов; ошибка ограничена +-32767 */

    static int16_t to_um(int64_t nm)
    {
        const int64_t um = (nm + (nm < 0 ? -500 : 500)) / 1000;
        return (int16_t)(um > 32767 ? 32767 : um < -32767 ? -32767 : um);
    }
    static int magnitude(int16_t v) { return v == EMPTY ? -1 : v < 0 ? -v : v; }

    void compact(uint32_t pairs)
    {
        while (pairs-- && _merged < _merge_end) {
            const uint32_t i = _merged++;
            const uint32_t w = magnitude(_err[2 * i + 1]) > magnitude(_err[2 * i]) ? 2 * i + 1 : 2 * i;
            _ref[i]          = _ref[w];
            _err[i]          = _err[w];
        }
    }

    void commit()
    {
        /* место _n ещё может быть не прочитано прореживанием */
        while (_merged < _merge_end && _merged <= _n / 2) compact(1);
        _ref[_n] = _open_ref;
        _err[_n] = _open ? _open_err : EMPTY;
        _open    = false;
        if (++_n == _cap) {
            compact(_cap);
            _merged    = 0;
            _merge_end = _cap / 2;
            _n         = _cap / 2;
            _window_us *= 2;
        }
    }

    int32_t *_ref       = nullptr;
    int16_t *_err       = nullptr;
    uint32_t _cap       = 0;
    uint32_t _n         = 0;
    uint32_t _window_us = WINDOW_US;
    uint32_t _merged    = 0; /* прореживание: пары [_merged, _merge_end) ещё не объединены */
    uint32_t _merge_end = 0;
    bool     _open      = false; /* в текущем окне есть опросы */
    int32_t  _open_ref  = 0;
    int16_t  _open_err  = 0;
};
