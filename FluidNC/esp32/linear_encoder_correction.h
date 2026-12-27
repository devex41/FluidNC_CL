#pragma once
/*
 * Коррекция положения оси по линейке. Чистый алгоритм без зависимостей от ESP и FluidNC (тест на ПК).
 *
 * На входе - задание (шаги оси), линейка (отсчёты) и уже выполненные поправочные шаги; на выходе - сколько
 * поправочных шагов должно быть выполнено всего. Добавляет и пропускает шаги Stepping::step().
 *
 * Скорость поправки u = gain * e (мкм/с), e - ошибка "задание - линейка". Поправка накапливается в положении
 * мотора, поэтому такой закон - интегральный регулятор без отдельного интегратора:
 *   медленная - малое усиление, на ходу и в остановке;
 *   быстрая   - большое усиление, только на ходу.
 * Невыполненные шаги не копятся: задел ограничен двумя периодами регулятора.
 */
#include <math.h>
#include <stdint.h>

struct LeCorrectionConfig
{
    bool  slow_enable       = false;
    float slow_gain         = 5.0f;    /* 1/с */
    float slow_deadband_um  = 1.0f;    /* не больше - ошибки нет */
    float slow_max_um_s     = 300.0f;  /* предел скорости поправки */
    float rest_min_um_s     = 100.0f;  /* в остановке не медленнее: иначе зазор выбирается секундами */
    uint32_t rest_reversals = 3;       /* в остановке не больше смен направления (против рысканья) */
    bool  fast_enable       = false;
    float fast_gain         = 100.0f;
    float fast_deadband_um  = 2.0f;
    float fast_max_um_s     = 1500.0f;
    float reversal_um       = 0.0f;    /* сразу добавить при смене направления; 0 - нет */
    /* защита */
    float max_error_um      = 500.0f;
    float silence_um        = 300.0f;  /* путь мотора, за который линейка обязана сдвинуться */
    float max_correction_um = 5000.0f; /* сумма поправок от начала отсчёта */

    bool enabled() const { return slow_enable || fast_enable; }
};

enum class LeFault : uint8_t { None, Error, Silence, Total };

inline const char *le_fault_name(LeFault f)
{
    switch (f) {
        case LeFault::Error: return "error";
        case LeFault::Silence: return "silence";
        case LeFault::Total: return "total";
        default: return "none";
    }
}

struct LeCorrectionInput
{
    int32_t  ref;  /* задание, шаги оси */
    int32_t  pos;  /* линейка, отсчёты */
    int32_t  done; /* выполненные поправочные шаги */
    uint32_t t_us;
    int      dir;  /* направление движения по заданию: +1, -1, 0 - ось стоит */
};

class LeCorrection
{
public:
    void configure(float um_per_step, float um_per_count, uint32_t period_us)
    {
        _um_step   = um_per_step;
        _um_count  = um_per_count;
        _max_dt_us = 2 * period_us;
    }

    /* Начало отсчёта: здесь задание и линейка считаются совпадающими (после homing). */
    void sync(const LeCorrectionInput &in)
    {
        _ref0   = in.ref;
        _pos0   = in.pos;
        _done0  = in.done;
        _err_um = 0;
        _fault  = LeFault::None;
        _synced = true;
        _motor_last = motor(in); /* homing меняет задание скачком, это не движение мотора */
        resume(in);
    }
    void unsync() { _synced = false; }
    bool synced() const { return _synced; }

    /* Продолжить после паузы, когда update() не вызывался: начало отсчёта прежнее. */
    void resume(const LeCorrectionInput &in)
    {
        _target     = in.done;
        _part       = 0;
        _boost_um   = 0;
        _t_us       = in.t_us;
        _dir        = 0;
        _rest_sign  = 0;
        _rest_turns = 0;
        _quiet_us   = 0;
        anchor(in);
    }

    float   err_um() const { return _err_um; }
    float   total_um(int32_t done) const { return (float)diff(done, _done0) * _um_step; }
    LeFault fault() const { return _fault; }

    /* Вызывать всегда, в том числе без коррекции и до homing: ошибка и место мотора в зазоре. */
    void observe(const LeCorrectionInput &in, const LeCorrectionConfig &cfg)
    {
        track_gap(in, cfg);
        if (_synced) _err_um = (float)diff(in.ref, _ref0) * _um_step - (float)diff(in.pos, _pos0) * _um_count;
    }

    /* Шаг регулятора, сразу после observe(). Возвращает нужную сумму поправочных шагов. Если сработала защита
       (fault() != None), поправок больше нет до нового sync(). */
    int32_t update(const LeCorrectionInput &in, const LeCorrectionConfig &cfg)
    {
        if (!_synced || _fault != LeFault::None) return _target = in.done;

        const float e = _err_um;
        uint32_t dt_us = in.t_us - _t_us;
        _t_us = in.t_us;
        if (dt_us > _max_dt_us) dt_us = _max_dt_us; /* после задержки опроса */
        const float dt = (float)dt_us * 1e-6f;

        _fault = check(in, cfg);
        if (_fault != LeFault::None) return _target = in.done;

        const bool moving = in.dir != 0;
        float u = 0, limit = 0;
        if (cfg.slow_enable) {
            u     += layer(e, cfg.slow_gain, cfg.slow_deadband_um, cfg.slow_max_um_s);
            limit += cfg.slow_max_um_s;
            if (!moving && u != 0 && fabsf(u) < cfg.rest_min_um_s) u = u > 0 ? cfg.rest_min_um_s : -cfg.rest_min_um_s;
        }
        if (cfg.fast_enable && moving) {
            u     += layer(e, cfg.fast_gain, cfg.fast_deadband_um, cfg.fast_max_um_s);
            limit += cfg.fast_max_um_s;
        }
        if (!moving && rest_exhausted(u, dt_us, cfg)) u = 0;

        float want_um = u * dt;
        if (cfg.fast_enable && moving && in.dir != _dir) {
            /* сколько мотор пройдёт вхолостую, пока выберет зазор в новом направлении */
            _boost_um = in.dir > 0 ? cfg.reversal_um - _gap_um : _gap_um;
        }
        if (!moving) _boost_um = 0;
        if (_boost_um > 0) {
            float q = cfg.fast_max_um_s * dt;
            if (q > _boost_um) q = _boost_um;
            _boost_um -= q;
            want_um += (float)in.dir * q;
        }
        _dir = in.dir;
        if (moving) {
            _rest_sign  = 0;
            _rest_turns = 0;
            _quiet_us   = 0;
        }

        /* Невыполненный остаток остаётся в силе, только пока ошибка того же знака. */
        int32_t left = diff(_target, in.done);
        if (want_um == 0.0f || (float)left * want_um < 0) left = 0;
        if (want_um == 0.0f || _part * want_um < 0) _part = 0;

        _part += want_um / _um_step;
        const int32_t whole = (int32_t)_part;
        _part -= (float)whole;
        left += whole;

        const int32_t burst = (int32_t)(2.0f * limit * dt / _um_step) + 1;
        if (left > burst) left = burst;
        if (left < -burst) left = -burst;
        if (!moving && left != 0) note_rest_turn(left > 0 ? 1 : -1);
        return _target = add(in.done, left);
    }

private:
    static constexpr uint32_t REST_QUIET_US = 1000000; /* столько в мёртвой зоне - и счёт смен с нуля */

    /* Все счётчики - по модулю 2^32 */
    static int32_t diff(int32_t a, int32_t b) { return (int32_t)((uint32_t)a - (uint32_t)b); }
    static int32_t add(int32_t a, int32_t b) { return (int32_t)((uint32_t)a + (uint32_t)b); }
    static int32_t motor(const LeCorrectionInput &in) { return add(in.ref, in.done); }

    static float layer(float e, float gain, float deadband, float limit)
    {
        if (fabsf(e) <= deadband) return 0;
        const float u = gain * e;
        return u > limit ? limit : u < -limit ? -limit : u;
    }

    void anchor(const LeCorrectionInput &in)
    {
        _motor_a = motor(in);
        _pos_a   = in.pos;
    }

    /* Где мотор внутри зазора reversal_um: 0 - прижат для движения в минус, reversal_um - в плюс. */
    void track_gap(const LeCorrectionInput &in, const LeCorrectionConfig &cfg)
    {
        const int32_t m = motor(in);
        _gap_um += (float)diff(m, _motor_last) * _um_step;
        _motor_last = m;
        if (_gap_um < 0) _gap_um = 0;
        if (_gap_um > cfg.reversal_um) _gap_um = cfg.reversal_um;
    }

    LeFault check(const LeCorrectionInput &in, const LeCorrectionConfig &cfg)
    {
        if (fabsf(_err_um) > cfg.max_error_um) return LeFault::Error;
        if (fabsf(total_um(in.done)) > cfg.max_correction_um) return LeFault::Total;
        const float enc = fabsf((float)diff(in.pos, _pos_a) * _um_count);
        if (enc >= 0.2f * cfg.silence_um) {
            anchor(in);
        } else if (fabsf((float)diff(motor(in), _motor_a) * _um_step) >= cfg.silence_um) {
            return LeFault::Silence;
        }
        return LeFault::None;
    }

    void note_rest_turn(int sign)
    {
        if (_rest_sign && sign != _rest_sign) _rest_turns++;
        _rest_sign = sign;
    }

    /* Против рысканья в остановке: после нескольких смен направления ось больше не трогаем. */
    bool rest_exhausted(float u, uint32_t dt_us, const LeCorrectionConfig &cfg)
    {
        if (_rest_turns > cfg.rest_reversals) return true;
        if (u != 0) {
            _quiet_us = 0;
        } else if ((_quiet_us += dt_us) >= REST_QUIET_US) {
            _quiet_us   = 0;
            _rest_turns = 0;
        }
        return false;
    }

    bool     _synced = false;
    LeFault  _fault  = LeFault::None;
    float    _um_step = 1, _um_count = 1;
    uint32_t _max_dt_us = 2000;
    int32_t  _ref0 = 0, _pos0 = 0, _done0 = 0;
    float    _err_um = 0;
    int32_t  _target = 0;
    float    _part   = 0; /* доля шага, ещё не выданная */
    uint32_t _t_us   = 0;
    int      _dir    = 0;
    int32_t  _motor_last = 0;
    float    _gap_um = 0, _boost_um = 0;
    int32_t  _motor_a = 0, _pos_a = 0; /* опорная точка проверки молчания */
    int      _rest_sign = 0;
    uint32_t _rest_turns = 0;
    uint32_t _quiet_us = 0;
};
