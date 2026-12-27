// Тест самого модуля (FluidNC/esp32/linear_encoder.cpp) на ПК с моделью PCNT и esp_timer:
//   g++ -std=c++11 -O2 -I tools/fake_idf -I FluidNC/esp32 tools/host_module_test.cpp FluidNC/esp32/linear_encoder.cpp -o /tmp/m && /tmp/m
// Проверяется логика и настройка каналов, но НЕ поведение реального железа.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_timer.h"
#include "linear_encoder.h"

#include "model.h"

/* Квадратура: n отсчётов x4; n > 0 - фаза A опережает B (пины 32/33) */
static int phase = 0;
static void move(long n)
{
    static const int A[4] = {0, 1, 1, 0}, B[4] = {0, 0, 1, 1};
    const int dir = n > 0 ? 1 : -1;
    for (long i = 0; i < labs(n); i++) {
        phase = (phase + dir + 4) % 4;
        set_gpio(32, A[phase]);
        set_gpio(33, B[phase]);
    }
}

static int used_units() { int n = 0; for (fake_unit &u : units) n += u.used; return n; }

static int fails = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("FAIL line %d: ", __LINE__); printf(__VA_ARGS__); printf("\n"); fails++; } } while (0)

static LinearEncoderConfig config()
{
    LinearEncoderConfig c; c.pin_a = 32; c.pin_b = 33; return c;
}

int main()
{
    static LinearEncoder e[5];

    // неверные аргументы
    { LinearEncoderConfig c; CHECK(e[0].begin(c) == ESP_ERR_INVALID_ARG, "no pins");
      c = config(); c.um_per_count = 0; CHECK(e[0].begin(c) == ESP_ERR_INVALID_ARG, "scale");
      c = config(); c.speed_window_us = 0; CHECK(e[0].begin(c) == ESP_ERR_INVALID_ARG, "window");
      CHECK(used_units() == 0, "leak"); }

    // x4, направление, свежее и кэшированное чтение
    CHECK(e[0].begin(config()) == ESP_OK, "begin");
    CHECK(e[0].begin(config()) == ESP_ERR_INVALID_STATE, "double begin");
    CHECK(timer_obj.running && timer_obj.period == LE_SAMPLE_PERIOD_US && timer_obj.skip, "timer setup");
    move(4);
    CHECK(e[0].counts_now() == 4, "x4 forward: %d", e[0].counts_now());
    CHECK(e[0].counts() == 0, "cached must be old: %d", e[0].counts());
    advance(LE_SAMPLE_PERIOD_US);
    CHECK(e[0].counts() == 4, "cached: %d", e[0].counts());
    move(-7); CHECK(e[0].counts_now() == -3, "reverse: %d", e[0].counts_now());

    // инверсия
    { LinearEncoderConfig c = config(); c.invert = true; CHECK(e[1].begin(c) == ESP_OK, "inv begin");
      move(40); CHECK(e[1].counts_now() == -40, "invert: %d", e[1].counts_now()); e[1].end(); }

    // дальше движение идёт шагами по 250 мкс: такой же период опроса
    CHECK(LinearEncoder::set_sample_period_us(250) == ESP_OK, "250");

    // много сбросов PCNT, туда и обратно, с опросом
    advance(1000); e[0].zero(); CHECK(e[0].counts_now() == 0 && e[0].counts() == 0, "zero");
    for (int i = 0; i < 2000; i++) { move(100); advance(250); }
    CHECK(e[0].counts() == 200000, "long fwd: %d", e[0].counts());
    { const float v = e[0].speed_mm_per_s(); CHECK(std::fabs(v - 400.0f) < 1.0f, "speed: %f", v); }
    for (int i = 0; i < 3000; i++) { move(-100); advance(250); }
    CHECK(e[0].counts() == -100000, "long back: %d", e[0].counts());
    CHECK(e[0].max_step_counts() == 100, "max step: %d", e[0].max_step_counts());

    // задать положение, пока опрос ещё не видел движения
    move(10); e[0].set_position_counts(5000);
    CHECK(e[0].counts_now() == 5000, "set: %d", e[0].counts_now());
    advance(250); CHECK(e[0].counts() == 5000, "set cached: %d", e[0].counts());

    // период: нижний предел, смена на ходу, статистика
    CHECK(LE_SAMPLE_PERIOD_US == 500 && LE_MIN_PERIOD_US == 250, "period defaults");
    CHECK(LinearEncoder::set_sample_period_us(LE_SAMPLE_PERIOD_US) == ESP_OK && timer_obj.period == 500, "default");
    CHECK(LinearEncoder::set_sample_period_us(249) == ESP_ERR_INVALID_ARG && timer_obj.period == 500, "too short");
    CHECK(LinearEncoder::set_sample_period_us(250) == ESP_OK && timer_obj.period == 250, "restart");
    advance(250000);
    { LinearEncoderSamplerStats s = LinearEncoder::sampler_stats(true);
      CHECK(s.ticks == 1000 && s.min_dt_us == 250 && s.avg_dt_us == 250 && s.max_dt_us == 250 && s.late == 0,
            "stats %u %u %u %u %u", s.ticks, s.min_dt_us, s.avg_dt_us, s.max_dt_us, s.late); }

    // задержка опроса 140 мс при 100 мм/с: 14000 отсчётов, ничего не потеряно и видно в статистике
    e[0].zero(); move(14000); stall(140000);
    CHECK(e[0].counts() == 14000, "stall: %d", e[0].counts());
    { LinearEncoderSamplerStats s = LinearEncoder::sampler_stats(true); CHECK(s.late == 1, "late=%u", s.late); }

    // четыре энкодера, пятый не помещается, освобождение и повторное занятие
    for (int i = 1; i < 4; i++) CHECK(e[i].begin(config()) == ESP_OK, "begin %d", i);
    CHECK(e[4].begin(config()) == ESP_ERR_NO_MEM, "5th");
    e[2].end(); CHECK(used_units() == 3, "units %d", used_units());
    CHECK(e[4].begin(config()) == ESP_OK, "slot reuse");
    move(123); advance(250);
    CHECK(e[1].counts() == 123 && e[3].counts() == 123 && e[4].counts() == 123, "all read");
    for (LinearEncoder &x : e) x.end();
    CHECK(used_units() == 0 && !timer_obj.running, "all released, timer stopped");

    // отказ драйвера на полпути не оставляет занятых ресурсов
    fail_channel_after = 1;
    CHECK(e[0].begin(config()) == ESP_FAIL && used_units() == 0 && !e[0].running(), "cleanup");
    fail_channel_after = -1;

    // подтяжки: по умолчанию не трогаем; pullup=false отключает
    CHECK(floating_calls == 0, "default keeps pull-ups");
    { LinearEncoderConfig c = config(); c.pullup = false; CHECK(e[0].begin(c) == ESP_OK, "nopull");
      CHECK(floating_calls == 2, "floating calls %d", floating_calls); e[0].end(); }
    CHECK(timer_obj.running == false, "timer");

    // запись для анализа резонансов: триггер, предыстория, точное восстановление траектории
    {
        static LeSample buf[1000];
        CHECK(e[0].start_capture(buf, 1000, 10, 100) == ESP_ERR_INVALID_STATE, "capture on stopped");
        CHECK(LinearEncoder::set_sample_period_us(250) == ESP_OK && e[0].begin(config()) == ESP_OK, "begin");
        move(500); advance(250); e[0].zero();
        CHECK(e[0].start_capture(nullptr, 10, 1, 0) == ESP_ERR_INVALID_ARG, "null buf");
        CHECK(e[0].start_capture(buf, 1000, 10, 100) == ESP_OK, "arm");
        advance(250 * 3000);
        CHECK(!e[0].capture_triggered() && !e[0].capture_done(), "no motion, no trigger");
        static int truth[2000]; int n = 0, p = 0;
        while (!e[0].capture_done() && n < 2000) {
            const int step = (n / 40) % 2 ? -3 : 7;       // колебания
            move(step); p += step; advance(250); truth[n++] = p;
        }
        const LeCapture &c = e[0].capture();
        CHECK(e[0].capture_done() && c.size() == 1000, "done, size %u", c.size());
        // до срабатывания 100 отсчётов (99 покоя + сработавший), дальше 900 движения
        int pos = e[0].capture_start_counts(), bad = 0; uint32_t t_us = 0;
        for (uint32_t i = 0; i < c.size(); i++) {
            if (i) { pos += c.at(i).dpos; t_us += c.at(i).dt_us; }
            const int k = (int)i - 98;                    // сдвиг на 10 достигнут на 2-м шаге
            bad += pos != (k < 0 ? 0 : truth[k]);
        }
        CHECK(bad == 0, "reconstruction: %d mismatches", bad);
        CHECK(t_us == 999 * 250, "time axis %u", t_us);
        move(100); advance(2500);
        CHECK(c.size() == 1000 && e[0].capture_done(), "frozen after done");

        CHECK(e[0].start_capture(buf, 50, 0, 0) == ESP_OK, "immediate");
        advance(250);
        CHECK(e[0].capture_triggered(), "trigger 0");
        stall(100000);                                    // пауза длиннее 65.5 мс видна как 65535
        advance(250 * 60);
        bool gap = false;
        for (uint32_t i = 1; i < e[0].capture().size(); i++) gap |= e[0].capture().at(i).dt_us == 65535;
        CHECK(e[0].capture_done() && gap, "gap marker");
        e[0].stop_capture(); e[0].end();
    }

    CHECK(fake_lock_depth == 0, "unbalanced lock %d", fake_lock_depth);
    printf(fails ? "\nMODULE TESTS FAILED (%d)\n" : "\nMODULE TESTS PASSED\n", fails);
    return fails ? 1 : 0;
}
