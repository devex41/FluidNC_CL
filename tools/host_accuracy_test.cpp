// Тест замера точности "задание - линейка" на ПК: алгоритм, опрос и $-команды модуля.
//   g++ -std=c++17 -O2 -I tools/fake_fluidnc -I tools/fake_idf -I FluidNC/esp32 tools/host_accuracy_test.cpp
//       FluidNC/esp32/linear_encoder_module.cpp FluidNC/esp32/linear_encoder.cpp -o /tmp/a && /tmp/a
// (одной строкой). Заголовки FluidNC подменены: очередь планировщика, шаги и YAML не моделируются.
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include "Logging.h"
#include "Machine/Axes.h"
#include "Protocol.h"
#include "Settings.h"
#include "System.h"
#include "fake_stepping.h"
#include "linear_encoder_module.h"
#include "model.h"

static int fails = 0;
#define CHECK(cond)                                    \
    do {                                               \
        if (!(cond)) {                                 \
            printf("FAIL line %d: %s\n", __LINE__, #cond); \
            fails++;                                   \
        }                                              \
    } while (0)

/* n отсчётов x4; n > 0 - фаза A опережает B */
static void move(long n) {
    static const int A[4] = { 0, 1, 1, 0 }, B[4] = { 0, 0, 1, 1 };
    static int       phase = 0;
    const int        dir   = n > 0 ? 1 : -1;
    for (long i = 0; i < labs(n); i++) {
        phase = (phase + dir + 4) % 4;
        set_gpio(18, A[phase]);
        set_gpio(19, B[phase]);
    }
}

static std::vector<std::string> run(const char* grbl_name) {
    Channel out;
    for (UserCommand* c : UserCommand::list()) {
        if (std::string(c->grbl_name) == grbl_name) {
            c->action("", AuthenticationLevel::LEVEL_GUEST, out);
        }
    }
    return out.lines;
}

static bool has(const std::string& line, const char* field) {
    return (line + " ").find(std::string(" ") + field + " ") != std::string::npos ||
           line.find(std::string(" ") + field + "]") != std::string::npos;
}

int main() {
    // ---- чистый алгоритм ----
    {
        LeAccuracy a;
        a.push(100, 100, 5);  // до start() ничего не копится
        CHECK(a.samples == 0);
        // 100 шагов/мм = 10 мкм на шаг, линейка 1 мкм; начала не нулевые
        a.start(1000, -500, 0, LeAccuracy::scale_q16(10.0), LeAccuracy::scale_q16(1.0));
        a.push(1000, -500, 500);  // 0
        a.push(1001, -493, 1000);  // +3 мкм
        a.push(1002, -475, 2500);  // -5 мкм: максимум по модулю, со знаком
        a.push(1003, -468, 3000);  // -2 мкм
        CHECK(a.samples == 4 && a.max_err_nm == -5000 && a.ref_at_max == 1002);
        CHECK(std::fabs(a.avg_abs_um() - 2.5f) < 1e-4f);
        CHECK(a.time_us == 3000 && a.max_gap_us == 1500);
    }
    {
        // переполнение счётчиков и метки времени; дробный шаг 157.75 шага/мм без накопления ошибки
        LeAccuracy a;
        a.start(INT32_MAX - 10, INT32_MAX - 10, UINT32_MAX - 100, LeAccuracy::scale_q16(1000.0 / 157.75), LeAccuracy::scale_q16(1.0));
        a.push((int32_t)((uint32_t)(INT32_MAX - 10) + 15775u), (int32_t)((uint32_t)(INT32_MAX - 10) + 100000u), 400);
        CHECK(llabs(a.max_err_nm) <= 1 && a.time_us == 501);
    }

    // ---- внутри модуля ----
    Machine::Axis axis_x;
    axis_x._stepsPerMm            = 12800.0f;  // стенд
    Machine::Axes::_axis[X_AXIS]  = &axis_x;
    Machine::Axes::_numberAxis    = Y_AXIS;

    // без секции команд замера нет
    CHECK(UserCommand::list().empty());

    auto* m = static_cast<LinearEncoders*>(ConfigurableModuleFactory::builders().at("linear_encoders")());
    Configuration::HandlerBase h;
    h.values = { { "x/a_pin", "gpio.18" }, { "x/b_pin", "gpio.19" } };
    m->group(h);
    m->init();
    CHECK(UserCommand::list().size() == 3);
    CHECK(std::string(UserCommand::list()[0]->name) == "Encoder/Begin" && std::string(UserCommand::list()[1]->name) == "Encoder/End");
    CHECK(std::string(UserCommand::list()[2]->name) == "Encoder/Graph");
    CHECK(run("EG") == std::vector<std::string> { "[ENC:X no graph]" });

    CHECK(run("EE") == std::vector<std::string> { "[ENC:X not measuring]" });

    // Начало не в нуле. 1 мм по 1 мкм, линейка отстаёт на 2 мкм, в середине на 20 мкм
    fake_axis_steps[X_AXIS] = 64000;  // MPos 5.000
    move(250);
    advance(500);
    CHECK(run("EB") == std::vector<std::string> { "[ENC:X measuring graph_points=2730]" });
    CHECK(run("EG") == std::vector<std::string> { "[ENC:X measuring, send $EE first]" });
    int enc = 0;
    for (int um = 1; um <= 1000; um++) {
        fake_axis_steps[X_AXIS] = 64000 + (um * 128 + 5) / 10;  // 12.8 шага на мкм
        const int lag           = um == 500 ? 20 : (um < 2 ? um : 2);
        move((um - lag) - enc);
        enc = um - lag;
        advance(500);  // по одному опросу на точку
    }
    auto r = run("EE");
    CHECK(r.size() == 1 && r[0].rfind("[ENC:X ", 0) == 0);
    printf("%s\n", r.empty() ? "" : r[0].c_str());
    CHECK(has(r[0], "max_um=20.0") && has(r[0], "avg_um=2.0") && has(r[0], "at_mm=5.500"));
    CHECK(has(r[0], "cmd_mm=1.000") && has(r[0], "enc_mm=0.998"));
    CHECK(has(r[0], "samples=1001") && has(r[0], "time_s=0.5") && has(r[0], "max_gap_us=500"));
    CHECK(run("EE") == std::vector<std::string> { "[ENC:X not measuring]" });

    // График того же замера: 500 мс по 10 мс, максимум на месте
    {
        const auto g = run("EG");
        CHECK(g.size() == 51 + 2 && g.front() == "[ENC:X graph points=51 window_ms=10]" && g.back() == "[ENC:X graph end]");
        int peaks = 0;
        for (const auto& line : g) {
            peaks += line == "GR,X,24,5.499,20" || line == "GR,X,25,5.500,20";
        }
        CHECK(peaks == 1);
        CHECK(run("EG") == g);  // повторный вывод тот же
    }

    // Повторный $EB начинает заново; выброс между опросами не виден, на опросе - виден
    run("EB");
    move(50);
    advance(500);
    run("EB");
    move(10);
    move(-10);
    advance(500);
    r = run("EE");
    CHECK(has(r[0], "max_um=0.0") && has(r[0], "samples=2"));

    // Перевёрнутое направление линейки: ошибка равна удвоенному пути, это видно по cmd_mm и enc_mm
    run("EB");
    fake_axis_steps[X_AXIS] += 12800;
    move(-1000);
    r = run("EE");
    CHECK(has(r[0], "max_um=2000.0") && has(r[0], "cmd_mm=1.000") && has(r[0], "enc_mm=-1.000"));

    // Джог ещё идёт: $EE дожидается его конца и берёт конечное положение
    run("EB");
    fake_jog_polls     = 4;
    fake_realtime_hook = [] {
        fake_axis_steps[X_AXIS] += 128;  // 10 мкм
        move(10);
        advance(500);
    };
    r                  = run("EE");
    fake_realtime_hook = nullptr;
    CHECK(fake_jog_polls == 0 && has(r[0], "cmd_mm=0.040") && has(r[0], "enc_mm=0.040") && has(r[0], "max_um=0.0"));

    // Ось энкодера, которой нет в axes:
    Machine::Axes::_numberAxis = X_AXIS;
    CHECK((run("EB") == std::vector<std::string> { "[ENC:X no such axis in axes:]", "[ENC:none]" }));

    // graph_kb: 0 - замер без графика; две оси делят буфер
    Machine::Axes::_numberAxis = Y_AXIS;
    delete m;
    CHECK(run("EB").empty() && run("EE").empty() && run("EG").empty());

    for (const char* kb : { "0", "16" }) {
        auto* n = static_cast<LinearEncoders*>(ConfigurableModuleFactory::builders().at("linear_encoders")());
        Configuration::HandlerBase h2;
        h2.values = { { "graph_kb", kb },           { "x/a_pin", "gpio.18" }, { "x/b_pin", "gpio.19" },
                      { "y/a_pin", "gpio.21" }, { "y/b_pin", "gpio.22" } };
        n->group(h2);
        n->init();
        Machine::Axis axis_y;
        axis_y._stepsPerMm           = 80.0f;
        Machine::Axes::_axis[Y_AXIS] = &axis_y;
        Machine::Axes::_numberAxis   = Z_AXIS;
        const bool off               = std::string(kb) == "0";
        const auto b                 = run("EB");
        CHECK(b.size() == 2 && b[0] == (off ? "[ENC:X measuring]" : "[ENC:X measuring graph_points=1364]"));
        advance(500);
        run("EE");
        CHECK(run("EG").size() == (off ? 2u : 6u));  // на ось: заголовок, точка, конец
        delete n;
        Machine::Axes::_axis[Y_AXIS] = nullptr;
    }
    CHECK(fake_lock_depth == 0);
    printf(fails ? "\nACCURACY TESTS FAILED (%d)\n" : "\nACCURACY TESTS PASSED\n", fails);
    return fails ? 1 : 0;
}
