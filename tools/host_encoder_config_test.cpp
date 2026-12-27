// Тест подключения энкодера к FluidNC (FluidNC/esp32/linear_encoder_module.cpp) на ПК:
//   g++ -std=c++17 -O2 -I tools/fake_fluidnc -I tools/fake_idf -I FluidNC/esp32 tools/host_encoder_config_test.cpp
//       FluidNC/esp32/linear_encoder_module.cpp FluidNC/esp32/linear_encoder.cpp -o /tmp/c && /tmp/c
// (одной строкой). Заголовки FluidNC подменены: проверяется логика модуля, а не разбор YAML и не железо.
#include <cstdio>
#include <cstdlib>
#include <string>
#include "Logging.h"
#include "Settings.h"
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

/* n отсчётов x4 на паре пинов; n > 0 - фаза A опережает B */
static void move(long n, int pin_a = 18, int pin_b = 19) {
    static const int A[4] = { 0, 1, 1, 0 }, B[4] = { 0, 0, 1, 1 };
    static int       phase = 0;
    const int        dir   = n > 0 ? 1 : -1;
    for (long i = 0; i < labs(n); i++) {
        phase = (phase + dir + 4) % 4;
        set_gpio(pin_a, A[phase]);
        set_gpio(pin_b, B[phase]);
    }
}

static int used_units() {
    int n = 0;
    for (fake_unit& u : units) {
        n += u.used;
    }
    return n;
}

typedef std::map<std::string, std::string> Values;

/* То же, что делает FluidNC, встретив секцию linear_encoders: */
static LinearEncoders* load(const Values& v, Configuration::HandlerBase* h_out = nullptr) {
    fake_info.clear();
    fake_warn.clear();
    fake_config_error.clear();
    auto* m = static_cast<LinearEncoders*>(ConfigurableModuleFactory::builders().at("linear_encoders")());
    Configuration::HandlerBase h;
    h.values = v;
    m->group(h);
    if (h_out) {
        h_out->limits = h.limits;
    }
    m->init();
    return m;
}

static std::vector<std::string> read() {
    Channel out;
    ReportCommand::list().at(0)->action("", AuthenticationLevel::LEVEL_GUEST, out);
    return out.lines;
}

static const Values X_ONLY = { { "x/a_pin", "gpio.18" }, { "x/b_pin", "gpio.19" } };

int main() {
    // без секции: модуль только зарегистрирован - ни команды, ни PCNT, ни таймера
    CHECK(ConfigurableModuleFactory::builders().count("linear_encoders") == 1);
    CHECK(ReportCommand::list().empty() && used_units() == 0 && !timer_obj.running);

    // одна ось X, остальные без секций
    {
        Configuration::HandlerBase h;
        LinearEncoders*            m = load(X_ONLY, &h);
        CHECK(fake_config_error.empty() && fake_warn.empty());
        CHECK(used_units() == 1 && timer_obj.running && timer_obj.period == 500);
        CHECK(h.limits["sample_period_us"].first == 250 && h.limits["sample_period_us"].second == 5000);
        CHECK(ReportCommand::list().size() == 1);
        ReportCommand* c = ReportCommand::list().at(0);
        CHECK(std::string(c->grbl_name) == "ER" && std::string(c->name) == "Encoder/Read" && c->checker == anyState);

        CHECK(read() == std::vector<std::string> { "[ENC:X mm=0.000 counts=0]" });
        move(12345);  // без опроса: команда берёт свежее значение счётчика
        CHECK(read() == std::vector<std::string> { "[ENC:X mm=12.345 counts=12345]" });
        advance(500);
        move(-12545);
        CHECK(read() == std::vector<std::string> { "[ENC:X mm=-0.200 counts=-200]" });

        m->init();  // повторный init ничего не дублирует
        CHECK(used_units() == 1 && ReportCommand::list().size() == 1);
        delete m;
        CHECK(used_units() == 0 && !timer_obj.running);
        CHECK(read().empty());  // команда без модуля не обращается к удалённому объекту
    }

    // цена отсчёта, инверсия, период из конфига, атрибут пина
    {
        Values v                = X_ONLY;
        v["x/um_per_count"]     = "0.5";
        v["x/invert"]           = "true";
        v["x/a_pin"]            = "gpio.18:low";
        v["sample_period_us"]   = "1000";
        LinearEncoders* m       = load(v);
        CHECK(timer_obj.period == 1000 && fake_warn.size() == 1 && fake_config_error.empty());
        move(1000);
        CHECK(read() == std::vector<std::string> { "[ENC:X mm=-0.500 counts=-1000]" });
        delete m;
    }

    // две оси из трёх: порядок вывода по осям, Y пропущена
    {
        Values v       = X_ONLY;
        v["z/a_pin"]   = "gpio.32";
        v["z/b_pin"]   = "gpio.33";
        LinearEncoders* m = load(v);
        CHECK(used_units() == 2);
        move(7, 32, 33);
        auto r = read();
        CHECK(r.size() == 2 && r[0].rfind("[ENC:X ", 0) == 0 && r[1] == "[ENC:Z mm=0.007 counts=7]");
        delete m;
    }

    // оба NO_PIN - ось выключена без ошибки; пустая секция модуля
    {
        LinearEncoders* m = load({ { "x/a_pin", "" }, { "x/b_pin", "" } });
        CHECK(fake_config_error.empty() && used_units() == 0 && !timer_obj.running);
        CHECK(read() == std::vector<std::string> { "[ENC:none]" });
        delete m;
    }

    // ошибки конфига: один пин; не GPIO
    for (const Values& v : { Values { { "x/a_pin", "gpio.18" } }, Values { { "x/a_pin", "gpio.18" }, { "x/b_pin", "i2so.1" } } }) {
        LinearEncoders* m = load(v);
        CHECK(fake_config_error.size() == 1 && used_units() == 0);
        CHECK(read() == std::vector<std::string> { "[ENC:X not running]" });
        delete m;
    }

    // отказ драйвера
    {
        fail_channel_after = 1;
        LinearEncoders* m  = load(X_ONLY);
        fail_channel_after = -1;
        CHECK(fake_config_error.size() == 1 && used_units() == 0);
        CHECK(read() == std::vector<std::string> { "[ENC:X not running]" });
        delete m;
    }

    // вторая секция linear_encoders: отклоняется, первая продолжает работать
    {
        LinearEncoders* m1 = load(X_ONLY);
        LinearEncoders* m2 = load({ { "y/a_pin", "gpio.32" }, { "y/b_pin", "gpio.33" } });
        CHECK(fake_config_error.size() == 1 && used_units() == 1 && ReportCommand::list().size() == 1);
        CHECK(read().at(0).rfind("[ENC:X ", 0) == 0);
        delete m2;
        CHECK(read().size() == 1);
        delete m1;
    }

    CHECK(fake_lock_depth == 0);
    printf(fails ? "\nENCODER CONFIG TESTS FAILED (%d)\n" : "\nENCODER CONFIG TESTS PASSED\n", fails);
    return fails ? 1 : 0;
}
