// Тест коррекции по линейке на ПК: модуль FluidNC/esp32/linear_encoder_module.cpp вместе с настоящими Stepping.cpp и
// Stepper.cpp, моделью движка I2S и моделью каретки (tools/core_model). Команды сборки - в docs/BENCH.md.
// Заголовки FluidNC для самого модуля подменены: YAML, планировщик и главная задача не моделируются.
//   host_correction_test          - проверки
//   host_correction_test sweep    - таблица ошибок при разных люфтах, усилениях и резонансах
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <string>
#include "Logging.h"
#include "Machine/Axes.h"
#include "MotionControl.h"
#include "Protocol.h"
#include "Settings.h"
#include "System.h"
#include "Stepping.h"
#include "linear_encoder_module.h"
#include "carriage.h"
#include "core_model.h"
#include "model.h"

using Machine::Stepping;

static int fails = 0;
#define CHECK(cond)                                                                                                                        \
    do {                                                                                                                                   \
        if (!(cond)) {                                                                                                                     \
            printf("FAIL line %d: %s\n", __LINE__, #cond);                                                                                 \
            fails++;                                                                                                                       \
        }                                                                                                                                  \
    } while (0)

static const float SPM = 1600.0f;  // стенд: 1/8 шага, винт 1 мм
static const float ACC = 20.0f;    // мм/с2, как в конфиге стенда

typedef std::map<std::string, std::string> Values;

enum class Cable { Ok, Cut, OnlyA };

struct Bench {
    LinearEncoders* m;
    Carriage        car;
    Cable           cable  = Cable::Ok;
    int             sign   = 1;
    int32_t         enc    = 0;
    int             phase  = 0;
    int32_t         motor0 = 0;
    bool            follow = true;  // fake_state повторяет состояние степпера
    double          push   = 0;     // каретку сдвинули извне, мкм
    // за время измерения
    double  max_err = 0, max_err_at = 0, sum_err = 0;
    int64_t n = 0;

    explicit Bench(const Values& extra) {
        Values v = { { "x/a_pin", "gpio.18" }, { "x/b_pin", "gpio.19" } };
        for (const auto& e : extra) {
            v["x/" + e.first] = e.second;
        }
        fake_state = State::Idle;
        fake_critical.clear();
        fake_events.clear();
        fake_info.clear();
        fake_warn.clear();
        fake_error.clear();
        fake_config_error.clear();
        m = static_cast<LinearEncoders*>(ConfigurableModuleFactory::builders().at("linear_encoders")());
        Configuration::HandlerBase h;
        h.values = v;
        m->group(h);
        m->init();
        fake_critical_hook = [] {
            fake_state = State::Critical;
            core_model::reset();
        };
    }
    ~Bench() {
        core_model::reset();
        delete m;
    }

    double cmd_um() const { return core_model::axis_steps(0) * 1000.0 / SPM; }
    double motor_um() const { return (core_model::motor[0] - motor0) * 1000.0 / SPM; }
    double err_um() const { return cmd_um() - (sign * enc); }

    void put_encoder(int32_t c) {
        static const int A[4] = { 0, 1, 1, 0 }, B[4] = { 0, 0, 1, 1 };
        while (enc != c) {
            const int d = c > enc ? 1 : -1;
            enc += d;
            phase = (phase + d + 4) % 4;
            if (cable != Cable::Cut) {
                set_gpio(18, A[phase]);
            }
            if (cable == Cable::Ok) {
                set_gpio(19, B[phase]);
            }
        }
    }

    // Степпер и каретка до момента t_us, без опроса линейки
    void step_to(int64_t t_us) {
        core_model::run_until(t_us);
        if (follow && fake_state != State::Critical) {
            fake_state = core_model::held() ? State::Hold : core_model::moving() ? State::Cycle : State::Idle;
        }
        for (int i = 0; i < 2; i++) {
            fake_axis_steps[i] = core_model::axis_steps(i);
        }
        put_encoder(sign * (int32_t)std::floor(car.update(motor_um(), 50) + push));
    }
    // Опрос не работал us мкс (запись во flash)
    void sampler_stall(int64_t us) {
        for (int64_t t = 50; t <= us; t += 50) {
            step_to(now_us + t);
        }
        stall(us);
    }
    void tick() {
        step_to(now_us + 50);
        advance(50);
        fake_run_events();
        const double e = err_um();
        if (std::fabs(e) > std::fabs(max_err)) {
            max_err    = e;
            max_err_at = now_us * 1e-6;
        }
        sum_err += std::fabs(e);
        n++;
    }
    void run(double s) {
        for (int64_t i = 0; i < (int64_t)(s * 20000); i++) {
            tick();
        }
    }
    void finish() {
        for (int64_t i = 0; core_model::moving() && fake_state != State::Critical && i < 20000 * 600; i++) {
            tick();
        }
    }
    void move(double mm, double feed) { core_model::move((int32_t)lround(mm * SPM), 0, feed, ACC); }

    // Homing: ход к концевику, отъезд в плюс; потом положение задаётся заново, и модуль сводит отсчёты.
    // from_steps - где ось была по axis_steps до homing: положение меняется скачком
    void home(int32_t from_steps = 0) {
        follow     = false;
        fake_state = State::Homing;
        core_model::set_axis_steps(0, from_steps);
        car.reset(motor_um(), 1);
        move(-1, 100);
        move(1, 100);
        finish();
        run(0.5);
        follow = true;
        core_model::set_axis_steps(0, 0);
        fake_axis_steps[0] = 0;
        motor0             = core_model::motor[0];
        car.reset(0, 1);
        enc = 0;
        core_model::homed(0);
        run(0.01);
        clear();
    }
    void clear() {
        max_err = sum_err = 0;
        n                 = 0;
    }
};

static std::string field(const std::string& line, const char* name) {
    const size_t p = line.find(std::string(" ") + name + "=");
    if (p == std::string::npos) {
        return "";
    }
    const size_t b = line.find('=', p) + 1;
    return line.substr(b, line.find_first_of(" ]", b) - b);
}
static std::string status() {
    Channel out;
    for (ReportCommand* c : ReportCommand::list()) {
        if (std::string(c->grbl_name) == "EC") {
            c->action("", AuthenticationLevel::LEVEL_GUEST, out);
        }
    }
    return out.lines.empty() ? "" : out.lines.back();
}

static const Values SLOW = { { "slow_correction", "true" } };
static const Values BOTH = { { "slow_correction", "true" }, { "fast_correction", "true" } };
static Values       with(Values v, const Values& more) {
    for (const auto& e : more) {
        v[e.first] = e.second;
    }
    return v;
}

struct Result {
    double max_um, avg_um, rest_um, rest_pp_um;  // наибольшая, средняя, в остановке через 1,5 с и её размах
    int  rest_steps;                             // импульсов за последние 0,5 с пауз
    bool fault;
};
/* То же, что tools/bench_graph.nc: три хода туда-обратно по 10 мм; pause_s - стоянка после каждого хода */
static Result three_cycles(const Values& v, double feed, double pause_s = 0, Carriage car = Carriage()) {
    Bench b(v);
    b.car = car;
    b.home();
    Result r = {};
    for (int i = 0; i < 6; i++) {
        b.move(i % 2 ? -10 : 10, feed);
        if (pause_s <= 0 && i < 5) {
            continue;
        }
        b.finish();
        b.run(1.5);
        double        lo = 1e9, hi = -1e9;
        const int64_t p0 = core_model::pulses[0];
        for (int k = 0; k < 10000; k++) {
            b.tick();
            const double e = b.err_um();
            lo             = std::min(lo, e);
            hi             = std::max(hi, e);
        }
        r.rest_um    = std::max(r.rest_um, std::max(std::fabs(lo), std::fabs(hi)));
        r.rest_pp_um = std::max(r.rest_pp_um, hi - lo);
        r.rest_steps += (int)(core_model::pulses[0] - p0);
    }
    r.max_um = b.max_err;
    r.avg_um = b.sum_err / b.n;
    r.fault  = !fake_critical.empty();
    if (core_model::axis_steps(0) != 0 && !r.fault) {
        printf("axis_steps %d after closed path\n", core_model::axis_steps(0));
        fails++;
    }
    return r;
}
static void print(const char* name, const Result& r) {
    printf("%-34s max %7.1f  avg %5.1f  rest %4.1f  rest p-p %3.1f  rest pulses %d%s\n",
           name,
           r.max_um,
           r.avg_um,
           r.rest_um,
           r.rest_pp_um,
           r.rest_steps,
           r.fault ? "  FAULT" : "");
}

static void sweep() {
    for (double gap : { 40.0, 55.0, 70.0, 85.0 }) {
        for (const char* rev : { "0", "30" }) {
            for (const char* gain : { "60", "100", "150" }) {
                Carriage c;
                c.backlash_um = gap;
                char name[80];
                snprintf(name, sizeof(name), "gap %.0f reversal_um %s gain %s", gap, rev, gain);
                print(name, three_cycles(with(BOTH, { { "fast_gain", gain }, { "reversal_um", rev } }), 100, 0, c));
            }
        }
    }
    for (double fn : { 40.0, 60.0, 100.0, 200.0 }) {
        for (const char* gain : { "60", "100", "150" }) {
            Carriage c;
            c.fn_hz = fn;
            char name[80];
            snprintf(name, sizeof(name), "resonance %.0f Hz gain %s", fn, gain);
            print(name, three_cycles(with(BOTH, { { "fast_gain", gain } }), 100, 0, c));
        }
    }
    for (double f : { 30.0, 60.0, 200.0, 290.0, 310.0, 400.0, 600.0 }) {
        char name[80];
        snprintf(name, sizeof(name), "F%.0f both", f);
        print(name, three_cycles(BOTH, f));
    }
}

static void test_algorithm() {
    LeCorrectionConfig c;
    c.slow_enable = c.fast_enable = true;
    // задание и линейка у границы int32: разности по модулю 2^32
    LeCorrectionInput in = { INT32_MAX - 5, INT32_MIN + 3, INT32_MAX - 1, UINT32_MAX - 200, 1 };
    LeCorrection      l;
    l.configure(0.625f, 1.0f, 1000);
    CHECK(!l.synced() && l.update(in, c) == in.done);  // без начала отсчёта поправок нет
    l.observe(in, c);
    l.sync(in);
    CHECK(l.synced() && l.err_um() == 0);
    in.ref = (int32_t)((uint32_t)in.ref + 160);  // +100 мкм
    in.pos = (int32_t)((uint32_t)in.pos + 90);
    in.t_us += 1000;
    l.observe(in, c);
    CHECK(std::fabs(l.err_um() - 10.0f) < 1e-3f);
    // 10 мкм * (5 + 100) 1/с * 1 мс = 1,05 мкм = 1 шаг, остаток накапливается
    CHECK((int32_t)((uint32_t)l.update(in, c) - (uint32_t)in.done) == 1 && l.fault() == LeFault::None);

    // Шаги никто не выполняет: задел не растёт выше двух периодов (1,8 мм/с * 2 мс / 0,625 мкм + 1)
    in.pos       = (int32_t)((uint32_t)in.pos - 60);
    int32_t left = 0;
    for (int i = 0; i < 1000; i++) {
        in.t_us += 1000;
        l.observe(in, c);
        left = (int32_t)((uint32_t)l.update(in, c) - (uint32_t)in.done);
    }
    CHECK(left == 6);
    // Ошибка сменила знак - прежний остаток отброшен
    in.pos = (int32_t)((uint32_t)in.pos + 200);
    in.t_us += 1000;
    l.observe(in, c);
    CHECK((int32_t)((uint32_t)l.update(in, c) - (uint32_t)in.done) < 0);

    // Сумма поправок
    in.pos  = (int32_t)((uint32_t)in.pos - 130);
    in.done = (int32_t)((uint32_t)in.done + 8001);  // 5000,6 мкм
    in.ref  = (int32_t)((uint32_t)in.ref);
    in.t_us += 1000;
    l.observe(in, c);
    CHECK(l.update(in, c) == in.done && l.fault() == LeFault::Total);
    l.sync(in);
    CHECK(l.fault() == LeFault::None);
}

static void test_off() {
    // Коррекция выключена: импульсы один в один с axis_steps, ядро коррекцию не выполняет
    const int64_t p0 = core_model::pulses[0];
    const Result  r  = three_cycles({}, 100);
    print("off", r);
    CHECK(core_model::pulses[0] - p0 == 2 * 1600 + 6 * 16000 && Stepping::correction_mask == 0);  // с ходами homing
    CHECK(Stepping::correction_added[0] == 0 && Stepping::correction_skipped[0] == 0);
    CHECK(std::fabs(r.max_um) > 200 && !r.fault);
}

static void test_accuracy() {
    const Result slow = three_cycles(SLOW, 100);
    print("slow", slow);
    CHECK(std::fabs(slow.max_um) < 60 && slow.rest_um <= 2 && slow.rest_steps == 0 && !slow.fault);
    const Result both = three_cycles(BOTH, 100);
    print("both", both);
    CHECK(std::fabs(both.max_um) <= 20 && both.rest_um <= 2 && both.rest_steps == 0 && !both.fault);
    const Result pause = three_cycles(BOTH, 100, 2);
    print("both, pauses", pause);
    CHECK(std::fabs(pause.max_um) <= 20 && pause.rest_um <= 2 && pause.rest_pp_um <= 2 && pause.rest_steps == 0 && !pause.fault);
    const Result rev = three_cycles(with(BOTH, { { "reversal_um", "30" } }), 100, 2);
    print("both, reversal_um 30", rev);
    CHECK(std::fabs(rev.max_um) <= 15 && rev.rest_um <= 2 && rev.rest_steps == 0 && !rev.fault);
    for (double fn : { 60.0, 100.0, 200.0 }) {
        Carriage c;
        c.fn_hz        = fn;
        const Result r = three_cycles(BOTH, 100, 2, c);
        print("both, resonance", r);
        CHECK(std::fabs(r.max_um) <= 25 && r.rest_um <= 2 && r.rest_steps == 0 && !r.fault);
    }
    // Выше 8000 шагов/с свободных тактов нет: ошибка больше, но ограничена, и после остановки выбирается
    const Result f400 = three_cycles(BOTH, 400, 2);
    print("both, F400", f400);
    CHECK(std::fabs(f400.max_um) <= 100 && f400.rest_um <= 2 && f400.rest_steps == 0 && !f400.fault);
}

// Случайные ходы и остановки, в том числе каретка с прилипанием: рысканья в остановке нет
static void test_random_stops() {
    for (double stick : { 0.0, 2.0, 5.0 }) {
        Bench b(BOTH);
        b.car.stick_um = stick;
        b.home();
        srand(3);
        double  worst = 0, pos = 0;
        int64_t late = 0;
        for (int i = 0; i < 200; i++) {
            double d = 0.05 + (rand() % 3000) * 0.001;
            if (rand() % 2 ? pos + d > 9.5 : pos - d > 0) {
                d = -d;
            }
            pos += d;
            b.move(d, 60 + rand() % 140);
            b.finish();
            b.run(1.5);
            worst = std::max(worst, std::fabs(b.err_um()));
            if (stick > 2) {
                b.run(3);  // скачки больше мёртвой зоны: останавливает только предел смен направления
            }
            const int64_t p0 = core_model::pulses[0];
            b.run(0.5);
            late += core_model::pulses[0] - p0;
        }
        printf("random stops, stick %.0f um: worst rest error %.1f, max %.1f, late pulses %d\n", stick, worst, b.max_err, (int)late);
        CHECK(worst <= std::max(2.0, stick) && late == 0 && fake_critical.empty());
    }
}

// Обрыв линейки и другие причины остановки
static void test_faults() {
    struct Case {
        const char* name;
        Cable       cable;
        int         sign;
        const char* reason;
    };
    for (const Case& k : { Case { "cable cut", Cable::Cut, 1, "silence" },
                           Case { "channel B cut", Cable::OnlyA, 1, "silence" },
                           Case { "inverted", Cable::Ok, -1, "error" } }) {
        for (const Values& v : { SLOW, BOTH }) {
            Bench b(v);
            b.home();
            if (k.sign > 0) {
                b.move(8, 100);
                b.run(2.0);  // на ходу, около 3 мм
            } else {
                b.sign = -1;
                b.enc  = 0;
                b.move(8, 100);
            }
            b.cable            = k.cable;
            const double  from = b.motor_um();
            const int64_t t0   = now_us;
            b.finish();
            const double path = b.motor_um() - from;
            printf("%s: motor went %.0f um in %.0f ms, %s\n", k.name, path, (now_us - t0) * 1e-3, status().c_str());
            CHECK(fake_critical.size() == 1 && fake_critical[0] == ExecAlarm::EncoderFault && fake_error.size() == 1);
            CHECK(field(status(), "corr") == "fault" && field(status(), "fault") == k.reason);
            CHECK(path < 500 && Stepping::correction_mask == 0);
            // дальше мотор не трогают, пока не сделан homing
            const int64_t p0 = core_model::pulses[0];
            b.run(1);
            CHECK(core_model::pulses[0] == p0 && fake_critical.size() == 1);
            fake_state = State::Idle;  // сброс
            b.run(0.5);
            CHECK(core_model::pulses[0] == p0 && field(status(), "corr") == "fault");
            b.cable = Cable::Ok;
            b.sign  = 1;
            b.home();
            CHECK(field(status(), "corr") == "active" && field(status(), "fault") == "none");
            b.move(2, 100);
            b.finish();
            b.run(1.5);
            CHECK(std::fabs(b.err_um()) <= 2 && fake_critical.size() == 1);
        }
    }
    // Каретку держат в остановке: коррекция давит, но не дальше silence_um
    {
        Bench b(BOTH);
        b.home();
        b.push = 40;
        b.run(0.001);
        b.cable           = Cable::Cut;
        const double from = b.motor_um();
        b.run(10);
        CHECK(fake_critical.size() == 1 && std::fabs(b.motor_um() - from) < 320);
    }
    // Событие потерялось (очередь полна) - отправляется снова
    {
        Bench b(BOTH);
        b.home();
        b.move(8, 100);
        b.run(1.0);
        b.cable = Cable::Cut;
        while (field(status(), "corr") != "fault") {
            b.step_to(now_us + 50);
            advance(50);
        }
        CHECK(fake_events.size() == 1);
        fake_events.clear();
        for (int i = 0; i < 600; i++) {
            b.step_to(now_us + 50);
            advance(50);
        }
        CHECK(fake_events.size() == 1);
        fake_run_events();
        CHECK(fake_critical.size() == 1);
    }
}

// Когда коррекция работает, а когда нет
static void test_states() {
    Bench b(BOTH);
    CHECK(field(status(), "corr") == "no_home");
    b.run(0.01);
    const int32_t m0 = core_model::motor[0];
    b.move(1, 100);
    b.finish();
    b.run(0.5);
    CHECK(Stepping::correction_mask == 0 && core_model::motor[0] - m0 == 1600);
    b.home();
    CHECK(field(status(), "corr") == "active" && field(status(), "slow") == "on" && field(status(), "fast") == "on");

    b.follow = false;
    for (State s : { State::Homing, State::CheckMode, State::SafetyDoor, State::Sleep }) {
        fake_state = s;
        b.push += 10;
        const int64_t p0 = core_model::pulses[0];
        b.run(0.1);
        CHECK(field(status(), "corr") == "paused" && core_model::pulses[0] == p0);
    }
    fake_state = State::Idle;
    b.run(1.5);
    CHECK(field(status(), "corr") == "active" && std::fabs(b.err_um()) <= 1);
    Machine::Axes::disabled = true;  // драйверы отключены (idle_ms не 255)
    b.run(0.01);
    CHECK(field(status(), "corr") == "paused");
    Machine::Axes::disabled = false;
    b.run(0.01);
    CHECK(field(status(), "corr") == "active");
    for (State s : { State::Alarm, State::Critical, State::ConfigAlarm }) {
        fake_state = s;
        b.run(0.01);
        fake_state = State::Idle;
        b.run(0.01);
        CHECK(field(status(), "corr") == "no_home");
        b.home();
        b.follow = false;
        CHECK(field(status(), "corr") == "active");
    }
}

static void test_core() {
    // Ось X стоит, Y едет: X правится в обе стороны, Y не затронута, axis_steps обеих верны
    {
        Bench b(BOTH);
        b.home();
        const int32_t y0 = core_model::motor[1], ys = core_model::axis_steps(1);
        for (int dir : { 1, -1 }) {
            core_model::move(0, dir * 1600 * 6, 100, ACC);
            b.run(0.3);
            b.push = dir * 30;
            b.run(1.5);
            CHECK(core_model::moving() && std::fabs(b.err_um()) <= 1);
            b.push = 0;
            b.finish();
            CHECK(std::fabs(b.err_um()) <= 1);
            CHECK(core_model::motor[1] - y0 == core_model::axis_steps(1) - ys && core_model::axis_steps(0) == 0);
        }
        CHECK(core_model::axis_steps(1) == ys && fake_critical.empty());
    }
    // Homing записал положение сразу после опроса, до шага регулятора: начало отсчёта - по следующему опросу.
    // Заодно: скачок axis_steps при homing не сбивает учёт зазора, и reversal_um работает с первого хода
    for (int32_t from : { -48000, 48000 }) {
        Bench b(with(BOTH, { { "reversal_um", "30" } }));
        b.home(from);
        b.move(3, 100);
        b.finish();
        printf("first move after homing from %d: max %.1f\n", from, b.max_err);
        CHECK(std::fabs(b.max_err) <= 12 && fake_critical.empty());

        b.run(1);
        static int32_t jump;
        jump                  = from;
        fake_after_axis_steps = [] {
            core_model::set_axis_steps(0, jump);
            fake_axis_steps[0] = jump;
            core_model::homed(0);
            fake_after_axis_steps = nullptr;
        };
        for (int i = 0; i < 2000; i++) {
            b.step_to(now_us + 50);
            advance(50);
            fake_run_events();
        }
        CHECK(fake_after_axis_steps == nullptr && fake_critical.empty() && field(status(), "corr") == "active");
        CHECK(std::fabs(std::stod(field(status(), "err_um"))) <= 1);
    }
    // Две оси вместе: X - не ведущая
    {
        Bench b(BOTH);
        b.home();
        for (int i = 0; i < 4; i++) {
            const int d = i % 2 ? -1 : 1;
            core_model::move(d * 1600 * 4, d * 1600 * 9, 200, ACC);
        }
        const int32_t y0 = core_model::motor[1] - core_model::axis_steps(1);
        b.finish();
        printf("X with Y leading: max %.1f\n", b.max_err);
        b.run(1.5);
        CHECK(std::fabs(b.max_err) <= 20 && std::fabs(b.err_um()) <= 2 && core_model::axis_steps(0) == 0);
        CHECK(core_model::motor[1] - core_model::axis_steps(1) == y0);
    }
    // Feed hold на ходу и продолжение
    {
        Bench b(BOTH);
        b.home();
        b.move(8, 150);
        b.run(1.3);
        core_model::feed_hold();
        b.run(2.0);
        const int32_t at = core_model::axis_steps(0);
        CHECK(core_model::held() && std::fabs(b.err_um()) <= 2 && at > 1000 && at < 12000);
        core_model::resume();
        b.finish();
        b.run(1.5);
        CHECK(core_model::axis_steps(0) == 12800 && std::fabs(b.max_err) <= 20 && std::fabs(b.err_um()) <= 2 && fake_critical.empty());
    }
    // Опрос задержан на 18,6 мс (запись во flash, замер на плате)
    {
        Bench b(BOTH);
        b.home();
        b.move(8, 200);
        for (int i = 0; i < 8; i++) {
            b.run(0.2);
            b.sampler_stall(18600);
        }
        b.finish();
        printf("sampler stalls: max %.1f\n", b.max_err);
        b.run(1.5);
        CHECK(std::fabs(b.max_err) <= 35 && std::fabs(b.err_um()) <= 2 && fake_critical.empty());
    }
    // Концевик остановил мотор: поправка его не двигает
    {
        Bench b(BOTH);
        b.home();
        core_model::limit(0, true);
        const int64_t p0 = core_model::pulses[0];
        b.push           = 20;
        b.run(0.3);
        CHECK(core_model::pulses[0] == p0 && Stepping::correction_mask != 0);
        core_model::limit(0, false);
    }
    // Такт в остановке короче импульса (так движок I2S начинает работу): поправка сама ставит свой такт
    {
        Bench b(BOTH);
        b.home();
        core_model::set_tick_period(100);
        b.push = 20;
        b.run(1.5);
        CHECK(std::fabs(b.err_um()) <= 1 && core_model::violations == 0);
    }
    // Поправка - это разница между мотором и axis_steps
    {
        Bench b(BOTH);
        b.home();
        const int32_t d0 = Stepping::correction_done[0];
        b.move(9, 100);
        b.finish();
        b.run(1.5);
        CHECK(core_model::motor[0] - b.motor0 - core_model::axis_steps(0) == Stepping::correction_done[0] - d0);
        char t[20];
        snprintf(t, sizeof(t), "%.1f", (Stepping::correction_done[0] - d0) * 0.625);
        CHECK(field(status(), "total_um") == t);
    }
    CHECK(core_model::violations == 0);
    printf("shortest gap between pulses %d us\n", (int)core_model::min_pulse_gap_us);
}

int main(int argc, char** argv) {
    static Machine::Axis axis_x, axis_y;
    axis_x._stepsPerMm           = SPM;
    Machine::Axes::_axis[X_AXIS] = &axis_x;
    Machine::Axes::_axis[Y_AXIS] = &axis_y;
    core_model::init(SPM, SPM);

    if (argc > 1) {
        sweep();
        return 0;
    }
    test_algorithm();
    test_off();
    test_accuracy();
    test_random_stops();
    test_faults();
    test_states();
    test_core();
    CHECK(fake_lock_depth == 0);
    printf(fails ? "\nCORRECTION TESTS FAILED (%d)\n" : "\nCORRECTION TESTS PASSED\n", fails);
    return fails ? 1 : 0;
}
