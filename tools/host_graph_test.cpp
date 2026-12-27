// Тест буфера графика на ПК (linear_encoder_graph.h).
//   g++ -std=c++17 -O2 -I FluidNC/esp32 tools/host_graph_test.cpp -o /tmp/g && /tmp/g
#include <cstdio>
#include <cstdlib>
#include <random>
#include <vector>
#include "linear_encoder_accuracy.h"

static int fails = 0;
#define CHECK(cond)                                        \
    do {                                                   \
        if (!(cond)) {                                     \
            printf("FAIL line %d: %s\n", __LINE__, #cond); \
            fails++;                                       \
        }                                                  \
    } while (0)

struct Sample {
    uint64_t t;
    int32_t  ref;
    int      um;
};

/* Эталон: для каждой точки - наибольшая по модулю ошибка среди опросов её окна; пустое окно повторяет предыдущее */
static void compare(const LeGraph& g, const std::vector<Sample>& s) {
    const uint64_t w = g.window_us();
    size_t         k = 0;
    int            held_um = 0;
    int32_t        held_ref = 0;
    for (uint32_t i = 0; i < g.size(); i++) {
        bool any = false;
        int  um  = 0;
        int32_t ref = 0;
        for (; k < s.size() && s[k].t < (i + 1) * w; k++) {
            if (!any || abs(s[k].um) > abs(um)) {
                um = s[k].um, ref = s[k].ref, any = true;
            }
        }
        if (any) held_um = um, held_ref = ref;
        if (g.err_um(i) != held_um || g.ref(i) != held_ref) {
            printf("point %u: err %d/%d ref %d/%d\n", i, g.err_um(i), held_um, g.ref(i), held_ref);
            fails++;
            return;
        }
    }
    CHECK(k == s.size());
}

static std::vector<Sample> feed(LeGraph& g, std::mt19937& rng, uint64_t duration_us, bool stalls) {
    std::vector<Sample> s;
    g.reset();
    uint64_t t = 0;
    int32_t  ref = 0;
    while (t < duration_us) {
        /* уникальные модули ошибки, чтобы "большая из двух" была одна */
        const int um = (int)(rng() % 60001) - 30000;
        s.push_back({ t, ref, um });
        g.push(t, ref, (int64_t)um * 1000);
        ref += 7;
        t += 450 + rng() % 100;
        if (stalls && rng() % 5000 == 0) t += 3 * g.window_us() + rng() % 100000;
    }
    g.finish();
    return s;
}

int main() {
    std::mt19937 rng(1);
    static uint32_t mem[4096];

    for (uint32_t bytes : { 24u, 600u, 16384u }) {
        for (uint64_t dur : { 3000u, 9000u, 1000000u, 30000000u, 200000000u }) {
            for (bool stalls : { false, true }) {
                LeGraph g;
                g.attach(mem, bytes);
                CHECK(g.capacity() == ((bytes / 6) & ~1u));
                const auto s = feed(g, rng, dur, stalls);
                CHECK(g.size() > 0 && g.size() < g.capacity());
                /* окно - наименьшее, при котором всё помещается */
                const uint64_t last = s.back().t;
                CHECK(last < (uint64_t)g.size() * g.window_us() && last >= (uint64_t)(g.size() - 1) * g.window_us());
                CHECK(g.window_us() == LeGraph::WINDOW_US || g.size() >= g.capacity() / 2);
                compare(g, s);
                int max_s = 0, max_g = 0;
                for (const auto& x : s) max_s = abs(x.um) > max_s ? abs(x.um) : max_s;
                for (uint32_t i = 0; i < g.size(); i++) max_g = abs(g.err_um(i)) > max_g ? abs(g.err_um(i)) : max_g;
                CHECK(max_s == max_g);
                const uint32_t n = g.size();
                g.finish();
                CHECK(g.size() == n);
            }
        }
    }

    /* плотный опрос на крошечном окне не нужен: проверяется место, которое прореживание ещё не прочитало */
    {
        LeGraph g;
        g.attach(mem, 16384);
        std::vector<Sample> s;
        for (uint32_t i = 0; i < 3000; i++) { /* один опрос на окно: порции прореживания не успевают заранее */
            const uint64_t t = (uint64_t)i * 10000 + (i >= 2730 ? (i - 2730) * 10000ull : 0);
            s.push_back({ t, (int32_t)i, (int)(i % 30000) + 1 });
            g.push(t, (int32_t)i, (int64_t)(i % 30000 + 1) * 1000);
        }
        g.finish();
        CHECK(g.window_us() == 20000);
        compare(g, s);
    }

    /* через LeAccuracy: максимум графика совпадает с итогом замера, ошибка округляется и ограничивается */
    {
        LeGraph g;
        g.attach(mem, 600);
        LeAccuracy a;
        a.start(0, 0, 0, LeAccuracy::scale_q16(0.078125), LeAccuracy::scale_q16(1.0), &g);
        for (int i = 1; i <= 100000; i++) a.push(i * 3, (i * 3 * 5) / 64 - (i == 77777 ? 321 : i % 50), i * 500u);
        g.finish();
        int max_g = 0;
        for (uint32_t i = 0; i < g.size(); i++) max_g = abs(g.err_um(i)) > abs(max_g) ? g.err_um(i) : max_g;
        CHECK(abs((int)(a.max_err_nm / 1000) - max_g) <= 1);
        g.reset();
        g.push(0, 0, -40000000000LL);
        g.push(10000, 0, 1499);
        g.push(20000, 0, -1500);
        g.finish();
        CHECK(g.size() == 3 && g.err_um(0) == -32767 && g.err_um(1) == 1 && g.err_um(2) == -2);
    }

    /* без буфера ничего не пишется */
    {
        LeGraph g;
        g.push(0, 1, 2);
        g.finish();
        CHECK(g.size() == 0);
    }

    printf(fails ? "\nGRAPH TESTS FAILED (%d)\n" : "\nGRAPH TESTS PASSED\n", fails);
    return fails ? 1 : 0;
}
