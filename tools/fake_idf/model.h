#pragma once
/* Модель PCNT, esp_timer и GPIO для тестов на ПК. Включать только в один .cpp программы. */
#include <cstdint>
#include "driver/gpio.h"
#include "driver/pulse_cnt.h"
#include "esp_timer.h"

/* ---------------- модель ---------------- */
struct fake_chan { bool used; fake_unit *u; int edge, level; int pos, neg, high, low; };
struct fake_unit { bool used, enabled, running; int low, high, count; fake_chan ch[2]; };
struct fake_timer { esp_timer_cb_t cb; void *arg; bool running, skip; uint64_t period; int64_t next; };

int fake_lock_depth = 0;
static fake_unit units[8];
static fake_timer timer_obj;
static int64_t now_us = 1000;
static int gpio_level[40];
static int floating_calls = 0;
static int fail_channel_after = -1; // сколько каналов создать успешно до отказа

esp_err_t gpio_set_pull_mode(gpio_num_t, gpio_pull_mode_t) { floating_calls++; return ESP_OK; }

esp_err_t pcnt_new_unit(const pcnt_unit_config_t *c, pcnt_unit_handle_t *out)
{
    for (fake_unit &u : units) {
        if (u.used) continue;
        u = fake_unit(); u.used = true; u.low = c->low_limit; u.high = c->high_limit; *out = &u;
        return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}
esp_err_t pcnt_del_unit(pcnt_unit_handle_t u)
{
    if (u->enabled || u->ch[0].used || u->ch[1].used) return ESP_ERR_INVALID_STATE;
    u->used = false; return ESP_OK;
}
esp_err_t pcnt_unit_set_glitch_filter(pcnt_unit_handle_t u, const pcnt_glitch_filter_config_t *c)
{ return u->enabled ? ESP_ERR_INVALID_STATE : (c->max_glitch_ns > 12787 ? ESP_ERR_INVALID_ARG : ESP_OK); }
esp_err_t pcnt_new_channel(pcnt_unit_handle_t u, const pcnt_chan_config_t *c, pcnt_channel_handle_t *out)
{
    if (fail_channel_after == 0) return ESP_FAIL;
    if (fail_channel_after > 0) fail_channel_after--;
    for (fake_chan &h : u->ch) {
        if (h.used) continue;
        h = fake_chan(); h.used = true; h.u = u; h.edge = c->edge_gpio_num; h.level = c->level_gpio_num; *out = &h;
        return ESP_OK;
    }
    return ESP_ERR_NOT_FOUND;
}
esp_err_t pcnt_del_channel(pcnt_channel_handle_t h) { h->used = false; return ESP_OK; }
esp_err_t pcnt_channel_set_edge_action(pcnt_channel_handle_t h, pcnt_channel_edge_action_t p, pcnt_channel_edge_action_t n)
{ h->pos = p; h->neg = n; return ESP_OK; }
esp_err_t pcnt_channel_set_level_action(pcnt_channel_handle_t h, pcnt_channel_level_action_t hi, pcnt_channel_level_action_t lo)
{ h->high = hi; h->low = lo; return ESP_OK; }
esp_err_t pcnt_unit_enable(pcnt_unit_handle_t u)  { if (u->enabled) return ESP_ERR_INVALID_STATE; u->enabled = true; return ESP_OK; }
esp_err_t pcnt_unit_disable(pcnt_unit_handle_t u) { if (!u->enabled || u->running) return ESP_ERR_INVALID_STATE; u->enabled = false; return ESP_OK; }
esp_err_t pcnt_unit_start(pcnt_unit_handle_t u)   { if (!u->enabled) return ESP_ERR_INVALID_STATE; u->running = true; return ESP_OK; }
esp_err_t pcnt_unit_stop(pcnt_unit_handle_t u)    { u->running = false; return ESP_OK; }
esp_err_t pcnt_unit_clear_count(pcnt_unit_handle_t u) { u->count = 0; return ESP_OK; }
esp_err_t pcnt_unit_get_count(pcnt_unit_handle_t u, int *v) { *v = u->count; return ESP_OK; }

esp_err_t esp_timer_create(const esp_timer_create_args_t *a, esp_timer_handle_t *out)
{ timer_obj = fake_timer(); timer_obj.cb = a->callback; timer_obj.arg = a->arg; timer_obj.skip = a->skip_unhandled_events; *out = &timer_obj; return ESP_OK; }
esp_err_t esp_timer_start_periodic(esp_timer_handle_t t, uint64_t p)
{ if (t->running) return ESP_ERR_INVALID_STATE; t->running = true; t->period = p; t->next = now_us + (int64_t)p; return ESP_OK; }
esp_err_t esp_timer_stop(esp_timer_handle_t t) { if (!t->running) return ESP_ERR_INVALID_STATE; t->running = false; return ESP_OK; }
int64_t esp_timer_get_time(void) { return now_us; }

static void advance(int64_t us)
{
    const int64_t end = now_us + us;
    while (timer_obj.running && timer_obj.next <= end) {
        now_us = timer_obj.next;
        timer_obj.next += (int64_t)timer_obj.period;
        timer_obj.cb(timer_obj.arg);
    }
    now_us = end;
}
/* Задача опроса не выполнялась us мкс; затем один опрос (skip_unhandled_events) */
static void stall(int64_t us) { now_us += us; timer_obj.cb(timer_obj.arg); timer_obj.next = now_us + (int64_t)timer_obj.period; }

static void set_gpio(int pin, int lv)
{
    if (gpio_level[pin] == lv) return;
    gpio_level[pin] = lv;
    for (fake_unit &u : units) {
        if (!u.used || !u.running) continue;
        for (fake_chan &h : u.ch) {
            if (!h.used || h.edge != pin) continue;
            int act = lv ? h.pos : h.neg;
            const int lact = gpio_level[h.level] ? h.high : h.low;
            int d = act == PCNT_CHANNEL_EDGE_ACTION_INCREASE ? 1 : act == PCNT_CHANNEL_EDGE_ACTION_DECREASE ? -1 : 0;
            if (lact == PCNT_CHANNEL_LEVEL_ACTION_INVERSE) d = -d;
            if (lact == PCNT_CHANNEL_LEVEL_ACTION_HOLD) d = 0;
            u.count += d;
            if (u.count >= u.high || u.count <= u.low) u.count = 0;
        }
    }
}
