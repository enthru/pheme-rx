#include "cpu_load.h"
#include <Arduino.h>
#include <esp_freertos_hooks.h>
#include <esp_timer.h>

namespace cpuload {

static volatile uint32_t s_idle[2];       // idle cycles, wrapping
static uint32_t s_last[2];                // cycle count at the previous idle pass
static float s_load[2];

// The gap between two passes of an undisturbed idle loop is a few hundred cycles;
// a longer one means another task (or a long interrupt) ran in between.
static const uint32_t GAP_MAX = 4000;

static inline uint32_t ccount()
{
    uint32_t c;
    asm volatile("rsr %0, ccount" : "=a"(c));
    return c;
}

static bool IRAM_ATTR hook(int core)
{
    uint32_t c = ccount(), d = c - s_last[core];
    s_last[core] = c;
    if (d < GAP_MAX) s_idle[core] += d;
    return false;   // keep spinning: with WAITI the sleep would not be counted
}
static bool IRAM_ATTR hook0() { return hook(0); }
static bool IRAM_ATTR hook1() { return hook(1); }

void begin()
{
    esp_register_freertos_idle_hook_for_cpu(hook0, 0);
    esp_register_freertos_idle_hook_for_cpu(hook1, 1);
}

void update()
{
    static int64_t t0 = 0;
    static uint32_t i0[2];
    int64_t t = esp_timer_get_time();
    if (t0 && t - t0 < 1000000) return;
    uint32_t i[2] = {s_idle[0], s_idle[1]};
    if (t0) {
        double cycles = (t - t0) * (double)getCpuFrequencyMhz();
        for (int k = 0; k < 2; k++) {
            float l = 1.0f - (float)((uint32_t)(i[k] - i0[k]) / cycles);
            s_load[k] = l < 0 ? 0 : (l > 1 ? 1 : l);
        }
    }
    t0 = t;
    i0[0] = i[0];
    i0[1] = i[1];
}

float load(int core) { return s_load[core & 1]; }

} // namespace cpuload
