#include "battery.h"
#include "config.h"
#include <Arduino.h>

namespace battery {

static bool s_on = false;
static float s_v = 0;
static bool s_charging = false;
static float s_hist[8];          // voltage once every 15 s, for the trend
static int s_hist_n = 0;

void begin()
{
#if PIN_BAT_ADC >= 0
    analogSetPinAttenuation(PIN_BAT_ADC, ADC_11db);   // up to ~3.1 V at the pin
    s_on = true;
#endif
}

static float readOnce()
{
#if PIN_BAT_ADC >= 0
    uint32_t mv = 0;
    for (int i = 0; i < 16; i++) mv += analogReadMilliVolts(PIN_BAT_ADC);
    return mv / 16.0f / 1000.0f * BAT_DIVIDER;
#else
    return 0;
#endif
}

void update()
{
    if (!s_on) return;
    static uint32_t last = 0, last_hist = 0;
    uint32_t now = millis();
    if (last && now - last < 1000) return;
    last = now;
    float v = readOnce();
    s_v = (s_v < 1 || fabsf(v - s_v) > 0.3f) ? v : s_v + (v - s_v) * 0.1f;
    // charging: up by more than 20 mV over the last 2 minutes (a loaded cell only falls)
    if (now - last_hist >= 15000 || !last_hist) {
        last_hist = now;
        if (s_hist_n == 8) memmove(s_hist, s_hist + 1, 7 * sizeof(float)), s_hist_n = 7;
        s_hist[s_hist_n++] = s_v;
        if (s_hist_n == 8) s_charging = s_v - s_hist[0] > 0.02f || (s_charging && s_v >= s_hist[0]);
    }
}

bool present() { return s_on && s_v > 2.5f; }
float volts() { return s_v; }
bool charging() { return present() && s_charging; }

int percent()
{
    // resting Li-ion curve (volts -> %), linear in between
    static const float V[] = {3.30f, 3.50f, 3.65f, 3.70f, 3.73f, 3.77f, 3.81f, 3.86f, 3.92f, 4.00f, 4.10f, 4.20f};
    static const int P[] = {0, 5, 10, 20, 30, 40, 50, 60, 70, 80, 90, 100};
    const int n = sizeof(P) / sizeof(P[0]);
    if (s_v <= V[0]) return 0;
    if (s_v >= V[n - 1]) return 100;
    for (int i = 1; i < n; i++)
        if (s_v < V[i]) return P[i - 1] + (int)((s_v - V[i - 1]) / (V[i] - V[i - 1]) * (P[i] - P[i - 1]) + 0.5f);
    return 100;
}

}
