#pragma once
// Battery gauge: a 1S Li-ion on the display board's battery connector, measured through
// the display board's own divider on GPIO5 (PIN_BAT_ADC and BAT_DIVIDER in config.h;
// -1 = the gauge stays off). There is no charge-status signal from
// the charger, so "charging" is guessed from the voltage rising.
#include <stdint.h>

namespace battery {
void begin();
void update();              // call from the UI loop; samples once a second
bool present();             // fitted and a cell is connected
float volts();              // cell voltage, smoothed
int  percent();             // 0..100, from a Li-ion discharge curve
bool charging();
}
