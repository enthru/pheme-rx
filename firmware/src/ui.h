#pragma once
#include <stdint.h>

namespace ui {
bool begin();
void loop();      // call continuously from the Arduino loop (core 1)
}
