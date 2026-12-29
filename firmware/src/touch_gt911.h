#pragma once
#include <stdint.h>

// Minimal GT911 driver: single touch point, polled.
namespace touch {
bool begin(int width, int height);
// Returns true while the panel is touched; x/y are in display pixels.
bool read(int &x, int &y);
}
