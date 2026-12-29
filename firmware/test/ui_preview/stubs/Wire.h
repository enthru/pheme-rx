#pragma once
#include <stdint.h>
struct TwoWire {
    void beginTransmission(uint8_t) {}
    uint8_t endTransmission(bool = true) { return 2; }
};
static TwoWire Wire;
