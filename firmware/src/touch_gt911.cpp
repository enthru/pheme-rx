#include "touch_gt911.h"
#include "config.h"
#include <Arduino.h>
#include <Wire.h>

namespace touch {

static uint8_t s_addr = 0x5D;
static int s_w, s_h, s_max_x, s_max_y;
static bool s_down;
static int s_x, s_y;

static bool readRegs(uint16_t reg, uint8_t *buf, uint8_t len)
{
    Wire.beginTransmission(s_addr);
    Wire.write(reg >> 8);
    Wire.write(reg & 0xFF);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(s_addr, len) != len) return false;
    for (uint8_t i = 0; i < len; i++) buf[i] = Wire.read();
    return true;
}

static void writeReg(uint16_t reg, uint8_t v)
{
    Wire.beginTransmission(s_addr);
    Wire.write(reg >> 8);
    Wire.write(reg & 0xFF);
    Wire.write(v);
    Wire.endTransmission();
}

bool begin(int width, int height)
{
    s_w = width;
    s_h = height;
    // reset with INT low selects I2C address 0x5D
    pinMode(PIN_TP_RST, OUTPUT);
    pinMode(PIN_TP_INT, OUTPUT);
    digitalWrite(PIN_TP_RST, LOW);
    digitalWrite(PIN_TP_INT, LOW);
    delay(10);
    digitalWrite(PIN_TP_RST, HIGH);
    delay(10);
    pinMode(PIN_TP_INT, INPUT);
    delay(60);

    Wire.begin(PIN_TP_SDA, PIN_TP_SCL, 400000);
    uint8_t cfg[4];
    if (!readRegs(0x8048, cfg, 4)) {
        s_addr = 0x14;
        if (!readRegs(0x8048, cfg, 4)) return false;
    }
    s_max_x = cfg[0] | (cfg[1] << 8);
    s_max_y = cfg[2] | (cfg[3] << 8);
    if (s_max_x <= 0 || s_max_y <= 0) { s_max_x = width; s_max_y = height; }
    return true;
}

bool read(int &x, int &y)
{
    // the GT911 reports about every 10 ms: asking more often only costs I2C time
    static uint32_t last_ms = 0;
    uint32_t now = millis();
    if (now - last_ms < 8) {
        x = s_x;
        y = s_y;
        return s_down;
    }
    last_ms = now;
    uint8_t st;
    if (readRegs(0x814E, &st, 1) && (st & 0x80)) {
        uint8_t n = st & 0x0F;
        if (n > 0) {
            uint8_t p[4];
            if (readRegs(0x8150, p, 4)) {
                int rx = p[0] | (p[1] << 8);
                int ry = p[2] | (p[3] << 8);
#if TOUCH_SWAP_XY
                int t = rx; rx = ry; ry = t;
                int mx = s_max_y, my = s_max_x;
#else
                int mx = s_max_x, my = s_max_y;
#endif
                rx = rx * s_w / mx;
                ry = ry * s_h / my;
#if TOUCH_FLIP_X
                rx = s_w - 1 - rx;
#endif
#if TOUCH_FLIP_Y
                ry = s_h - 1 - ry;
#endif
                s_x = constrain(rx, 0, s_w - 1);
                s_y = constrain(ry, 0, s_h - 1);
                s_down = true;
            }
        } else {
            s_down = false;
        }
        writeReg(0x814E, 0);
    }
    x = s_x;
    y = s_y;
    return s_down;
}

} // namespace touch
