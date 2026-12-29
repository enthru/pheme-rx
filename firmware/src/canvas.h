#pragma once
// Minimal drawing library over an RGB565 framebuffer: anti-aliased text and
// rounded rectangles, alpha blending, gradients. Everything is clipped.
#include <stdint.h>
#include "fonts.h"

namespace cv {

constexpr uint16_t rgb(uint8_t r, uint8_t g, uint8_t b)
{
    return (uint16_t)(((r & 0xF8) << 8) | ((g & 0xFC) << 3) | (b >> 3));
}
constexpr uint16_t hex(uint32_t c) { return rgb(c >> 16, (c >> 8) & 0xFF, c & 0xFF); }

// a = 0..256 (opacity of fg)
static inline uint16_t blend(uint16_t bg, uint16_t fg, int a)
{
    a = (a + 4) >> 3;   // 0..32
    uint32_t b = (bg | ((uint32_t)bg << 16)) & 0x07E0F81F;
    uint32_t f = (fg | ((uint32_t)fg << 16)) & 0x07E0F81F;
    uint32_t r = (b + (((f - b) * a) >> 5)) & 0x07E0F81F;
    return (uint16_t)(r | (r >> 16));
}
uint16_t lerp(uint16_t c0, uint16_t c1, float t);

enum Align { LEFT, CENTER, RIGHT };

void begin(uint16_t *fb, int w, int h);
uint16_t *row(int y);
void clip(int x, int y, int w, int h);
void noClip();

void fill(int x, int y, int w, int h, uint16_t c);
void fillBlend(int x, int y, int w, int h, uint16_t c, int a);
void hline(int x, int y, int w, uint16_t c);
void vline(int x, int y, int h, uint16_t c);
void vlineBlend(int x, int y, int h, uint16_t c, int a);
void pixelBlend(int x, int y, uint16_t c, int a);
void vgradient(int x, int y, int w, int h, uint16_t top, uint16_t bottom);
void roundRect(int x, int y, int w, int h, int r, uint16_t c, int a = 256);
// filled rounded rectangle with a 1 px border
void panel(int x, int y, int w, int h, int r, uint16_t fill_c, uint16_t border);
void triangle(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c);

int textWidth(const Font &f, const char *s);
int capHeight(const Font &f);   // height of '0' above the baseline
// returns the x after the last glyph
int text(const Font &f, int x, int baseline, const char *s, uint16_t c, Align al = LEFT);
// text vertically centred in a box
void textIn(const Font &f, int x, int y, int w, int h, const char *s, uint16_t c, Align al = CENTER);

} // namespace cv
