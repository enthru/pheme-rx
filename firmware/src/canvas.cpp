#include "canvas.h"
#include <math.h>
#include <string.h>
#include <algorithm>

namespace cv {

static uint16_t *s_fb;
static int s_w, s_h;
static int cx0, cy0, cx1, cy1;   // clip, exclusive max

void begin(uint16_t *fb, int w, int h)
{
    s_fb = fb;
    s_w = w;
    s_h = h;
    noClip();
}

uint16_t *row(int y) { return s_fb + y * s_w; }

void clip(int x, int y, int w, int h)
{
    cx0 = std::max(0, x);
    cy0 = std::max(0, y);
    cx1 = std::min(s_w, x + w);
    cy1 = std::min(s_h, y + h);
}

void noClip() { clip(0, 0, s_w, s_h); }

uint16_t lerp(uint16_t c0, uint16_t c1, float t)
{
    if (t <= 0) return c0;
    if (t >= 1) return c1;
    return blend(c0, c1, (int)(t * 256));
}

static bool clipRect(int &x, int &y, int &w, int &h)
{
    int x1 = std::min(cx1, x + w), y1 = std::min(cy1, y + h);
    x = std::max(cx0, x);
    y = std::max(cy0, y);
    w = x1 - x;
    h = y1 - y;
    return w > 0 && h > 0;
}

void fill(int x, int y, int w, int h, uint16_t c)
{
    if (!clipRect(x, y, w, h)) return;
    for (int j = 0; j < h; j++) {
        uint16_t *p = row(y + j) + x;
        for (int i = 0; i < w; i++) p[i] = c;
    }
}

void fillBlend(int x, int y, int w, int h, uint16_t c, int a)
{
    if (a >= 256) { fill(x, y, w, h, c); return; }
    if (a <= 0 || !clipRect(x, y, w, h)) return;
    for (int j = 0; j < h; j++) {
        uint16_t *p = row(y + j) + x;
        for (int i = 0; i < w; i++) p[i] = blend(p[i], c, a);
    }
}

void hline(int x, int y, int w, uint16_t c) { fill(x, y, w, 1, c); }
void vline(int x, int y, int h, uint16_t c) { fill(x, y, 1, h, c); }
void vlineBlend(int x, int y, int h, uint16_t c, int a) { fillBlend(x, y, 1, h, c, a); }

void pixelBlend(int x, int y, uint16_t c, int a)
{
    if (x < cx0 || x >= cx1 || y < cy0 || y >= cy1 || a <= 0) return;
    uint16_t *p = row(y) + x;
    *p = a >= 256 ? c : blend(*p, c, a);
}

void vgradient(int x, int y, int w, int h, uint16_t top, uint16_t bottom)
{
    for (int j = 0; j < h; j++) fill(x, y + j, w, 1, lerp(top, bottom, h > 1 ? (float)j / (h - 1) : 0));
}

void roundRect(int x, int y, int w, int h, int r, uint16_t c, int a)
{
    r = std::min(r, std::min(w, h) / 2);
    for (int j = 0; j < h; j++) {
        int dy = j < r ? r - j : (j >= h - r ? j - (h - r - 1) : 0);   // distance into the corner zone
        if (dy == 0) { fillBlend(x, y + j, w, 1, c, a); continue; }
        // corner rows: anti-aliased edge on both sides
        float fy = dy - 0.5f;
        int solid_from = r;
        for (int i = 0; i < r; i++) {
            float fx = r - i - 0.5f;
            float d = sqrtf(fx * fx + fy * fy);
            float cov = r - d + 0.5f;
            if (cov >= 1) { solid_from = i; break; }
            if (cov > 0) {
                int aa = (int)(cov * a);
                pixelBlend(x + i, y + j, c, aa);
                pixelBlend(x + w - 1 - i, y + j, c, aa);
            }
        }
        fillBlend(x + solid_from, y + j, w - 2 * solid_from, 1, c, a);
    }
}

void panel(int x, int y, int w, int h, int r, uint16_t fill_c, uint16_t border)
{
    roundRect(x, y, w, h, r, border);
    roundRect(x + 1, y + 1, w - 2, h - 2, r > 1 ? r - 1 : 0, fill_c);
}

void triangle(int x0, int y0, int x1, int y1, int x2, int y2, uint16_t c)
{
    // scanline fill with 4x vertical supersampling of the edges for smoothness
    int ymin = std::min({y0, y1, y2}), ymax = std::max({y0, y1, y2});
    for (int y = ymin; y <= ymax; y++) {
        float cov[64] = {0};
        int xl = std::min({x0, x1, x2}), xr = std::max({x0, x1, x2});
        if (xr - xl >= 64) xr = xl + 63;
        for (int s = 0; s < 4; s++) {
            float sy = y + (s + 0.5f) / 4;
            float xs[3];
            int n = 0;
            const int px[3] = {x0, x1, x2}, py[3] = {y0, y1, y2};
            for (int e = 0; e < 3; e++) {
                float ax = px[e], ay = py[e], bx = px[(e + 1) % 3], by = py[(e + 1) % 3];
                if ((sy >= ay && sy < by) || (sy >= by && sy < ay)) xs[n++] = ax + (sy - ay) * (bx - ax) / (by - ay);
            }
            if (n < 2) continue;
            float a = std::min(xs[0], xs[1]), b = std::max(xs[0], xs[1]);
            for (int x = xl; x <= xr; x++) {
                float l = std::max(a, (float)x), r = std::min(b, (float)x + 1);
                if (r > l) cov[x - xl] += (r - l) / 4;
            }
        }
        for (int x = xl; x <= xr; x++) pixelBlend(x, y, c, (int)(cov[x - xl] * 256));
    }
}

// glyph lookup tables, built on first use of each font (strchr per character was a
// noticeable part of drawing text)
static int glyphIndex(const Font &f, char ch)
{
    struct Lut { const Font *f; int8_t idx[128]; };
    static Lut luts[8];
    static int nluts = 0;
    if ((uint8_t)ch >= 128 || !ch) return -1;
    for (int i = 0; i < nluts; i++)
        if (luts[i].f == &f) return luts[i].idx[(int)ch];
    if (nluts == 8) {   // more fonts than expected: plain search
        const char *p = strchr(f.chars, ch);
        return p ? (int)(p - f.chars) : -1;
    }
    Lut &l = luts[nluts++];
    l.f = &f;
    memset(l.idx, -1, sizeof(l.idx));
    for (int i = 0; f.chars[i]; i++)
        if ((uint8_t)f.chars[i] < 128 && l.idx[(int)f.chars[i]] < 0) l.idx[(int)f.chars[i]] = i;
    return l.idx[(int)ch];
}

int textWidth(const Font &f, const char *s)
{
    int w = 0;
    for (; *s; s++) {
        int g = glyphIndex(f, *s);
        if (g >= 0) w += f.glyph[g].adv;
    }
    return w;
}

int capHeight(const Font &f)
{
    int g = glyphIndex(f, '0');
    return g >= 0 ? -f.glyph[g].dy : f.ascent;
}

int text(const Font &f, int x, int baseline, const char *s, uint16_t c, Align al)
{
    if (al == CENTER) x -= textWidth(f, s) / 2;
    else if (al == RIGHT) x -= textWidth(f, s);
    for (; *s; s++) {
        int gi = glyphIndex(f, *s);
        if (gi < 0) continue;
        const Glyph &g = f.glyph[gi];
        const uint8_t *bmp = f.bmp + g.off;
        int stride = (g.w + 1) / 2;
        int gx = x + g.dx, gy = baseline + g.dy;
        for (int j = 0; j < g.h; j++) {
            int yy = gy + j;
            if (yy < cy0 || yy >= cy1) continue;
            uint16_t *p = row(yy);
            const uint8_t *src = bmp + j * stride;
            for (int i = 0; i < g.w; i++) {
                int xx = gx + i;
                if (xx < cx0 || xx >= cx1) continue;
                int a = (i & 1) ? (src[i >> 1] & 0x0F) : (src[i >> 1] >> 4);
                if (!a) continue;
                p[xx] = a == 15 ? c : blend(p[xx], c, a * 17);
            }
        }
        x += g.adv;
    }
    return x;
}

void textIn(const Font &f, int x, int y, int w, int h, const char *s, uint16_t c, Align al)
{
    int base = y + (h + capHeight(f)) / 2;
    int tx = al == CENTER ? x + w / 2 : (al == RIGHT ? x + w : x);
    text(f, tx, base, s, c, al);
}

} // namespace cv
