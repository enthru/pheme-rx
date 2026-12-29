#pragma once
// NV3041A 480x272 over QSPI with DMA in the background: a flush only queues the
// rectangle; a task on core 1 converts it chunk by chunk into internal-RAM DMA
// buffers and sends it while the caller draws the next frame (into another buffer).
#include <stdint.h>

namespace lcd {

bool begin();
// Queue a rectangle of a full-width RGB565 frame buffer (stride LCD_W). The buffer
// must stay unchanged until done(ticket) is true. Returns the ticket.
uint32_t flush(const uint16_t *fb, int x, int y, int w, int h);
// Rows y..y+h-1 of the screen from a ring of full-width rows (`rows` of them, the
// top one shown is `top`), with a band (columns band_x0..band_x1, band_a 0..256, 0 = none)
// and then a vertical line at mark_x (mark_a, 0 = none) blended in. The ring rows must
// stay unchanged until done(ticket).
uint32_t flushRing(const uint16_t *ring, int rows, int top, int y, int h, int mark_x, uint16_t mark_c, int mark_a,
                   int band_x0 = 0, int band_x1 = -1, uint16_t band_c = 0, int band_a = 0);
bool done(uint32_t ticket);
void wait(uint32_t ticket);
void waitAll();
uint32_t busyUs();   // time the bus spent sending since the last call (log)

} // namespace lcd
