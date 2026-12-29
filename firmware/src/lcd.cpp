#include "lcd.h"
#include "config.h"
#include <Arduino.h>
#include <driver/spi_master.h>
#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <string.h>
#include <algorithm>
#include "canvas.h"

namespace lcd {

// NV3041A over QSPI: commands go out as 0x02 + {00, reg, 00} on one line, pixels as
// 0x32 + {00, 2C, 00} with the data on four lines. 32 MHz is the controller's limit.
static const int SPI_HZ = 32000000;
static const int CHUNK_PX = LCD_W * 10;   // 9.6 KB per DMA buffer, 0.6 ms on the wire
static const int NBUF = 2;

static spi_device_handle_t s_dev;
static uint16_t *s_buf[NBUF];
static spi_transaction_ext_t s_tr[NBUF];

// rows come from fb (stride LCD_W, starting at row y), or from a ring of full-width
// rows (ring_rows, the first one shown = ring_top); band_a > 0: a blended band of
// columns band_x0..band_x1; mark_a > 0: a blended vertical line over it
struct Job {
    const uint16_t *fb;
    int16_t x, y, w, h;
    int16_t ring_rows, ring_top;
    int16_t mark_x, mark_a;
    uint16_t mark_c;
    uint32_t ticket;
    int16_t band_x0, band_x1, band_a;
    uint16_t band_c;
};
static QueueHandle_t s_jobs;
static uint32_t s_next = 0;                 // last ticket handed out (UI task only)
static volatile uint32_t s_done = 0;        // last ticket on the screen
static volatile TaskHandle_t s_waiter = nullptr;
static volatile uint32_t s_busy_us = 0;

static inline void csLow() { gpio_set_level((gpio_num_t)PIN_LCD_CS, 0); }
static inline void csHigh() { gpio_set_level((gpio_num_t)PIN_LCD_CS, 1); }

// register write, up to 4 data bytes, blocking (nothing else may be in flight)
static void reg(uint8_t c, const uint8_t *d = nullptr, int n = 0)
{
    spi_transaction_t t;
    memset(&t, 0, sizeof(t));
    t.flags = SPI_TRANS_MULTILINE_CMD | SPI_TRANS_MULTILINE_ADDR | (n ? SPI_TRANS_USE_TXDATA : 0);
    t.cmd = 0x02;
    t.addr = (uint32_t)c << 8;
    if (n) memcpy(t.tx_data, d, n);
    t.length = n * 8;
    csLow();
    spi_device_polling_transmit(s_dev, &t);
    csHigh();
}

static void reg1(uint8_t c, uint8_t d) { reg(c, &d, 1); }

static void window(int x, int y, int w, int h)
{
    int x1 = x + w - 1, y1 = y + h - 1;
    const uint8_t ca[4] = {(uint8_t)(x >> 8), (uint8_t)x, (uint8_t)(x1 >> 8), (uint8_t)x1};
    const uint8_t ra[4] = {(uint8_t)(y >> 8), (uint8_t)y, (uint8_t)(y1 >> 8), (uint8_t)y1};
    reg(0x2A, ca, 4);   // CASET
    reg(0x2B, ra, 4);   // RASET
    reg(0x2C);          // RAMWR
}

static inline const uint16_t *srcRow(const Job &j, int r)
{
    if (j.ring_rows) return j.fb + ((j.ring_top + r) % j.ring_rows) * LCD_W + j.x;
    return j.fb + (j.y + r) * LCD_W + j.x;
}

// RGB565 little endian (frame buffer) -> big endian (the wire), rows r0..r0+n-1 of the job
static void IRAM_ATTR convert(uint16_t *dst, const Job &j, int r0, int n)
{
    const int w = j.w;
    const int mx = j.mark_x - j.x;
    const bool mark = j.mark_a > 0 && mx >= 0 && mx < w;
    const int b0 = std::max(0, j.band_x0 - j.x), b1 = std::min(w - 1, j.band_x1 - j.x);
    const bool band = j.band_a > 0 && b0 <= b1;
    for (int r = r0; r < r0 + n; r++, dst += w) {
        const uint16_t *src = srcRow(j, r);
        if (!(w & 1) && !((uintptr_t)src & 3)) {
            const uint32_t *s = (const uint32_t *)src;
            uint32_t *d = (uint32_t *)dst;
            for (int i = 0; i < w / 2; i++) {
                uint32_t v = s[i];
                d[i] = ((v & 0xFF00FF00u) >> 8) | ((v & 0x00FF00FFu) << 8);
            }
        } else {
            for (int i = 0; i < w; i++) dst[i] = __builtin_bswap16(src[i]);
        }
        if (band)
            for (int i = b0; i <= b1; i++) dst[i] = __builtin_bswap16(cv::blend(src[i], j.band_c, j.band_a));
        if (mark) dst[mx] = __builtin_bswap16(cv::blend(band && mx >= b0 && mx <= b1 ? cv::blend(src[mx], j.band_c, j.band_a) : src[mx], j.mark_c, j.mark_a));
    }
}

static void send(const Job &j)
{
    window(j.x, j.y, j.w, j.h);
    const int rows = std::max(1, std::min<int>(j.h, CHUNK_PX / j.w));
    int y = 0, pending = 0, k = 0;
    bool first = true;
    csLow();
    while (y < j.h || pending) {
        if (y < j.h && pending < NBUF) {
            int n = std::min(rows, j.h - y);
            convert(s_buf[k], j, y, n);
            spi_transaction_ext_t &t = s_tr[k];
            memset(&t, 0, sizeof(t));
            if (first) {
                t.base.flags = SPI_TRANS_MODE_QIO;
                t.base.cmd = 0x32;
                t.base.addr = 0x003C00;
                first = false;
            } else {
                // continuation of the same RAM write: no command / address phase
                t.base.flags = SPI_TRANS_MODE_QIO | SPI_TRANS_VARIABLE_CMD | SPI_TRANS_VARIABLE_ADDR |
                               SPI_TRANS_VARIABLE_DUMMY;
            }
            t.base.tx_buffer = s_buf[k];
            t.base.length = n * j.w * 16;
            spi_device_queue_trans(s_dev, &t.base, portMAX_DELAY);
            pending++;
            k = (k + 1) % NBUF;
            y += n;
        } else {
            spi_transaction_t *r;
            spi_device_get_trans_result(s_dev, &r, portMAX_DELAY);   // sleeps: the UI draws meanwhile
            pending--;
        }
    }
    csHigh();
}

static void task(void *)
{
    Job j;
    for (;;) {
        xQueueReceive(s_jobs, &j, portMAX_DELAY);
        uint32_t t0 = micros();
        send(j);
        s_busy_us += micros() - t0;
        s_done = j.ticket;
        TaskHandle_t w = s_waiter;
        if (w) xTaskNotifyGive(w);
    }
}

bool begin()
{
    gpio_reset_pin((gpio_num_t)PIN_LCD_CS);
    gpio_set_direction((gpio_num_t)PIN_LCD_CS, GPIO_MODE_OUTPUT);
    csHigh();

    spi_bus_config_t bus;
    memset(&bus, 0, sizeof(bus));
    bus.mosi_io_num = PIN_LCD_D0;
    bus.miso_io_num = PIN_LCD_D1;
    bus.quadwp_io_num = PIN_LCD_D2;
    bus.quadhd_io_num = PIN_LCD_D3;
    bus.sclk_io_num = PIN_LCD_SCK;
    bus.data4_io_num = bus.data5_io_num = bus.data6_io_num = bus.data7_io_num = -1;
    bus.max_transfer_sz = CHUNK_PX * 2 + 8;
    bus.flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_GPIO_PINS;
    if (spi_bus_initialize(SPI2_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return false;

    spi_device_interface_config_t dev;
    memset(&dev, 0, sizeof(dev));
    dev.command_bits = 8;
    dev.address_bits = 24;
    dev.mode = 0;
    dev.clock_speed_hz = SPI_HZ;
    dev.spics_io_num = -1;   // CS by hand: one RAM write spans several transactions
    dev.flags = SPI_DEVICE_HALFDUPLEX;
    dev.queue_size = NBUF;
    if (spi_bus_add_device(SPI2_HOST, &dev, &s_dev) != ESP_OK) return false;
    spi_device_acquire_bus(s_dev, portMAX_DELAY);   // the only device on this bus

    for (int i = 0; i < NBUF; i++) {
        s_buf[i] = (uint16_t *)heap_caps_aligned_alloc(16, CHUNK_PX * 2, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
        if (!s_buf[i]) return false;
    }

    // vendor init sequence (as in Arduino_GFX 1.4.9), IPS: inverted, MADCTL MX|MY
    static const uint8_t init[][2] = {
        {0xFF, 0xA5}, {0x36, 0xC0}, {0x3A, 0x01}, {0x41, 0x03}, {0x44, 0x15}, {0x45, 0x15}, {0x7D, 0x03}, {0xC1, 0xBB},
        {0xC2, 0x05}, {0xC3, 0x10}, {0xC6, 0x3E}, {0xC7, 0x25}, {0xC8, 0x11}, {0x7A, 0x5F}, {0x6F, 0x44}, {0x78, 0x70},
        {0xC9, 0x00}, {0x67, 0x21}, {0x51, 0x0A}, {0x52, 0x76}, {0x53, 0x0A}, {0x54, 0x76}, {0x46, 0x0A}, {0x47, 0x2A},
        {0x48, 0x0A}, {0x49, 0x1A}, {0x56, 0x43}, {0x57, 0x42}, {0x58, 0x3C}, {0x59, 0x64}, {0x5A, 0x41}, {0x5B, 0x3C},
        {0x5C, 0x02}, {0x5D, 0x3C}, {0x5E, 0x1F}, {0x60, 0x80}, {0x61, 0x3F}, {0x62, 0x21}, {0x63, 0x07}, {0x64, 0xE0},
        {0x65, 0x02}, {0xCA, 0x20}, {0xCB, 0x52}, {0xCC, 0x10}, {0xCD, 0x42}, {0xD0, 0x20}, {0xD1, 0x52}, {0xD2, 0x10},
        {0xD3, 0x42}, {0xD4, 0x0A}, {0xD5, 0x32}, {0x80, 0x00}, {0xA0, 0x00}, {0x81, 0x07}, {0xA1, 0x06}, {0x82, 0x02},
        {0xA2, 0x01}, {0x86, 0x11}, {0xA6, 0x10}, {0x87, 0x27}, {0xA7, 0x27}, {0x83, 0x37}, {0xA3, 0x37}, {0x84, 0x35},
        {0xA4, 0x35}, {0x85, 0x3F}, {0xA5, 0x3F}, {0x88, 0x0B}, {0xA8, 0x0B}, {0x89, 0x14}, {0xA9, 0x14}, {0x8A, 0x1A},
        {0xAA, 0x1A}, {0x8B, 0x0A}, {0xAB, 0x0A}, {0x8C, 0x14}, {0xAC, 0x08}, {0x8D, 0x17}, {0xAD, 0x07}, {0x8E, 0x16},
        {0xAE, 0x06}, {0x8F, 0x1B}, {0xAF, 0x07}, {0x90, 0x04}, {0xB0, 0x04}, {0x91, 0x0A}, {0xB1, 0x0A}, {0x92, 0x16},
        {0xB2, 0x15}, {0xFF, 0x00},
    };
    reg(0x01);   // software reset
    delay(120);
    for (auto &r : init) reg1(r[0], r[1]);
    reg1(0x11, 0x00);   // sleep out
    delay(120);
    reg1(0x29, 0x00);   // display on
    delay(100);
    reg(0x21);          // inversion on (IPS)
    reg1(0x36, 0xC0);   // MADCTL: MX | MY, RGB

    s_jobs = xQueueCreate(8, sizeof(Job));
    if (!s_jobs) return false;
    // above the UI loop (priority 1) so that the bus never idles, below the audio task
    if (xTaskCreatePinnedToCore(task, "lcd", 3072, nullptr, 3, nullptr, 1) != pdPASS) return false;
    return true;
}

static uint32_t queue(Job &j)
{
    if (j.w <= 0 || j.h <= 0) return s_next;
    j.ticket = ++s_next;
    xQueueSend(s_jobs, &j, portMAX_DELAY);
    return j.ticket;
}

uint32_t flush(const uint16_t *fb, int x, int y, int w, int h)
{
    Job j = {fb, (int16_t)x, (int16_t)y, (int16_t)w, (int16_t)h, 0, 0, 0, 0, 0, 0, 0, -1, 0, 0};
    return queue(j);
}

uint32_t flushRing(const uint16_t *ring, int rows, int top, int y, int h, int mark_x, uint16_t mark_c, int mark_a,
                   int band_x0, int band_x1, uint16_t band_c, int band_a)
{
    Job j = {ring, 0, (int16_t)y, LCD_W, (int16_t)h, (int16_t)rows, (int16_t)top, (int16_t)mark_x, (int16_t)mark_a, mark_c, 0,
             (int16_t)band_x0, (int16_t)band_x1, (int16_t)band_a, band_c};
    return queue(j);
}

bool done(uint32_t ticket) { return (int32_t)(s_done - ticket) >= 0; }

void wait(uint32_t ticket)
{
    if (done(ticket)) return;
    s_waiter = xTaskGetCurrentTaskHandle();
    while (!done(ticket)) ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2));
    s_waiter = nullptr;
}

void waitAll() { wait(s_next); }

uint32_t busyUs()
{
    uint32_t v = s_busy_us;
    s_busy_us -= v;
    return v;
}

} // namespace lcd
