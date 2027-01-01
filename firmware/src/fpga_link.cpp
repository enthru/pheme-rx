#include "fpga_link.h"
#include "config.h"

#include <Arduino.h>
#include <string.h>
#include <driver/spi_master.h>
#include <driver/gpio.h>
#include <esp_heap_caps.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

namespace fpga {

static spi_device_handle_t s_dev;
static uint8_t *s_rxbuf;            // short reads (status, clocks)
static uint8_t *s_blk[2];           // block reads, alternating
static int s_blk_cur = 0;           // buffer of the queued / last panorama read
static uint8_t *s_chbuf;            // channel block reads
static uint8_t *s_tapbuf;           // channel FIR taps (burst write)
static spi_transaction_ext_t s_tq;  // the queued block read
static bool s_pending = false;
static TaskHandle_t s_waiter;
static volatile uint32_t s_blocks, s_pan_blocks, s_timeouts;

static void IRAM_ATTR drdy_isr(void *)
{
    BaseType_t woken = pdFALSE;
    if (s_waiter) vTaskNotifyGiveFromISR(s_waiter, &woken);
    if (woken) portYIELD_FROM_ISR();
}

// The link device; the flash bridge (flashOpen) swaps it for a slower one on the same CS
static bool addDevice(spi_device_handle_t *h, int hz, int queue)
{
    spi_device_interface_config_t dev = {};
    dev.command_bits = 8;
    dev.address_bits = 0;
    dev.dummy_bits = 0;
    dev.mode = 0;
    dev.clock_speed_hz = hz;
    dev.spics_io_num = PIN_FPGA_CS;
    dev.flags = SPI_DEVICE_HALFDUPLEX;
    dev.queue_size = queue;
    if (spi_bus_add_device(SPI3_HOST, &dev, h) != ESP_OK) return false;
    // weakest drivers on the lines we drive: less ringing on long jumper wires
    gpio_set_drive_capability((gpio_num_t)PIN_FPGA_SCK, GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability((gpio_num_t)PIN_FPGA_CS, GPIO_DRIVE_CAP_0);
    gpio_set_drive_capability((gpio_num_t)PIN_FPGA_D0, GPIO_DRIVE_CAP_0);
    return true;
}

bool begin()
{
    spi_bus_config_t bus = {};
    bus.data0_io_num = PIN_FPGA_D0;
    bus.data1_io_num = PIN_FPGA_D1;
    bus.data2_io_num = PIN_FPGA_D2;
    bus.data3_io_num = PIN_FPGA_D3;
    bus.sclk_io_num = PIN_FPGA_SCK;
    bus.data4_io_num = -1;
    bus.data5_io_num = -1;
    bus.data6_io_num = -1;
    bus.data7_io_num = -1;
    bus.max_transfer_sz = FPGA_BLOCK * 6 + 16;   // the larger of the two block reads
    bus.flags = SPICOMMON_BUSFLAG_MASTER | SPICOMMON_BUSFLAG_QUAD;
    if (spi_bus_initialize(SPI3_HOST, &bus, SPI_DMA_CH_AUTO) != ESP_OK) return false;

    if (!addDevice(&s_dev, FPGA_SPI_HZ, 2)) return false;

    s_rxbuf = (uint8_t *)heap_caps_malloc(16, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_blk[0] = (uint8_t *)heap_caps_malloc(FPGA_BLOCK * 6 + 16, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_blk[1] = (uint8_t *)heap_caps_malloc(FPGA_BLOCK * 6 + 16, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_chbuf = (uint8_t *)heap_caps_malloc(FPGA_CH_BLOCK * 12 + 16, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    s_tapbuf = (uint8_t *)heap_caps_malloc(128 * 4, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    if (!s_rxbuf || !s_blk[0] || !s_blk[1] || !s_chbuf || !s_tapbuf) return false;

    gpio_config_t io = {};
    io.pin_bit_mask = 1ULL << PIN_FPGA_DRDY;
    io.mode = GPIO_MODE_INPUT;
    io.pull_down_en = GPIO_PULLDOWN_ENABLE;
    io.intr_type = GPIO_INTR_POSEDGE;
    gpio_config(&io);
    gpio_install_isr_service(0);   // harmless if already installed
    gpio_isr_handler_add((gpio_num_t)PIN_FPGA_DRDY, drdy_isr, nullptr);
    return true;
}

// a queued block read must complete before anything else goes on the bus
static void waitPending()
{
    if (!s_pending) return;
    spi_transaction_t *r;
    spi_device_get_trans_result(s_dev, &r, portMAX_DELAY);
    s_pending = false;
}

void writeReg(uint8_t addr, uint32_t value)
{
    waitPending();
    spi_transaction_ext_t t = {};
    t.base.flags = SPI_TRANS_VARIABLE_DUMMY | SPI_TRANS_USE_TXDATA;
    t.base.cmd = 0x80 | (addr & 0x7F);
    t.dummy_bits = 0;
    t.base.length = 32;
    t.base.tx_data[0] = value >> 24;
    t.base.tx_data[1] = value >> 16;
    t.base.tx_data[2] = value >> 8;
    t.base.tx_data[3] = value;
    spi_device_transmit(s_dev, &t.base);
}

static void quadRead(uint8_t cmd, size_t bytes)
{
    waitPending();
    spi_transaction_ext_t t = {};
    t.base.flags = SPI_TRANS_MODE_QIO | SPI_TRANS_VARIABLE_DUMMY;
    t.base.cmd = cmd;
    t.dummy_bits = 8;          // FPGA starts driving IO[3:0] in the middle of these
    t.base.length = 0;
    t.base.rxlength = bytes * 8;
    t.base.rx_buffer = s_rxbuf;
    spi_device_transmit(s_dev, &t.base);
}

void i2cWrite(const uint8_t *bytes, int n)
{
    // words: [31] START [30] STOP [25:24] bytes - 1, then up to 3 bytes
    for (int i = 0; i < n; i += 3) {
        int k = n - i < 3 ? n - i : 3;
        uint32_t w = (i == 0 ? 1u << 31 : 0) | (i + k == n ? 1u << 30 : 0) | (uint32_t)(k - 1) << 24;
        for (int j = 0; j < k; j++) w |= (uint32_t)bytes[i + j] << (16 - 8 * j);
        writeReg(FPGA_REG_I2C, w);
    }
}

bool readStatus(FpgaStatus &st)
{
    quadRead(0x10, 6);
    const uint8_t *b = s_rxbuf;
    memcpy(st.raw, b, 6);
    st.valid = (b[0] == 0xA5);
    st.version = b[1];
    st.level = ((b[2] & 0x0F) << 8) | b[3];
    st.ch_level = b[5];
    uint8_t f = b[4];
    st.pll_lock = f & 0x01;
    st.drdy = f & 0x02;
    st.ch_overflow = f & 0x04;
    st.overflow = f & 0x44;
    st.overrange = f & 0x08;
    st.test_tone = f & 0x20;
    st.i2c_busy = b[2] & 0x80;
    st.i2c_nack = b[2] & 0x40;
    st.i2c_overflow = b[2] & 0x20;
    return st.valid && b[1] == FPGA_VERSION && !(b[2] & 0x10) && !(f & 0x80);
}

bool dataReady()
{
    return gpio_get_level((gpio_num_t)PIN_FPGA_DRDY);
}

static uint32_t s_false_drdy = 0;
static uint32_t s_ff_blocks = 0, s_ff_words = 0, s_ff_n = 0;
static int16_t s_ff_start[8];
void ffStats(uint32_t &blocks, uint32_t &words, int16_t start[8])
{
    blocks = s_ff_blocks; words = s_ff_words;
    memcpy(start, s_ff_start, sizeof(s_ff_start));
}

// diagnostics: a run of all-ones words at the end means the FPGA was not driving the bus
static void checkTail(const uint8_t *buf, int words)
{
    const uint32_t *w = (const uint32_t *)buf;   // 6 bytes/word -> 3 words per 2 samples
    int n32 = words * 6 / 4, k = n32;
    while (k > 0 && w[k - 1] == 0xFFFFFFFFu) k--;
    int tail = (n32 - k) * 4 / 6;                 // trailing all-ones I/Q words
    if (tail >= 2) {
        s_ff_blocks++;
        s_ff_words += tail;
        s_ff_start[s_ff_n++ & 7] = words - tail;
    }
}

static void convert(const uint8_t *b, float *iq, int words, float k)
{
    for (int i = 0; i < words * 2; i++, b += 3) {
        int32_t v = (int32_t)(((uint32_t)b[0] << 24) | ((uint32_t)b[1] << 16) | ((uint32_t)b[2] << 8)) >> 8;
        iq[i] = v * k;
    }
}

bool waitChannel(uint32_t timeout_ms, FpgaStatus &st)
{
    // DRDY only wakes us up. A glitch on the DRDY wire (crosstalk from SCK or the
    // data lines) would make us read a half-empty FIFO, i.e. repeat old samples:
    // so confirm the fill level over SPI before reading the block.
    waitPending();
    TickType_t deadline = xTaskGetTickCount() + pdMS_TO_TICKS(timeout_ms);
    for (;;) {
        if (dataReady()) {
            if (readStatus(st) && st.ch_level >= FPGA_CH_BLOCK) return true;
            s_false_drdy++;
        }
        TickType_t now = xTaskGetTickCount();
        if ((int32_t)(deadline - now) <= 0) { s_timeouts++; return false; }
        s_waiter = xTaskGetCurrentTaskHandle();
        ulTaskNotifyTake(pdTRUE, 0);          // drop stale notifications
        if (!dataReady()) ulTaskNotifyTake(pdTRUE, deadline - now);
    }
}

// channel CIC gain 1280^5, output bits [68:45]: full scale 2^22.58 -> 1.0
// (the FIR has unity gain in its passband). WFM: {audio, magnitude}, full scale 2^23 -> 1.0
static const float K_IQ = 536870912.0f / 3435973836800000.0f;   // 2^29 / 1280^5
static float s_ch_k = K_IQ;

void setWfm(bool on)
{
    writeReg(FPGA_REG_CH_MODE, on ? 1 : 0);
    s_ch_k = on ? 1.0f / 8388608.0f : K_IQ;
}

void readChannel(float *wide, float *filt)
{
    const float k = s_ch_k;
    waitPending();
    spi_transaction_ext_t t = {};
    t.base.flags = SPI_TRANS_MODE_QIO | SPI_TRANS_VARIABLE_DUMMY;
    t.base.cmd = 0x21;
    t.dummy_bits = 8;
    t.base.rxlength = FPGA_CH_BLOCK * 12 * 8;
    t.base.rx_buffer = s_chbuf;
    spi_device_transmit(s_dev, &t.base);
    s_blocks++;
    checkTail(s_chbuf, FPGA_CH_BLOCK * 2);
    // word: {wide I, wide Q, filtered I, filtered Q}, 3 bytes each
    const uint8_t *b = s_chbuf;
    for (int i = 0; i < FPGA_CH_BLOCK; i++) {
        convert(b, wide + 2 * i, 1, k);
        convert(b + 6, filt + 2 * i, 1, k);
        b += 12;
    }
}

void writeTaps(const int16_t *re, const int16_t *im, int n, int shift)
{
    if (n > 128) n = 128;
    writeReg(FPGA_REG_FIR_CTRL, 0);          // write address 0 of the shadow bank
    for (int i = 0; i < n; i++) {
        s_tapbuf[4 * i]     = (uint16_t)re[i] >> 8;
        s_tapbuf[4 * i + 1] = (uint16_t)re[i];
        s_tapbuf[4 * i + 2] = (uint16_t)im[i] >> 8;
        s_tapbuf[4 * i + 3] = (uint16_t)im[i];
    }
    spi_transaction_ext_t t = {};
    t.base.flags = SPI_TRANS_VARIABLE_DUMMY;
    t.base.cmd = 0x80 | FPGA_REG_FIR_TAP;    // any number of 32-bit taps follow
    t.dummy_bits = 0;
    t.base.length = n * 32;
    t.base.tx_buffer = s_tapbuf;
    spi_device_transmit(s_dev, &t.base);
    writeReg(FPGA_REG_FIR_CTRL, 0x8000 | ((shift & 15) << 8));   // commit
}

void startPan()
{
    waitPending();
    s_blk_cur ^= 1;
    memset(&s_tq, 0, sizeof(s_tq));
    s_tq.base.flags = SPI_TRANS_MODE_QIO | SPI_TRANS_VARIABLE_DUMMY;
    s_tq.base.cmd = 0x20;
    s_tq.dummy_bits = 8;
    s_tq.base.rxlength = FPGA_BLOCK * 6 * 8;
    s_tq.base.rx_buffer = s_blk[s_blk_cur];
    if (spi_device_queue_trans(s_dev, &s_tq.base, portMAX_DELAY) == ESP_OK) s_pending = true;
}

void finishPan(float *iq)
{
    waitPending();
    const uint8_t *buf = s_blk[s_blk_cur];
    s_pan_blocks++;
    checkTail(buf, FPGA_BLOCK);
    convert(buf, iq, FPGA_BLOCK, 1.0f / 8388608.0f);
}

bool readClocks(uint32_t &c27, uint32_t &cadc)
{
    quadRead(0x30, 6);
    const uint8_t *b = s_rxbuf;
    c27 = ((uint32_t)b[0] << 16) | (b[1] << 8) | b[2];
    cadc = ((uint32_t)b[3] << 16) | (b[4] << 8) | b[5];
    return true;
}

void setBlanker(int level)
{
    // threshold in units of the mean |x| of the whole HF band (a noise-like sum has a
    // crest factor of 4-5; 8 is about 6.4 sigma), hold in ADC samples after the last
    // sample over it (16 = 0.26 us; impulses ring through the input filter)
    static const uint8_t thr[4]  = {0, 20, 12, 8};
    static const uint8_t hold[4] = {16, 16, 24, 32};
    if (level < 0) level = 0;
    if (level > 3) level = 3;
    writeReg(FPGA_REG_NB, ((uint32_t)hold[level] << 8) | thr[level]);
}

bool readBlanker(uint32_t &impulses, uint32_t &samples)
{
    quadRead(0x31, 6);
    const uint8_t *b = s_rxbuf;
    impulses = ((uint32_t)b[0] << 16) | (b[1] << 8) | b[2];
    samples = ((uint32_t)b[3] << 16) | (b[4] << 8) | b[5];
    return true;
}

bool readLevel(AdcLevel &l)
{
    quadRead(0x32, 6);
    const uint8_t *b = s_rxbuf;
    if (b[0] != 0x5A) return false;
    l.seq = b[1];
    l.peak = ((uint16_t)b[2] << 4) | (b[3] >> 4);
    l.clip = ((uint32_t)(b[3] & 15) << 16) | ((uint32_t)b[4] << 8) | b[5];
    return l.peak <= 2048;
}

void readRaw(uint16_t *codes)
{
    writeReg(FPGA_REG_RAW, 1);
    delayMicroseconds(200);                  // 4096 samples take 67 us
    const int words = FPGA_RAW_N / 4, chunk = FPGA_CH_BLOCK * 2;   // 128 words = 768 bytes
    for (int w = 0; w < words; w += chunk) {
        spi_transaction_ext_t t = {};
        t.base.flags = SPI_TRANS_MODE_QIO | SPI_TRANS_VARIABLE_DUMMY;
        t.base.cmd = 0x22;
        t.dummy_bits = 8;
        t.base.rxlength = chunk * 6 * 8;
        t.base.rx_buffer = s_chbuf;
        spi_device_transmit(s_dev, &t.base);
        const uint8_t *b = s_chbuf;
        for (int i = 0; i < chunk; i++, b += 6) {
            uint16_t *c = codes + 4 * (w + i);
            c[0] = (b[0] << 4) | (b[1] >> 4);
            c[1] = ((b[1] & 15) << 8) | b[2];
            c[2] = (b[3] << 4) | (b[4] >> 4);
            c[3] = ((b[4] & 15) << 8) | b[5];
        }
    }
}

void debugInfo(uint32_t &blocks, uint32_t &timeouts, uint8_t raw[12])
{
    blocks = s_blocks;
    timeouts = s_timeouts + (s_false_drdy << 16);   // high half: DRDY high but FIFO < block
    memcpy(raw, s_chbuf, 12);
}

static double s_adc_fs = ADC_FS;
void setPpm(float ppm) { s_adc_fs = ADC_FS * (1.0 + ppm * 1e-6); }

// Above the Nyquist frequency the word wraps (modulo the sample rate): the NCO then sits
// on the alias of hz with the right orientation (x * exp(-j w n) picks the positive-
// frequency image of a real signal at hz), whichever Nyquist zone it falls in.
uint32_t frequencyWord(double hz)
{
    double w = hz / s_adc_fs;
    if (w < 0) w = 0;
    w -= floor(w);
    return (uint32_t)(uint64_t)(w * 4294967296.0 + 0.5);
}

// ---- configuration flash, through the FPGA (register 0x7F) ----
// The flash's answer goes through two FPGA pins and back (tens of ns), so the
// bridge runs slower than the link.
static spi_device_handle_t s_fdev;

bool flashOpen()
{
    waitPending();
    writeReg(FPGA_REG_FLASH, FPGA_FLASH_MAGIC);
    spi_bus_remove_device(s_dev);
    s_dev = nullptr;
    if (addDevice(&s_fdev, FPGA_FLASH_HZ, 1)) return true;
    s_fdev = nullptr;
    addDevice(&s_dev, FPGA_SPI_HZ, 2);
    return false;
}

bool flashCmd(uint8_t cmd, bool with_addr, uint32_t addr, const uint8_t *tx, size_t ntx, uint8_t *rx, size_t nrx)
{
    if (!s_fdev || ntx > 256 || nrx > 256 || (ntx && nrx)) return false;
    spi_transaction_ext_t t = {};
    t.base.flags = SPI_TRANS_VARIABLE_ADDR | SPI_TRANS_VARIABLE_DUMMY;
    t.base.cmd = cmd;
    t.address_bits = with_addr ? 24 : 0;
    t.base.addr = addr;
    if (ntx) {
        memcpy(s_tapbuf, tx, ntx);
        t.base.length = ntx * 8;
        t.base.tx_buffer = s_tapbuf;
    }
    if (nrx) {
        t.base.rxlength = nrx * 8;
        t.base.rx_buffer = s_chbuf;
    }
    if (spi_device_transmit(s_fdev, &t.base) != ESP_OK) return false;
    if (nrx) memcpy(rx, s_chbuf, nrx);
    return true;
}

void flashClose()
{
    if (s_fdev) {
        // the FPGA reads 0xFF + 32 bits as a write of 0 to register 0x7F (bridge off);
        // the flash sees command 0xFF, which it ignores
        static const uint8_t zero[4] = {0, 0, 0, 0};
        flashCmd(0xFF, false, 0, zero, 4, nullptr, 0);
        spi_bus_remove_device(s_fdev);
        s_fdev = nullptr;
    }
    if (!s_dev) addDevice(&s_dev, FPGA_SPI_HZ, 2);
}

} // namespace fpga
