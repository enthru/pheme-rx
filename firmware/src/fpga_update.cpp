#include "fpga_update.h"
#include "fpga_link.h"
#include "fs_image.h"
#include "radio.h"
#include "recorder.h"

#include <Arduino.h>
#include <SD_MMC.h>
#include <esp_heap_caps.h>
#include <string.h>

namespace fpgaupd {

static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static State s_st = {};
static volatile bool s_busy = false;

static const size_t IMG_MAX = 2u << 20;   // the GW2AR-18 bitstream is about 0.9 MB

static void set(Stage st, uint32_t done, uint32_t total)
{
    portENTER_CRITICAL(&s_mux);
    s_st.stage = st;
    s_st.done = done;
    s_st.total = total;
    portEXIT_CRITICAL(&s_mux);
}

static void progress(uint32_t done)
{
    portENTER_CRITICAL(&s_mux);
    s_st.done = done;
    portEXIT_CRITICAL(&s_mux);
}

static bool fail(const char *e)
{
    portENTER_CRITICAL(&s_mux);
    strncpy(s_st.msg, e, sizeof(s_st.msg) - 1);
    s_st.msg[sizeof(s_st.msg) - 1] = 0;
    s_st.stage = FAILED;
    portEXIT_CRITICAL(&s_mux);
    Serial.printf("fpga update: %s\n", e);
    return false;
}

// ---- SPI flash commands (common to the 25-series parts) ----
static uint8_t readSr()
{
    uint8_t sr = 0xFF;
    fpga::flashCmd(0x05, false, 0, nullptr, 0, &sr, 1);
    return sr;
}

static bool waitIdle(uint32_t timeout_ms)
{
    uint32_t t0 = millis();
    for (;;) {
        uint8_t sr = readSr();
        if (!(sr & 0x01)) return true;
        if (millis() - t0 > timeout_ms) return false;
        if (timeout_ms > 20) vTaskDelay(1);
        else taskYIELD();               // the UI task has the same priority
    }
}

static bool writeEnable()
{
    fpga::flashCmd(0x06, false, 0, nullptr, 0, nullptr, 0);
    return (readSr() & 0x03) == 0x02;     // WEL set, not busy
}

static bool loadImage(uint8_t *img, size_t &len)
{
    if (rec::active()) return fail("stop the recording first");
    if (!rec::mountCard()) return fail("no SD card");
    File f = SD_MMC.open(FPGA_UPDATE_FILE);
    if (!f) return fail("no " FPGA_UPDATE_FILE " on the card");
    uint32_t fsize = f.size();
    set(LOADING, 0, fsize);
    FsImage fs(img, IMG_MAX);
    static char buf[4096];
    uint32_t got = 0;
    for (;;) {
        int n = f.read((uint8_t *)buf, sizeof(buf));
        if (n <= 0) break;
        got += n;
        progress(got);
        if (!fs.feed(buf, n)) break;
    }
    f.close();
    if (!fs.finish()) return fail(fs.error());
    len = fs.size();
    return true;
}

static bool program(const uint8_t *img, size_t len)
{
    // 0x66 0x99: software reset (leaves any odd mode); 0x9F: ID
    fpga::flashCmd(0x66, false, 0, nullptr, 0, nullptr, 0);
    fpga::flashCmd(0x99, false, 0, nullptr, 0, nullptr, 0);
    delayMicroseconds(100);
    uint8_t id[3] = {0, 0, 0};
    fpga::flashCmd(0x9F, false, 0, nullptr, 0, id, 3);
    uint32_t jedec = ((uint32_t)id[0] << 16) | (id[1] << 8) | id[2];
    portENTER_CRITICAL(&s_mux);
    s_st.jedec = jedec;
    portEXIT_CRITICAL(&s_mux);
    Serial.printf("fpga update: flash ID %06lx\n", (unsigned long)jedec);
    if (jedec == 0 || jedec == 0xFFFFFF)
        return fail("no flash answers: FPGA older than v7? (USB once)");
    if (id[2] < 0x10 || id[2] > 0x20 || (1u << id[2]) < len) return fail("unexpected flash size");
    uint8_t sr = readSr();
    if (sr & 0x01) return fail("flash busy");
    if (sr & 0x7C) return fail("flash is write-protected");

    // erase 64 KB blocks
    const uint32_t blocks = (len + 0xFFFF) >> 16;
    set(ERASING, 0, blocks);
    portENTER_CRITICAL(&s_mux);
    s_st.touched = true;
    portEXIT_CRITICAL(&s_mux);
    for (uint32_t b = 0; b < blocks; b++) {
        if (!writeEnable()) return fail("flash refuses writes (WEL)");
        fpga::flashCmd(0xD8, true, b << 16, nullptr, 0, nullptr, 0);
        if (!waitIdle(4000)) return fail("block erase timed out");
        progress(b + 1);
    }
    // program 256-byte pages
    set(WRITING, 0, len);
    for (uint32_t a = 0; a < len; a += 256) {
        size_t n = len - a < 256 ? len - a : 256;
        if (!writeEnable()) return fail("flash refuses writes (WEL)");
        fpga::flashCmd(0x02, true, a, img + a, n, nullptr, 0);
        if (!waitIdle(50)) return fail("page write timed out");
        if ((a & 0xFFFF) == 0) progress(a);
    }
    // read back
    set(VERIFYING, 0, len);
    static uint8_t rd[256];
    for (uint32_t a = 0; a < len; a += 256) {
        size_t n = len - a < 256 ? len - a : 256;
        fpga::flashCmd(0x03, true, a, nullptr, 0, rd, n);
        if (memcmp(rd, img + a, n) != 0) {
            char e[64];
            snprintf(e, sizeof(e), "verify failed at 0x%06lx", (unsigned long)a);
            return fail(e);
        }
        if ((a & 0xFFFF) == 0) progress(a);
    }
    return true;
}

static void task(void *)
{
    uint8_t *img = (uint8_t *)heap_caps_malloc(IMG_MAX, MALLOC_CAP_SPIRAM);
    size_t len = 0;
    if (!img) fail("out of memory");
    else if (loadImage(img, len)) {
        Serial.printf("fpga update: image %u bytes\n", (unsigned)len);
        if (!radio::pauseLink(true)) fail("radio task does not stop");
        else {
            bool ok = false;
            if (!fpga::flashOpen()) fail("SPI device");
            else {
                ok = program(img, len);
                fpga::flashClose();
            }
            radio::pauseLink(false);
            if (ok) {
                portENTER_CRITICAL(&s_mux);
                snprintf(s_st.msg, sizeof(s_st.msg), "%u bytes written and checked", (unsigned)len);
                s_st.stage = DONE;
                s_st.done = s_st.total;
                portEXIT_CRITICAL(&s_mux);
                Serial.printf("fpga update: done\n");
            }
        }
    }
    heap_caps_free(img);
    s_busy = false;
    vTaskDelete(nullptr);
}

bool start()
{
    if (s_busy) return false;
    s_busy = true;
    portENTER_CRITICAL(&s_mux);
    s_st = {};
    s_st.stage = LOADING;
    portEXIT_CRITICAL(&s_mux);
    // core 1, below the UI: the DSP task on core 0 is parked during the write anyway
    if (xTaskCreatePinnedToCore(task, "fpgaupd", 4096, nullptr, 1, nullptr, 1) != pdPASS) {
        s_busy = false;
        return fail("no memory for the task");
    }
    return true;
}

State state()
{
    portENTER_CRITICAL(&s_mux);
    State s = s_st;
    portEXIT_CRITICAL(&s_mux);
    return s;
}

bool busy() { return s_busy; }

}
