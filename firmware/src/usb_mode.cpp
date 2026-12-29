#include "usb_mode.h"
#include "radio.h"
#include "config.h"
#include <Arduino.h>
#include <USB.h>
#include <USBCDC.h>
#include <USBMSC.h>
#include <driver/sdmmc_host.h>
#include <sdmmc_cmd.h>
#include <esp32-hal-tinyusb.h>
#include <esp_system.h>
#include <string.h>
#include <math.h>
#include "device/usbd_pvt.h"
#include "device/dcd.h"
#include <driver/periph_ctrl.h>
#include <soc/rtc_cntl_reg.h>
#include <soc/usb_serial_jtag_reg.h>
#include <soc/usb_struct.h>

namespace usbmode {

static Mode s_mode = OFF;
static bool s_active = false;
static USBCDC *s_cat = nullptr;

// ---------------- audio ring (stereo int16 frames) ----------------
static const uint32_t RING = 4096;               // frames, 85 ms
static const uint32_t TARGET = 960;              // fill kept by the rate control, 20 ms
static int16_t s_ring[RING * 2];
static volatile uint32_t s_head = 0, s_tail = 0;
static volatile uint32_t s_under = 0;

void push(const int16_t *lr, int n)
{
    if (!s_active) return;
    uint32_t h = s_head;
    if (RING - (h - s_tail) < (uint32_t)n) return;   // host not reading: drop
    for (int i = 0; i < n; i++) {
        uint32_t o = (h + i) % RING;
        s_ring[2 * o] = lr[2 * i];
        s_ring[2 * o + 1] = lr[2 * i + 1];
    }
    __sync_synchronize();
    s_head = h + n;
}

// ---------------- UAC1 class driver (TinyUSB application driver) ----------------
// AudioControl + AudioStreaming (alt 0: no bandwidth, alt 1: iso IN 48 kHz stereo 16 bit).
// Asynchronous source: the number of frames per packet (about 48) follows the ring's
// fill, so the stream runs at the FPGA's clock and the host adapts.
static const int FRAME = 4, MAXF = 49, EP_SIZE = MAXF * FRAME;
static const uint16_t AC_TOTAL = 9 + 12 + 9;
static const uint16_t DESC_LEN = 8 + 9 + AC_TOTAL + 9 + 9 + 7 + 11 + 9 + 7;
static uint8_t s_itf_ac = 0, s_itf_as = 0, s_ep = 0;
static tusb_desc_endpoint_t const *s_ep_desc = nullptr;
static uint8_t s_alt = 0;
static volatile bool s_stream = false;
static bool s_ep_open = false;
static int16_t s_pkt[2][MAXF * 2];
static volatile bool s_pending = false;      // a transfer is armed on the endpoint
static int s_pkt_i = 0;

static uint16_t loadDescriptor(uint8_t *dst, uint8_t *itf)
{
    uint8_t str = tinyusb_add_string_descriptor("Pheme-RX audio");
    s_ep = tinyusb_get_free_in_endpoint();
    if (!s_ep) return 0;
    s_itf_ac = *itf;
    s_itf_as = *itf + 1;
    const uint8_t ep = 0x80 | s_ep;
    uint8_t d[DESC_LEN] = {
        // IAD: two interfaces, audio function
        8, TUSB_DESC_INTERFACE_ASSOCIATION, s_itf_ac, 2, 0x01, 0x00, 0x00, str,
        // AudioControl interface
        9, TUSB_DESC_INTERFACE, s_itf_ac, 0, 0, 0x01, 0x01, 0x00, str,
        // AC header, UAC 1.0, one streaming interface
        9, 0x24, 0x01, 0x00, 0x01, AC_TOTAL & 0xFF, AC_TOTAL >> 8, 1, s_itf_as,
        // input terminal 1: line connector, 2 channels (L, R)
        12, 0x24, 0x02, 1, 0x03, 0x06, 0, 2, 0x03, 0x00, 0, 0,
        // output terminal 2: USB streaming, from 1
        9, 0x24, 0x03, 2, 0x01, 0x01, 0, 1, 0,
        // AudioStreaming, alt 0 (no endpoint)
        9, TUSB_DESC_INTERFACE, s_itf_as, 0, 0, 0x01, 0x02, 0x00, 0,
        // AudioStreaming, alt 1
        9, TUSB_DESC_INTERFACE, s_itf_as, 1, 1, 0x01, 0x02, 0x00, 0,
        // AS general: terminal 2, delay 1, PCM
        7, 0x24, 0x01, 2, 1, 0x01, 0x00,
        // format type I: 2 channels, 2 bytes, 16 bits, one rate 48000
        11, 0x24, 0x02, 0x01, 2, 2, 16, 1, 0x80, 0xBB, 0x00,
        // standard iso endpoint (audio: 9 bytes), asynchronous, 1 ms
        9, TUSB_DESC_ENDPOINT, ep, 0x05, EP_SIZE & 0xFF, EP_SIZE >> 8, 1, 0, 0,
        // class-specific endpoint: no controls
        7, 0x25, 0x01, 0x00, 0, 0, 0,
    };
    memcpy(dst, d, DESC_LEN);
    *itf += 2;
    return DESC_LEN;
}

static void queuePacket(uint8_t rhport)
{
    int32_t fill = s_head - s_tail;
    int n = 48 + (fill - (int32_t)TARGET) / 16;
    if (n < 0) n = 0;
    if (n > MAXF) n = MAXF;
    int16_t *p = s_pkt[s_pkt_i];
    s_pkt_i ^= 1;
    uint32_t t = s_tail;
    for (int i = 0; i < n; i++) {
        if (s_head - t > 0) {
            uint32_t o = t % RING;
            p[2 * i] = s_ring[2 * o];
            p[2 * i + 1] = s_ring[2 * o + 1];
            t++;
        } else {
            p[2 * i] = p[2 * i + 1] = 0;
            s_under++;
        }
    }
    __sync_synchronize();
    s_tail = t;
    // The DWC2 core sends an iso IN packet only in a frame of the parity in DIEPCTL
    // (EO_FrNum), and this TinyUSB port never sets it, so every other frame stayed
    // empty. Aim at the next frame, before the endpoint is enabled.
    uint32_t next = ((USB0.dsts >> 8) + 1) & 1;
    USB0.in_ep_reg[s_ep].diepctl = (USB0.in_ep_reg[s_ep].diepctl & ~(BIT(31) | BIT(30))) |
                                   (next ? BIT(29) /* SODDFRM */ : BIT(28) /* SEVNFRM */);
    // straight to the controller driver: usbd's "busy" flag would stay set forever after
    // a transfer the host abandoned (alt setting 0), and this port cannot close endpoints
    s_pending = true;
    dcd_edpt_xfer(rhport, 0x80 | s_ep, (uint8_t *)p, n * FRAME);
}

// Drop a transfer the host never collected (it stopped polling): disable the endpoint
// and flush its TX FIFO (DWC2 procedure), so a new one can be armed.
static void abortTransfer()
{
    volatile uint32_t &ctl = USB0.in_ep_reg[s_ep].diepctl;
    if (ctl & BIT(31)) {
        ctl |= BIT(27);                       // SNAK
        delayMicroseconds(50);
        ctl |= BIT(30) | BIT(27);             // EPDIS
        for (int i = 0; i < 1000 && (ctl & BIT(31)); i++) delayMicroseconds(1);
    }
    uint32_t fifo = (ctl >> 22) & 0xF;
    USB0.grstctl = (fifo << 6) | BIT(5);      // TXFFLSH
    for (int i = 0; i < 1000 && (USB0.grstctl & BIT(5)); i++) delayMicroseconds(1);
    USB0.in_ep_reg[s_ep].diepint = BIT(1);    // EPDISBLD
    s_pending = false;
}

static void drvInit() {}
static void drvReset(uint8_t) { s_stream = false; s_alt = 0; s_ep_open = false; }

static uint16_t drvOpen(uint8_t rhport, tusb_desc_interface_t const *itf, uint16_t max_len)
{
    (void)rhport;
    if (itf->bInterfaceClass != 0x01 || itf->bInterfaceSubClass != 0x01 || itf->bInterfaceNumber != s_itf_ac)
        return 0;
    // take the AC interface and both AS alternate settings
    uint8_t const *p = (uint8_t const *)itf, *end = p + max_len;
    uint16_t len = 0;
    bool first = true;
    while (p + len < end) {
        uint8_t const *d = p + len;
        if (d[1] == TUSB_DESC_INTERFACE && !first) {
            auto const *i = (tusb_desc_interface_t const *)d;
            if (i->bInterfaceClass != 0x01 || i->bInterfaceNumber != s_itf_as) break;
        }
        if (d[1] == TUSB_DESC_INTERFACE_ASSOCIATION) break;
        if (d[1] == TUSB_DESC_ENDPOINT) s_ep_desc = (tusb_desc_endpoint_t const *)d;
        first = false;
        len += d[0];
    }
    return len;
}

static bool drvControl(uint8_t rhport, uint8_t stage, tusb_control_request_t const *req)
{
    if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_STANDARD &&
        req->bmRequestType_bit.recipient == TUSB_REQ_RCPT_INTERFACE) {
        uint8_t itf = req->wIndex & 0xFF;
        if (req->bRequest == TUSB_REQ_SET_INTERFACE) {
            if (stage != CONTROL_STAGE_SETUP) return true;
            if (itf == s_itf_as) {
                s_alt = req->wValue & 0xFF;
                if (s_alt == 1) {
                    if (!s_ep_open && s_ep_desc) s_ep_open = usbd_edpt_open(rhport, s_ep_desc);
                    // start with the ring at its target fill
                    uint32_t fill = s_head - s_tail;
                    if (fill > TARGET) s_tail = s_head - TARGET;
                    s_stream = s_ep_open;
                    if (s_stream) {
                        if (s_pending) abortTransfer();
                        queuePacket(rhport);
                    }
                } else {
                    s_stream = false;
                }
            }
            tud_control_status(rhport, req);
            return true;
        }
        if (req->bRequest == TUSB_REQ_GET_INTERFACE) {
            if (stage != CONTROL_STAGE_SETUP) return true;
            static uint8_t alt;
            alt = itf == s_itf_as ? s_alt : 0;
            return tud_control_xfer(rhport, req, &alt, 1);
        }
        return false;
    }
    if (req->bmRequestType_bit.type == TUSB_REQ_TYPE_CLASS) {
        // no controls are announced, but some hosts still set or ask the sampling rate
        static uint8_t buf[4];
        if (stage != CONTROL_STAGE_SETUP) return true;
        uint16_t n = req->wLength > sizeof(buf) ? sizeof(buf) : req->wLength;
        if (req->bmRequestType_bit.direction == TUSB_DIR_IN) {
            buf[0] = 0x80; buf[1] = 0xBB; buf[2] = 0x00; buf[3] = 0;   // 48000
        }
        return tud_control_xfer(rhport, req, buf, n);
    }
    return false;
}

static bool drvXfer(uint8_t rhport, uint8_t ep, xfer_result_t, uint32_t)
{
    if (ep != (0x80 | s_ep)) return true;
    s_pending = false;
    if (s_stream) queuePacket(rhport);
    return true;
}

static usbd_class_driver_t const s_driver = {
    .init = drvInit,
    .reset = drvReset,
    .open = drvOpen,
    .control_xfer_cb = drvControl,
    .xfer_cb = drvXfer,
    .sof = nullptr,
};

} // namespace usbmode

extern "C" usbd_class_driver_t const *usbd_app_driver_get_cb(uint8_t *count)
{
    *count = usbmode::s_active ? 1 : 0;
    return &usbmode::s_driver;
}

namespace usbmode {

static uint32_t s_test_s = 0;

// The PHY selection lives in the RTC domain and survives esp_restart(): hand the port
// back to the USB-Serial-JTAG first, or the board stays off the USB until a hard reset.
void restart()
{
    if (s_active) {
        periph_module_reset(PERIPH_USB_MODULE);
        periph_module_disable(PERIPH_USB_MODULE);
        CLEAR_PERI_REG_MASK(RTC_CNTL_USB_CONF_REG,
                            RTC_CNTL_SW_HW_USB_PHY_SEL | RTC_CNTL_SW_USB_PHY_SEL | RTC_CNTL_USB_PAD_ENABLE);
        CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_PHY_SEL);
        CLEAR_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
        // pull D- / D+ low for a moment: the host sees a disconnect and re-enumerates
        pinMode(19, OUTPUT_OPEN_DRAIN);
        pinMode(20, OUTPUT_OPEN_DRAIN);
        digitalWrite(19, LOW);
        digitalWrite(20, LOW);
        delay(100);
        SET_PERI_REG_MASK(USB_SERIAL_JTAG_CONF0_REG, USB_SERIAL_JTAG_USB_PAD_ENABLE);
        delay(50);
    }
    esp_restart();
}

static void testTask(void *)
{
    vTaskDelay(pdMS_TO_TICKS(s_test_s * 1000));
    restart();
}

// ---------------- DISK: the microSD card as USB mass storage ----------------
// The card is driven directly (ESP-IDF sdmmc, 1-bit like the recorder), FAT is the
// host's business: nothing on the ESP32 mounts it in this mode.
static sdmmc_card_t s_card;
static bool s_card_ok = false;
static USBMSC *s_msc = nullptr;
static uint8_t *s_sec = nullptr;          // one sector, DMA-capable, for partial blocks

static bool cardInit()
{
    pinMode(PIN_SD_D3, OUTPUT);           // DAT3 high: the card stays in SD mode
    digitalWrite(PIN_SD_D3, HIGH);
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.flags = SDMMC_HOST_FLAG_1BIT;
    host.max_freq_khz = SDMMC_FREQ_DEFAULT;
    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();
    slot.width = 1;
    slot.clk = (gpio_num_t)PIN_SD_CLK;
    slot.cmd = (gpio_num_t)PIN_SD_CMD;
    slot.d0 = (gpio_num_t)PIN_SD_D0;
    slot.flags |= SDMMC_SLOT_FLAG_INTERNAL_PULLUP;
    if (sdmmc_host_init() != ESP_OK) return false;
    if (sdmmc_host_init_slot(host.slot, &slot) != ESP_OK) return false;
    if (sdmmc_card_init(&host, &s_card) != ESP_OK) return false;
    s_sec = (uint8_t *)heap_caps_malloc(s_card.csd.sector_size, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL);
    return s_sec != nullptr;
}

// TinyUSB hands over whole blocks from a block boundary; a partial one is handled anyway
static int32_t mscRead(uint32_t lba, uint32_t offset, void *buf, uint32_t n)
{
    const uint32_t ss = s_card.csd.sector_size;
    if (offset == 0 && n % ss == 0)
        return sdmmc_read_sectors(&s_card, buf, lba, n / ss) == ESP_OK ? (int32_t)n : -1;
    if (offset + n > ss) n = ss - offset;
    if (sdmmc_read_sectors(&s_card, s_sec, lba, 1) != ESP_OK) return -1;
    memcpy(buf, s_sec + offset, n);
    return n;
}

static int32_t mscWrite(uint32_t lba, uint32_t offset, uint8_t *buf, uint32_t n)
{
    const uint32_t ss = s_card.csd.sector_size;
    if (offset == 0 && n % ss == 0)
        return sdmmc_write_sectors(&s_card, buf, lba, n / ss) == ESP_OK ? (int32_t)n : -1;
    if (offset + n > ss) n = ss - offset;
    if (sdmmc_read_sectors(&s_card, s_sec, lba, 1) != ESP_OK) return -1;
    memcpy(s_sec + offset, buf, n);
    return sdmmc_write_sectors(&s_card, s_sec, lba, 1) == ESP_OK ? (int32_t)n : -1;
}

static bool mscStartStop(uint8_t, bool, bool) { return true; }

bool diskOk() { return s_card_ok; }

bool begin(Mode m, uint32_t test_s)
{
    if (s_active || m == OFF) return false;
    s_mode = m;
    s_active = true;
    if (m == DISK) {
        s_card_ok = cardInit();
        Serial.printf("usb disk: %s\n", s_card_ok ? "card ready" : "no card");
        s_msc = new USBMSC();
        s_msc->vendorID("Pheme-RX");
        s_msc->productID("microSD");
        s_msc->productRevision("1.0");
        s_msc->onRead(mscRead);
        s_msc->onWrite(mscWrite);
        s_msc->onStartStop(mscStartStop);
        s_msc->mediaPresent(s_card_ok);
        s_msc->begin(s_card_ok ? s_card.csd.capacity : 0, s_card_ok ? s_card.csd.sector_size : 512);
    } else {
        tinyusb_enable_interface(USB_INTERFACE_CUSTOM, DESC_LEN, loadDescriptor);
        s_cat = new USBCDC(0);
        s_cat->begin();
    }
    USB.productName("Pheme-RX");
    USB.manufacturerName("Pheme-RX");
    USB.begin();
    if (test_s) {
        s_test_s = test_s;
        xTaskCreate(testTask, "usbtest", 2048, nullptr, 1, nullptr);
    }
    return true;
}

Mode mode() { return s_mode; }
bool active() { return s_active; }
bool hostConnected() { return s_active && tud_mounted(); }
bool streaming() { return s_stream; }
uint32_t underruns() { return s_under; }

// ---------------- CAT: Kenwood TS-2000 subset ----------------
static char s_cmd[48];
static int s_len = 0;
static double s_fb = 0;

static void reply(const char *s)
{
    s_cat->write((const uint8_t *)s, strlen(s));
}

// TS-2000 mode codes: 1 LSB, 2 USB, 3 CW, 4 FM, 5 AM, 7 CW-R
static int tsMode(::Mode m)
{
    switch (m) {
    case MODE_LSB: return 1;
    case MODE_USB: return 2;
    case MODE_CW:  return 3;
    case MODE_NFM: case MODE_WFM: return 4;
    default:       return 5;
    }
}

static void command(const char *c, int n, void (*tune)(double), float smcal)
{
    char out[48];
    RadioSettings st = radio::settings();
    auto is = [&](const char *k) { return c[0] == k[0] && c[1] == k[1]; };
    const char *arg = c + 2;
    int na = n - 2;
    if (is("FA") || is("FB")) {
        if (na == 0) {
            double f = is("FA") ? st.freq : (s_fb ? s_fb : st.freq);
            snprintf(out, sizeof(out), "%s%011llu;", is("FA") ? "FA" : "FB", (unsigned long long)llround(f));
            reply(out);
        } else {
            double f = atof(arg);
            if (f >= 10000 && f <= 60000000) {
                if (is("FA")) tune(f);
                else s_fb = f;
            }
        }
    } else if (is("MD")) {
        if (na == 0) {
            snprintf(out, sizeof(out), "MD%d;", tsMode(st.mode));
            reply(out);
        } else {
            static const int8_t map[10] = {-1, MODE_LSB, MODE_USB, MODE_CW, MODE_NFM, MODE_AM, MODE_USB, MODE_CW, -1, MODE_LSB};
            int k = arg[0] - '0';
            // "AM" from the computer keeps SAM, "FM" keeps WFM (TS-2000 has no codes for them)
            if (k >= 0 && k <= 9 && map[k] >= 0 && map[k] != st.mode && !(map[k] == MODE_AM && st.mode == MODE_SAM) &&
                !(map[k] == MODE_NFM && st.mode == MODE_WFM))
                radio::setMode((::Mode)map[k]);
        }
    } else if (is("IF")) {
        // P1 freq(11) P2 step(5) P3 RIT(5) P4 RIT P5 XIT P6 bank P7 channel(2) P8 TX/RX
        // P9 mode P10 VFO P11 scan P12 split P13 tone P14 tone no.(2) P15 shift
        snprintf(out, sizeof(out), "IF%011llu     +0000000000%d0000000;", (unsigned long long)llround(st.freq),
                 tsMode(st.mode));
        reply(out);
    } else if (is("ID")) {
        reply("ID019;");
    } else if (is("PS")) {
        if (na == 0) reply("PS1;");
    } else if (is("AI")) {
        if (na == 0) reply("AI0;");
    } else if (is("FR") || is("FT")) {
        if (na == 0) reply(is("FR") ? "FR0;" : "FT0;");
    } else if (is("RX")) {
        reply("RX0;");
    } else if (is("TX")) {
        // receiver only: accept and ignore (PTT via CAT)
    } else if (is("SM")) {
        // 0..30: 15 = S9, 0 = S9 - 54 dB, 30 = S9 + 60 dB
        float v = radio::signalDb() + smcal + 73;
        float sm = v <= 0 ? 15 + v * 15 / 54 : 15 + v * 15 / 60;
        int k = (int)lroundf(sm < 0 ? 0 : sm > 30 ? 30 : sm);
        snprintf(out, sizeof(out), "SM0%04d;", k);
        reply(out);
    } else if (is("AG")) {
        if (na <= 1) {
            snprintf(out, sizeof(out), "AG0%03d;", st.volume * 255 / 30);
            reply(out);
        } else {
            radio::setVolume((atoi(arg + 1) * 30 + 127) / 255);
        }
    } else if (is("NB")) {
        if (na == 0) { snprintf(out, sizeof(out), "NB%d;", st.nb ? 1 : 0); reply(out); }
        else radio::setNb(arg[0] == '0' ? 0 : (st.nb ? st.nb : 1));
    } else if (is("NR")) {
        if (na == 0) { snprintf(out, sizeof(out), "NR%d;", st.nr > 2 ? 2 : st.nr); reply(out); }
        else radio::setNr(arg[0] - '0');
    } else if (is("FW")) {
        if (na == 0) {
            snprintf(out, sizeof(out), "FW%04d;", (int)st.bw_hz);
            reply(out);
        } else {
            radio::setBandwidthHz(atoi(arg));   // rounded and limited to the mode's range
        }
    } else if (is("RA")) {
        if (na == 0) reply("RA00;");
    } else if (is("PA")) {
        if (na == 0) reply("PA00;");
    } else if (is("SQ")) {
        if (na <= 1) reply("SQ0000;");
    } else if (is("RT") || is("XT")) {
        if (na == 0) reply(is("RT") ? "RT0;" : "XT0;");
    } else {
        reply("?;");
    }
}

void loop(void (*tune)(double), float smcal)
{
    if (!s_cat) return;
    while (s_cat->available()) {
        int ch = s_cat->read();
        if (ch < 0) break;
        if (ch == ';') {
            s_cmd[s_len] = 0;
            if (s_len >= 2) {
                for (int i = 0; i < 2; i++) s_cmd[i] = toupper(s_cmd[i]);
                command(s_cmd, s_len, tune, smcal);
            }
            s_len = 0;
        } else if (ch == '\r' || ch == '\n' || ch == ' ') {
            // ignore
        } else if (s_len < (int)sizeof(s_cmd) - 1) {
            s_cmd[s_len++] = ch;
        } else {
            s_len = 0;   // junk
        }
    }
}

} // namespace usbmode
