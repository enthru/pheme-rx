#include "net.h"
#include <Arduino.h>
#include <WiFi.h>
#include <Preferences.h>
#include <esp_sntp.h>
#include <sys/time.h>
#include <string.h>
#include <algorithm>

namespace net {

static const uint32_t RESYNC_MS = 3600000, RETRY_MS = 300000;
static const uint32_t CONNECT_TIMEOUT = 20000, SYNC_TIMEOUT = 15000;

static Preferences s_prefs;
static char s_ssid[33], s_pass[65];
static State s_state = IDLE;
static uint32_t s_t0, s_last_sync, s_next_try;
static bool s_synced_once, s_radio_on, s_enabled = true;
static int s_fails = 0;   // failed attempts in a row: the retry interval doubles
static char s_fail[24];
static Ap s_aps[16];
static int s_nap = 0;

static void radioOn()
{
    if (s_radio_on) return;
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    s_radio_on = true;
}

static void radioOff()
{
    if (!s_radio_on) return;
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    s_radio_on = false;
}

static void startConnect()
{
    radioOn();
    WiFi.begin(s_ssid, s_pass);
    s_state = CONNECTING;
    s_t0 = millis();
}

static void fail(const char *why)
{
    strncpy(s_fail, why, sizeof(s_fail) - 1);
    radioOff();
    s_state = FAILED;
    // 5, 10, 20, 40 min, then hourly: switching the radio on and off is not free
    uint32_t wait = s_fails >= 4 ? RESYNC_MS : RETRY_MS << s_fails;
    if (s_fails < 4) s_fails++;
    s_next_try = millis() + wait;
}

void begin()
{
    s_prefs.begin("net", false);
    s_prefs.getString("ssid", s_ssid, sizeof(s_ssid));
    s_prefs.getString("pass", s_pass, sizeof(s_pass));
    s_enabled = s_prefs.getBool("on", true);
    s_next_try = millis() + 1500;   // let the radio settle first
}

void setCredentials(const char *ssid, const char *pass)
{
    strncpy(s_ssid, ssid, sizeof(s_ssid) - 1);
    s_ssid[sizeof(s_ssid) - 1] = 0;
    strncpy(s_pass, pass, sizeof(s_pass) - 1);
    s_pass[sizeof(s_pass) - 1] = 0;
    s_prefs.putString("ssid", s_ssid);
    s_prefs.putString("pass", s_pass);
    if (!s_enabled) { s_enabled = true; s_prefs.putBool("on", true); }
    if (s_state == FAILED) s_state = IDLE;
    syncNow();
}

const char *ssid() { return s_ssid; }

void setEnabled(bool on)
{
    if (on == s_enabled) return;
    s_enabled = on;
    s_prefs.putBool("on", on);
    if (on) {
        s_next_try = millis();
        if (s_state == FAILED) s_state = IDLE;
    } else if (s_state == CONNECTING || s_state == SYNCING || s_state == FAILED) {
        if (s_state == SYNCING) sntp_stop();
        radioOff();
        s_state = IDLE;
    }
}

bool enabled() { return s_enabled; }

void syncNow()
{
    if (!s_ssid[0] || !s_enabled) return;
    s_fails = 0;   // asked for by hand: start the back-off over
    if (s_state == CONNECTING || s_state == SYNCING) return;
    if (s_state == SCANNING) { WiFi.scanDelete(); }
    startConnect();
}

void startScan()
{
    if (s_state == CONNECTING || s_state == SYNCING) return;
    radioOn();
    WiFi.disconnect();
    s_nap = 0;
    WiFi.scanNetworks(true);
    s_state = SCANNING;
    s_t0 = millis();
}

static void collectScan()
{
    // strongest first, duplicates (several APs of one network) removed
    int n = WiFi.scanComplete();
    s_nap = 0;
    for (int i = 0; i < n && s_nap < 16; i++) {
        String s = WiFi.SSID(i);
        if (!s.length()) continue;
        bool dup = false;
        for (int j = 0; j < s_nap && !dup; j++) dup = !strcmp(s_aps[j].ssid, s.c_str());
        if (dup) continue;
        Ap &a = s_aps[s_nap++];
        strncpy(a.ssid, s.c_str(), 32);
        a.ssid[32] = 0;
        a.rssi = WiFi.RSSI(i);
        a.open = WiFi.encryptionType(i) == WIFI_AUTH_OPEN;
    }
    std::sort(s_aps, s_aps + s_nap, [](const Ap &a, const Ap &b) { return a.rssi > b.rssi; });
    WiFi.scanDelete();
}

int scanResults(Ap *out, int max)
{
    if (s_state == SCANNING) return -1;
    int k = std::min(max, s_nap);
    memcpy(out, s_aps, k * sizeof(Ap));
    return k;
}

void loop()
{
    uint32_t now = millis();
    switch (s_state) {
    case IDLE:
    case FAILED:
        if (s_enabled && s_ssid[0] && (int32_t)(now - s_next_try) >= 0 &&
            (!s_synced_once || now - s_last_sync >= RESYNC_MS))
            startConnect();
        break;
    case SCANNING:
        if (WiFi.scanComplete() >= 0 || now - s_t0 > 15000) {
            collectScan();
            s_state = IDLE;
            radioOff();
            s_next_try = now + 2000;
        }
        break;
    case CONNECTING:
        if (WiFi.status() == WL_CONNECTED) {
            sntp_set_sync_status(SNTP_SYNC_STATUS_RESET);
            configTime(0, 0, "pool.ntp.org", "time.google.com", "time.cloudflare.com");
            s_state = SYNCING;
            s_t0 = now;
        } else if (now - s_t0 > CONNECT_TIMEOUT) {
            fail(WiFi.status() == WL_NO_SSID_AVAIL ? "network not found" : "no connection");
        }
        break;
    case SYNCING:
        if (sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED) {
            s_synced_once = true;
            s_fails = 0;
            s_last_sync = now;
            s_fail[0] = 0;
            sntp_stop();
            radioOff();
            s_state = IDLE;
            s_next_try = now;
            Serial.printf("net: time synced %ld\n", (long)time(nullptr));
        } else if (now - s_t0 > SYNC_TIMEOUT) {
            fail("no NTP answer");
        }
        break;
    }
}

State state() { return s_state; }

bool timeOk() { return time(nullptr) > 1735689600; }   // after 2025-01-01

int32_t syncAgeS() { return s_synced_once ? (int32_t)((millis() - s_last_sync) / 1000) : -1; }

const char *stateText()
{
    static char s[48];
    switch (s_state) {
    case SCANNING:   return "scanning...";
    case CONNECTING: return "connecting...";
    case SYNCING:    return "getting time...";
    case FAILED:     snprintf(s, sizeof(s), "failed: %s", s_fail); return s;
    default: break;
    }
    if (!s_ssid[0]) return "not configured";
    if (!s_enabled) return "off";
    int32_t a = syncAgeS();
    if (a < 0) return "waiting";
    if (a < 120) snprintf(s, sizeof(s), "synced %ld s ago", (long)a);
    else snprintf(s, sizeof(s), "synced %ld min ago", (long)(a / 60));
    return s;
}

} // namespace net
