#pragma once
// Wi-Fi only for keeping UTC: connect, SNTP, then the radio goes off again (it is
// a noise source next to an HF receiver). Re-sync every hour.
#include <stdint.h>

namespace net {

enum State : uint8_t { IDLE, SCANNING, CONNECTING, SYNCING, FAILED };
struct Ap { char ssid[33]; int8_t rssi; bool open; };

void begin();                                   // loads saved credentials, syncs if any
void loop();                                    // call often from the UI loop
void setCredentials(const char *ssid, const char *pass);   // saves and syncs now
const char *ssid();                             // "" when not configured
void syncNow();
// Off: the Wi-Fi radio stays off (no hourly sync, no manual sync). Saved in NVS.
// Choosing a network turns it back on.
void setEnabled(bool on);
bool enabled();
State state();
const char *stateText();                        // short human readable status
bool timeOk();                                  // UTC is set (by SNTP or the console)
int32_t syncAgeS();                             // seconds since the last SNTP sync, -1 = never
void startScan();
int  scanResults(Ap *out, int max);             // -1 while scanning

} // namespace net
