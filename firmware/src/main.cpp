// Pheme-RX: compact HF SDR
//   Tang Nano 20K (DDC) + AD9226 (12-bit, 61.44 MS/s) + Guition JC4827W543 (UI, DSP, audio)
#include <Arduino.h>
#include "ui.h"

void setup()
{
    Serial.begin(115200);
    if (!ui::begin()) {
        Serial.println("UI init failed");
    }
}

void loop()
{
    ui::loop();
}
