#include <Arduino.h>
#include "AudioAnnouncer.h"

#define VOLTAGE_ADC_PIN 34
#define CURRENT_ADC_PIN 35
#define SPEAK_BTN_PIN   4

bool isVoltageMode = true;

float readVoltageFromADC() {
    int raw = analogRead(VOLTAGE_ADC_PIN);
    // Replace with your voltage divider calibration formula
    return (raw / 4095.0f) * 30.0f;
}

float readCurrentFromADC() {
    int raw = analogRead(CURRENT_ADC_PIN);
    // Replace with your shunt / current sensor calibration formula
    return (raw / 4095.0f) * 2.0f;
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    pinMode(SPEAK_BTN_PIN, INPUT_PULLUP);

    if (!audioInit(15, 19, 18, 70)) {
        Serial.println("Audio init failed!");
    }
}

void loop() {
    // 1. Listen for Serial Monitor commands (V12.5, A0.025, VM, CM, B, P, Q, T, L)
    handleAudioSerial();

    // 2. Read ADC probes and speak on button press
    if (digitalRead(SPEAK_BTN_PIN) == LOW) {
        if (isVoltageMode) {
            speakVoltage(readVoltageFromADC());
        } else {
            speakCurrent(readCurrentFromADC());
        }
        delay(300); // Debounce
    }
}