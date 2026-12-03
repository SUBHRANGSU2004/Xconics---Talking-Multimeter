#ifndef AUDIO_ANNOUNCER_H
#define AUDIO_ANNOUNCER_H

#include <Arduino.h>

// Initialize LittleFS and I2S audio output.
// Default pins: BCLK = 15, LRC = 19, DOUT = 18, Volume = 70%
bool audioInit(int bclk = 15, int lrc = 19, int dout = 18, uint8_t volumePercent = 70);

// Call this inside loop() to process Serial Monitor commands (V, A, VM, CM, B, P, Q, T, L)
void handleAudioSerial();
void processAudioSerialCommand(String command);

// Adjust software volume at runtime (0 to 100%)
void audioSetVolume(uint8_t volumePercent);

// Measurement announcements (Voltage: 0–30 V, Current: 0–2 A, up to 3 decimal places)
bool speakVoltage(float voltage);
bool speakCurrent(float current);

// Mode announcements
bool announceVoltageMode();
bool announceCurrentMode();

// Warning announcements
bool batteryLowWarning();
bool positiveProbeDisconnected();
bool bothProbesDisconnected();

// Utility functions
bool playAudioClip(const char *clipName);
void listAudioFiles();

#endif // AUDIO_ANNOUNCER_H