#include "AudioAnnouncer.h"
#include <FS.h>
#include <LittleFS.h>
#include <ESP_I2S.h>
#include <math.h>
#include <stdlib.h>
#include <string.h>

// ==========================================
// INTERNAL CONFIGURATION & BUFFERS
// ==========================================

#define AUDIO_SAMPLE_RATE 16000 // Change to 8000 if voice plays too fast
#define ADPCM_CHUNK_SIZE  256
#define PCM_BUFFER_SIZE   512

#define MAX_VOLTAGE 30.0f
#define MAX_CURRENT 2.0f

static I2SClass audioI2S;
static bool audioInitialized = false;
static uint8_t currentVolume = 70;

static uint8_t adpcmChunk[ADPCM_CHUNK_SIZE];
static int16_t pcmBuffer[PCM_BUFFER_SIZE];

// ==========================================
// IMA ADPCM TABLES
// ==========================================

static const int indexTable[16] = {
    -1, -1, -1, -1, 2, 4, 6, 8,
    -1, -1, -1, -1, 2, 4, 6, 8
};

static const int stepTable[89] = {
    7, 8, 9, 10, 11, 12, 13, 14, 16, 17,
    19, 21, 23, 25, 28, 31, 34, 37, 41, 45,
    50, 55, 60, 66, 73, 80, 88, 97, 107, 118,
    130, 143, 157, 173, 190, 209, 230, 253, 279,
    307, 337, 371, 408, 449, 494, 544, 598, 658,
    724, 796, 876, 963, 1060, 1166, 1282, 1411,
    1552, 1707, 1878, 2066, 2272, 2499, 2749, 3024,
    3327, 3660, 4026, 4428, 4871, 5358, 5894, 6484,
    7132, 7845, 8630, 9493, 10442, 11487, 12635,
    13899, 15289, 16818, 18500, 20350, 22385,
    24623, 27086, 29794, 32767
};

// ==========================================
// INTERNAL AUDIO HELPERS
// ==========================================

static int16_t decodeNibble(uint8_t nibble, int16_t &predictor, int &index) {
    int step = stepTable[index];
    int difference = step >> 3;

    if (nibble & 1) difference += step >> 2;
    if (nibble & 2) difference += step >> 1;
    if (nibble & 4) difference += step;

    int32_t newPredictor = predictor;

    if (nibble & 8)
        newPredictor -= difference;
    else
        newPredictor += difference;

    if (newPredictor > 32767) newPredictor = 32767;
    else if (newPredictor < -32768) newPredictor = -32768;

    predictor = (int16_t)newPredictor;

    index += indexTable[nibble];
    index = constrain(index, 0, 88);

    return (int16_t)(((int32_t)predictor * currentVolume) / 100);
}

static bool writePCM(int16_t *data, size_t samples) {
    const uint8_t *bytes = reinterpret_cast<const uint8_t *>(data);
    size_t totalBytes = samples * sizeof(int16_t);
    size_t written = 0;

    while (written < totalBytes) {
        size_t n = audioI2S.write(bytes + written, totalBytes - written);
        if (n == 0) {
            delay(1);
            continue;
        }
        written += n;
    }

    return true;
}

static void playPause(uint16_t milliseconds) {
    static int16_t silence[256] = {0};
    uint32_t samplesRemaining = (uint32_t)AUDIO_SAMPLE_RATE * milliseconds / 1000;

    while (samplesRemaining > 0) {
        size_t chunk = samplesRemaining > 256 ? 256 : samplesRemaining;
        writePCM(silence, chunk);
        samplesRemaining -= chunk;
    }
}

static bool speakWholeNumber(int number) {
    char filename[16];

    if (number >= 0 && number <= 20) {
        snprintf(filename, sizeof(filename), "%d", number);
        return playAudioClip(filename);
    }

    if (number >= 21 && number <= 99) {
        int tens = (number / 10) * 10;
        int ones = number % 10;

        snprintf(filename, sizeof(filename), "%d", tens);
        if (!playAudioClip(filename)) return false;

        if (ones > 0) {
            playPause(80);
            snprintf(filename, sizeof(filename), "%d", ones);
            return playAudioClip(filename);
        }
        return true;
    }

    Serial.println("Number outside supported range (0-99).");
    return false;
}

static bool speakNumber(float number) {
    if (!isfinite(number) || number < 0)
        return false;

    int32_t scaled = (int32_t)roundf(number * 1000.0f);
    int whole = scaled / 1000;
    int frac = scaled % 1000;

    if (whole > 99)
        return false;

    if (!speakWholeNumber(whole))
        return false;

    if (frac > 0) {
        playPause(80);
        if (!playAudioClip("point")) return false;
        playPause(80);

        int d1 = frac / 100;
        int d2 = (frac / 10) % 10;
        int d3 = frac % 10;

        char filename[16];

        snprintf(filename, sizeof(filename), "%d", d1);
        if (!playAudioClip(filename)) return false;

        if (d2 != 0 || d3 != 0) {
            playPause(60);
            snprintf(filename, sizeof(filename), "%d", d2);
            if (!playAudioClip(filename)) return false;
        }

        if (d3 != 0) {
            playPause(60);
            snprintf(filename, sizeof(filename), "%d", d3);
            if (!playAudioClip(filename)) return false;
        }
    }

    return true;
}

static bool speakMeasurement(float value, bool isVoltage) {
    if (!audioInitialized || !isfinite(value) || value < 0)
        return false;

    if (isVoltage && value > MAX_VOLTAGE) {
        Serial.println("Voltage exceeds 30 V limit.");
        return false;
    }

    if (!isVoltage && value > MAX_CURRENT) {
        Serial.println("Current exceeds 2 A limit.");
        return false;
    }

    float scaledValue;
    const char *prefix;

    if (value == 0.0f || value >= 0.09995f) {
        scaledValue = value;
        prefix = "";
    } else if (value >= 0.00009995f) {
        scaledValue = value * 1000.0f;
        prefix = "milli";
    } else {
        scaledValue = value * 1000000.0f;
        prefix = "micro";
    }

    if (!speakNumber(scaledValue))
        return false;

    playPause(100);

    if (strlen(prefix) > 0) {
        if (!playAudioClip(prefix)) return false;
        playPause(80);
    }

    return playAudioClip(isVoltage ? "volt" : "ampere");
}

// ==========================================
// PUBLIC API FUNCTIONS
// ==========================================

bool audioInit(int bclk, int lrc, int dout, uint8_t volumePercent) {
    audioSetVolume(volumePercent);

    if (!LittleFS.begin(false)) {
        Serial.println("LittleFS mounting failed!");
        return false;
    }
    Serial.println("LittleFS mounted successfully.");

    audioI2S.setPins(bclk, lrc, dout, -1, -1);

    if (!audioI2S.begin(I2S_MODE_STD, AUDIO_SAMPLE_RATE, I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO)) {
        Serial.println("I2S initialization failed!");
        return false;
    }
    Serial.println("I2S initialized successfully.");

    Serial.println("\nSerial Audio Commands:");
    Serial.println("V0.2354 - Speak voltage (0 to 30 V)");
    Serial.println("A0.025  - Speak current (0 to 2 A)");
    Serial.println("VM / CM - Voltage / Current mode");
    Serial.println("B       - Battery low warning");
    Serial.println("P / Q   - Probe(s) disconnected");
    Serial.println("T       - Test audio");
    Serial.println("L       - List audio files\n");

    audioInitialized = true;
    return true;
}

void audioSetVolume(uint8_t volumePercent) {
    currentVolume = volumePercent > 100 ? 100 : volumePercent;
}

bool playAudioClip(const char *clipName) {
    if (!audioInitialized) return false;

    char path[64];
    snprintf(path, sizeof(path), "/%s.adpcm", clipName);

    File audioFile = LittleFS.open(path, "r");
    if (!audioFile) {
        Serial.print("Missing audio file: ");
        Serial.println(path);
        return false;
    }

    int16_t predictor = 0;
    int index = 0;

    while (audioFile.available()) {
        size_t bytesRead = audioFile.read(adpcmChunk, ADPCM_CHUNK_SIZE);
        size_t sampleCount = 0;

        for (size_t i = 0; i < bytesRead; i++) {
            uint8_t byte = adpcmChunk[i];
            pcmBuffer[sampleCount++] = decodeNibble(byte & 0x0F, predictor, index);
            pcmBuffer[sampleCount++] = decodeNibble((byte >> 4) & 0x0F, predictor, index);
        }

        writePCM(pcmBuffer, sampleCount);
    }

    audioFile.close();
    playPause(50);
    return true;
}

bool speakVoltage(float voltage) {
    Serial.print("Voltage: ");
    Serial.println(voltage, 6);
    return speakMeasurement(voltage, true);
}

bool speakCurrent(float current) {
    Serial.print("Current: ");
    Serial.println(current, 6);
    return speakMeasurement(current, false);
}

bool announceVoltageMode() {
    Serial.println("MODE: Voltage mode");
    return playAudioClip("voltage mode");
}

bool announceCurrentMode() {
    Serial.println("MODE: Current mode");
    return playAudioClip("current mode");
}

bool batteryLowWarning() {
    Serial.println("WARNING: Battery low");
    return playAudioClip("low battery");
}

bool positiveProbeDisconnected() {
    Serial.println("WARNING: Probe disconnected");
    return playAudioClip("probes disconnected");
}

bool bothProbesDisconnected() {
    Serial.println("WARNING: Both probes disconnected");
    return playAudioClip("probes disconnected");
}

void listAudioFiles() {
    Serial.println("\n--- LITTLEFS FILES ---");
    File root = LittleFS.open("/");
    if (!root || !root.isDirectory()) {
        Serial.println("Unable to open LittleFS root directory.");
        return;
    }

    File file = root.openNextFile();
    while (file) {
        Serial.print(file.name());
        Serial.print("  ");
        Serial.print(file.size());
        Serial.println(" bytes");
        file = root.openNextFile();
    }
    Serial.println("----------------------");
}

// ==========================================
// SERIAL MONITOR INPUT HANDLER
// ==========================================

void processAudioSerialCommand(String command) {
    command.trim();
    if (command.length() == 0) return;

    command.toUpperCase();

    if (command == "VM") { announceVoltageMode(); return; }
    if (command == "CM") { announceCurrentMode(); return; }

    char cmd = command.charAt(0);

    if (cmd == 'L') { listAudioFiles(); return; }
    if (cmd == 'T') { playAudioClip("1"); return; }
    if (cmd == 'B') { batteryLowWarning(); return; }
    if (cmd == 'P') { positiveProbeDisconnected(); return; }
    if (cmd == 'Q') { bothProbesDisconnected(); return; }

    if (cmd == 'V' || cmd == 'A') {
        const char *numberText = command.c_str() + 1;
        char *endPointer;
        float value = strtof(numberText, &endPointer);

        if (endPointer == numberText || *endPointer != '\0' || !isfinite(value) || value < 0) {
            Serial.println("Invalid numerical input.");
            return;
        }

        if (cmd == 'V') speakVoltage(value);
        else speakCurrent(value);
        return;
    }

    Serial.println("Unknown command.");
}

void handleAudioSerial() {
    if (Serial.available()) {
        String command = Serial.readStringUntil('\n');
        processAudioSerialCommand(command);
    }
}