#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Adafruit_ADS1115 ads;

constexpr uint8_t MODE_PIN = 23;     // LOW = Current (AN1), HIGH = Voltage (AN0)
constexpr uint8_t NUM_SAMPLES = 32;

// Updated for 6.50V reference from 6.534V reading (471.5094 * 6.50 / 6.534)
constexpr float BASE_DIVIDER_RATIO = 469.0558f;

// Current sensing range: 1 mA (0.001 A) to 500 mA (0.500 A)
constexpr float CURR_MIN_AMPS = 0.001f;
constexpr float CURR_MAX_AMPS = 0.500f;

// Linear calibration for Current Mode: I = (CURR_SLOPE * V_an1 + CURR_OFFSET) * feedbackGain
constexpr float CURR_SLOPE  = 1.0106f;
constexpr float CURR_OFFSET = 0.0000f;

// Probe-sensing thresholds on raw ADC pin voltage (AN0 / AN1)
constexpr float VOLT_PROBE_MIN_TAP = 0.00040f;
constexpr float CURR_PROBE_MIN_TAP = 0.00050f;

// Settling window while "Reading..." is displayed
constexpr unsigned long MIN_READ_MS = 350UL;
constexpr unsigned long MAX_READ_MS = 900UL;
constexpr uint8_t REQUIRED_STABLE_READS = 2;

enum ProbeState : uint8_t {
  STATE_OL,
  STATE_READING,
  STATE_LOCKED,
  STATE_OVER_RANGE
};

struct MeterChannel {
  uint8_t channel;
  adsGain_t gain;
  float feedbackGain;
  float sampleSum;
  uint16_t sampleCount;
  float prevVal;
  float finalVal;
  ProbeState state;
  uint8_t stableHits;
  unsigned long readStartMs;
};

MeterChannel voltCh = {0, GAIN_SIXTEEN, 1.0f, 0.0f, 0, 0.0f, 0.0f, STATE_OL, 0, 0};
MeterChannel currCh = {1, GAIN_TWO,     1.0f, 0.0f, 0, 0.0f, 0.0f, STATE_OL, 0, 0};

void resetChannel(MeterChannel &ch) {
  ch.state = STATE_OL;
  ch.sampleSum = 0.0f;
  ch.sampleCount = 0;
  ch.stableHits = 0;
  ch.prevVal = 0.0f;
  ch.finalVal = 0.0f;
}

adsGain_t pickGain(float absVolts) {
  if (absVolts < 0.240f) return GAIN_SIXTEEN;
  if (absVolts < 0.480f) return GAIN_EIGHT;
  if (absVolts < 0.960f) return GAIN_FOUR;
  if (absVolts < 1.920f) return GAIN_TWO;
  return GAIN_ONE;
}

float readPinAverage(MeterChannel &ch) {
  ads.setGain(ch.gain);
  float acc = 0.0f;
  for (uint8_t i = 0; i < NUM_SAMPLES; i++) {
    acc += ads.computeVolts(ads.readADC_SingleEnded(ch.channel));
  }
  float avg = acc / (float)NUM_SAMPLES;

  adsGain_t nextGain = pickGain(fabsf(avg));
  if (nextGain != ch.gain) {
    ch.gain = nextGain;
  }
  return avg;
}

void handleSerialCalibration(MeterChannel &vCh, MeterChannel &iCh) {
  static char buf[24];
  static uint8_t pos = 0;

  while (Serial.available() > 0) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (pos >= 3) {
        buf[pos] = '\0';
        char kind = (buf[0] >= 'a' && buf[0] <= 'z') ? (char)(buf[0] - 32) : buf[0];
        if (buf[1] == ':') {
          float refVal = strtof(&buf[2], nullptr);
          if (kind == 'V' && refVal > 0.0f && vCh.finalVal > 0.0005f) {
            vCh.feedbackGain *= (refVal / vCh.finalVal);
            vCh.finalVal = refVal;
            Serial.print(F("[CAL-V] Gain="));
            Serial.println(vCh.feedbackGain, 6);
          } else if (kind == 'I' && refVal >= 0.0f && iCh.finalVal > 0.0005f) {
            iCh.feedbackGain *= (refVal / iCh.finalVal);
            iCh.finalVal = refVal;
            Serial.print(F("[CAL-I] Gain="));
            Serial.println(iCh.feedbackGain, 6);
          }
        }
      }
      pos = 0;
    } else if (pos < sizeof(buf) - 1) {
      buf[pos++] = c;
    }
  }
}

void updateDirectReading(
  MeterChannel &ch,
  float tapVolts,
  float minTap,
  float scaledVal,
  float minRangeVal,
  float maxRangeVal,
  float settleTol,
  float reLockDelta
) {
  unsigned long now = millis();

  if (tapVolts < minTap || scaledVal < minRangeVal) {
    resetChannel(ch);
    return;
  }

  if (scaledVal > maxRangeVal) {
    ch.state = STATE_OVER_RANGE;
    ch.finalVal = maxRangeVal;
    ch.sampleSum = 0.0f;
    ch.sampleCount = 0;
    ch.stableHits = 0;
    return;
  }

  if (ch.state == STATE_OVER_RANGE) {
    ch.state = STATE_READING;
    ch.readStartMs = now;
    ch.sampleSum = scaledVal;
    ch.sampleCount = 1;
    ch.prevVal = scaledVal;
    ch.stableHits = 0;
    return;
  }

  if (ch.state == STATE_LOCKED) {
    if (fabsf(scaledVal - ch.finalVal) > reLockDelta) {
      ch.state = STATE_READING;
      ch.readStartMs = now;
      ch.sampleSum = scaledVal;
      ch.sampleCount = 1;
      ch.prevVal = scaledVal;
      ch.stableHits = 0;
    }
    return;
  }

  if (ch.state == STATE_OL) {
    ch.state = STATE_READING;
    ch.readStartMs = now;
    ch.sampleSum = scaledVal;
    ch.sampleCount = 1;
    ch.prevVal = scaledVal;
    ch.stableHits = 0;
    return;
  }

  if (fabsf(scaledVal - ch.prevVal) > settleTol * 2.0f) {
    ch.sampleSum = scaledVal;
    ch.sampleCount = 1;
    ch.stableHits = 0;
  } else {
    ch.sampleSum += scaledVal;
    ch.sampleCount++;
    if (fabsf(scaledVal - ch.prevVal) <= settleTol) {
      ch.stableHits++;
    } else {
      ch.stableHits = 0;
    }
  }
  ch.prevVal = scaledVal;

  unsigned long elapsed = now - ch.readStartMs;
  if ((elapsed >= MIN_READ_MS && ch.stableHits >= REQUIRED_STABLE_READS) || elapsed >= MAX_READ_MS) {
    float avgVal = ch.sampleSum / (float)ch.sampleCount;
    if (avgVal < minRangeVal) avgVal = minRangeVal;
    if (avgVal > maxRangeVal) avgVal = maxRangeVal;
    ch.finalVal = avgVal;
    ch.state = STATE_LOCKED;
  }
}

void drawMeterScreen(const char* modeLabel, const MeterChannel &ch, uint8_t decimals, const char* unit) {
  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);

  display.setTextSize(1);
  display.setCursor(0, 0);
  display.print(F("MODE: "));
  display.println(modeLabel);
  display.drawLine(0, 10, 128, 10, SSD1306_WHITE);

  if (ch.state == STATE_OL) {
    display.setTextSize(3);
    display.setCursor(38, 26);
    display.println(F("OL"));
  } else if (ch.state == STATE_READING) {
    display.setTextSize(2);
    display.setCursor(4, 28);
    display.println(F("Reading..."));
  } else if (ch.state == STATE_OVER_RANGE) {
    display.setTextSize(2);
    display.setCursor(4, 28);
    display.println(F("OVER 0.5A"));
  } else {
    display.setTextSize(3);
    display.setCursor(0, 25);
    display.print(ch.finalVal, decimals);
    display.setTextSize(2);
    display.print(' ');
    display.println(unit);
  }

  display.display();
}

void processVoltage(MeterChannel &ch) {
  float tap = readPinAverage(ch);
  float volts = (tap * BASE_DIVIDER_RATIO) * ch.feedbackGain;
  updateDirectReading(ch, tap, VOLT_PROBE_MIN_TAP, volts, 0.001f, 1500.0f, 0.015f, 0.080f);

  Serial.print(F("[VOLT] State="));
  Serial.print((int)ch.state);
  Serial.print(F(" Val="));
  Serial.println(ch.finalVal, 3);

  drawMeterScreen("VOLT", ch, 2, "V");
}

void processCurrent(MeterChannel &ch) {
  float tap = readPinAverage(ch);
  float amps = ((CURR_SLOPE * tap) + CURR_OFFSET) * ch.feedbackGain;

  if (amps < CURR_MIN_AMPS) {
    amps = 0.0f;
  }

  updateDirectReading(ch, tap, CURR_PROBE_MIN_TAP, amps, CURR_MIN_AMPS, CURR_MAX_AMPS, 0.003f, 0.010f);

  Serial.print(F("[CURR 1mA-0.5A] State="));
  Serial.print((int)ch.state);
  Serial.print(F(" Val="));
  Serial.println(ch.finalVal, 4);

  drawMeterScreen("CURR", ch, 3, "A");
}

void setup() {
  Serial.begin(115200);
  pinMode(MODE_PIN, INPUT_PULLUP);
  Wire.begin(21, 22);

  if (!display.begin(SSD1306_SWITCHCAPVCC, 0x3C)) {
    Serial.println(F("OLED init failed"));
    while (1) delay(100);
  }

  if (!ads.begin()) {
    Serial.println(F("ADS1115 init failed"));
    display.clearDisplay();
    display.setTextSize(1);
    display.setTextColor(SSD1306_WHITE);
    display.setCursor(0, 24);
    display.println(F("ADS1115 Init Failed"));
    display.display();
    while (1) delay(100);
  }

  ads.setDataRate(RATE_ADS1115_250SPS);

  display.clearDisplay();
  display.setTextColor(SSD1306_WHITE);
  display.setTextSize(1);
  display.setCursor(0, 0);
  display.println(F("MODE: READY"));
  display.drawLine(0, 10, 128, 10, SSD1306_WHITE);
  display.setTextSize(3);
  display.setCursor(38, 26);
  display.println(F("OL"));
  display.display();
}

void loop() {
  static bool prevCurrentMode = (digitalRead(MODE_PIN) == LOW);
  bool isCurrentMode = (digitalRead(MODE_PIN) == LOW);

  if (isCurrentMode != prevCurrentMode) {
    resetChannel(voltCh);
    resetChannel(currCh);
    prevCurrentMode = isCurrentMode;
  }

  handleSerialCalibration(voltCh, currCh);

  if (isCurrentMode) {
    processCurrent(currCh);
  } else {
    processVoltage(voltCh);
  }

  delay(40);
}