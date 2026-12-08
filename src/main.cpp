#include <Arduino.h>
#include <LSM6DS3.h>
#include <Wire.h>
#include <mbed.h>
#include <math.h>
#include "ble_alerts.h"
#include "detector.h"

// Uncomment to stream CSV over USB Serial
#define RECORD_CSV

LSM6DS3 myIMU(I2C_MODE, 0x6A); // XIAO nRF52840 Sense onboard IMU

constexpr uint32_t SAMPLE_RATE_HZ   = 100;
constexpr uint32_t SAMPLE_PERIOD_US = 1000000 / SAMPLE_RATE_HZ; // 10,000 us
constexpr uint32_t SAMPLE_PERIOD_MS = 1000 / SAMPLE_RATE_HZ;    // 10 ms

constexpr size_t WINDOW_SIZE = 250; // 2.5s @ 100 Hz
constexpr size_t STEP_SIZE   = 125; // 1.25s hop (50% overlap)
constexpr size_t FFT_SIZE    = 256;

// LSM6DS3 Register & Scale Constants (±4g, ±500 dps)
constexpr uint8_t REG_CTRL3_C      = 0x12;
constexpr uint8_t REG_OUTX_L_G     = 0x22;
constexpr float   ACCEL_SCALE_G    = 4.0f / 32768.0f;   // 0.000122 g/LSB
constexpr float   GYRO_SCALE_DPS   = 0.0175f; // 17.50 mdps/LSB

struct ImuSample {
  uint32_t timestamp_ms;
  float ax, ay, az;
  float gx, gy, gz;
};

struct WindowFeatures {
  float meanMag_g;
  float rmsDynamic_g;
  float signalEnergy;
  float dominantFreq_Hz;
  float peakPower;
  bool  valid;
};

ImuSample ringBuffer[WINDOW_SIZE];
size_t writeIndex = 0;
size_t totalSamples = 0;
size_t samplesSinceLastEval = 0;

// Track errors across both 125-sample halves of the 250-sample overlapping window
uint32_t prevHalfErrors = 0;
uint32_t currHalfErrors = 0;

static inline int16_t toInt16(uint8_t low, uint8_t high) {
  return static_cast<int16_t>((static_cast<uint16_t>(high) << 8) | low);
}

bool pushSample(const ImuSample& sample) {
  ringBuffer[writeIndex] = sample;
  writeIndex = (writeIndex + 1) % WINDOW_SIZE;
  totalSamples++;
  samplesSinceLastEval++;

  if (totalSamples >= WINDOW_SIZE && samplesSinceLastEval >= STEP_SIZE) {
    samplesSinceLastEval = 0;
    return true;
  }
  return false;
}

ImuSample getWindowSample(size_t logicalIndex) {
  size_t physicalIndex = (writeIndex + logicalIndex) % WINDOW_SIZE;
  return ringBuffer[physicalIndex];
}

void computeFFT(float* vReal, float* vImag, size_t n) {
  size_t j = 0;
  for (size_t i = 0; i < n; i++) {
    if (i < j) {
      float tr = vReal[i]; vReal[i] = vReal[j]; vReal[j] = tr;
      float ti = vImag[i]; vImag[i] = vImag[j]; vImag[j] = ti;
    }
    size_t m = n >> 1;
    while (m >= 1 && j >= m) {
      j -= m;
      m >>= 1;
    }
    j += m;
  }

  for (size_t s = 1; s < n; s <<= 1) {
    size_t m = s << 1;
    float theta = -2.0f * PI / static_cast<float>(m);
    float wStepR = cosf(theta);
    float wStepI = sinf(theta);

    for (size_t k = 0; k < n; k += m) {
      float wR = 1.0f;
      float wI = 0.0f;
      for (size_t idx = 0; idx < s; idx++) {
        size_t even = k + idx;
        size_t odd  = even + s;

        float tR = wR * vReal[odd] - wI * vImag[odd];
        float tI = wR * vImag[odd] + wI * vReal[odd];

        vReal[odd]  = vReal[even] - tR;
        vImag[odd]  = vImag[even] - tI;
        vReal[even] += tR;
        vImag[even] += tI;

        float nextWR = wR * wStepR - wI * wStepI;
        wI = wR * wStepI + wI * wStepR;
        wR = nextWR;
      }
    }
  }
}

WindowFeatures extractFeatures(bool isWindowValid) {
  static float mag[WINDOW_SIZE];
  static float vReal[FFT_SIZE];
  static float vImag[FFT_SIZE];

  float sumMag = 0.0f;
  for (size_t i = 0; i < WINDOW_SIZE; i++) {
    ImuSample s = getWindowSample(i);
    mag[i] = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
    sumMag += mag[i];
  }
  float meanMag = sumMag / static_cast<float>(WINDOW_SIZE);

  float sumSqDynamic = 0.0f;
  for (size_t i = 0; i < WINDOW_SIZE; i++) {
    float dynamicMag = mag[i] - meanMag;
    sumSqDynamic += dynamicMag * dynamicMag;

    float hann = 0.5f * (1.0f - cosf((2.0f * PI * i) / (WINDOW_SIZE - 1)));
    vReal[i] = dynamicMag * hann;
    vImag[i] = 0.0f;
  }

  for (size_t i = WINDOW_SIZE; i < FFT_SIZE; i++) {
    vReal[i] = 0.0f;
    vImag[i] = 0.0f;
  }

  computeFFT(vReal, vImag, FFT_SIZE);

  size_t peakBin = 1;
  float maxSpecMag = 0.0f;
  for (size_t bin = 1; bin <= FFT_SIZE / 2; bin++) {
    float specMag = sqrtf(vReal[bin] * vReal[bin] + vImag[bin] * vImag[bin]);
    if (specMag > maxSpecMag) {
      maxSpecMag = specMag;
      peakBin = bin;
    }
  }

  WindowFeatures f;
  f.meanMag_g       = meanMag;
  f.signalEnergy    = sumSqDynamic / static_cast<float>(WINDOW_SIZE);
  f.rmsDynamic_g    = sqrtf(f.signalEnergy);
  f.dominantFreq_Hz = (static_cast<float>(peakBin) * SAMPLE_RATE_HZ) / static_cast<float>(FFT_SIZE);
  f.peakPower       = maxSpecMag;
  f.valid           = isWindowValid;
  return f;
}

// S4 detector + alert output
det::Detector detector;
BleAlerts phoneAlerts;

// Local alert (spec: on-device LED required). Red LED on until the cooldown ends.
void onSeizureAlert(uint32_t timestamp_ms) {
  digitalWrite(LED_RED, LOW);  // XIAO LEDs are active LOW
  phoneAlerts.record(timestamp_ms);
#ifdef RECORD_CSV
  if (Serial) { Serial.print("#ALERT,t_ms="); Serial.println(timestamp_ms); }
#endif
}

// Mbed Hardware Ticker Counter
mbed::Ticker sampleTicker;
volatile uint32_t isrTickCount = 0;
uint32_t processedTicks = 0;
uint32_t readErrors = 0;

void onSampleTick() {
  isrTickCount++;
}

bool readIMUBurst(uint32_t tickIndex, ImuSample& out) {
  uint8_t raw[12];
  // Single 12-byte I2C burst from OUTX_L_G (0x22) to OUTZ_H_A (0x2D)
  if (myIMU.readRegisterRegion(raw, REG_OUTX_L_G, 12) != IMU_SUCCESS) {
    return false;
  }

  out.timestamp_ms = tickIndex * SAMPLE_PERIOD_MS;
  out.gx = toInt16(raw[0],  raw[1])  * GYRO_SCALE_DPS;
  out.gy = toInt16(raw[2],  raw[3])  * GYRO_SCALE_DPS;
  out.gz = toInt16(raw[4],  raw[5])  * GYRO_SCALE_DPS;
  out.ax = toInt16(raw[6],  raw[7])  * ACCEL_SCALE_G;
  out.ay = toInt16(raw[8],  raw[9])  * ACCEL_SCALE_G;
  out.az = toInt16(raw[10], raw[11]) * ACCEL_SCALE_G;
  return true;
}

void setup() {
#ifdef RECORD_CSV
  Serial.begin(115200);
#endif
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  digitalWrite(LED_RED, HIGH);
  digitalWrite(LED_BLUE, HIGH);

  // Configure IMU settings BEFORE begin()
  myIMU.settings.accelEnabled    = 1;
  myIMU.settings.accelRange      = 4;   // ±4 g
  myIMU.settings.accelSampleRate = 104; // 104 Hz
  myIMU.settings.accelBandWidth  = 50;  // 50 Hz anti-aliasing filter
  myIMU.settings.gyroEnabled     = 1;
  myIMU.settings.gyroRange       = 500; // ±500 dps
  myIMU.settings.gyroSampleRate  = 104; // 104 Hz

  if (myIMU.begin() != 0) {
    while (1) {
      digitalWrite(LED_RED, !digitalRead(LED_RED));
      delay(200);
    }
  }

  Wire1.setClock(400000); // Fast-mode 400 kHz I2C

  // Enable Block Data Update (BDU, bit 6 of CTRL3_C) after begin()
  uint8_t ctrl3 = 0;
  myIMU.readRegister(&ctrl3, REG_CTRL3_C);
  ctrl3 |= (1 << 6);
  myIMU.writeRegister(REG_CTRL3_C, ctrl3);

  if (!phoneAlerts.begin()) {
#ifdef RECORD_CSV
    if (Serial) Serial.println("#BLE,start_failed");
#endif
  }
  sampleTicker.attach_us(&onSampleTick, SAMPLE_PERIOD_US);
}

void loop() {
  noInterrupts();
  uint32_t currentTicks = isrTickCount;
  interrupts();

  if (currentTicks != processedTicks) {
    uint32_t missed = currentTicks - processedTicks - 1;
    if (missed > 0) {
      currHalfErrors += missed;
    }
    processedTicks = currentTicks;

    ImuSample sample;
    if (!readIMUBurst(processedTicks, sample)) {
      readErrors++;
      currHalfErrors++;
      return;
    }

    // Before the first full 250-sample window completes, shift first-half errors at sample 125
    if (totalSamples == STEP_SIZE) {
      prevHalfErrors = currHalfErrors;
      currHalfErrors = 0;
    }

    bool windowReady = pushSample(sample);

#ifdef RECORD_CSV
    if (Serial) {
      Serial.print(sample.timestamp_ms); Serial.print(',');
      Serial.print(sample.ax, 4);        Serial.print(',');
      Serial.print(sample.ay, 4);        Serial.print(',');
      Serial.print(sample.az, 4);        Serial.print(',');
      Serial.print(sample.gx, 2);        Serial.print(',');
      Serial.print(sample.gy, 2);        Serial.print(',');
      Serial.println(sample.gz, 2);
    }
#endif

    if (windowReady) {
      digitalWrite(LED_BLUE, !digitalRead(LED_BLUE));

      uint32_t tStart = micros();
      bool isValid = (prevHalfErrors == 0 && currHalfErrors == 0);
      WindowFeatures feat = extractFeatures(isValid);
      det::Event ev = detector.update(feat.valid, feat.rmsDynamic_g, feat.dominantFreq_Hz);
      if (ev == det::Event::Alert) onSeizureAlert(sample.timestamp_ms);
      if (detector.state() == det::State::Normal) digitalWrite(LED_RED, HIGH);  // alert LED off after cooldown
      uint32_t execUs = micros() - tStart;

      // Current 125-sample hop becomes the previous half for the next overlapping window
      prevHalfErrors = currHalfErrors;
      currHalfErrors = 0;

#ifdef RECORD_CSV
      if (Serial) {
        Serial.print("#FEAT,valid=");   Serial.print(feat.valid ? 1 : 0);
        Serial.print(",mean_g=");        Serial.print(feat.meanMag_g, 4);
        Serial.print(",energy=");        Serial.print(feat.signalEnergy, 5);
        Serial.print(",rms_g=");         Serial.print(feat.rmsDynamic_g, 4);
        Serial.print(",dom_hz=");        Serial.print(feat.dominantFreq_Hz, 2);
        Serial.print(",peak_mag=");      Serial.print(feat.peakPower, 2);
        Serial.print(",read_err=");      Serial.print(readErrors);
        Serial.print(",state=");         Serial.print(det::stateName(detector.state()));
        Serial.print(",count=");         Serial.print(detector.count());
        Serial.print(",calc_us=");       Serial.println(execUs);
      }
#endif
    }
  } else {
    // Service the radio between samples, including when no phone is connected.
    phoneAlerts.poll();
  }
}
