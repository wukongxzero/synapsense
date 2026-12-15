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

// The IMU samples itself at 104 Hz into its hardware FIFO; the MCU only collects them.
constexpr uint32_t SAMPLE_RATE_HZ   = 104;    // IMU ODR = true sample rate (used for FFT bins + timestamps)
constexpr uint32_t DRAIN_PERIOD_US  = 10000;  // ticker: check the FIFO every 10 ms (timing is not critical)

constexpr size_t WINDOW_SIZE = 250; // ~2.4 s @ 104 Hz
constexpr size_t STEP_SIZE   = 125; // ~1.2 s hop (50% overlap)
constexpr size_t FFT_SIZE    = 256;
constexpr float kPi = 3.14159265f;
// Dominant-frequency search starts here: the lowest bins hold slow arm motion and the on/off
// envelope of a shake (and clipping), which otherwise win as "0.41 Hz" during violent shaking.
constexpr float  MIN_PEAK_HZ  = 1.5f;
constexpr size_t MIN_PEAK_BIN = static_cast<size_t>((MIN_PEAK_HZ * FFT_SIZE) / SAMPLE_RATE_HZ + 0.999f);  // = 4 (1.625 Hz)
static float hannTable[WINDOW_SIZE];
constexpr uint32_t MAX_GAPS_PER_WINDOW = 3;   // <=3 of 250 samples missing (~1%) still counts as valid



// LSM6DS3 Register & Scale Constants (±8g, ±500 dps)
constexpr uint8_t REG_CTRL3_C      = 0x12;
constexpr uint8_t REG_OUTX_L_G     = 0x22;
// ±8 g: hard shaking reached 3.47 g on one axis in the 12-12 recordings, too close to ±4 g.
constexpr float   ACCEL_RANGE_G    = 8.0f;
constexpr float   ACCEL_SCALE_G    = 0.000244f;  // 0.244 mg/LSB at ±8 g (datasheet)
constexpr float   ACCEL_CLIP_G     = 0.98f * ACCEL_RANGE_G;  // an axis at/above this = saturated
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
  float gyroMean_dps;     // mean |angular rate| over the window (rotation, spec §2/§5)
  uint32_t clipped;       // samples with an accel axis at the range limit (sensor-quality flag)
  char  dominantAxis;     // ★ C: 'x', 'y', or 'z'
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
    float theta = -2.0f * kPi / static_cast<float>(m);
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
  float sumGyro = 0.0f;
  uint32_t clipped = 0;

  // ★ A1: per-axis running totals
  float sumX = 0.0f, sumSqX = 0.0f;
  float sumY = 0.0f, sumSqY = 0.0f;
  float sumZ = 0.0f, sumSqZ = 0.0f;

  for (size_t i = 0; i < WINDOW_SIZE; i++) {
    ImuSample s = getWindowSample(i);
    mag[i] = sqrtf(s.ax * s.ax + s.ay * s.ay + s.az * s.az);
    sumMag += mag[i];
    sumGyro += sqrtf(s.gx * s.gx + s.gy * s.gy + s.gz * s.gz);
    if (fabsf(s.ax) >= ACCEL_CLIP_G || fabsf(s.ay) >= ACCEL_CLIP_G || fabsf(s.az) >= ACCEL_CLIP_G) clipped++;

    // ★ A2: accumulate ax, ay, az into running totals
    sumX += s.ax;
    sumSqX += s.ax * s.ax;
    sumY += s.ay;
    sumSqY += s.ay * s.ay;
    sumZ += s.az;
    sumSqZ += s.az * s.az;
  }

  const float invN = 1.0f / static_cast<float>(WINDOW_SIZE);
  float meanMag = sumMag * invN;

  // ★ A3: compute variance per axis and pick the largest
  float meanX = sumX * invN;
  float meanY = sumY * invN;
  float meanZ = sumZ * invN;

  float varX = (sumSqX * invN) - (meanX * meanX);
  float varY = (sumSqY * invN) - (meanY * meanY);
  float varZ = (sumSqZ * invN) - (meanZ * meanZ);

  char dominantAxis = 'x';
  float maxVar = varX;
  float dominantMean = meanX;

  if (varY > maxVar) {
    maxVar = varY;
    dominantAxis = 'y';
    dominantMean = meanY;
  }
  if (varZ > maxVar) {
    maxVar = varZ;
    dominantAxis = 'z';
    dominantMean = meanZ;
  }

  float sumSqDynamic = 0.0f;
  for (size_t i = 0; i < WINDOW_SIZE; i++) {
    float dynamicMag = mag[i] - meanMag;
    sumSqDynamic += dynamicMag * dynamicMag;

    // ★ B: re-fetch sample and feed chosen axis minus its mean into FFT
    ImuSample s = getWindowSample(i);
    float axisVal = (dominantAxis == 'x') ? s.ax :
                    (dominantAxis == 'y') ? s.ay : s.az;

    float hann = hannTable[i];
    vReal[i] = (axisVal - dominantMean) * hann;
    vImag[i] = 0.0f;
  }

  for (size_t i = WINDOW_SIZE; i < FFT_SIZE; i++) {
    vReal[i] = 0.0f;
    vImag[i] = 0.0f;
  }

  computeFFT(vReal, vImag, FFT_SIZE);

  size_t peakBin = MIN_PEAK_BIN;
  float maxSpecMag = 0.0f;
  for (size_t bin = MIN_PEAK_BIN; bin <= FFT_SIZE / 2; bin++) {
    float specMag = sqrtf(vReal[bin] * vReal[bin] + vImag[bin] * vImag[bin]);
    if (specMag > maxSpecMag) {
      maxSpecMag = specMag;
      peakBin = bin;
    }
  }

  WindowFeatures f;
  f.meanMag_g       = meanMag;
  f.signalEnergy    = sumSqDynamic * invN;
  f.rmsDynamic_g    = sqrtf(f.signalEnergy);
  f.dominantFreq_Hz = (static_cast<float>(peakBin) * SAMPLE_RATE_HZ) / static_cast<float>(FFT_SIZE);
  f.peakPower       = maxSpecMag;
  f.gyroMean_dps    = sumGyro * invN;
  f.clipped         = clipped;
  f.dominantAxis    = dominantAxis;   // ★ C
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

// The ticker ISR only counts and wakes loop(). While loop() is blocked on the flag the RTOS
// runs the BLE/USB threads or its idle thread, which puts the CPU to sleep (WFI) until the
// next interrupt: no busy-waiting between 10 ms ticks.
rtos::EventFlags tickFlag;
constexpr uint32_t TICK_FLAG = 1;

void onSampleTick() {
  isrTickCount++;
  tickFlag.set(TICK_FLAG);  // ISR-safe
}

// Share of time loop() spent blocked waiting for the next tick (reset each report).
uint32_t blockedUs = 0, statsStartUs = 0;
uint32_t blockedPct() {
  uint32_t now = micros(), span = now - statsStartUs;
  uint32_t pct = span ? static_cast<uint32_t>((100ULL * blockedUs) / span) : 0;
  blockedUs = 0; statsStartUs = now;
  return pct;
}

// ---- IMU hardware FIFO ---------------------------------------------------------------------
// The LSM6DS3 writes every sample (gx gy gz ax ay az, six 16-bit words) into its own 4 KB FIFO
// at 104 Hz. The MCU drains it whenever it gets around to it, so a slow BLE.poll() or feature
// calculation delays samples but never loses them (FIFO holds ~3 s of data).
// Not using the library's fifoBegin(): it hard-codes FIFO_CTRL4 = 0x09, which adds extra datasets.
constexpr uint8_t  REG_FIFO_CTRL3   = 0x08;
constexpr uint8_t  REG_FIFO_CTRL4   = 0x09;
constexpr uint8_t  REG_FIFO_CTRL5   = 0x0A;
constexpr uint8_t  REG_FIFO_STATUS1 = 0x3A;  // STATUS1..4 read as one 4-byte burst
constexpr uint8_t  REG_FIFO_DATA_L  = 0x3E;  // FIFO output word (L at 0x3E, H at 0x3F)
constexpr uint16_t WORDS_PER_SAMPLE = 6;
constexpr uint32_t MAX_SAMPLES_PER_DRAIN = 16;  // bound one pass so BLE still gets serviced

uint32_t sampleIndex  = 0;  // samples taken from the FIFO since boot (timestamp = index / 104 Hz)
uint32_t fifoOverruns = 0;

bool fifoStart() {
  // Bypass mode first: empties the FIFO.
  if (myIMU.writeRegister(REG_FIFO_CTRL5, 0x00) != IMU_SUCCESS) return false;
  myIMU.writeRegister(REG_FIFO_CTRL3, 0x09);  // DEC_FIFO_GYRO = 001, DEC_FIFO_XL = 001: both, no decimation
  myIMU.writeRegister(REG_FIFO_CTRL4, 0x00);  // no 3rd/4th dataset
  // ODR_FIFO = 0100 (104 Hz) << 3 | FIFO_MODE = 110 (continuous: newest data overwrites oldest)
  return myIMU.writeRegister(REG_FIFO_CTRL5, 0x26) == IMU_SUCCESS;
}

bool readFifoWord(int16_t& w) {
  uint8_t b[2];
  if (myIMU.readRegisterRegion(b, REG_FIFO_DATA_L, 2) != IMU_SUCCESS) return false;
  w = toInt16(b[0], b[1]);
  return true;
}

// Fixed-point text for the CSV (same output as Serial.print(x, decimals); no float printf needed).
static char* putFixed(char* p, float x, int decimals) {
  const int32_t scale = (decimals == 4) ? 10000 : 100;
  int32_t v = static_cast<int32_t>(lroundf(x * scale));
  if (v < 0) { *p++ = '-'; v = -v; }
  return p + sprintf(p, (decimals == 4) ? "%ld.%04ld" : "%ld.%02ld",
                     static_cast<long>(v / scale), static_cast<long>(v % scale));
}

void handleSample(const ImuSample& sample);

// Called every 10 ms: hand every complete sample waiting in the FIFO to handleSample().
void drainFifo() {
  uint8_t st[4];
  if (myIMU.readRegisterRegion(st, REG_FIFO_STATUS1, 4) != IMU_SUCCESS) { readErrors++; return; }
  uint16_t words   = st[0] | ((st[1] & 0x0F) << 8);  // DIFF_FIFO: unread 16-bit words
  bool     overrun = st[1] & 0x40;                   // OVER_RUN: FIFO filled up, samples were lost
  uint16_t pattern = st[2] | ((st[3] & 0x03) << 8);  // FIFO_PATTERN: next word's slot (0 = gx)

  if (overrun) {                       // lost data: restart clean and invalidate the current window
    fifoOverruns++;
    currHalfErrors += STEP_SIZE;
    fifoStart();
    return;
  }

  // Re-align to a sample boundary (only needed if an earlier read failed halfway through a sample).
  while (pattern != 0 && words > 0) {
    int16_t junk;
    if (!readFifoWord(junk)) { readErrors++; currHalfErrors++; return; }
    pattern = (pattern + 1) % WORDS_PER_SAMPLE;
    words--;
  }

  uint32_t n = words / WORDS_PER_SAMPLE;
  if (n > MAX_SAMPLES_PER_DRAIN) n = MAX_SAMPLES_PER_DRAIN;  // the rest waits safely in the FIFO
  for (uint32_t k = 0; k < n; k++) {
    // One 12-byte burst per sample: the FIFO read address wraps 0x3F -> 0x3E, so consecutive
    // bytes are consecutive FIFO words (6 I2C transactions per sample was too slow on mbed).
    uint8_t raw[2 * WORDS_PER_SAMPLE];
    if (myIMU.readRegisterRegion(raw, REG_FIFO_DATA_L, sizeof(raw)) != IMU_SUCCESS) {
      readErrors++; currHalfErrors++; return;  // realigned next pass
    }
    int16_t w[WORDS_PER_SAMPLE];
    for (uint16_t j = 0; j < WORDS_PER_SAMPLE; j++) w[j] = toInt16(raw[2 * j], raw[2 * j + 1]);
    ImuSample s;
    s.timestamp_ms = static_cast<uint32_t>((static_cast<uint64_t>(sampleIndex++) * 1000) / SAMPLE_RATE_HZ);
    s.gx = w[0] * GYRO_SCALE_DPS;
    s.gy = w[1] * GYRO_SCALE_DPS;
    s.gz = w[2] * GYRO_SCALE_DPS;
    s.ax = w[3] * ACCEL_SCALE_G;
    s.ay = w[4] * ACCEL_SCALE_G;
    s.az = w[5] * ACCEL_SCALE_G;
    handleSample(s);
  }
}

void setup() {
#ifdef RECORD_CSV
  Serial.begin(115200);
#endif
  delay(1000);  // let the IMU finish powering up first: without it some boards never start the FIFO
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  digitalWrite(LED_RED, HIGH); //switching it off //depends on which pin you are connecting to 
  digitalWrite(LED_BLUE, HIGH); 


  // Configure IMU settings BEFORE begin()
  myIMU.settings.accelEnabled    = 1;
  myIMU.settings.accelRange      = 8;   // ±8 g
  myIMU.settings.accelSampleRate = 104; // 104 Hz
  myIMU.settings.accelBandWidth  = 50;  // 50 Hz anti-aliasing filter
  myIMU.settings.gyroEnabled     = 1;
  myIMU.settings.gyroRange       = 500; // ±500 dps
  myIMU.settings.gyroSampleRate  = 104; // 104 Hz

  if (myIMU.begin() != 0) {
#ifdef RECORD_CSV
    if (Serial) Serial.println("#ERR,imu_begin_failed");  // unplug 10 s if the IMU is wedged
#endif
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

  if (!fifoStart()) {
#ifdef RECORD_CSV
    if (Serial) Serial.println("#ERR,fifo_start_failed");
#endif
  }

  if (!phoneAlerts.begin()) {
#ifdef RECORD_CSV
    if (Serial) Serial.println("#BLE,start_failed");
#endif
  }
  for(size_t i = 0; i<WINDOW_SIZE;i++){
  hannTable[i] = 0.5f * (1.0f - cosf((2.0f * kPi * i) / (WINDOW_SIZE - 1)));  }
  statsStartUs = micros();
  sampleTicker.attach(&onSampleTick, std::chrono::microseconds(DRAIN_PERIOD_US));
}

void loop() {
  uint32_t t0 = micros();
  tickFlag.wait_any(TICK_FLAG);  // block (CPU sleeps) until the 10 ms ticker fires
  blockedUs += micros() - t0;

  noInterrupts();
  uint32_t currentTicks = isrTickCount;
  interrupts();

  if (currentTicks != processedTicks) {
    processedTicks = currentTicks;  // a late or skipped tick is harmless: the FIFO kept the samples
    drainFifo();
  }
  phoneAlerts.poll();  // service the radio once per tick, including when no phone is connected
}

// One IMU sample: ring buffer, CSV, and (every STEP_SIZE samples) features + detector.
void handleSample(const ImuSample& sample) {
  {
    // Before the first full 250-sample window completes, shift first-half errors at sample 125
    if (totalSamples == STEP_SIZE) {
      prevHalfErrors = currHalfErrors;
      currHalfErrors = 0;
    }

    bool windowReady = pushSample(sample);

#ifdef RECORD_CSV
    if (Serial) {
      // Whole line in one buffer, one Serial.write: 7 separate prints per sample (~1 USB frame
      // each) made the loop slower than the 104 Hz IMU and the FIFO overflowed.
      char line[96];
      char* p = line + sprintf(line, "%lu,", static_cast<unsigned long>(sample.timestamp_ms));
      p = putFixed(p, sample.ax, 4); *p++ = ',';
      p = putFixed(p, sample.ay, 4); *p++ = ',';
      p = putFixed(p, sample.az, 4); *p++ = ',';
      p = putFixed(p, sample.gx, 2); *p++ = ',';
      p = putFixed(p, sample.gy, 2); *p++ = ',';
      p = putFixed(p, sample.gz, 2); *p++ = '\r'; *p++ = '\n';
      Serial.write(reinterpret_cast<const uint8_t*>(line), p - line);
    }
#endif

    if (windowReady) {
      digitalWrite(LED_BLUE, !digitalRead(LED_BLUE));

      uint32_t tStart = micros();
      uint32_t windowGaps = prevHalfErrors + currHalfErrors; //missed and failed samples 
      bool isValid = (windowGaps <= MAX_GAPS_PER_WINDOW);
      WindowFeatures feat = extractFeatures(isValid);
      det::Event ev = detector.update(feat.valid, feat.rmsDynamic_g, feat.dominantFreq_Hz, feat.gyroMean_dps);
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
        Serial.print(",gaps=");          Serial.print(windowGaps);
        Serial.print(",gyro_dps=");      Serial.print(feat.gyroMean_dps, 1); 
        Serial.print(",clip=");          Serial.print(feat.clipped);
        Serial.print(",axis=");  Serial.print(feat.dominantAxis); // ★ 
        Serial.print(",blocked_pct=");   Serial.print(blockedPct());
        Serial.print(",state=");         Serial.print(det::stateName(detector.state()));
        Serial.print(",count=");         Serial.print(detector.count());
        Serial.print(",calc_us=");       Serial.println(execUs);
      }
#endif
    }
  }
}
