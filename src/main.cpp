#include <Arduino.h>
#include <LSM6DS3.h>
#include <Wire.h>
#include <mbed.h>


// Hardware & Sampling Configuration
LSM6DS3 myIMU(I2C_MODE, 0x6A); // XIAO nRF52840 Sense onboard IMU address

constexpr uint32_t SAMPLE_RATE_HZ   = 100;
constexpr uint32_t SAMPLE_PERIOD_US = 1000000 / SAMPLE_RATE_HZ; // 10,000 us (10 ms)

// SynapSense spec: 2-5 second overlapping windows
// 250 samples @ 100 Hz = 2.5s window; step of 125 samples = 50% overlap (1.25s)
constexpr size_t WINDOW_SIZE = 250;
constexpr size_t STEP_SIZE   = 125;

// Step 4: Ring Buffer (2.5s Sliding Window)
struct ImuSample {
  uint32_t timestamp_ms;
  float ax, ay, az; // Linear acceleration (g)
  float gx, gy, gz; // Angular velocity (dps)
};

ImuSample ringBuffer[WINDOW_SIZE];
size_t writeIndex = 0;
size_t totalSamples = 0;
size_t samplesSinceLastEval = 0;

// Returns true when the buffer is primed AND a new overlapping step is ready
bool pushSample(const ImuSample& sample) {
  ringBuffer[writeIndex] = sample;
  writeIndex = (writeIndex + 1) % WINDOW_SIZE;

  if (totalSamples < WINDOW_SIZE) {
    totalSamples++;
  }
  samplesSinceLastEval++;

  if (totalSamples == WINDOW_SIZE && samplesSinceLastEval >= STEP_SIZE) {
    samplesSinceLastEval = 0;
    return true;
  }
  return false;
}

// Helper to read samples in chronological order (oldest = 0, newest = WINDOW_SIZE - 1)
ImuSample getWindowSample(size_t logicalIndex) {
  size_t physicalIndex = (writeIndex + logicalIndex) % WINDOW_SIZE;
  return ringBuffer[physicalIndex];
}

// Step 3: Mbed Hardware Ticker Flag
mbed::Ticker sampleTicker;
volatile bool sampleTimerFlag = false;

void onSampleTick() {
  sampleTimerFlag = true;
}

void setupSampleTimer() {
  sampleTicker.attach_us(&onSampleTick, SAMPLE_PERIOD_US);
}

// Step 2: LSM6DS3 IMU Read
ImuSample readIMU() {
  ImuSample s;
  s.timestamp_ms = millis();
  s.ax = myIMU.readFloatAccelX();
  s.ay = myIMU.readFloatAccelY();
  s.az = myIMU.readFloatAccelZ();
  s.gx = myIMU.readFloatGyroX();
  s.gy = myIMU.readFloatGyroY();
  s.gz = myIMU.readFloatGyroZ();
  return s;
}

// Setup & Main Loop
void setup() {
  Serial.begin(115200);
  pinMode(LED_RED, OUTPUT);
  pinMode(LED_BLUE, OUTPUT);
  digitalWrite(LED_RED, HIGH);  // XIAO LEDs are active-LOW (HIGH = off)
  digitalWrite(LED_BLUE, HIGH);

  if (myIMU.begin() != 0) {
    // Blink red rapidly if IMU initialization fails
    while (1) {
      digitalWrite(LED_RED, !digitalRead(LED_RED));
      delay(200);
    }
  }

  setupSampleTimer();
}

void loop() {
  if (sampleTimerFlag) {
    sampleTimerFlag = false;

    ImuSample sample = readIMU();
    bool windowReady = pushSample(sample);

    // Output CSV line for Python capture script: t,ax,ay,az,gx,gy,gz
    Serial.print(sample.timestamp_ms); Serial.print(',');
    Serial.print(sample.ax, 4);        Serial.print(',');
    Serial.print(sample.ay, 4);        Serial.print(',');
    Serial.print(sample.az, 4);        Serial.print(',');
    Serial.print(sample.gx, 2);        Serial.print(',');
    Serial.print(sample.gy, 2);        Serial.print(',');
    Serial.println(sample.gz, 2);

    if (windowReady) {
      // Toggle blue LED every 1.25s once the 2.5s sliding window is active
      digitalWrite(LED_BLUE, !digitalRead(LED_BLUE));

      // TODO (Step 5): Run feature extraction (magnitude, energy, dominant freq)
      // using getWindowSample(0 ... WINDOW_SIZE - 1)
    }
  }
}
