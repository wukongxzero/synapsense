#include <Arduino.h>
#include <Wire.h>          // Uncomment for I2C IMUs (e.g., MPU6050, BMI270, LSM6DS3)

//add imu sample here 
struct ImuSample {
  uint32_t timestamp_ms;
  float ax, ay, az;
  float gx, gy, gz;
};

constexpr size_t BUFFER_SIZE = 128; // Adjust to your analysis window size
ImuSample ringBuffer[BUFFER_SIZE];
size_t writeIndex = 0;
size_t sampleCount = 0;

// Returns true when a full window of samples has been collected
bool pushSample(const ImuSample& sample) {
  ringBuffer[writeIndex] = sample;
  writeIndex = (writeIndex + 1) % BUFFER_SIZE; // Wrap around

  if (sampleCount < BUFFER_SIZE) {
    sampleCount++;
  }
  return (sampleCount == BUFFER_SIZE);
}
//timer flag set 
volatile bool sampleTimerFlag = false;
constexpr uint32_t SAMPLE_INTERVAL_US = 10000; // 100 Hz (10,000 us)

// Hardware timer ISR (or fallback millis/micros check)
// On ESP32 / NRF52 / RP2040, attach your hardware timer callback here:
void onSampleTimer() {
  sampleTimerFlag = true;
}

// ==========================================
// 3. IMU Read Wrapper (Step 2)
// ==========================================
bool initIMU() {
  // TODO: Call your IMU .begin() here
  return true;
}

ImuSample readIMU() {
  ImuSample s;
  s.timestamp_ms = millis();
  // TODO: Replace dummy values with your library's accel/gyro getters
  s.ax = 0.0f; s.ay = 0.0f; s.az = 9.81f;
  s.gx = 0.0f; s.gy = 0.0f; s.gz = 0.0f;
  return s;
}

// ==========================================
// Setup & Main Loop
// ==========================================
uint32_t lastMicros = 0; // Fallback timer if hardware timer isn't wired up yet

void setup() {
  Serial.begin(115200);
  pinMode(LED_RED, OUTPUT);

  if (!initIMU()) {
    Serial.println("IMU init failed!");
    while (1) { delay(100); }
  }

  // TODO: Start your board's hardware timer to call onSampleTimer() every 10ms
}

void loop() {
  // Software fallback so this compiles & runs identically until HW timer is set
  uint32_t now = micros();
  //polled software timer
  if (now - lastMicros >= SAMPLE_INTERVAL_US) {
    lastMicros = now;
    onSampleTimer();
  }

  // Only read the IMU when the timer flag fires
  if (sampleTimerFlag) {
    sampleTimerFlag = false;

    ImuSample latest = readIMU();
    bool windowFull = pushSample(latest);

    if (windowFull) {
      // Toggle LED each time a full window is ready (or stream over Serial)
      digitalWrite(LED_RED, !digitalRead(LED_RED));
      
      // Optional: reset sampleCount = 0 if you want non-overlapping windows
      // Leave it at BUFFER_SIZE if you want a sliding window!
    }
  }
}
