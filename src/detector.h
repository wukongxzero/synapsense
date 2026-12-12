// detector.h - S4: two-stage seizure detector (candidate -> confirm -> alert -> cooldown).
// Pure C++ (no Arduino includes) so it runs in the native unit tests too.
//
// Input: one feature set per 250-sample window at 104 Hz (~2.4 s, a new window every ~1.2 s).
// Stage 1, candidate (spec l.183): the window moves hard AND rhythmically in the seizure band.
// Stage 2, confirm   (spec l.184): the candidate persists for CONFIRM_WINDOWS windows in a row.
// Then one alert, then a cooldown so one event = one alert.
//
// All thresholds are STARTING VALUES: tune them from the recorded S2 CSVs (rest, walking, typing,
// brushing teeth, hard rhythmic shaking) so shaking separates from everything else.
#pragma once
#include <cstdint>

namespace det {

// ---- tunables -----------------------------------------------------------------------------------
constexpr float RMS_ON_G        = 0.40f;  // enter: dynamic accel RMS above this (g). Tuned 12-12 from logs/: negatives in-band max 0.34 g (walking), shaking 0.5-0.9 g
constexpr float RMS_OFF_G       = 0.27f;  // stay: hysteresis, ~2/3 of RMS_ON_G
constexpr float BAND_LO_HZ      = 2.5f;   // rhythmic band (vault: ~3-6 Hz; widened by one 0.39 Hz bin each side)
constexpr float BAND_HI_HZ      = 6.5f;
constexpr float GYRO_ON_DPS     = 80.0f;  // and the wrist must rotate: mean |angular rate| (dps). Tuned 12-12:
                                          // every shaking candidate window >= 110 dps; rejects rotation-free
                                          // vibration (spec §5 multi-feature confirmation)
constexpr uint8_t CONFIRM_WINDOWS  = 3;   // 3 in a row ~ 2.4 + 2 x 1.2 = 4.8 s of shaking before the alert
constexpr uint8_t COOLDOWN_WINDOWS = 24;  // 24 x 1.2 s ~ 29 s quiet time after an alert

enum class State : uint8_t { Normal, Suspect, Alert, Cooldown };
enum class Event : uint8_t { None, Alert };

inline const char* stateName(State s) {
  switch (s) {
    case State::Normal:   return "normal";
    case State::Suspect:  return "suspect";
    case State::Alert:    return "alert";
    case State::Cooldown: return "cooldown";
  }
  return "?";
}

class Detector {
 public:
  // Call once per window. valid = no missed ticks / read errors in the window.
  Event update(bool valid, float rmsDynamic_g, float dominantFreq_Hz, float gyroMean_dps) {
    // A window with gaps gives no evidence either way: hold the state, don't count it.
    if (!valid) return Event::None;

    const bool inBand = dominantFreq_Hz >= BAND_LO_HZ && dominantFreq_Hz <= BAND_HI_HZ;
    // Hysteresis: once suspecting, the lower threshold keeps the count going.
    const float rmsThreshold = (state_ == State::Normal) ? RMS_ON_G : RMS_OFF_G;
    const bool rotating = gyroMean_dps >= GYRO_ON_DPS;
    const bool candidate = inBand && rmsDynamic_g > rmsThreshold && rotating;

    switch (state_) {
      case State::Normal:
        if (candidate) { state_ = State::Suspect; count_ = 1; }
        break;

      case State::Suspect:
        if (!candidate) { state_ = State::Normal; count_ = 0; break; }
        if (++count_ >= CONFIRM_WINDOWS) {
          state_ = State::Alert;
          ++alerts_;
          return Event::Alert;  // fire exactly once, on the transition
        }
        break;

      case State::Alert:  // the window after the alert starts the cooldown
        state_ = State::Cooldown;
        count_ = 0;
        releaseSeen_ = false;
        // Evaluate this first valid post-alert window as a cooldown window.
        // fall through
      case State::Cooldown:
        if (!candidate) releaseSeen_ = true;
        if (count_ < COOLDOWN_WINDOWS) ++count_;
        if (count_ == COOLDOWN_WINDOWS && releaseSeen_) {
          state_ = State::Normal;
          count_ = 0;
        }
        break;
    }
    return Event::None;
  }

  State state() const { return state_; }
  uint8_t count() const { return count_; }
  uint32_t alerts() const { return alerts_; }
  void reset() { state_ = State::Normal; count_ = 0; }

 private:
  State state_ = State::Normal;
  uint8_t count_ = 0;
  bool releaseSeen_ = false;
  uint32_t alerts_ = 0;
};

}  // namespace det
