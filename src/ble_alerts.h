#pragma once

#include <ArduinoBLE.h>
#include <cstdint>
#include <cstdio>

class BleAlerts {
 public:
  bool begin() {
    if (!BLE.begin()) return false;

    BLE.setLocalName("SynapSense");
    BLE.setAdvertisedService(service_);
    service_.addCharacteristic(alert_);
    BLE.addService(service_);
    alert_.writeValue("READY");
    running_ = BLE.advertise();
    return running_;
  }

  void record(uint32_t timestampMs) {
    // While a phone is offline, retain the most recent event with its original time.
    std::snprintf(pending_, sizeof(pending_), "ALERT,%lu", static_cast<unsigned long>(timestampMs));
    // With no subscriber, also store it as the characteristic value so a plain read shows the
    // latest alert (some phones fail to subscribe). Subscribers still get it once, from poll().
    if (running_ && !alert_.subscribed()) alert_.writeValue(pending_);
  }

  void poll() {
    if (!running_) return;
    BLE.poll();
    if (pending_[0] && alert_.subscribed() && alert_.writeValue(pending_) > 0) {
      pending_[0] = '\0';
    }
  }

 private:
  char pending_[sizeof("ALERT,4294967295")] = {};
  BLEService service_{"a81c0001-8a38-4de4-9770-0ac1aab72d9b"};
  BLECharacteristic alert_{"a81c0002-8a38-4de4-9770-0ac1aab72d9b",
                           BLERead | BLENotify, sizeof(pending_) - 1};
  bool running_ = false;
};
