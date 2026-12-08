#pragma once

#include <cstring>
#include <string>

enum { BLERead = 0x02, BLENotify = 0x10 };

struct BLECharacteristic {
  BLECharacteristic(const char*, int properties, int capacity) : properties(properties), capacity(capacity) {}

  bool subscribed() const { return notifyEnabled; }
  int writeValue(const char* text) {
    const int length = static_cast<int>(std::strlen(text));
    if (!acceptWrites || length > capacity) return 0;
    value = text;
    if (notifyEnabled) ++notifications;
    return length;
  }

  int properties, capacity;
  bool notifyEnabled = false, acceptWrites = true;
  int notifications = 0;
  std::string value;
};

struct BLEService {
  explicit BLEService(const char*) {}
  void addCharacteristic(BLECharacteristic& c) { characteristic = &c; }
  BLECharacteristic* characteristic = nullptr;
};

struct FakeRadio {
  bool begin() { return available; }
  void setLocalName(const char* name) { localName = name; }
  void setAdvertisedService(BLEService& s) { advertised = &s; }
  void addService(BLEService& s) { registered = &s; }
  bool advertise() { return registered && registered == advertised; }
  void poll() { ++polls; }

  bool available = true;
  int polls = 0;
  std::string localName;
  BLEService* registered = nullptr;
  BLEService* advertised = nullptr;
};

static FakeRadio BLE;
