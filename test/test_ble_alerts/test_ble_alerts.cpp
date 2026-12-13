#include <unity.h>
#include "../../src/ble_alerts.h"

void setUp() { BLE = FakeRadio{}; }
void tearDown() {}

void test_subscribed_phone_gets_one_message_per_event() {
  BleAlerts alerts;
  TEST_ASSERT_TRUE(alerts.begin());
  TEST_ASSERT_EQUAL_STRING("SynapSense", BLE.localName.c_str());
  auto& characteristic = *BLE.registered->characteristic;
  TEST_ASSERT_EQUAL(BLERead | BLENotify, characteristic.properties);
  TEST_ASSERT_EQUAL_STRING("READY", characteristic.value.c_str());
  characteristic.notifyEnabled = true;
  alerts.poll();
  TEST_ASSERT_EQUAL(0, characteristic.notifications);

  alerts.record(6250);
  alerts.poll();
  alerts.poll();
  TEST_ASSERT_EQUAL(1, characteristic.notifications);
  TEST_ASSERT_EQUAL_STRING("ALERT,6250", characteristic.value.c_str());
  alerts.record(45000);
  alerts.poll();
  TEST_ASSERT_EQUAL(2, characteristic.notifications);
  TEST_ASSERT_EQUAL_STRING("ALERT,45000", characteristic.value.c_str());
}

void test_subscription_delivers_only_the_latest_unsent_event() {
  BleAlerts alerts;
  TEST_ASSERT_TRUE(alerts.begin());
  auto& characteristic = *BLE.registered->characteristic;
  alerts.record(1000);
  alerts.poll();
  alerts.record(UINT32_MAX);
  alerts.poll();
  TEST_ASSERT_EQUAL(0, characteristic.notifications);
  characteristic.notifyEnabled = true;
  alerts.poll();
  TEST_ASSERT_EQUAL_STRING("ALERT,4294967295", characteristic.value.c_str());
  characteristic.notifyEnabled = false;
  alerts.poll();
  characteristic.notifyEnabled = true;
  alerts.poll();
  TEST_ASSERT_EQUAL(1, characteristic.notifications);
}

void test_unsuccessful_write_retries_without_duplicating_the_event() {
  BleAlerts alerts;
  TEST_ASSERT_TRUE(alerts.begin());
  auto& characteristic = *BLE.registered->characteristic;
  characteristic.notifyEnabled = true;
  characteristic.acceptWrites = false;
  alerts.record(0);
  alerts.poll();
  TEST_ASSERT_EQUAL(0, characteristic.notifications);
  characteristic.acceptWrites = true;
  alerts.poll();
  alerts.poll();
  TEST_ASSERT_EQUAL(1, characteristic.notifications);
  TEST_ASSERT_EQUAL_STRING("ALERT,0", characteristic.value.c_str());
}

void test_unsubscribed_read_shows_the_latest_alert() {
  BleAlerts alerts;
  TEST_ASSERT_TRUE(alerts.begin());
  auto& characteristic = *BLE.registered->characteristic;
  alerts.record(7000);
  alerts.poll();
  TEST_ASSERT_EQUAL_STRING("ALERT,7000", characteristic.value.c_str());
  TEST_ASSERT_EQUAL(0, characteristic.notifications);
}

void test_failed_radio_start_disables_ble_polling() {
  BLE.available = false;
  BleAlerts alerts;
  TEST_ASSERT_FALSE(alerts.begin());
  alerts.record(5000);
  alerts.poll();
  TEST_ASSERT_EQUAL(0, BLE.polls);
}

int main(int, char**) {
  UNITY_BEGIN();
  RUN_TEST(test_subscribed_phone_gets_one_message_per_event);
  RUN_TEST(test_subscription_delivers_only_the_latest_unsent_event);
  RUN_TEST(test_unsuccessful_write_retries_without_duplicating_the_event);
  RUN_TEST(test_unsubscribed_read_shows_the_latest_alert);
  RUN_TEST(test_failed_radio_start_disables_ble_polling);
  return UNITY_END();
}
