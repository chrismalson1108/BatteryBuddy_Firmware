// Battery Buddy - firmware entry point.
//
// Pins and config constants live as constexpr at the top of this file - edit those first.
//
// BLE: advertises as BLE_NAME. Connect with nRF Connect or LightBlue.
//   * Battery Service (0x180F) — Battery Level (placeholder, counts 100→0)
//   * write to the custom RX characteristic; the ESP echoes it on TX and Serial
//
//   pio run              build
//   pio run -t upload    flash
//   pio device monitor   serial console

#include <Arduino.h>
#include <Log.h>            // LOG(...) variadic serial logger (lib/Log)
#include <Ble.h>            // BLE GATT server (lib/Ble)

// ---- configuration ----
constexpr uint8_t  LED_PIN     = 2;        // onboard LED on most esp32dev boards
constexpr uint32_t SERIAL_BAUD = 115200;   // must match monitor_speed in platformio.ini
constexpr const char *BLE_NAME = "BatteryBuddy";

// =====================================================================
//  Arduino entry points
// =====================================================================

void setup() {
  LOG.begin(SERIAL_BAUD);
  pinMode(LED_PIN, OUTPUT);
  LOG();
  LOG("Battery Buddy - boot");
  BLE.begin(BLE_NAME);
  // TODO: init battery monitor / ADC here
}

void loop() {
  BLE.poll();

  // LED: solid while a phone is connected, blink while advertising.
  if (BLE.isConnected()) {
    digitalWrite(LED_PIN, HIGH);
  } else {
    digitalWrite(LED_PIN, HIGH);
    delay(80);
    digitalWrite(LED_PIN, LOW);
    delay(420);
  }

  // Placeholder SoC so nRF Connect shows a changing Battery Level until real ADC is wired.
  static uint8_t fake_soc = 100;
  static uint32_t last_notify_ms = 0;
  const uint32_t now = millis();
  if (now - last_notify_ms >= 2000) {
    last_notify_ms = now;
    BLE.setBatteryLevel(fake_soc);
    if (fake_soc == 0) fake_soc = 100;
    else --fake_soc;
  }

  delay(20);  // let the BLE stack run
}
