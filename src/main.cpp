// Battery Buddy - firmware entry point.
//
// Scaffold only: setup()/loop() wired to the Serial logger, nothing implemented yet.
// Pins and config constants live as constexpr at the top of this file - edit those first.
//
//   pio run              build
//   pio run -t upload    flash
//   pio device monitor   serial console

#include <Arduino.h>
#include <Log.h>            // LOG(...) variadic serial logger (lib/Log)

// ---- configuration ----
constexpr uint8_t  LED_PIN     = 2;        // onboard LED on most esp32dev boards
constexpr uint32_t SERIAL_BAUD = 115200;   // must match monitor_speed in platformio.ini

// =====================================================================
//  Arduino entry points
// =====================================================================

void setup() {
  LOG.begin(SERIAL_BAUD);
  pinMode(LED_PIN, OUTPUT);
  LOG();
  LOG("Battery Buddy - boot");
  // TODO: init battery monitor / ADC / comms here
}

void loop() {
  // TODO: sampling + reporting loop
  digitalWrite(LED_PIN, HIGH);
  delay(500);
  digitalWrite(LED_PIN, LOW);
  delay(500);
}
