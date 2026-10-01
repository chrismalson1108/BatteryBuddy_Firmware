// Console - a serial command line for bring-up.
//
// Type a command into the PlatformIO monitor and press Enter. It exists so the
// board can be interrogated while it is on the bench, instead of reflashing to
// change what gets printed:
//
//   help            list the commands
//   read            one-shot battery volts / shunt amps / board temperature
//   adc             dump the ADS131M02 registers, decoded
//   zero            re-zero the current channel (NO current must be flowing)
//   standby / wake  ADC low-power state
//   led r|g|b|off   drive one RGB channel hard, to compare brightness
//   mon on|off      pause the 1 Hz background PRINTING so output stays readable
//                   (measurement carries on - only the printing is gated)
//   scan            I2C bus scan
//   crash           why the board last reset (CrashReport.h): the starved task,
//                   the phases, the core-dump summary, the USB decode procedure
//   crash erase     erase the core-dump image - console only, never over BLE
//
//   void setup() { Console.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B); }
//   void loop()  { Console.poll(); }
//
// main() must also honour the two state flags this exposes - see monitorEnabled()
// and ledOverride(). Without that, the background pollers talk over the command
// output and StatusLed fights the `led` command for the pins.

#pragma once
#include <Arduino.h>

class ConsoleClass {
 public:
  void begin(uint8_t r_pin, uint8_t g_pin, uint8_t b_pin);
  void poll();     // call every loop(); non-blocking, reads whatever has arrived

  // main() gates the background work on these.
  bool monitorEnabled() const { return monitor_; }
  bool ledOverride() const { return led_override_; }

 private:
  void dispatch(char *line);
  void help() const;
  void doLed(const char *arg);
  void scanI2c();

  uint8_t r_ = 0, g_ = 0, b_ = 0;
  bool    monitor_      = true;
  bool    led_override_ = false;
  bool    sampler_parked_ = false;   // `sampler stop` typed here; only that is resumable
  char    buf_[48];
  uint8_t len_ = 0;
};

extern ConsoleClass Console;
