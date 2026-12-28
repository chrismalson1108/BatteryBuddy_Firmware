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
// The app's Developer Mode can also type here (0.36.0): CMD_CONSOLE_LINE
// carries a line over BLE, Ble.cpp refuses `crash erase`, `zero force` and the
// bulk exports (lib/Ble/src/RemoteConsole.h), and runRemote() runs the rest
// through the same dispatch() with LOG's output captured for the reply.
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

  // The remote console (0.36.0). Runs ONE line through dispatch() exactly as a
  // line typed at the serial prompt, on the calling task (loopTask, from
  // Ble::poll), with what it LOGs captured into out[cap] as well as printed.
  // Returns the captured length; *truncated says the text passed cap and ends
  // in logcap::kTruncMarker. `line` must be writable and NUL-terminated - the
  // caller's own copy; dispatch() cuts it in place. The CALLER owns the
  // console-only refusals (rcon::check): this runs whatever it is given.
  size_t runRemote(char *line, char *out, size_t cap, bool *truncated);

  // main() gates the background work on these.
  bool monitorEnabled() const { return monitor_; }
  bool ledOverride() const { return led_override_; }
  // A line was typed on USB serial since the boot: a sleep cycle's window stays
  // awake for it (SleepAuto.cpp). A line from the app needs a link, which does the same.
  bool used() const { return used_; }

 private:
  void dispatch(char *line);
  void help() const;
  void doLed(const char *arg);
  void scanI2c();

  uint8_t r_ = 0, g_ = 0, b_ = 0;
  bool    monitor_      = true;
  bool    led_override_ = false;
  bool    used_         = false;
  bool    sampler_parked_ = false;   // `sampler stop` typed here; only that is resumable
  char    buf_[48];
  uint8_t len_ = 0;
};

extern ConsoleClass Console;
