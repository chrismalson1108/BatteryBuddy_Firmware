// StatusLed - the policy layer for the RGB status LED.
//
// This is the one place that decides what the LED shows: it reads the shared
// Fault registry and the BLE link state and drives LEDInterface (the low-level
// colour/blink primitives). main just wires the pins and calls update().
//
//   priority (highest first)     LED
//   ------------------------     -----------------------------------
//   any module raised a fault    cue red x3,  then fast red blink
//   BLE phone connected          cue blue x2, then slow blue blink
//   nominal                      cue green x1, then solid green
//   nominal, park sleep Light+   dark (0.47.0) - faults and a phone still show
//
//   setup(): StatusLed.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B);
//   loop():  StatusLed.update();      // also pumps LEDInterface - nothing else needed

#pragma once
#include <Arduino.h>

class StatusLedClass {
 public:
  void begin(uint8_t r_pin, uint8_t g_pin, uint8_t b_pin);
  void update();   // call every loop(): map system state onto the LED
  /**
   * 0.47.0 park sleep (ParkSleep.h): in Light or Silent the steady green is
   * the only thing that goes dark. A fault still flashes red and a phone still
   * shows blue - a sleep tier never hides an alert, on the LED either.
   */
  void setParked(bool parked) { parked_ = parked; }

 private:
  enum class State : uint8_t { Nominal, Connected, Fault, Parked };
  State read() const;

  State state_     = State::Nominal;
  bool  haveState_ = false;
  bool  settled_   = false;
  bool  parked_    = false;
};

extern StatusLedClass StatusLed;   // the one shared instance
