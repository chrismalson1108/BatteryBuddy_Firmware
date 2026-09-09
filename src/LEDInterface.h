// LEDInterface - the RGB status LED as colour primitives, with a change cue.
//
// Wraps three ezLED channels (one per anode of the common-cathode RGB LED) so
// the rest of the firmware works in colours, not pins, and never blocks.
//
//   setup(): LED.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B);
//   loop():  LED.update();                 // pumps the ezLED state machines
//   policy:  LED.blink(LedColor::Blue, 500);   // set-and-forget; idempotent
//
// Every time the requested colour/pattern changes, the LED first blanks and
// double-blinks the new colour as a "something happened" cue, then settles into
// the steady indication (solid, or a blink at the given period). Re-requesting
// the same thing every loop() does nothing - the cue only fires on a real
// change. The status *policy* (which colour means what) lives in main.cpp.

#pragma once
#include <Arduino.h>

class ezLED;   // fwd decl - keeps the ezLED header out of main's include path

enum class LedColor : uint8_t {
  Off, Red, Green, Blue, Yellow, Cyan, Magenta, White
};

class LEDInterface {
 public:
  // Common-cathode RGB LED: each pin drives one anode, HIGH = lit.
  void begin(uint8_t r_pin, uint8_t g_pin, uint8_t b_pin);

  void solid(LedColor c);                             // cue, then steady colour
  void blink(LedColor c, uint16_t period_ms = 500);   // cue, then 50% blink
  void off();                                         // straight to dark, no cue

  void update();   // drive the LED - call once per loop()

 private:
  enum class Phase : uint8_t { Steady, Cue };

  void request(LedColor c, bool do_blink, uint16_t period_ms);
  void startCue();
  void applySteady();
  void applySteadyChannel(ezLED* ch, bool lit);
  bool cueChannelsIdle();

  LedColor color_    = LedColor::Off;
  bool     blinking_ = false;
  uint16_t periodMs_ = 0;
  Phase    phase_    = Phase::Steady;
  bool     haveTarget_ = false;
  bool     begun_      = false;
};

extern LEDInterface LED;   // the one shared instance
