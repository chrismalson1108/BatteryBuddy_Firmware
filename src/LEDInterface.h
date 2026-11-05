// LEDInterface - the RGB status LED as colour primitives.
//
// Wraps three ezLED channels (one per anode of the common-cathode RGB LED) so
// the rest of the firmware works in colours, not pins, and never blocks.
//
//   setup(): LED.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B);
//   loop():  LED.update();                    // pumps the ezLED state machines
//
// Four commands, each one set-and-forget and idempotent (re-issuing the same
// one every loop() is a no-op):
//
//   LED.solid(c)                 steady on
//   LED.blink(c, period)         blink forever, 50% duty
//   LED.blinkTimes(c, n, period) blink n times, then hold solid c
//   LED.off()                    dark
//
// busy() is true while a blinkTimes() run is still flashing (before it settles
// to solid), so the caller can sequence a short cue before a steady command.
// The status *policy* (which colour means what) lives in main.cpp.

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

  void solid(LedColor c);
  void blink(LedColor c, uint16_t period_ms = 500);
  void blinkTimes(LedColor c, uint8_t count, uint16_t period_ms = 200);  // ...then holds solid c
  void off();

  bool busy() const;   // true while a blinkTimes() run is still flashing
  void update();        // drive the LED - call once per loop()

 private:
  enum class Mode : uint8_t { Off, Solid, Blink, BlinkTimes };

  void arm(Mode mode, LedColor c, uint16_t period_ms, uint8_t count);
  void applyChannel(ezLED* ch, bool lit);
  bool litChannelsIdle();

  Mode     mode_     = Mode::Off;
  LedColor color_    = LedColor::Off;
  uint16_t periodMs_ = 0;
  uint8_t  count_    = 0;
  bool     begun_    = false;
};

extern LEDInterface LED;   // the one shared instance
