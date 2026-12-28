// StatusLed - see StatusLed.h.
//
// Two-phase transition: on a state change, flash the new colour a few times as
// a cue (LED.blinkTimes), then once the flashing stops (LED.busy() clears) drop
// into the steady indication for that state.

#include "StatusLed.h"

#include "LEDInterface.h"
#include <Ble.h>
#include <Fault.h>

StatusLedClass StatusLed;   // the shared instance declared in StatusLed.h

namespace {

// steady blink half-periods
constexpr uint16_t kFaultMs = 120;   // fast red = fault
constexpr uint16_t kBleMs   = 500;   // slow blue = phone connected

// the cue: a few quick flashes of the new colour on every transition
constexpr uint16_t kCueMs      = 100;
constexpr uint8_t  kFaultFlash = 3;
constexpr uint8_t  kBleFlash   = 2;
constexpr uint8_t  kOkFlash    = 1;

}  // namespace

void StatusLedClass::begin(uint8_t r_pin, uint8_t g_pin, uint8_t b_pin) {
  LED.begin(r_pin, g_pin, b_pin);   // LED starts off; loop()'s first update() shows the real status
}

StatusLedClass::State StatusLedClass::read() const {
  if (Fault.any())       return State::Fault;       // any module reported an error
  if (BLE.isConnected()) return State::Connected;
  if (parked_)           return State::Parked;      // 0.47.0: long park, nothing to show
  return State::Nominal;
}

void StatusLedClass::update() {
  const State s = read();

  if (!haveState_ || s != state_) {          // transition -> play the cue
    haveState_ = true;
    state_     = s;
    settled_   = false;
    switch (s) {
      case State::Fault:     LED.blinkTimes(LedColor::Red,   kFaultFlash, kCueMs); break;
      case State::Connected: LED.blinkTimes(LedColor::Blue,  kBleFlash,   kCueMs); break;
      case State::Nominal:   LED.blinkTimes(LedColor::Green, kOkFlash,    kCueMs); break;
      case State::Parked:    LED.off(); break;   // no cue: going dark is the cue
    }
  } else if (!settled_ && !LED.busy()) {     // cue done -> steady indication
    settled_ = true;
    switch (s) {
      case State::Fault:     LED.blink(LedColor::Red,  kFaultMs); break;
      case State::Connected: LED.blink(LedColor::Blue, kBleMs);   break;
      case State::Nominal:   LED.solid(LedColor::Green);          break;
      case State::Parked:    LED.off();                           break;
    }
  }

  LED.update();   // pump the ezLED channels so main doesn't have to
}
