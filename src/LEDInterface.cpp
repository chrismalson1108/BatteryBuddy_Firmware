// LEDInterface - see LEDInterface.h.
//
// Three ezLED channels, one per RGB anode. ezLED does the non-blocking on/off
// and blink timing in its loop(); this class just maps a LedColor onto the
// three channels and remembers the last command so re-issuing it is free.

#include "LEDInterface.h"

#include <ezLED.h>   // arduinogetstarted/ezLED

LEDInterface LED;   // the shared instance declared in LEDInterface.h

namespace {

// ezLED needs the pin at construction, so the channels are built on the first
// begin() call (same pattern as TempSense's P3T1755 instance). CTRL_ANODE: the
// GPIO drives the LED anode, so turnON() = HIGH.
ezLED* chR = nullptr;
ezLED* chG = nullptr;
ezLED* chB = nullptr;

bool wantsRed(LedColor c) {
  return c == LedColor::Red || c == LedColor::Yellow ||
         c == LedColor::Magenta || c == LedColor::White;
}
bool wantsGreen(LedColor c) {
  return c == LedColor::Green || c == LedColor::Yellow ||
         c == LedColor::Cyan || c == LedColor::White;
}
bool wantsBlue(LedColor c) {
  return c == LedColor::Blue || c == LedColor::Cyan ||
         c == LedColor::Magenta || c == LedColor::White;
}

}  // namespace

void LEDInterface::begin(uint8_t r_pin, uint8_t g_pin, uint8_t b_pin) {
  static ezLED r(r_pin, CTRL_ANODE);
  static ezLED g(g_pin, CTRL_ANODE);
  static ezLED b(b_pin, CTRL_ANODE);
  chR = &r;
  chG = &g;
  chB = &b;
  begun_ = true;

  // start dark - all three anodes driven LOW - until the first solid()/blink()
  chR->turnOFF();
  chG->turnOFF();
  chB->turnOFF();
  mode_ = Mode::Off;
  color_ = LedColor::Off;
  periodMs_ = 0;
  count_ = 0;
}

void LEDInterface::solid(LedColor c) {
  arm(Mode::Solid, c, /*period_ms=*/0, /*count=*/0);
}

void LEDInterface::blink(LedColor c, uint16_t period_ms) {
  arm(Mode::Blink, c, period_ms, /*count=*/0);
}

void LEDInterface::blinkTimes(LedColor c, uint8_t count, uint16_t period_ms) {
  arm(Mode::BlinkTimes, c, period_ms, count);
}

void LEDInterface::off() {
  arm(Mode::Off, LedColor::Off, /*period_ms=*/0, /*count=*/0);
}

void LEDInterface::arm(Mode mode, LedColor c, uint16_t period_ms, uint8_t count) {
  if (!begun_)
    return;
  if (mode == mode_ && c == color_ && period_ms == periodMs_ && count == count_)
    return;   // same command already running - don't restart it
  mode_     = mode;
  color_    = c;
  periodMs_ = period_ms;
  count_    = count;

  applyChannel(chR, wantsRed(c));
  applyChannel(chG, wantsGreen(c));
  applyChannel(chB, wantsBlue(c));
}

void LEDInterface::applyChannel(ezLED* ch, bool lit) {
  // turnOFF() first so ezLED is idle and re-inits the blink counter cleanly.
  ch->turnOFF();
  if (!lit)
    return;
  switch (mode_) {
    case Mode::Off:                                                    break;
    case Mode::Solid:      ch->turnON();                               break;
    case Mode::Blink:      ch->blink(periodMs_, periodMs_);            break;
    case Mode::BlinkTimes: ch->blinkNumberOfTimes(periodMs_, periodMs_, count_); break;
  }
}

bool LEDInterface::litChannelsIdle() {
  if (wantsRed(color_)   && chR->getState() != LED_IDLE) return false;
  if (wantsGreen(color_) && chG->getState() != LED_IDLE) return false;
  if (wantsBlue(color_)  && chB->getState() != LED_IDLE) return false;
  return true;
}

bool LEDInterface::busy() const {
  return mode_ == Mode::BlinkTimes;
}

void LEDInterface::update() {
  if (!begun_)
    return;
  chR->loop();
  chG->loop();
  chB->loop();

  // when the counted flashes finish, hold solid at the same colour (busy() clears)
  if (mode_ == Mode::BlinkTimes && litChannelsIdle()) {
    mode_     = Mode::Solid;
    periodMs_ = 0;
    count_    = 0;   // cached state now == solid(color_), so a matching solid() no-ops
    applyChannel(chR, wantsRed(color_));
    applyChannel(chG, wantsGreen(color_));
    applyChannel(chB, wantsBlue(color_));
  }
}
