// LEDInterface - see LEDInterface.h.
//
// Three ezLED channels, one per RGB anode. ezLED does the non-blocking on/off
// and blink timing in its loop(); this class maps a LedColor onto the three
// channels and runs the two-phase "cue then steady" transition:
//
//   change requested -> blank all channels, blinkNumberOfTimes(new colour, 2)
//   cue channels go idle -> apply the steady pattern (turnON / blink-forever)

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

// the cue: quick flashes of the new colour before it settles (count is per-call)
constexpr unsigned long kCueOnMs  = 90;
constexpr unsigned long kCueOffMs = 110;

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
  chR->turnOFF();
  chG->turnOFF();
  chB->turnOFF();
}

void LEDInterface::solid(LedColor c, uint8_t cue_blinks) {
  request(c, /*do_blink=*/false, /*period_ms=*/0, cue_blinks);
}

void LEDInterface::blink(LedColor c, uint16_t period_ms, uint8_t cue_blinks) {
  request(c, /*do_blink=*/true, period_ms, cue_blinks);
}

void LEDInterface::off() {
  request(LedColor::Off, /*do_blink=*/false, /*period_ms=*/0, /*cue_blinks=*/0);
}

void LEDInterface::request(LedColor c, bool do_blink, uint16_t period_ms,
                           uint8_t cue_blinks) {
  if (!begun_)
    return;
  if (haveTarget_ && c == color_ && do_blink == blinking_ && period_ms == periodMs_)
    return;   // no real change - don't restart the cue

  color_      = c;
  blinking_   = do_blink;
  periodMs_   = period_ms;
  cueBlinks_  = cue_blinks;
  haveTarget_ = true;

  if (c == LedColor::Off || cue_blinks == 0) {   // no cue - go to the steady state now
    applySteady();
    return;
  }
  startCue();
}

void LEDInterface::startCue() {
  // blank everything, then flash the channels of the new colour cueBlinks_ times.
  // turnOFF() first so ezLED is idle and re-inits the blink counter cleanly.
  chR->turnOFF();
  chG->turnOFF();
  chB->turnOFF();
  if (wantsRed(color_))   chR->blinkNumberOfTimes(kCueOnMs, kCueOffMs, cueBlinks_);
  if (wantsGreen(color_)) chG->blinkNumberOfTimes(kCueOnMs, kCueOffMs, cueBlinks_);
  if (wantsBlue(color_))  chB->blinkNumberOfTimes(kCueOnMs, kCueOffMs, cueBlinks_);
  phase_ = Phase::Cue;
}

bool LEDInterface::cueChannelsIdle() {
  if (wantsRed(color_)   && chR->getState() != LED_IDLE) return false;
  if (wantsGreen(color_) && chG->getState() != LED_IDLE) return false;
  if (wantsBlue(color_)  && chB->getState() != LED_IDLE) return false;
  return true;
}

void LEDInterface::applySteadyChannel(ezLED* ch, bool lit) {
  if (!lit)
    ch->turnOFF();
  else if (blinking_)
    ch->blink(periodMs_, periodMs_);
  else
    ch->turnON();
}

void LEDInterface::applySteady() {
  applySteadyChannel(chR, wantsRed(color_));
  applySteadyChannel(chG, wantsGreen(color_));
  applySteadyChannel(chB, wantsBlue(color_));
  phase_ = Phase::Steady;
}

void LEDInterface::update() {
  if (!begun_)
    return;
  chR->loop();
  chG->loop();
  chB->loop();

  if (phase_ == Phase::Cue && cueChannelsIdle())
    applySteady();
}
