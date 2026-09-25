// Drives the classifier through whole scenarios.
//   c++ -std=c++17 -O1 -Wall -o /tmp/csv test/carstate_vectors.cpp && /tmp/csv
#include "../src/CarState.h"
#include <cstdio>
#include <initializer_list>

static int fails = 0;
static void is(const char* what, car::State got, car::State want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-52s got %-22s want %-22s %s\n", what, car::name(got), car::name(want), ok ? "ok" : "FAIL");
}
static void run(car::Classifier& c, float v, float a, float secs, float dt = 1.0f) {
  for (float t = 0; t < secs; t += dt) c.update(v, a, dt);
}

int main() {
  using car::State;

  std::puts("-- a car parked overnight, then started --");
  car::Classifier c;
  run(c, 12.60f, -0.05f, 400);                       // quiet
  is("settles to resting", c.state(), State::Resting);
  if (!c.restedEnoughForOcv()) { fails++; std::puts("   FAIL: should be OCV-ready after 400 s"); }

  run(c, 12.45f, -6.0f, 3);                          // key to ACC
  is("accessory load is key-on", c.state(), State::KeyOn);

  run(c, 10.40f, -280.0f, 1);                        // starter
  is("starter is cranking", c.state(), State::Cranking);

  run(c, 14.20f, 40.0f, 10);                         // alternator
  is("alternator is charging", c.state(), State::Charging);

  std::puts("\n-- the alternator fails while the engine runs --");
  run(c, 12.20f, -25.0f, 5);
  is("running on the battery is a fault", c.state(), State::RunningNotCharging);

  std::puts("\n-- and parking again clears it --");
  run(c, 12.55f, -0.05f, 400);
  is("back to resting", c.state(), State::Resting);

  std::puts("\n-- a parked car with the radio on must NOT read as a fault --");
  {
    car::Classifier p;
    run(p, 12.50f, -0.05f, 400);                     // never ran
    run(p, 12.30f, -8.0f, 60);                       // radio
    is("radio while parked is key-on", p.state(), State::KeyOn);
  }

  std::puts("\n-- a long accessory drain must not hide the next crank --");
  {
    car::Classifier p;
    run(p, 12.60f, -0.05f, 600);
    const float restBefore = p.restVolts();
    run(p, 11.90f, -9.0f, 1800);                     // half an hour of load
    std::printf("%-52s %.3f -> %.3f V\n", "rest reference held", restBefore, p.restVolts());
    if (p.restVolts() < restBefore - 0.05f) {
      fails++; std::puts("   FAIL: reference drifted down under load - a crank dip would be missed");
    }
    run(p, 11.30f, -260.0f, 1);
    is("crank still detected after the drain", p.state(), State::Cranking);
  }

  std::puts("\n-- duty cycle tracks the state, and the rate never changes --");
  std::printf("  resting %u%%, parked %u%%, key-on %u%%, cranking %u%%, charging %u%%\n",
              car::dutyPercent(State::Resting), car::dutyPercent(State::ParkedActive),
              car::dutyPercent(State::KeyOn), car::dutyPercent(State::Cranking),
              car::dutyPercent(State::Charging));
  // Anything that can precede or contain a crank must be continuous - a missed
  // starter is the one failure this product cannot recover from.
  for (auto s : { State::KeyOn, State::Cranking, State::Charging }) {
    if (car::dutyPercent(s) != 100) { fails++; std::printf("   FAIL: %s must be continuous\n", car::name(s)); }
  }
  // And the blind window while resting must stay bounded.
  const car::Duty d = car::dutyFor(State::Resting);
  const uint16_t blind = d.periodMs - d.awakeMs;
  std::printf("  worst-case blind window while resting: %u ms\n", blind);
  if (blind > 750) { fails++; std::puts("   FAIL: blind window exceeds the stated 750 ms bound"); }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
