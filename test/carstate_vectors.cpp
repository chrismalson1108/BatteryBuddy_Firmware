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

  std::puts("\n-- telemetry flags come from the classifier, not the bus voltage (X-05) --");
  {
    // ⚠️ ENGINE_RUNNING WITHOUT CHARGING IS A DEAD ALTERNATOR, AND THE WIRE
    // COULD NEVER SAY IT. Ble.cpp derived both bits from `volts > 13.2`, so
    // they were always set together and AT_REST was set whenever they were
    // not - including while cranking and while running on the battery with
    // the alternator gone (W2-080). The mapping now lives here, where a host
    // can pin it; Ble.cpp applies it and keeps the voltage fallback only for
    // Unknown, the first seconds after boot.
    using car::telemetryFlags;
    const uint8_t R = car::kTfEngineRunning, A = car::kTfAtRest, C = car::kTfCharging,
                  K = car::kTfCrankInProgress;
    auto flags = [&](const char* what, State s, uint8_t want) {
      const uint8_t got = telemetryFlags(s);
      if (got != want) fails++;
      std::printf("%-52s got 0x%02x want 0x%02x %s\n", what, got, want, got == want ? "ok" : "FAIL");
    };
    if (R != 0x01 || A != 0x02 || C != 0x04 || K != 0x08) { fails++; std::puts("   FAIL: bit values must match the wire (0x01/0x02/0x04/0x08)"); }
    flags("RunningNotCharging -> ENGINE_RUNNING only (the fault)", State::RunningNotCharging, R);
    flags("Charging -> ENGINE_RUNNING|CHARGING",                  State::Charging,           R | C);
    flags("Cranking -> ENGINE_RUNNING|CRANK, never AT_REST",      State::Cranking,           R | K);
    flags("Resting -> AT_REST",                                   State::Resting,            A);
    flags("ParkedActive -> AT_REST (engine off, something drawing)", State::ParkedActive,    A);
    flags("KeyOn sets neither",                                   State::KeyOn,              0);
    flags("Unknown sets nothing (Ble.cpp's voltage fallback applies)", State::Unknown,       0);
    // CHARGING never appears without ENGINE_RUNNING, and AT_REST never with it.
    for (auto s : { State::Unknown, State::Resting, State::ParkedActive, State::KeyOn,
                    State::Cranking, State::Charging, State::RunningNotCharging }) {
      const uint8_t f = telemetryFlags(s);
      if ((f & C) && !(f & R)) { fails++; std::printf("   FAIL: %s charging without running\n", car::name(s)); }
      if ((f & A) && (f & R))  { fails++; std::printf("   FAIL: %s at rest while running\n", car::name(s)); }
    }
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
  // ⚠️ THESE TWO ASSERTIONS PIN THE DISABLED STATE. dutyFor() has returned
  // {0,0} for every state since 2026-09-25 (the ADC came back converting zero
  // after STANDBY), so dutyPercent is 100 everywhere and this blind window is
  // 0 ms. They stay - never delete a test - and the policy they were written
  // for is pinned against dutyForWhenProven below.
  const car::Duty d = car::dutyFor(State::Resting);
  const uint16_t blind = d.periodMs - d.awakeMs;
  std::printf("  worst-case blind window while resting: %u ms\n", blind);
  if (blind > 750) { fails++; std::puts("   FAIL: blind window exceeds the stated 750 ms bound"); }

  std::puts("\n-- duty cycling is DISABLED in every state (2026-09-25), and that is pinned --");
  {
    // Mutation: dutyFor returning dutyForWhenProven passed this suite before
    // 2026-10-01 (cross:X-11 item 7, FW-13). A board that cycles the ADC into
    // STANDBY reads 0.0000 V with a passing CRC; re-enabling is a hardware
    // demonstration, not an edit, so an edit must fail here.
    for (auto s : { State::Unknown, State::Resting, State::ParkedActive, State::KeyOn,
                    State::Cranking, State::Charging, State::RunningNotCharging }) {
      const car::Duty d0 = car::dutyFor(s);
      const bool cont = d0.awakeMs == 0 && d0.periodMs == 0;
      if (!cont) fails++;
      std::printf("  %-22s dutyFor = {%u,%u} (continuous) %s\n", car::name(s), d0.awakeMs, d0.periodMs, cont ? "ok" : "FAIL");
    }
  }

  std::puts("\n-- the policy that WOULD apply, once wake() is proven on hardware --");
  {
    // dutyForWhenProven is the intent the 2026-09-25 decision preserved, and
    // nothing tested it (W2-094, verifier item 1). Pinned so an edit to the
    // intended table is a visible change, and so the stated 750 ms blind
    // window is computed from the policy that actually has one.
    auto duty = [&](const char* what, State s, uint16_t awake, uint16_t period) {
      const car::Duty d1 = car::dutyForWhenProven(s);
      const bool ok = d1.awakeMs == awake && d1.periodMs == period;
      if (!ok) fails++;
      std::printf("%-52s got {%u,%u} want {%u,%u} %s\n", what, d1.awakeMs, d1.periodMs, awake, period, ok ? "ok" : "FAIL");
    };
    duty("Resting: 25 % (OCV needs only a trickle)", State::Resting,      250, 1000);
    duty("ParkedActive: 50 % (something is drawing)", State::ParkedActive, 500, 1000);
    duty("KeyOn: continuous",    State::KeyOn,    0, 0);
    duty("Cranking: continuous", State::Cranking, 0, 0);
    duty("Charging: continuous", State::Charging, 0, 0);
    duty("RunningNotCharging: continuous", State::RunningNotCharging, 0, 0);
    duty("Unknown: continuous",  State::Unknown,  0, 0);
    const car::Duty r = car::dutyForWhenProven(State::Resting);
    const uint16_t blindProven = r.periodMs - r.awakeMs;
    std::printf("  blind window under the proven policy, resting: %u ms\n", blindProven);
    if (blindProven > 750) { fails++; std::puts("   FAIL: the intended policy exceeds the stated 750 ms bound"); }
    const car::Duty p = car::dutyForWhenProven(State::ParkedActive);
    if (p.periodMs - p.awakeMs > 750) { fails++; std::puts("   FAIL: parked-active policy exceeds 750 ms"); }
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
