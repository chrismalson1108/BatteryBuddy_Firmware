// The temperature sensor's checked read and stuck-reading detector, on a host.
//   c++ -std=c++17 -O1 -Wall -Wextra -I src -o /tmp/tsv test/tempstuck_vectors.cpp && /tmp/tsv
//
// Board 441d644f733a returned exactly 19.625 C (raw 0x13A0) for 55 h from
// 2026-10-18 11:08Z, every reading published as valid. Before the freeze its
// longest natural run of one identical value was 16 minutes (70 s while
// charging). These vectors pin:
//   - I2cRegs.h: a short or failed transfer is a FAILURE that leaves the
//     caller's buffer untouched - never the library's uninitialised stack bytes;
//   - TempStuck.h: natural variation passes; one value held > 30 min of engine
//     running, or > 3 h at any time, is withheld; a value that moves off it for
//     3 readings in a row is live again, a single glitch is not; a failed read
//     is NaN, not the last good value; the detector survives a reset; the
//     estimators do not hold a dead sensor's last value for ever.
// tempstuck::sample() is the exact function TempSense::poll() calls, driven
// here with a fake bus in place of Arduino's Wire.

#include "../src/TempStuck.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

using namespace tempstuck;

static int fails = 0;
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-78s %s\n", what, got ? "ok" : "FAIL");
}
template <class A, class B>
static void eq(const char* what, A got, B want) {
  const bool ok = got == static_cast<A>(want);
  if (!ok) fails++;
  std::printf("%-66s got %-6ld want %-6ld %s\n", what, (long)got, (long)want, ok ? "ok" : "FAIL");
}

// A TwoWire-shaped bus that serves one 16- or 8-bit register and can be told
// to fail each phase the way arduino-esp32 2.0.17 reports it.
struct FakeBus {
  uint16_t value        = 0x13A0;   // what the part would send, MSB first
  size_t   deliver      = 99;       // bytes requestFrom says arrived (capped at the ask)
  uint8_t  endNoStopRet = 0;        // endTransmission(false)
  uint8_t  endStopRet   = 0;        // endTransmission(true)
  int      readFailAt   = -1;       // read() returns -1 at this byte index

  std::vector<uint8_t> tx;          // bytes of the current write
  std::vector<uint8_t> lastWrite;   // bytes of the last STOP-terminated write
  uint8_t  pointer   = 0xFF;
  size_t   rxLen = 0, rxIdx = 0;
  uint8_t  rx[4] = {0, 0, 0, 0};
  unsigned requests = 0;

  void beginTransmission(uint16_t) { tx.clear(); }
  size_t write(uint8_t b) { tx.push_back(b); return 1; }
  uint8_t endTransmission(bool stop) {
    if (!tx.empty()) pointer = tx[0];
    if (!stop) return endNoStopRet;
    lastWrite = tx;
    return endStopRet;
  }
  size_t requestFrom(uint16_t, size_t n, bool) {
    ++requests;
    rxIdx = 0;
    rxLen = deliver < n ? deliver : n;
    if (n == 1) { rx[0] = static_cast<uint8_t>(value & 0xFF); }
    else        { rx[0] = static_cast<uint8_t>(value >> 8); rx[1] = static_cast<uint8_t>(value & 0xFF); }
    return rxLen;
  }
  int available() { return static_cast<int>(rxLen - rxIdx); }
  int read() {
    if (rxIdx >= rxLen) return -1;
    if (static_cast<int>(rxIdx) == readFailAt) { ++rxIdx; return -1; }
    return rx[rxIdx++];
  }
};

static constexpr uint32_t S   = 1000UL;
static constexpr uint32_t MIN = 60UL * S;
static constexpr uint32_t HR  = 60UL * MIN;

// Raw register for a temperature on the 0.0625 C grid.
static uint16_t regFor(float c) { return static_cast<uint16_t>(static_cast<int16_t>(std::lround(c * 16.0f)) * 16); }

int main() {
  std::puts("-- conversions ------------------------------------------------------------");
  eq("0x13A0 -> 314 counts", countFromReg(0x13A0), 314);
  yes("0x13A0 -> 19.625 C (the frozen value)", celsiusFromReg(0x13A0) == 19.625f);
  eq("0xFF00 -> -16 counts", countFromReg(0xFF00), -16);
  yes("0xFF00 -> -1.0 C", celsiusFromReg(0xFF00) == -1.0f);
  yes("0xE700 -> -25.0 C", celsiusFromReg(0xE700) == -25.0f);
  yes("regFor(19.625) == 0x13A0", regFor(19.625f) == 0x13A0);

  std::puts("\n-- I2cRegs: a failed transfer is a failure, and touches nothing ----------");
  {
    FakeBus bus;
    uint16_t reg = 0;
    yes("full 2-byte read succeeds", i2creg::read16(bus, 0x48, 0x00, &reg));
    eq("...MSB first", reg, 0x13A0);
    eq("...pointer 0x00 written", bus.pointer, 0x00);
  }
  {
    FakeBus bus; bus.deliver = 0;     // what 2.0.17 returns for ANY failed transfer
    uint16_t reg = 0xBEEF;            // stands in for the library's stack leftovers
    yes("requestFrom 0 bytes -> false", !i2creg::read16(bus, 0x48, 0x00, &reg));
    eq("...and the buffer is untouched, not 'read'", reg, 0xBEEF);
  }
  {
    FakeBus bus; bus.deliver = 1;     // a short transfer, which the library would hang on
    uint16_t reg = 0xBEEF;
    yes("requestFrom 1 of 2 bytes -> false (no wait for the second)", !i2creg::read16(bus, 0x48, 0x00, &reg));
    eq("...buffer untouched", reg, 0xBEEF);
    eq("...the stray byte is drained", bus.available(), 0);
  }
  {
    FakeBus bus; bus.readFailAt = 1;
    uint16_t reg = 0xBEEF;
    yes("read() -1 mid-frame -> false", !i2creg::read16(bus, 0x48, 0x00, &reg));
    eq("...buffer untouched (no half-new value)", reg, 0xBEEF);
  }
  {
    FakeBus bus; bus.endNoStopRet = 2;   // a core that reports the pointer NACK here
    uint16_t reg = 0xBEEF;
    yes("pointer-phase NACK -> false", !i2creg::read16(bus, 0x48, 0x00, &reg));
    eq("...no read attempted", bus.requests, 0u);
  }
  {
    FakeBus bus; bus.value = 0x0028;
    uint8_t conf = 0xAA;
    yes("8-bit read succeeds", i2creg::read8(bus, 0x48, 0x01, &conf));
    eq("...Conf 0x28", conf, 0x28);
    bus.deliver = 0; conf = 0xAA;
    yes("8-bit read failure -> false", !i2creg::read8(bus, 0x48, 0x01, &conf));
    eq("...untouched", conf, 0xAA);
  }
  {
    FakeBus bus;
    yes("write8 ACKed -> true", i2creg::write8(bus, 0x48, 0x01, 0x28));
    yes("...sent [0x01, 0x28]", bus.lastWrite.size() == 2 && bus.lastWrite[0] == 0x01 && bus.lastWrite[1] == 0x28);
    bus.endStopRet = 2;
    yes("write8 NACKed -> false", !i2creg::write8(bus, 0x48, 0x01, 0x28));
    bus.endStopRet = 0;
    yes("write16 sends MSB first", i2creg::write16(bus, 0x48, 0x02, 0x4B00)
        && bus.lastWrite.size() == 3 && bus.lastWrite[1] == 0x4B && bus.lastWrite[2] == 0x00);
  }

  std::puts("\n-- a failed read is NaN, never the last good value ------------------------");
  {
    FakeBus bus; Detector d;
    Reading r = sample(bus, 0x48, d, 0, false);
    yes("good read -> 19.625 C, valid", r.readOk && r.step.valid && r.celsius == 19.625f);
    bus.deliver = 0;
    r = sample(bus, 0x48, d, 1 * S, false);
    yes("next read fails -> NaN (not 19.625)", !r.readOk && !r.step.valid && std::isnan(r.celsius));
    bus.deliver = 1;
    r = sample(bus, 0x48, d, 2 * S, true);
    yes("a short read -> NaN too", !r.readOk && std::isnan(r.celsius));
    bus.deliver = 99;
    r = sample(bus, 0x48, d, 3 * S, false);
    yes("the bus answers again -> 19.625 C, valid", r.readOk && r.step.valid && r.celsius == 19.625f);
  }

  std::puts("\n-- natural variation passes ----------------------------------------------");
  {
    // 6 h parked moving one LSB every 15 min (just under the 16-min natural
    // maximum), then 2 h charging moving every 60 s, then a 29-min engine run
    // that holds one value: nothing may trip.
    FakeBus bus; Detector d;
    float c = 18.0f;
    uint32_t t = 0;
    bool allValid = true;
    for (; t < 6 * HR; t += S) {
      if (t % (15 * MIN) == 0) c += 0.0625f;
      bus.value = regFor(c);
      allValid = allValid && sample(bus, 0x48, d, t, false).step.valid;
    }
    for (uint32_t end = t + 2 * HR; t < end; t += S) {
      if (t % MIN == 0) c += 0.0625f;
      bus.value = regFor(c);
      allValid = allValid && sample(bus, 0x48, d, t, true).step.valid;
    }
    c += 0.0625f; bus.value = regFor(c);
    for (uint32_t end = t + 29 * MIN; t < end; t += S)
      allValid = allValid && sample(bus, 0x48, d, t, true).step.valid;
    yes("6 h parked + 2 h charging + a 29-min flat engine run: all valid", allValid);
    eq("no trips", d.trips, 0u);
  }

  std::puts("\n-- identical value while charging: invalid after 30 min ------------------");
  {
    FakeBus bus; Detector d;
    unsigned tripped = 0, reinits = 0;
    bool validAt30 = false, validAfter = true;
    for (uint32_t t = 0; t <= 30 * MIN + 1 * S; t += S) {
      const Reading r = sample(bus, 0x48, d, t, true);
      if (r.step.event == Event::Tripped) tripped++;
      if (r.step.reinit) reinits++;
      if (t == 30 * MIN) validAt30 = r.step.valid;
      if (t == 30 * MIN + 1 * S) validAfter = r.step.valid || !std::isnan(r.celsius);
    }
    yes("at exactly 30 min of engine running: still valid", validAt30);
    yes("at 30 min + 1 s: invalid, NaN", !validAfter);
    eq("tripped once", tripped, 1u);
    eq("re-init requested at the trip", reinits, 1u);
    yes("stuck() latched", d.stuck);
  }

  std::puts("\n-- identical value while parked: valid under 3 h, invalid after ----------");
  {
    FakeBus bus; Detector d;
    bool allValidUnder3h = true;
    uint32_t t = 0;
    for (; t <= 3 * HR; t += S) allValidUnder3h = allValidUnder3h && sample(bus, 0x48, d, t, false).step.valid;
    yes("parked, one value for exactly 3 h: every reading valid", allValidUnder3h);
    const Reading r = sample(bus, 0x48, d, t, false);
    yes("3 h + 1 s: invalid", !r.step.valid && std::isnan(r.celsius) && r.step.event == Event::Tripped);
  }

  std::puts("\n-- engine time accrues across a park inside one run -----------------------");
  {
    // 20 min charging + 2 h parked + 11 min charging, one value throughout:
    // 31 min of engine running inside a 2 h 31 min run - the engine rule trips.
    FakeBus bus; Detector d;
    uint32_t t = 0, trippedAt = 0;
    auto run = [&](uint32_t dur, bool eng) {
      for (uint32_t end = t + dur; t < end; t += S)
        if (sample(bus, 0x48, d, t, eng).step.event == Event::Tripped) trippedAt = t;
    };
    run(20 * MIN, true); run(2 * HR, false); run(11 * MIN, true);
    yes("tripped in the second drive, past 30 engine-minutes",
        trippedAt > 2 * HR + 20 * MIN && trippedAt <= 2 * HR + 31 * MIN);
  }

  std::puts("\n-- failed reads neither end nor extend the run ---------------------------");
  {
    FakeBus bus; Detector d;
    uint32_t t = 0;
    for (; t < 20 * MIN; t += S) sample(bus, 0x48, d, t, true);
    bus.deliver = 0;
    for (uint32_t end = t + 10 * S; t < end; t += S) sample(bus, 0x48, d, t, true);
    bus.deliver = 99;
    bool tripped = false;
    for (uint32_t end = t + 11 * MIN; t < end; t += S)
      tripped = tripped || sample(bus, 0x48, d, t, true).step.event == Event::Tripped;
    yes("20 min + 10 failed reads + 11 min, same value, engine on: trips", tripped);
  }
  {
    // Offline for 5 h, back with the value it had: only 60 s of the gap is
    // credited, so it is NOT stuck on its first reading back.
    FakeBus bus; Detector d;
    sample(bus, 0x48, d, 0, false);
    bus.deliver = 0;
    for (uint32_t t = S; t < 5 * HR; t += 10 * S) sample(bus, 0x48, d, t, false);
    bus.deliver = 99;
    const Reading r = sample(bus, 0x48, d, 5 * HR, false);
    yes("5 h offline, same value back: valid (not stuck)", r.step.valid && !d.stuck);
    eq("...credited 60 s of the gap, not 5 h", d.runMs, kMaxCreditGapMs);
  }

  std::puts("\n-- recovery: three readings in a row off the stuck value ------------------");
  {
    FakeBus bus; Detector d;
    uint32_t t = 0;
    for (; t <= 31 * MIN; t += S) sample(bus, 0x48, d, t, true);
    yes("stuck after 31 min engine-on", d.stuck);
    Reading r = sample(bus, 0x48, d, t, true); t += S;
    yes("same value: still withheld", !r.step.valid && std::isnan(r.celsius));
    bus.value = regFor(19.6875f);   // one LSB up, as a re-initialised part would read
    r = sample(bus, 0x48, d, t, true); t += S;
    yes("1st moved reading: still withheld (could be a glitch)", !r.step.valid && std::isnan(r.celsius));
    r = sample(bus, 0x48, d, t, true); t += S;
    yes("2nd moved reading: still withheld", !r.step.valid);
    r = sample(bus, 0x48, d, t, true); t += S;
    yes("3rd in a row: valid again, 19.6875 C", r.step.valid && r.celsius == 19.6875f);
    yes("...Recovered event", r.step.event == Event::Recovered);
    yes("...latch cleared and the run restarted", !d.stuck && d.runMs == 0 && d.runEngineMs == 0);
    eq("...recoveries", d.recoveries, 1u);
    r = sample(bus, 0x48, d, t, true);
    yes("the next reading (same new value) is valid", r.step.valid);
    // And it can trip again on a fresh freeze.
    const uint32_t from = t;
    for (t += S; t <= from + 31 * MIN; t += S) sample(bus, 0x48, d, t, true);
    eq("a second freeze trips again", d.trips, 2u);
  }
  {
    // Moved readings that are not the same value still count: a real part
    // converting again wanders.
    FakeBus bus; Detector d;
    uint32_t t = 0;
    for (; t <= 31 * MIN; t += S) sample(bus, 0x48, d, t, true);
    const float walk[3] = { 19.6875f, 19.75f, 19.6875f };
    Reading r;
    for (int i = 0; i < 3; ++i, t += S) { bus.value = regFor(walk[i]); r = sample(bus, 0x48, d, t, true); }
    yes("three different moved values in a row: recovered", r.step.valid && r.step.event == Event::Recovered);
  }

  std::puts("\n-- a glitch is not a recovery --------------------------------------------");
  {
    // Frozen at 0x13A0, tripped; the bus completes one corrupted transfer
    // (the field lead-up's 41.25 C) every 5 minutes for 2 h.
    FakeBus bus; Detector d;
    uint32_t t = 0;
    for (; t <= 31 * MIN; t += S) sample(bus, 0x48, d, t, true);
    bool everValid = false, everRecovered = false;
    for (uint32_t end = t + 2 * HR; t < end; t += S) {
      bus.value = (t % (5 * MIN) == 0) ? regFor(41.25f) : 0x13A0;
      const Reading r = sample(bus, 0x48, d, t, false);
      everValid = everValid || r.step.valid;
      everRecovered = everRecovered || r.step.event == Event::Recovered;
    }
    yes("24 single glitches over 2 h: never published, never recovered", !everValid && !everRecovered && d.stuck);
    bus.value = regFor(41.25f); sample(bus, 0x48, d, t, false); t += S;
    sample(bus, 0x48, d, t, false); t += S;
    bus.value = 0x13A0; sample(bus, 0x48, d, t, false); t += S;
    yes("two glitch reads then back: the streak resets", d.stuck && d.recoverStreak == 0);
  }

  std::puts("\n-- re-init cadence while stuck --------------------------------------------");
  {
    FakeBus bus; Detector d;
    unsigned reinits = 0;
    for (uint32_t t = 0; t <= 30 * MIN + 1 * S + 25 * MIN; t += S)
      if (sample(bus, 0x48, d, t, true).step.reinit) reinits++;
    eq("trip + every 10 min for 25 min stuck = 3 re-inits", reinits, 3u);
  }

  std::puts("\n-- the field case, replayed ----------------------------------------------");
  {
    // 10:54-11:08Z: 44 failed reads (spread out), one spurious 41.25 C, then
    // 19.625 C for good. Parked 2 h, then a drive.
    FakeBus bus; Detector d;
    uint32_t t = 0;
    bus.value = regFor(18.5f);
    for (; t < 10 * MIN; t += S) sample(bus, 0x48, d, t, false);
    unsigned nanOut = 0;
    for (int i = 0; i < 44; ++i, t += 19 * S) {
      bus.deliver = 0;
      nanOut += std::isnan(sample(bus, 0x48, d, t, false).celsius) ? 1u : 0u;
      bus.deliver = 99;
      sample(bus, 0x48, d, t + S, false);
    }
    eq("all 44 failed reads published as NaN", nanOut, 44u);
    bus.value = regFor(41.25f); sample(bus, 0x48, d, t, false); t += S;
    bus.value = 0x13A0;
    bool validParked = true;
    for (uint32_t end = t + 2 * HR; t < end; t += S) validParked = validParked && sample(bus, 0x48, d, t, false).step.valid;
    yes("frozen at 19.625 C, first 2 h parked: still valid (indistinguishable yet)", validParked);
    uint32_t driveStart = t, trippedAt = 0;
    for (uint32_t end = t + 2 * HR; t < end; t += S) {
      const Reading r = sample(bus, 0x48, d, t, true);
      if (r.step.event == Event::Tripped) trippedAt = t;
    }
    yes("caught 30 min into the drive", trippedAt == driveStart + 30 * MIN);
    yes("withheld for the rest of it", d.stuck);
  }

  std::puts("\n-- the detector survives a reset (RTC memory on the board) ----------------");
  {
    // A run in progress is resumed; the reboot gap is not credited.
    FakeBus bus; Detector d;
    uint32_t t = 0;
    for (; t <= 20 * MIN; t += S) sample(bus, 0x48, d, t, true);
    const Saved v = save(d);
    Detector fresh;
    yes("an intact copy restores", restore(fresh, v, 500));
    yes("...same count, run and engine time", fresh.have && fresh.count == d.count
        && fresh.runMs == d.runMs && fresh.runEngineMs == d.runEngineMs && !fresh.stuck);
    yes("...the clock restarts at the boot's millis()", fresh.lastOkMs == 500);
    sample(bus, 0x48, fresh, 1500, true);
    eq("...first poll after the boot credits 1 s, not the gap", fresh.runMs, d.runMs + 1000);
  }
  {
    // A board that resets every 5 minutes, engine running, frozen value:
    // without persistence it would never reach 30 min.
    FakeBus bus;
    Saved rtc{};
    unsigned boots = 0; bool tripped = false;
    for (; boots < 12 && !tripped; ++boots) {
      Detector d;
      restore(d, rtc, 0);
      for (uint32_t t = 0; t < 5 * MIN; t += S) {
        if (sample(bus, 0x48, d, t, true).step.event == Event::Tripped) { tripped = true; break; }
        rtc = save(d);
      }
    }
    yes("resetting every 5 min, it still trips", tripped);
    eq("...in the 7th boot (30 engine-min watched)", boots, 7u);
  }
  {
    // A stuck verdict outlives the reset, and the first reading after it is withheld.
    FakeBus bus; Detector d;
    uint32_t t = 0;
    for (; t <= 31 * MIN; t += S) sample(bus, 0x48, d, t, true);
    const Saved v = save(d);
    Detector fresh;
    yes("stuck copy restores as stuck", restore(fresh, v, 0) && fresh.stuck);
    yes("...first reading after the reset withheld", std::isnan(sample(bus, 0x48, fresh, 1000, false).celsius));
  }
  {
    // Power-on garbage, a torn copy, a copy from before the first reading.
    Saved junk;
    std::memset(&junk, 0xA5, sizeof(junk));
    Detector d;
    yes("random RTC memory is refused", !restore(d, junk, 0) && !d.have);
    FakeBus bus; Detector live;
    sample(bus, 0x48, live, 0, false);
    sample(bus, 0x48, live, 1000, false);
    Saved v = save(live);
    v.runMs += 1;   // one field changed after the check was taken
    yes("a copy whose check does not match is refused", !restore(d, v, 0) && !d.have);
    Saved m = save(live);
    m.magic ^= 1u;
    yes("a wrong magic is refused", !restore(d, m, 0));
    Detector none;
    yes("nothing to keep before the first good reading", !restore(d, save(none), 0));
  }

  std::puts("\n-- what the estimators get -------------------------------------------------");
  yes("live value wins",                         estimatorTemp(18.0f, 21.0f, false, 0) == 21.0f);
  yes("failed reads: last live value for 60 s",  estimatorTemp(18.0f, NAN, false, 60 * S) == 18.0f);
  yes("...NaN after 60 s (a dead sensor is not 18 C for ever)",
      std::isnan(estimatorTemp(18.0f, NAN, false, 60 * S + 1)));
  yes("stuck: NaN at once",                      std::isnan(estimatorTemp(19.625f, NAN, true, 0)));
  yes("nothing live yet: NaN stays NaN",         std::isnan(estimatorTemp(NAN, NAN, false, 0)));

  std::puts("\n-- engine-running is the wire's ENGINE_RUNNING ----------------------------");
  yes("Cranking -> running",            engineRunning(car::State::Cranking));
  yes("Charging -> running",            engineRunning(car::State::Charging));
  yes("RunningNotCharging -> running",  engineRunning(car::State::RunningNotCharging));
  yes("Resting -> not",                 !engineRunning(car::State::Resting));
  yes("ParkedActive -> not",            !engineRunning(car::State::ParkedActive));
  yes("KeyOn -> not",                   !engineRunning(car::State::KeyOn));
  yes("Unknown -> not (3 h rule only)", !engineRunning(car::State::Unknown));

  std::puts("\n-- clocks and counters ----------------------------------------------------");
  {
    // millis() wraps every 49.7 days; the interval is still right.
    Detector d;
    update(d, true, 314, 0xFFFFF000UL, true);
    update(d, true, 314, 0x00000400UL, true);
    eq("dt across the millis() wrap = 5120 ms", d.runMs, 5120u);
    // A run cannot overflow into "fresh".
    d.runMs = UINT32_MAX - 10; d.stuck = true;
    update(d, true, 314, 0x00000400UL + 30 * S, true);
    eq("runMs saturates", d.runMs, UINT32_MAX);
    yes("...and stays stuck", d.stuck);
  }

  std::printf("\n%s\n", fails ? "FAILED" : "all ok");
  return fails ? 1 : 0;
}
