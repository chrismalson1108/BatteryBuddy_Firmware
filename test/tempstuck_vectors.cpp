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
//
// 0.34.0 (TEM-3) adds, after the 0.33.0 vectors (which still drive the
// unfiltered sample() and pin the detector on its own, unchanged):
//   - the median-of-3 filter poll() now publishes, and the glitch rule it hands
//     the detector; the Conf read-back; the stamp rule the crank and the zero use;
//   - real-data REGRESSION PINS on SYNTHETIC 1 Hz sequences FROM LOGGED ROWS
//     (test/tempfilter_733a_fixture.h, scripts/gen_tempfilter_fixture.py): the
//     board logs one row per ~10 s, so the true 1 Hz readings are unknown.
//     They are not accuracy evidence.

#include "../src/TempStuck.h"
#include "tempfilter_733a_fixture.h"
#include "shared_vectors.h"
#include "shared_util.h"
#include <string>

// The app repo's tempStuckVectors.json (plan B2.4), checked by hash before use; scripts/check_shared_vectors.py
// --app <app checkout> compares this hash with the app file.
static const char* kSharedSha = "8300569e0d12a2fbefa7a74f06094b668892852358666e281274b4cc7fb15c9f";  // shared: tempStuckVectors.json

#include <cmath>
#include <cstdio>
#include <cstring>
#include <cstdlib>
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


  /* ======================================================================== *
   *  0.34.0 (TEM-3): one reader, one value - the median filter
   * ======================================================================== */
  std::puts("\n== 0.34.0: median of the last 3 good reads ====================================");
  // Feed one reading through the filtered path; returns what poll() would publish.
  auto feed = [](FakeBus& bus, Detector& d, Filter& f, uint32_t t, float c, bool eng = false) {
    bus.value = regFor(c);
    return sample(bus, 0x48, d, f, t, eng);
  };
  {
    FakeBus bus; Detector d; Filter f;
    feed(bus, d, f, 0, 19.75f); feed(bus, d, f, S, 19.75f); feed(bus, d, f, 2 * S, 19.75f);
    const Reading a = feed(bus, d, f, 3 * S, 19.75f);
    const Reading b = feed(bus, d, f, 4 * S, 41.25f);
    const Reading c = feed(bus, d, f, 5 * S, 19.75f);
    yes("19.75, 41.25, 19.75 publishes 19.75 at every step",
        a.celsius == 19.75f && b.celsius == 19.75f && c.celsius == 19.75f);
    yes("...the 41.25 read is a glitch, the 19.75 after it is not", b.glitch && !c.glitch);
    eq("...the detector counted one glitch", d.glitches, 1u);
    yes("...and its run was neither ended nor restarted (count still 19.75)", d.count == 316 && !d.stuck);
  }
  {
    // A real 1.7 C step: the first reading after it still publishes the old
    // value, the second publishes the new one.
    FakeBus bus; Detector d; Filter f;
    for (uint32_t t = 0; t < 5 * S; t += S) feed(bus, d, f, t, 20.0f);
    const Reading r1 = feed(bus, d, f, 5 * S, 21.6875f);
    const Reading r2 = feed(bus, d, f, 6 * S, 21.6875f);
    yes("a real 1.7 C step: 1st read still 20.0 (could be a spike)", r1.celsius == 20.0f && !r1.glitch);
    yes("...2nd read publishes 21.6875 - passes after 2 reads", r2.celsius == 21.6875f);
  }
  {
    // A real 3 C step (beyond kSpikeC) is a glitch for ONE read only, and still
    // passes on the second.
    FakeBus bus; Detector d; Filter f;
    for (uint32_t t = 0; t < 5 * S; t += S) feed(bus, d, f, t, 20.0f);
    const Reading r1 = feed(bus, d, f, 5 * S, 23.0f);
    const Reading r2 = feed(bus, d, f, 6 * S, 23.0f);
    yes("a real 3 C step: 1st read is a glitch and publishes 20.0", r1.glitch && r1.celsius == 20.0f);
    yes("...2nd read is not, and publishes 23.0", !r2.glitch && r2.celsius == 23.0f);
  }
  {
    // 1 C/min ramp at 1 Hz on the 0.0625 C grid: the median of a monotone
    // window is its middle element, the reading one poll ago.
    FakeBus bus; Detector d; Filter f;
    std::vector<int16_t> truth, pub;
    for (uint32_t i = 0; i < 600; ++i) {
      const float c = 15.0f + i / 60.0f;
      const int16_t q = static_cast<int16_t>(std::lround(c * 16.0f));
      const Reading r = feed(bus, d, f, i * S, c);
      truth.push_back(q);
      pub.push_back(std::isnan(r.celsius) ? INT16_MIN : static_cast<int16_t>(std::lround(r.celsius * 16.0f)));
    }
    bool lag1 = true;
    for (size_t i = 2; i < pub.size(); ++i) lag1 = lag1 && pub[i] == truth[i - 1];
    yes("1 C/min ramp: from the 3rd read on, published == the reading 1 s earlier (lag <= 1 s)", lag1);
    yes("...and nothing before the window holds 2 agreeing reads", pub[0] == INT16_MIN && pub[1] == truth[1]);
  }
  {
    // Plan amendment C26: what the median does with a BURST of 3 bad reads.
    // It cannot remove a burst of 2 or more: the bad value IS the median then.
    FakeBus bus; Detector d; Filter f;
    uint32_t t = 0;
    for (; t < 5 * S; t += S) feed(bus, d, f, t, 19.75f);
    float p[6];
    const float seq[6] = { 41.25f, 41.25f, 41.25f, 19.75f, 19.75f, 19.75f };
    for (int i = 0; i < 6; ++i, t += S) p[i] = feed(bus, d, f, t, seq[i]).celsius;
    std::printf("    burst 41.25 x3 then 19.75 x3 publishes %.2f %.2f %.2f %.2f %.2f %.2f\n",
                p[0], p[1], p[2], p[3], p[4], p[5]);
    yes("3-read garbage burst: 1st bad read removed (19.75)", p[0] == 19.75f);
    yes("...2nd and 3rd bad reads ARE published (41.25): the median cannot stop a burst",
        p[1] == 41.25f && p[2] == 41.25f);
    yes("...the 1st good read after it is a glitch against the burst and still publishes 41.25", p[3] == 41.25f);
    yes("...the 2nd good read is 19.75 again", p[4] == 19.75f && p[5] == 19.75f);
  }
  {
    // Round-3 review: the burst need not be IDENTICAL. Two consecutive bad
    // reads on the same side of the true value - here 41.25 then 38.0, 3.25 C
    // apart, so each is flagged a glitch - still publish the second one: it is
    // the median of [19.75, 41.25, 38.0], and again of [41.25, 38.0, 19.75]
    // on the next poll, where the first real read back is itself a glitch
    // against the two garbage reads. The glitch flag does not stop it. Pinned
    // exactly, so the documented limitation cannot read narrower than this.
    FakeBus bus; Detector d; Filter f;
    uint32_t t = 0;
    for (; t < 5 * S; t += S) feed(bus, d, f, t, 19.75f);
    float p[4]; bool g[4];
    const float seq[4] = { 41.25f, 38.0f, 19.75f, 19.75f };
    for (int i = 0; i < 4; ++i, t += S) {
      const Reading r = feed(bus, d, f, t, seq[i]);
      p[i] = r.celsius; g[i] = r.glitch;
    }
    std::printf("    19.75 x5, 41.25, 38.0, 19.75, 19.75 publishes %.2f %.2f %.2f %.2f (glitch %d %d %d %d)\n",
                p[0], p[1], p[2], p[3], g[0], g[1], g[2], g[3]);
    yes("distinct 2-read burst: publishes 19.75, 38.0, 38.0, 19.75",
        p[0] == 19.75f && p[1] == 38.0f && p[2] == 38.0f && p[3] == 19.75f);
    yes("...both garbage reads AND the 1st real read after them are glitch = true; the 2nd is not",
        g[0] && g[1] && g[2] && !g[3]);
    yes("...the sensor stays live throughout (glitches never latch it)", !d.stuck);
  }
  {
    // Contrast: two bad reads on OPPOSITE sides of the true value never become
    // the median - 19.75 is published at every step.
    FakeBus bus; Detector d; Filter f;
    uint32_t t = 0;
    for (; t < 5 * S; t += S) feed(bus, d, f, t, 19.75f);
    float p[4];
    const float seq[4] = { 41.25f, -5.0f, 19.75f, 19.75f };
    for (int i = 0; i < 4; ++i, t += S) p[i] = feed(bus, d, f, t, seq[i]).celsius;
    yes("2 bad reads on opposite sides (41.25, -5.0): 19.75 published at every step",
        p[0] == 19.75f && p[1] == 19.75f && p[2] == 19.75f && p[3] == 19.75f);
  }
  {
    // Fewer than 3 in the window: a lone reading is not a median.
    FakeBus bus; Detector d; Filter f;
    const Reading r0 = feed(bus, d, f, 0, 20.0f);
    const Reading r1 = feed(bus, d, f, S, 20.0625f);
    yes("first read after boot: NaN (a lone reading is not a median)", std::isnan(r0.celsius) && r0.step.valid);
    yes("second read agreeing within 2 C: the newer one (20.0625), not an average", r1.celsius == 20.0625f);
    FakeBus bus2; Detector d2; Filter f2;
    feed(bus2, d2, f2, 0, 20.0f);
    const Reading q1 = feed(bus2, d2, f2, S, 41.25f);
    const Reading q2 = feed(bus2, d2, f2, 2 * S, 20.0f);
    yes("two disagreeing by > 2 C: NaN (either could be the spike)", std::isnan(q1.celsius));
    yes("...the third decides: median 20.0", q2.celsius == 20.0f);
  }
  {
    // A failed read is still NaN (0.33.0), and after > 5 s of them the window
    // is emptied: the first reading back is not a median with old values.
    FakeBus bus; Detector d; Filter f;
    uint32_t t = 0;
    for (; t < 3 * S; t += S) feed(bus, d, f, t, 30.0f);
    bus.deliver = 0;
    const Reading fail = sample(bus, 0x48, d, f, t, false); t += S;
    yes("a failed read publishes NaN, not the median", std::isnan(fail.celsius));
    bus.deliver = 99;
    const Reading back = feed(bus, d, f, t, 30.0f); t += S;
    yes("...one failed read later: the window still holds 3 fresh reads -> 30.0", back.celsius == 30.0f);
    bus.deliver = 0;
    for (uint32_t end = t + 6 * S; t < end; t += S) sample(bus, 0x48, d, f, t, false);
    bus.deliver = 99;
    const Reading after = feed(bus, d, f, t, 25.0f);
    yes("6 s of failed reads: window emptied, first reading back is NaN (not 30.0)", std::isnan(after.celsius) && f.n == 1);
  }
  {
    // Median-of-3 never invents a value: 20,000 reads of a wandering signal
    // with random spikes and failed reads; whatever is published is one of the
    // counts in the window at that moment.
    FakeBus bus; Detector d; Filter f;
    uint32_t rng = 12345u;
    auto next = [&]() { rng = rng * 1103515245u + 12345u; return (rng >> 8) & 0xFFFFu; };
    float c = 20.0f;
    bool invented = false;
    for (uint32_t i = 0; i < 20000; ++i) {
      c += ((int)(next() % 3) - 1) * 0.0625f;
      const unsigned roll = next() % 100;
      bus.deliver = (roll < 3) ? 0 : 99;
      bus.value = regFor(roll >= 97 ? c + 25.0f : c);
      const Reading r = sample(bus, 0x48, d, f, i * S, false);
      if (std::isnan(r.celsius)) continue;
      const int16_t m = static_cast<int16_t>(std::lround(r.celsius * 16.0f));
      bool inWin = false;
      for (uint8_t k = 0; k < f.n; ++k) inWin = inWin || f.count[k] == m;
      invented = invented || !inWin;
    }
    yes("20,000 reads with spikes and failures: every published value is a delivered count", !invented);
  }

  std::puts("\n== 0.34.0: glitches neither extend nor end a run ===============================");
  {
    // A frozen register that glitches once every 5 min. 0.33.0's unfiltered
    // path restarted the run at every glitch AND at the return, so it never
    // tripped; with the glitch rule it trips 30 engine-minutes in.
    FakeBus bus; Detector d0, d1; Filter f1;
    uint32_t trip0 = 0, trip1 = 0, glitchesAtTrip = 0;
    for (uint32_t t = 0; t <= 2 * HR; t += S) {
      bus.value = (t > 0 && t % (5 * MIN) == 0) ? regFor(41.25f) : 0x13A0;
      if (sample(bus, 0x48, d0, t, true).step.event == Event::Tripped && !trip0) trip0 = t;
      if (sample(bus, 0x48, d1, f1, t, true).step.event == Event::Tripped && !trip1) { trip1 = t; glitchesAtTrip = d1.glitches; }
    }
    yes("frozen + a glitch every 5 min, 2 h engine on: the 0.33.0 path never trips", trip0 == 0);
    yes("...the 0.34.0 path trips, ~30 engine-min in (glitch seconds not credited)",
        trip1 > 30 * MIN && trip1 <= 30 * MIN + 10 * S);
    yes("...reason engine-30min", d1.reason == Reason::Engine30);
    eq("...glitches counted before the trip (5, 10, 15, 20, 25, 30 min)", glitchesAtTrip, 6u);
    eq("...and the 24 of the whole 2 h are all counted, none a recovery", d1.glitches, 24u);
    yes("...still stuck at the end", d1.stuck && d1.recoveries == 0);
  }
  {
    // A glitch's interval is consumed, not credited.
    Detector d;
    update(d, true, 314, 0, true);
    update(d, true, 314, 1000, true);
    update(d, true, 660, 2000, true, true);   // glitch
    eq("[F, F, glitch]: 1 s credited, the glitch's second is not", d.runMs, 1000u);
    update(d, true, 314, 3000, true);
    eq("...the next F credits its own 1 s only", d.runMs, 2000u);
    yes("...and the run's value is still F", d.count == 314 && d.have);
  }
  {
    // While stuck, a glitch is not a step towards recovery, and three moved
    // reads still recover - one more when the first moved read is a glitch.
    FakeBus bus; Detector d; Filter f;
    uint32_t t = 0;
    for (; t <= 31 * MIN; t += S) feed(bus, d, f, t, 19.625f, true);
    yes("stuck after 31 min engine-on, via the filtered path", d.stuck && d.reason == Reason::Engine30);
    bool everValid = false;
    for (uint32_t end = t + 2 * HR; t < end; t += S) {
      const Reading r = feed(bus, d, f, t, (t % (5 * MIN) == 0) ? 41.25f : 19.625f, false);
      everValid = everValid || r.step.valid;
    }
    yes("stuck + single glitches for 2 h: never published, never recovered", !everValid && d.stuck);
    Reading r;
    r = feed(bus, d, f, t, 19.6875f, false); t += S;
    r = feed(bus, d, f, t, 19.6875f, false); t += S;
    yes("2 moved reads: still withheld", !r.step.valid && std::isnan(r.celsius));
    r = feed(bus, d, f, t, 19.6875f, false); t += S;
    yes("3rd moved read: recovered, publishes 19.6875", r.step.event == Event::Recovered && r.celsius == 19.6875f);
    yes("...reason back to none", d.reason == Reason::None);
  }
  {
    FakeBus bus; Detector d; Filter f;
    uint32_t t = 0;
    for (; t <= 31 * MIN; t += S) feed(bus, d, f, t, 19.625f, true);
    int reads = 0; Reading r;
    do { r = feed(bus, d, f, t, 25.0f, false); t += S; ++reads; } while (!r.step.valid && reads < 10);
    eq("stuck at 19.625, the part comes back 5.4 C away: recovers on the 4th read (1st is a glitch)", reads, 4);
    yes("...publishing 25.0", r.celsius == 25.0f);
  }
  {
    // Review round 2: a read EQUAL to the stuck value resets the recovery
    // streak even when the window flags it a glitch (the 0.33.0 rule). The
    // case: frozen at 19.625, and the bus delivering PAIRS of identical
    // garbage between single frozen reads (A, A, F, ...). Before the fix the
    // F reads were glitches that left the streak alone, so it climbed on the
    // garbage, recovered on the 5th read and published 41.25 C from then on.
    // The 0.33.0 path (d0, unfiltered) is driven in step as the reference.
    FakeBus bus; Detector d0, d; Filter f;
    uint32_t t = 0;
    for (; t <= 31 * MIN; t += S) { bus.value = 0x13A0; sample(bus, 0x48, d0, t, true); sample(bus, 0x48, d, f, t, true); }
    yes("both paths stuck at 19.625 after 31 engine-min", d0.stuck && d.stuck && d0.count == 314 && d.count == 314);
    const float pat[3] = { 41.25f, 41.25f, 19.625f };
    Reading r;
    for (int i = 0; i < 3; ++i, t += S) { r = feed(bus, d, f, t, pat[i]); sample(bus, 0x48, d0, t, false); }
    yes("A, A, F: the frozen read is a glitch to the window...", r.glitch);
    eq("...and still resets the streak", d.recoverStreak, 0u);
    bool everRecovered = false, everValid = false, refRecovered = false; unsigned nan = 0;
    for (int i = 0; i < 60; ++i, t += S) {
      r = feed(bus, d, f, t, pat[i % 3]);
      everRecovered = everRecovered || r.step.event == Event::Recovered;
      everValid = everValid || r.step.valid;
      nan += std::isnan(r.celsius) ? 1u : 0u;
      refRecovered = refRecovered || sample(bus, 0x48, d0, t, false).step.event == Event::Recovered;
    }
    yes("A, A, F repeated 60 reads: never recovered, never valid, still stuck", !everRecovered && !everValid && d.stuck);
    eq("...every one of the 60 published as NaN", nan, 60u);
    yes("...the same as the 0.33.0 path (never recovers either)", !refRecovered && d0.stuck);
  }
  {
    // Parity, not endorsement: A, A, F, A, A, A recovers on the 6th read on
    // BOTH paths - three equal moved reads in a row are a moved part as far
    // as either can tell. The fix does not make 0.34.0 slower than 0.33.0 here.
    FakeBus bus; Detector d0, d; Filter f;
    uint32_t t = 0;
    for (; t <= 31 * MIN; t += S) { bus.value = 0x13A0; sample(bus, 0x48, d0, t, true); sample(bus, 0x48, d, f, t, true); }
    const float seq[6] = { 41.25f, 41.25f, 19.625f, 41.25f, 41.25f, 41.25f };
    int at = 0, at0 = 0;
    for (int i = 0; i < 6; ++i, t += S) {
      if (feed(bus, d, f, t, seq[i]).step.event == Event::Recovered && !at) at = i + 1;
      if (sample(bus, 0x48, d0, t, false).step.event == Event::Recovered && !at0) at0 = i + 1;
    }
    eq("A, A, F, A, A, A: 0.33.0 path recovers on read", at0, 6);
    eq("...0.34.0 filtered path on the same read", at, 6);
  }
  {
    // The property behind the fix, on 2,000 random post-trip sequences: the
    // filtered path's recovery streak never exceeds the 0.33.0 path's (its
    // increments are a subset - non-glitch moved reads only - and its resets a
    // superset), so it never recovers EARLIER than 0.33.0 would have. Only up
    // to the first recovery: after it the two runs start on different values.
    // Alphabet: F, F +/- 1 count (natural), F +/- 40 counts (garbage, > kSpikeCounts).
    const int16_t offs[5] = { 0, 1, -1, 40, -40 };
    uint32_t lcg = 12345u;
    bool streakNeverAhead = true, neverEarlier = true;
    unsigned recovered = 0;
    for (int trial = 0; trial < 2000; ++trial) {
      FakeBus bus; Detector d0, d; Filter f;
      uint32_t t = 0;
      for (; t <= 31 * MIN; t += S) { bus.value = 0x13A0; sample(bus, 0x48, d0, t, true); sample(bus, 0x48, d, f, t, true); }
      bool rec0 = false;
      for (int i = 0; i < 40; ++i, t += S) {
        lcg = lcg * 1103515245u + 12345u;
        bus.value = static_cast<uint16_t>((314 + offs[(lcg >> 16) % 5]) * 16);
        const bool r0 = sample(bus, 0x48, d0, t, false).step.event == Event::Recovered;
        const bool r1 = sample(bus, 0x48, d, f, t, false).step.event == Event::Recovered;
        if (r1 && !rec0 && !r0) neverEarlier = false;
        rec0 = rec0 || r0;
        if (r1) { ++recovered; break; }
        if (!rec0 && d.recoverStreak > d0.recoverStreak) streakNeverAhead = false;
      }
    }
    yes("2,000 random sequences: filtered streak never ahead of the 0.33.0 streak", streakNeverAhead);
    yes("...and the filtered path never recovers before the 0.33.0 path", neverEarlier);
    yes("...(non-vacuous: some sequences do recover)", recovered > 100);
  }
  {
    // The 0.33.0 timing, through the filtered path: a value that never moves
    // trips at exactly the same moment (no glitch, no change).
    FakeBus bus; Detector d; Filter f;
    bool validAt30 = false, validAfter = true;
    for (uint32_t t = 0; t <= 30 * MIN + 1 * S; t += S) {
      const Reading r = sample(bus, 0x48, d, f, t, true);
      if (t == 30 * MIN) validAt30 = r.step.valid && r.celsius == 19.625f;
      if (t == 30 * MIN + 1 * S) validAfter = r.step.valid || !std::isnan(r.celsius);
    }
    yes("filtered path: valid at exactly 30 min engine-on, NaN at 30 min + 1 s", validAt30 && !validAfter);
    FakeBus bus2; Detector d2; Filter f2;
    uint32_t t = 0;
    for (; t <= 3 * HR; t += S) sample(bus2, 0x48, d2, f2, t, false);
    const Reading r = sample(bus2, 0x48, d2, f2, t, false);
    yes("filtered path: parked, trips at 3 h + 1 s, reason any-3h",
        r.step.event == Event::Tripped && d2.reason == Reason::Any3h && std::isnan(r.celsius));
  }

  std::puts("\n== 0.34.0: Conf read-back ======================================================");
  yes("configOk(0x28, expected 0x28)",                          p3t1755::configOk(0x28, 0x28));
  yes("Conf 0x29 (SD set) fails",                               !p3t1755::configOk(0x29, 0x28));
  yes("OS is not compared (0xA8 vs 0x28 passes)",               p3t1755::configOk(0xA8, 0x28));
  yes("a changed conversion time fails (0x48 vs 0x28)",         !p3t1755::configOk(0x48, 0x28));
  yes("...unless it is what was last written (0x48 vs 0x48: C26)", p3t1755::configOk(0x48, 0x48));
  yes("SD = 1 alone fails, even if SD was written (0x29 vs 0x29)", !p3t1755::configOk(0x29, 0x29));
  yes("a changed fault queue / POL / TM fails",
      !p3t1755::configOk(0x30, 0x28) && !p3t1755::configOk(0x2C, 0x28) && !p3t1755::configOk(0x2A, 0x28));
  eq("the mask is SD|TM|POL|F|CR = 0x7F", p3t1755::kConfCheckMask, 0x7F);
  {
    // Conf 0x29 read back mid-run: stuck AT ONCE, re-init asked, and then
    // three moved reads are needed even though the part converts again.
    FakeBus bus; Detector d; Filter f;
    uint32_t t = 0;
    for (; t < 10 * MIN; t += S) feed(bus, d, f, t, 21.0f);
    bus.value = 0x0029;   // the Conf byte the part sends
    const ConfCheck c = checkConf(bus, 0x48, 0x28, d, t);
    yes("Conf 0x29: read ok, fails the check, NEW trip, re-init asked",
        c.readOk && c.conf == 0x29 && !c.ok && c.tripped && c.reinit);
    yes("...stuck at once, reason conf, after only 10 min of readings", d.stuck && d.reason == Reason::Conf);
    eq("...one trip", d.trips, 1u);
    Reading r = feed(bus, d, f, t, 21.0f); t += S;
    yes("...the next reading (same value) is withheld", !r.step.valid && std::isnan(r.celsius));
    for (int i = 0; i < 2; ++i, t += S) r = feed(bus, d, f, t, 21.0625f);
    yes("...2 moved reads: still withheld", std::isnan(r.celsius));
    r = feed(bus, d, f, t, 21.0625f); t += S;
    yes("...3rd moved read: recovered", r.step.event == Event::Recovered && r.celsius == 21.0625f);
  }
  {
    FakeBus bus; Detector d; Filter f;
    for (uint32_t t = 0; t < 3 * S; t += S) feed(bus, d, f, t, 21.0f);
    bus.value = 0x0028;
    const ConfCheck ok = checkConf(bus, 0x48, 0x28, d, 3 * S);
    yes("Conf 0x28 read back: ok, nothing happens", ok.readOk && ok.ok && !ok.tripped && !ok.reinit && !d.stuck);
    bus.deliver = 0;
    const ConfCheck failed = checkConf(bus, 0x48, 0x28, d, 4 * S);
    yes("a failed Conf read decides nothing", !failed.readOk && failed.ok && !failed.reinit && !d.stuck);
  }
  {
    // Already stuck (engine rule) and Conf is bad: not a new trip, the reason
    // is kept, and the recovery streak restarts.
    FakeBus bus; Detector d; Filter f;
    uint32_t t = 0;
    for (; t <= 31 * MIN; t += S) feed(bus, d, f, t, 19.625f, true);
    feed(bus, d, f, t, 19.6875f); t += S;
    feed(bus, d, f, t, 19.6875f); t += S;
    eq("stuck, 2 moved reads so far", d.recoverStreak, 2);
    bus.value = 0x0029;
    const ConfCheck c = checkConf(bus, 0x48, 0x28, d, t);
    yes("Conf bad while already stuck: re-init, not a new trip, reason kept",
        c.reinit && !c.tripped && d.reason == Reason::Engine30 && d.trips == 1);
    eq("...the streak restarts (moved reads must follow the re-init)", d.recoverStreak, 0);
  }
  {
    // No reading yet this boot: there is no value to hold, so any real count
    // moves off the kNoCount run - and still only after 3 reads.
    FakeBus bus; Detector d; Filter f;
    bus.value = 0x0029;
    const ConfCheck c = checkConf(bus, 0x48, 0x28, d, 0);
    yes("Conf bad before any reading: stuck, reason conf", c.tripped && d.stuck && d.count == kNoCount);
    Reading r;
    for (int i = 0; i < 2; ++i) r = feed(bus, d, f, (i + 1) * S, 20.0f);
    yes("...first 2 readings withheld", std::isnan(r.celsius));
    r = feed(bus, d, f, 3 * S, 20.0f);
    yes("...3rd recovers and publishes 20.0", r.step.event == Event::Recovered && r.celsius == 20.0f);
  }

  std::puts("\n== 0.34.0 round 3: SD = 1 at boot trips at once (tripConfAtBoot) ==============");
  {
    // Fresh boot (nothing restored), Conf read SD = 1, the restart write
    // NACKed, the Temp register read back 19.625 (count 314): the frozen value.
    FakeBus bus; Detector d; Filter f;
    const bool tripped = tripConfAtBoot(d, 0, /*restarted=*/false, /*haveFrozen=*/true, 314);
    yes("SD = 1 at boot, restart FAILED: a new trip, stuck, reason conf", tripped && d.stuck && d.reason == Reason::Conf);
    yes("...held on the frozen value read at boot (314), not kNoCount", d.count == 314);
    bool anyPublished = false, anyRecovered = false;
    for (uint32_t i = 1; i <= 60; ++i) {
      const Reading r = feed(bus, d, f, i * S, 19.625f);
      anyPublished = anyPublished || !std::isnan(r.celsius);
      anyRecovered = anyRecovered || r.step.event == Event::Recovered;
    }
    yes("...60 reads of the frozen register: none published, never recovers", !anyPublished && !anyRecovered && d.stuck);
    // Why the seed: tripConf alone leaves kNoCount, which the frozen register
    // moves off on its first read - it would be published from the 3rd read.
    FakeBus bus2; Detector d2; Filter f2;
    tripConf(d2, 0);
    Reading r2;
    for (uint32_t i = 1; i <= 3; ++i) r2 = feed(bus2, d2, f2, i * S, 19.625f);
    yes("(contrast: tripConf alone recovers onto the frozen 19.625 on the 3rd read)",
        r2.step.event == Event::Recovered && r2.celsius == 19.625f);
    const Saved v = save(d);
    Detector back;
    yes("...the boot latch survives a further reset (count 314, conf, the 60 s watched on it)",
        restore(back, v, 0) && back.stuck && back.reason == Reason::Conf && back.count == 314 && back.runMs == 60 * S);
  }
  {
    // The restart write was ACKed: the part converts again, so the count is
    // not seeded - 3 live reads release it, as at runtime.
    FakeBus bus; Detector d; Filter f;
    const bool tripped = tripConfAtBoot(d, 0, /*restarted=*/true, /*haveFrozen=*/true, 314);
    yes("SD = 1 at boot, restart ACKed: stuck, reason conf, count kNoCount (no seed)",
        tripped && d.stuck && d.reason == Reason::Conf && d.count == kNoCount);
    Reading r;
    for (uint32_t i = 1; i <= 2; ++i) r = feed(bus, d, f, i * S, 20.0f);
    yes("...first 2 live reads withheld", std::isnan(r.celsius) && d.stuck);
    r = feed(bus, d, f, 3 * S, 20.0f);
    yes("...the 3rd recovers and publishes 20.0", r.step.event == Event::Recovered && r.celsius == 20.0f);
  }
  {
    // A latch restored from before the reset (Engine30 on 21.0 C = 336), then
    // SD = 1 at boot with a failed restart and the register now holding 314.
    FakeBus bus; Detector d; Filter f;
    d.have = true; d.count = 336; d.stuck = true; d.reason = Reason::Engine30;
    d.runMs = 40 * 60 * S; d.runEngineMs = 31 * 60 * S; d.recoverStreak = 2;
    const bool tripped = tripConfAtBoot(d, 0, /*restarted=*/false, /*haveFrozen=*/true, 314);
    yes("restored latch + SD = 1 + restart FAILED: not a new trip, original reason kept",
        !tripped && d.stuck && d.reason == Reason::Engine30);
    yes("...streak restarted, held on the frozen 314 with a fresh run",
        d.recoverStreak == 0 && d.count == 314 && d.runMs == 0 && d.runEngineMs == 0);
    bool anyPublished = false;
    for (uint32_t i = 1; i <= 30; ++i) anyPublished = anyPublished || !std::isnan(feed(bus, d, f, i * S, 19.625f).celsius);
    yes("...30 frozen reads: none published", !anyPublished && d.stuck);
  }
  {
    // A LIVE detector restored from before the reset, then SD = 1 + failed restart.
    Detector d;
    d.have = true; d.count = 336; d.runMs = 5 * 60 * S;
    const bool tripped = tripConfAtBoot(d, 0, false, true, 314);
    yes("restored live run + SD = 1 + restart FAILED: a new trip, reason conf, held on 314",
        tripped && d.stuck && d.reason == Reason::Conf && d.count == 314 && d.runMs == 0);
  }
  {
    // No Temp read at boot either: nothing to seed with; the latch keeps
    // tripConf's kNoCount and the first poll's Conf check is the next look.
    Detector d;
    const bool tripped = tripConfAtBoot(d, 0, false, /*haveFrozen=*/false, 314);
    yes("SD = 1, restart FAILED, Temp read FAILED: stuck, reason conf, count kNoCount",
        tripped && d.stuck && d.reason == Reason::Conf && d.count == kNoCount);
  }

  std::puts("\n== 0.34.0: the reason survives a reset ==========================================");
  {
    FakeBus bus; Detector d; Filter f;
    for (uint32_t t = 0; t < 3 * S; t += S) feed(bus, d, f, t, 21.0f);
    bus.value = 0x0029;
    checkConf(bus, 0x48, 0x28, d, 3 * S);
    Detector back;
    yes("a Conf trip restores as stuck, reason conf", restore(back, save(d), 0) && back.stuck && back.reason == Reason::Conf);
    Saved old = save(d);
    old.reason = 0;   // what 0.33.0 wrote in that byte (padding)
    Detector b2;
    yes("a 0.33.0 copy (byte 0) still restores: reason derived from its runs",
        restore(b2, old, 0) && b2.stuck && b2.reason == Reason::Any3h);
    yes("reason names: none / engine-30min / any-3h / conf",
        !std::strcmp(reasonName(Reason::None), "none") && !std::strcmp(reasonName(Reason::Engine30), "engine-30min")
        && !std::strcmp(reasonName(Reason::Any3h), "any-3h") && !std::strcmp(reasonName(Reason::Conf), "conf"));
    yes("Saved is still 20 bytes", sizeof(Saved) == 20);
  }
  {
    // A Conf trip BEFORE the boot's first good reading holds count = kNoCount.
    // It survives a reset like any other Conf latch (B1.8 review), and only in
    // exactly that shape.
    FakeBus bus; Detector d; Filter f;
    bus.value = 0x0029;
    checkConf(bus, 0x48, 0x28, d, 0);
    const Saved v = save(d);
    yes("a Conf trip before any reading is kept (magic set, count kNoCount)", v.magic == kSavedMagic && v.count == kNoCount);
    Detector back;
    yes("...and restores as stuck, reason conf, count kNoCount",
        restore(back, v, 0) && back.stuck && back.reason == Reason::Conf && back.count == kNoCount);
    Reading r;
    for (int i = 0; i < 2; ++i) r = feed(bus, back, f, (i + 1) * S, 20.0f);
    yes("...after the reset the first 2 readings are withheld", std::isnan(r.celsius) && back.stuck);
    r = feed(bus, back, f, 3 * S, 20.0f);
    yes("...the 3rd recovers and publishes 20.0", r.step.event == Event::Recovered && r.celsius == 20.0f);
    yes("0.33.0's 12-bit range check (-2048..2047) refuses this copy: no latch, nothing published",
        v.count < -2048 || v.count > 2047);
    Saved wrongReason = v; wrongReason.reason = static_cast<uint8_t>(Reason::Any3h);
    Detector x1;
    yes("kNoCount with reason any-3h: refused", !restore(x1, wrongReason, 0) && !x1.have);
    Saved oldByte = v; oldByte.reason = 0;
    Detector x2;
    yes("kNoCount with reason byte 0 (a 0.33.0 writer): refused", !restore(x2, oldByte, 0) && !x2.have);
    Saved notStuck = v; notStuck.stuck = 0; notStuck.reason = 0; notStuck.check = savedCheck(notStuck);
    Detector x3;
    yes("kNoCount not stuck: refused", !restore(x3, notStuck, 0) && !x3.have);
    Saved withRun = v; withRun.runMs = 1000; withRun.check = savedCheck(withRun);
    Detector x4;
    yes("kNoCount with a run credited: refused", !restore(x4, withRun, 0) && !x4.have);
    Saved otherBad = v; otherBad.count = -2049; otherBad.check = savedCheck(otherBad);
    Detector x5;
    yes("any other out-of-range count (-2049), even as a Conf latch: refused", !restore(x5, otherBad, 0) && !x5.have);
  }

  std::puts("\n== 0.34.0: what a crank record or a zero may be stamped with ===================");
  yes("finite, live, fresh: stamped",               stampable(21.0f, false, 0));
  yes("5 s old: stamped",                           stampable(21.0f, false, kStampMaxAgeMs));
  yes("5 s + 1 ms old: not",                        !stampable(21.0f, false, kStampMaxAgeMs + 1));
  yes("held stuck: not, whatever the value",        !stampable(19.625f, true, 0));
  yes("NaN: not",                                   !stampable(NAN, false, 0));
  yes("-45 / 130 C (outside the car range): not",   !stampable(-45.0f, false, 0) && !stampable(130.0f, false, 0));
  yes("-44.9 / 129.9 C: stamped",                   stampable(-44.9f, false, 0) && stampable(129.9f, false, 0));

  std::puts("\n== 0.34.0: the new guard constants, pinned by VALUE ============================");
  // Each of these could otherwise be loosened with every vector above still
  // green (B1.8 review): a vector that passes the constant to itself checks
  // nothing about its value. Literals only below - never the constant's name
  // on both sides.
  eq("kSpikeCounts = 32 (2.0 C on the 0.0625 C grid)", kSpikeCounts, 32);
  yes("kSpikeC = 2.0 C", kSpikeC == 2.0f);
  eq("kFilterMaxAgeMs = 5000 ms", kFilterMaxAgeMs, 5000u);
  eq("kStampMaxAgeMs = 5000 ms", kStampMaxAgeMs, 5000u);
  eq("kConfCheckMs = 600000 ms (10 min)", kConfCheckMs, 600000u);
  {
    // The glitch threshold at its boundary: 32 counts from BOTH previous reads
    // is not a glitch, 33 is.
    Filter f;
    push(f, 320, 0); push(f, 320, 1000);
    yes("a read exactly 32 counts (2.0 C) from both previous reads: NOT a glitch", !isGlitch(f, 352) && !isGlitch(f, 288));
    yes("...33 counts (2.0625 C) from both: a glitch",                            isGlitch(f, 353) && isGlitch(f, 287));
    // Each neighbour's comparison at its own boundary (the other far away).
    Filter older; push(older, 320, 0); push(older, 288, 1000);   // 352 is 32 from the OLDER read, 64 from the newer
    yes("exactly 32 counts from the older read, 64 from the newer: NOT a glitch", !isGlitch(older, 352));
    yes("...33 from the older, 65 from the newer: a glitch",                      isGlitch(older, 353));
    Filter newer; push(newer, 288, 0); push(newer, 320, 1000);   // 352 is 64 from the older read, 32 from the newer
    yes("64 counts from the older read, exactly 32 from the newer: NOT a glitch", !isGlitch(newer, 352));
    yes("...65 from the older, 33 from the newer: a glitch",                      isGlitch(newer, 353));
    // The same boundary through the filtered poll path.
    FakeBus bus; Detector d; Filter g;
    for (uint32_t t = 0; t < 3 * S; t += S) { bus.value = static_cast<uint16_t>(320 * 16); sample(bus, 0x48, d, g, t, false); }
    bus.value = static_cast<uint16_t>(352 * 16);
    const Reading at = sample(bus, 0x48, d, g, 3 * S, false);
    FakeBus bus2; Detector d2; Filter g2;
    for (uint32_t t = 0; t < 3 * S; t += S) { bus2.value = static_cast<uint16_t>(320 * 16); sample(bus2, 0x48, d2, g2, t, false); }
    bus2.value = static_cast<uint16_t>(353 * 16);
    const Reading over = sample(bus2, 0x48, d2, g2, 3 * S, false);
    yes("...via sample(): +32 counts is not a glitch, +33 is", !at.glitch && over.glitch && d.glitches == 0 && d2.glitches == 1);
  }
  {
    // A window of 2 publishes its newer count only when they agree within
    // 32 counts.
    Filter f; int16_t m = 0;
    push(f, 320, 0); push(f, 352, 1000);
    yes("2 reads 32 counts apart: the newer one (352)", median(f, &m) && m == 352);
    Filter g;
    push(g, 320, 0); push(g, 353, 1000);
    yes("2 reads 33 counts apart: nothing (NaN)", !median(g, &m));
  }
  {
    // Filter age at its boundary: a count 5000 ms old stays, 5001 ms old leaves.
    Filter f;
    push(f, 320, 0);
    expire(f, 5000);
    eq("a count exactly 5000 ms old stays in the window", f.n, 1);
    expire(f, 5001);
    eq("...5001 ms old: dropped", f.n, 0);
  }
  yes("stampable at exactly 5000 ms old: yes", stampable(21.0f, false, 5000));
  yes("stampable at 5001 ms old: no",          !stampable(21.0f, false, 5001));

  /* ======================================================================== *
   *  REAL DATA - regression pins on SYNTHETIC 1 Hz sequences FROM LOGGED ROWS
   * ======================================================================== */
  std::puts("\n== real data (synthetic 1 Hz from logged rows; regression pins, not evidence) ==");
  using fixture733a::Row;
  // Linear interpolation of the good logged counts to 1 Hz, on the 12-bit grid.
  auto interp = [](const std::vector<Row>& good, uint32_t t) -> int16_t {
    if (t <= good.front().t) return good.front().count;
    for (size_t i = 1; i < good.size(); ++i)
      if (t <= good[i].t) {
        const double a = good[i - 1].count, b = good[i].count;
        const double w = double(t - good[i - 1].t) / double(good[i].t - good[i - 1].t);
        return static_cast<int16_t>(std::lround(a + (b - a) * w));
      }
    return good.back().count;
  };
  {
    // 733a 10-18 10:50-11:15 (board clock): 19.75-19.875 C, 44 failed reads,
    // the spurious 41.25 C at 11:06:56, then the frozen 19.625 C.
    const size_t n = sizeof(fixture733a::kLeadUp1018) / sizeof(Row);
    std::vector<Row> good;
    uint32_t spikeT = 0;
    for (size_t i = 0; i < n; ++i) {
      const Row& r = fixture733a::kLeadUp1018[i];
      if (r.count == fixture733a::kNull) continue;
      if (r.count == 660) { spikeT = r.t; continue; }   // 41.25 C * 16
      good.push_back(r);
    }
    eq("fixture: the 41.25 C read is in the window (11:06:56 board = +1016 s)", spikeT, 1016u);
    // Variant A: each null row is ONE failed read at its second; the seconds
    // between rows are interpolated good reads; 41.25 at its own second.
    // Variant B (worst case): every second from the first to the last null of
    // the long null stretch is a failed read, so the 41.25 arrives alone.
    for (int variant = 0; variant < 2; ++variant) {
      FakeBus bus; Detector d; Filter f;
      float maxPub = -99.0f; unsigned nanOut = 0, pubSpike = 0;
      const uint32_t end = fixture733a::kLeadUp1018[n - 1].t;
      for (uint32_t t = fixture733a::kLeadUp1018[0].t; t <= end; ++t) {
        bool failed = false;
        for (size_t i = 0; i < n; ++i)
          if (fixture733a::kLeadUp1018[i].t == t && fixture733a::kLeadUp1018[i].count == fixture733a::kNull) failed = true;
        if (variant == 1 && t >= 795 && t <= 1086 && t != spikeT) failed = true;
        bus.deliver = failed ? 0 : 99;
        bus.value = static_cast<uint16_t>(static_cast<int16_t>(t == spikeT ? 660 : interp(good, t)) * 16);
        const Reading r = sample(bus, 0x48, d, f, t * S, false);
        if (std::isnan(r.celsius)) { ++nanOut; continue; }
        if (r.celsius > maxPub) maxPub = r.celsius;
        if (r.celsius > 40.0f) ++pubSpike;
      }
      char what[128];
      std::snprintf(what, sizeof(what), "10-18 lead-up, variant %c: never publishes above 20.0 C (max %.4f, %u NaN)",
                    variant ? 'B' : 'A', maxPub, nanOut);
      yes(what, maxPub <= 20.0f && pubSpike == 0);
      yes(variant ? "...variant B: the lone 41.25 C after a 3.5-min outage is not published either"
                  : "...variant A: the 41.25 C read is never published", pubSpike == 0);
      if (variant == 0) yes("...and is not stuck yet (7 min of the freeze, parked)", !d.stuck);
    }
  }
  {
    // The four 10-17 heat soaks after engine-off, first 25 min each
    // (+13.4 / +20.9 / +20.7 / +14.7 C in the first 18 min).
    const Row* soaks[4] = { fixture733a::kSoak0, fixture733a::kSoak1, fixture733a::kSoak2, fixture733a::kSoak3 };
    const size_t sizes[4] = { sizeof(fixture733a::kSoak0) / sizeof(Row), sizeof(fixture733a::kSoak1) / sizeof(Row),
                              sizeof(fixture733a::kSoak2) / sizeof(Row), sizeof(fixture733a::kSoak3) / sizeof(Row) };
    for (int k = 0; k < 4; ++k) {
      std::vector<Row> good(soaks[k], soaks[k] + sizes[k]);
      FakeBus bus; Detector d; Filter f;
      double se = 0.0, maxErr = 0.0; unsigned m = 0, nanOut = 0;
      const uint32_t end = good.back().t;
      for (uint32_t t = 0; t <= end; ++t) {
        const int16_t q = interp(good, t);
        bus.value = static_cast<uint16_t>(q * 16);
        const Reading r = sample(bus, 0x48, d, f, t * S, false);
        if (std::isnan(r.celsius)) { ++nanOut; continue; }
        const double e = r.celsius - q / 16.0;
        se += e * e; ++m;
        if (std::fabs(e) > maxErr) maxErr = std::fabs(e);
      }
      const double rms = std::sqrt(se / m);
      char what[160];
      std::snprintf(what, sizeof(what), "heat soak %d (%+.2f C in %u s): RMS %.4f C <= 0.1, max %.4f, %u NaN, %u glitches",
                    k, (good.back().count - good.front().count) / 16.0, end, rms, maxErr, nanOut, d.glitches);
      yes(what, rms <= 0.1 && nanOut == 1 && d.glitches == 0 && !d.stuck);
    }
  }


  /* ======================================================================== *
   *  SHARED VECTORS - the app's tempStuckVectors.json (plan B2.4)
   * ======================================================================== */
  std::puts("\n== shared vectors: the real 10-18 freeze and the natural runs, ONE CALL PER LOGGED ROW ==");
  // IN-SAMPLE REGRESSION PINS on LOGGED ROWS (10-60 s apart), not the board's 1 Hz reads, and not evidence.
  // Detector::update is driven once per logged row, no glitch flag, with the TRUE clock as its millis (the
  // board's millis did not jump at the 10-18 clock sync). The app runs frozenTemp.frozenRunAround on the same
  // rows (app __tests__/sharedVectors.test.ts): it flags only after 2 h with 10 min of engine; this rule
  // withholds after 3 h parked; neither flags the natural runs.
  {
    yes("tempStuckVectors: the canonical text hashes to kSharedSha", sharedv::sha256Hex(shared::kCanon_tempStuckVectors) == kSharedSha);
    struct R { long long t; bool ok; int16_t count; bool engine; };
    std::vector<R> freeze;
    std::vector<std::pair<std::string, std::vector<R>>> natural;
    long long freezeStart = 0, fwTrip = 0, appFlag = 0;
    std::vector<long long> natFrom, natTo;
    for (const std::string& ln : sharedv::lines(shared::kCanon_tempStuckVectors)) {
      const auto f = sharedv::split(ln, ',');
      auto row = [&]() { bool has = false; const long long c = sharedv::num(f[3], &has);
                         return R{sharedv::num(f[1]), has, (int16_t)c, sharedv::num(f[4]) >= 13200}; };
      if (f[0] == "F") freeze.push_back(row());
      else if (f[0] == "FE") { freezeStart = sharedv::num(f[1]); fwTrip = sharedv::num(f[2]); appFlag = sharedv::num(f[3]); }
      else if (f[0] == "NR") { natural.push_back({f[1], {}}); natFrom.push_back(sharedv::num(f[2])); natTo.push_back(sharedv::num(f[3])); }
      else if (f[0] == "N") natural.back().second.push_back(row());
    }
    Detector d;
    long long tripT = -1;
    Reason tripWhy = Reason::None;
    unsigned withheldBefore = 0, publishedAfter = 0, spikes = 0;
    const long long t0 = freeze.front().t;
    for (const R& r : freeze) {
      const Step st = update(d, r.ok, r.count, (uint32_t)((r.t - t0) * 1000), r.engine);
      if (r.ok && r.count == 660) ++spikes;
      if (st.event == Event::Tripped && tripT < 0) { tripT = r.t; tripWhy = d.reason; }
      if (r.ok && tripT < 0 && !st.valid) ++withheldBefore;
      if (r.ok && tripT >= 0 && r.t > tripT && st.valid) ++publishedAfter;
    }
    eq("rows in the sequence", (long)freeze.size(), 2016L);
    eq("the 41.25 C read is in it once", spikes, 1u);
    eq("first withheld row = the pinned firmwareTripT", tripT, fwTrip);
    yes("...for one value held over 3 h (Any3h), parked", tripWhy == Reason::Any3h);
    yes("...not before 3 h of the frozen value", tripT - freezeStart >= 3 * 3600);
    eq("...180 min after the freeze began (logged cadence)", (long)((tripT - freezeStart) / 60), 180L);
    eq("no good read was withheld before the trip", withheldBefore, 0u);
    eq("no frozen read was published after it", publishedAfter, 0u);
    yes("the app flags later, once a drive adds 10 min of engine (appFlagT, asserted in the app suite)", appFlag > fwTrip);

    eq("natural runs", (long)natural.size(), 2L);
    for (size_t k = 0; k < natural.size(); ++k) {
      Detector n;
      bool tripped = false;
      uint32_t maxEngine = 0;
      const long long n0 = natural[k].second.front().t;
      for (const R& r : natural[k].second) {
        const Step st = update(n, r.ok, r.count, (uint32_t)((r.t - n0) * 1000), r.engine);
        if (st.event == Event::Tripped || n.stuck) tripped = true;
        if (n.runEngineMs > maxEngine) maxEngine = n.runEngineMs;
      }
      char what[128];
      std::snprintf(what, sizeof what, "natural run '%s' (%lld s): never withheld", natural[k].first.c_str(), natTo[k] - natFrom[k]);
      yes(what, !tripped);
      if (natural[k].first == "longest-watched") eq("...longest watched run, ms (16 min parked)", n.longestRunMs, 960000u);
      if (natural[k].first == "longest-engine")  eq("...longest engine-running run, ms (70 s)", maxEngine, 70000u);
    }
  }

  std::printf("\n%s\n", fails ? "FAILED" : "all ok");
  return fails ? 1 : 0;
}
