// sleepcycle_vectors - the automatic sleep cycle's decisions (src/SleepCycle.h),
// and the wiring that no host build can run, as source text.
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/sleepcycle_vectors.cpp -o sc && ./sc
//   (run from the repository root)
//
// A wrong answer here either flattens a battery (never sleeps), hides a car
// from its owner (sleeps when it should not), or misses a start. The board that
// runs it cannot be re-flashed by hand.

#include <cmath>
#include <cstdio>
#include <cstring>
#include <limits>
#include <string>

#include "SleepCycle.h"
#include "ParkSleep.h"
#include "Soc.h"
#include "SocStore.h"
#include "OcvWindows.h"
#include "../lib/Ble/src/BleWire.h"
#include "../lib/Ble/src/Opcodes.h"

using namespace sleepcycle;
using CS = car::State;   // sleepcycle has a State of its own (CHR_SLEEP byte 1)

static int fails = 0;
static void yes(const char* what, bool ok) {
  if (!ok) fails++;
  std::printf("%-86s %s\n", what, ok ? "ok" : "FAIL");
}
static std::string readAll(const char* path) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return "";
  std::string s; char b[4096]; size_t n;
  while ((n = std::fread(b, 1, sizeof b, f)) > 0) s.append(b, n);
  std::fclose(f);
  return s;
}
static bool has(const std::string& s, const char* n) { return s.find(n) != std::string::npos; }
static bool before(const std::string& s, const char* a, const char* b) {
  const size_t i = s.find(a), j = s.find(b);
  return i != std::string::npos && j != std::string::npos && i < j;
}
static std::string body(const std::string& s, const char* sig) {
  const size_t a = s.find(sig);
  if (a == std::string::npos) return "";
  const size_t e = s.find("\n}\n", a);
  return e == std::string::npos ? "" : s.substr(a, e - a);
}
static Wake probe(float v, float a, float ref, uint8_t mv = Config().deltaMv, bool forced = false) {
  Config c; c.deltaMv = mv;
  Probe p; p.volts = v; p.amps = a;
  return judgeProbe(p, std::isfinite(ref), ref, c, forced);
}

int main() {
  const float N = std::numeric_limits<float>::quiet_NaN();
  std::puts("-- configuration ------------------------------------------------------------------");
  {
    const Config d;
    yes("automatic sleep is ON by default", d.enabled && kEnabledByDefault);
    yes("48 h, 60 s, 5 s, 10 mV", d.afterH == 48 && d.periodS == 60 && d.windowS == 5 && d.deltaMv == 10 && valid(d));
    Config c = d; c.periodS = 20; c.windowS = 10; yes("20 s with a 10 s window fits", valid(c));
    c.windowS = 11; yes("20 s with an 11 s window does not (no room to boot and sleep)", !valid(c));
    c = d; c.periodS = 601; yes("over 10 minutes between wakes refused", !valid(c));
    c = d; c.windowS = 2; yes("a 2 s window refused", !valid(c));
    c = d; c.afterH = 0; yes("0 h refused", !valid(c));
    c = d; c.deltaMv = 4; yes("4 mV refused (inside the noise)", !valid(c));
    yes("stored: exactly 1 enables", loadConfig(1, 48, 60, 5, 20).enabled && !loadConfig(2, 48, 60, 5, 20).enabled
        && !loadConfig(0xFF, 48, 60, 5, 20).enabled);
    const Config bad = loadConfig(1, 48, 0xFFFF, 5, 20);
    yes("stored: one bad field gives the defaults, OFF", !bad.enabled && bad.periodS == 60);
    const uint8_t a[7] = { 1, 24, 0, 120, 0, 8, 10 };
    Config out; out.afterH = 777;
    yes("SetSleepConfig 01 1800 7800 08 0a", parseConfig(a, 7, &out) && out.enabled && out.afterH == 24
        && out.periodS == 120 && out.windowS == 8 && out.deltaMv == 10);
    Config keep; keep.afterH = 777;
    uint8_t b[7]; std::memcpy(b, a, 7);
    bool refused = !parseConfig(a, 6, &keep) && !parseConfig(a, 8, &keep) && !parseConfig(nullptr, 7, &keep);
    b[0] = 2; refused = refused && !parseConfig(b, 7, &keep);
    b[0] = 1; b[5] = 200; refused = refused && !parseConfig(b, 7, &keep);
    yes("...a wrong length, flag or field is refused whole, nothing written", refused && keep.afterH == 777);
    uint32_t v = 9;
    yes("console numbers: digits only, up to 5", parseCount("60", &v) && v == 60 && !parseCount("", &v)
        && !parseCount("-1", &v) && !parseCount("6s", &v) && !parseCount("123456", &v) && !parseCount(nullptr, &v) && v == 60);
  }

  std::puts("\n-- the wake's reading -----------------------------------------------------------------");
  yes("no change: keep sleeping",                             probe(12.600f, -0.05f, 12.600f) == Wake::None);
  yes("9 mV down or up: keep sleeping",                       probe(12.591f, 0.0f, 12.600f) == Wake::None && probe(12.609f, 0.0f, 12.600f) == Wake::None);
  yes("10 mV down: awake",                                    probe(12.590f, 0.0f, 12.600f) == Wake::Voltage);
  yes("10 mV up: awake",                                      probe(12.610f, 0.0f, 12.600f) == Wake::Voltage);
  yes("a 20 mV threshold: 20 mV wakes, 19 mV does not",
      probe(12.580f, 0.0f, 12.600f, 20) == Wake::Voltage && probe(12.581f, 0.0f, 12.600f, 20) == Wake::None);
  yes("the first wake only sets the reference",               probe(12.3f, 0.0f, N) == Wake::None);
  yes("0.5 A either way: awake", probe(12.6f, -0.5f, 12.6f) == Wake::Current && probe(12.6f, 0.5f, 12.6f) == Wake::Current);
  yes("0.49 A: keep sleeping",                                probe(12.6f, -0.49f, 12.6f) == Wake::None);
  yes("13.2 V: awake (alternator or charger)",                probe(13.2f, 0.0f, 13.2f) == Wake::Charging);
  yes("NaN, 0 V, 0.9 V: awake, never sleep blind",
      probe(N, 0.0f, 12.6f) == Wake::NoReading && probe(0.0f, 0.0f, 12.6f) == Wake::NoReading
      && probe(0.9f, 0.0f, N) == Wake::NoReading);
  yes("a NaN current alone does not wake it",                 probe(12.6f, N, 12.6f) == Wake::None);
  yes("forced bench cycle: 0 V, 900 A and 13.8 V all keep sleeping",
      probe(0.0f, 0.0f, 0.0f, 20, true) == Wake::None && probe(12.6f, 900.0f, 12.6f, 20, true) == Wake::None
      && probe(13.8f, 0.0f, 13.8f, 20, true) == Wake::None && probe(N, N, 12.6f, 20, true) == Wake::None);
  yes("...but a change still wakes it",                       probe(12.5f, 0.0f, 12.6f, 20, true) == Wake::Voltage);

  std::puts("\n-- the window -------------------------------------------------------------------------");
  {
    const Config c;
    WindowInputs in; in.maySleep = true; in.st = CS::Resting;
    auto st = [&](bool forced = false) { return windowStep(in, c, forced); };
    in.onMs = 9999; yes("waits up to 10 s for advertising to start", st().step == Step::Stay);
    in.onMs = 10000; yes("not advertising after 10 s: awake", st().step == Step::Wake && st().why == Wake::Advertiser);
    in.advRunning = true; in.advForMs = 3200; in.onMs = 4999; yes("on for 4.999 s in all: stay", st().step == Step::Stay);
    in.onMs = 5000; yes("5 s in all, restart included, with nobody: sleep", st().step == Step::Sleep);
    in.onMs = 4819; in.downMs = 180; yes("going down counts too: 4.819 s + 0.180 s is not yet 5", st().step == Step::Stay);
    in.onMs = 4820; yes("...and 4.820 s + 0.180 s is", st().step == Step::Sleep);
    in.onMs = 6400; in.advForMs = 1999; yes("a slow restart: advertising still gets 2 s", st().step == Step::Stay);
    in.advForMs = 2000; yes("...and no more", st().step == Step::Sleep);
    in.onMs = 5000; in.downMs = 0; in.advForMs = 3200;
    in.connected = true; yes("a phone at the last moment wins", st().step == Step::Wake && st().why == Wake::Phone);
    in.connected = false; in.linked = true; yes("a phone that came and went already counts", st().why == Wake::Phone);
    in.linked = false; in.console = true; yes("typing on USB: awake", st().why == Wake::Console);
    in.console = false;
    for (CS s : { CS::ParkedActive, CS::KeyOn, CS::Cranking, CS::Charging, CS::RunningNotCharging }) {
      in.st = s;
      yes(car::name(s), st().step == Step::Wake && st().why == Wake::CarState && st(true).step == Step::Sleep);
    }
    in.st = CS::Unknown; yes("Unknown (no reading yet) does not wake it", st().step == Step::Sleep);
    in.maySleep = false; yes("an OTA or transfer holds it up", st().step == Step::Stay);
    in.onMs = 65000; yes("...and after a minute of that it is awake", st().why == Wake::Blocked);
    yes("60 s period, 5 s on: 55 s asleep", sleepSeconds(c, 5000) == 55 && sleepSeconds(c, 5030) == 55);
    yes("60 s period, 7.4 s on: 53 s asleep", sleepSeconds(c, 7400) == 53);
    yes("up longer than the period: still 5 s", sleepSeconds(c, 90000) == 5 && sleepSeconds(c, 56000) == 5);
    yes("going down: measured, bounded, 0 when unknown", goingDownMs(5180, 5000) == 180 && goingDownMs(9000, 5000) == kMaxDownMs
        && goingDownMs(5180, 0) == 0 && goingDownMs(4000, 5000) == 0);

    // Wakes as SleepAuto runs them, 25 ms a pass: advertising confirmed at advAt, the
    // first loop pass at boot, going down takes down. The shortest and the longest whole
    // time on, after the first.
    struct Span { uint32_t first, least, most; bool slept55; };
    auto hour = [&](uint32_t advAt, uint32_t boot, uint32_t down) {
      Span r = { 0, UINT32_MAX, 0, true };
      uint32_t downMs = 0;
      for (int k = 0; k < 60; ++k) {
        WindowInputs w; w.maySleep = true; w.st = CS::Resting; w.advRunning = true; w.downMs = downMs;
        w.onMs = boot; w.advForMs = boot - advAt;
        while (windowStep(w, c, false).step == Step::Stay) { w.onMs += 25; w.advForMs += 25; }
        const uint32_t whole = w.onMs + down;
        if (k == 0) r.first = whole;
        else {
          if (whole < r.least) r.least = whole;
          if (whole > r.most)  r.most = whole;
          r.slept55 = r.slept55 && sleepSeconds(c, w.onMs + w.downMs) == 55;
        }
        downMs = goingDownMs(whole, w.onMs);
      }
      return r;
    };
    bool fives = true, first = true;
    for (uint32_t advAt : { 200u, 1300u, 2600u }) for (uint32_t down : { 20u, 180u, 400u }) {
      const Span r = hour(advAt, advAt + 1000, down);
      fives = fives && r.least >= 5000 && r.most < 5025 && r.slept55;
      first = first && r.first >= 5000 && r.first < 5025 + down;
    }
    yes("advertising by 2.6 s: an hour of wakes, each on for 5.00-5.03 s in all, then 55 s asleep", fives);
    yes("...the first of a cycle over by the time going down takes, not measured yet", first);
    const Span slow = hour(3500, 4500, 400);
    yes("advertising only at 3.5 s: over by just what its 2 s needs, 5.9 s", slow.least == 5900 && slow.most == 5900);
  }

  std::puts("\n-- when a parked car goes to sleep --------------------------------------------------------");
  {
    Config c; c.enabled = true;
    EntryInputs ok; ok.st = CS::Resting; ok.measuring = true; ok.maySleep = true;
    ok.idleS = 48 * 3600u; ok.calmS = 3600; ok.sinceLinkS = 3600;
    yes("48 h, the last one since the boot: sleep", entry(ok, c).hold == Hold::None && entry(ok, c).inS == 0);
    Config off = c; off.enabled = false;
    yes("off: never", entry(ok, off).hold == Hold::Off && entry(ok, off).inS == kNotScheduled);
    EntryInputs x = ok; x.idleS -= 7200;
    yes("46 h: 2 h to go", entry(x, c).hold == Hold::Waiting && entry(x, c).inS == 7200);
    x.armed = true; yes("...armed: now", entry(x, c).hold == Hold::None);
    x.idleS = 0; x.sinceLinkS = 60;
    yes("armed, a phone left 60 s ago: 59 minutes to go", entry(x, c).hold == Hold::Calm && entry(x, c).inS == 3540);
    x = ok; x.calmS = 3599; yes("a restart 59:59 ago holds it", entry(x, c).hold == Hold::Calm && entry(x, c).inS == 1);
    x = ok; x.connected = true; yes("a phone connected: never", entry(x, c).hold == Hold::Phone);
    x = ok; x.measuring = false; yes("ADC blind: never", entry(x, c).hold == Hold::NotMeasuring);
    x = ok; x.advFault = true; yes("advertiser fault: never", entry(x, c).hold == Hold::Advertiser);
    x = ok; x.maySleep = false; yes("OTA / transfer / held log: not now", entry(x, c).hold == Hold::Busy);
    bool all = true;
    for (CS s : { CS::Unknown, CS::ParkedActive, CS::KeyOn, CS::Cranking, CS::Charging, CS::RunningNotCharging }) {
      x = ok; x.st = s; x.armed = true; all = all && entry(x, c).hold == Hold::NotParked;
    }
    yes("every state but Resting refuses, armed or not", all);

    // What the connected phone reads: the answer once it has gone.
    x = ok; x.connected = true;
    yes("connected, not armed: 48 h after it leaves", entryAfterPhone(x, c).hold == Hold::Waiting && entryAfterPhone(x, c).inS == 48 * 3600u);
    x.armed = true;
    yes("connected, armed: an hour after it leaves", entryAfterPhone(x, c).hold == Hold::Calm && entryAfterPhone(x, c).inS == 3600);
    x.measuring = false; yes("...or never, and why", entryAfterPhone(x, c).hold == Hold::NotMeasuring && entryAfterPhone(x, c).inS == kNotScheduled);
    x = ok; yes("nobody connected: the same as entry()", entryAfterPhone(x, c).hold == Hold::None);

    // ⚠️ THE QUIET HOUR ENDED FIVE MINUTES BEFORE THE 65-MINUTE RESTING READING (sixth review). A door ends a
    // sleep and begins the rest again; an hour later the third OCV window (45-65 min) was a quarter short, the
    // board went down, and every wake after it booted with empty windows.
    yes("the reading lands 65 min into a rest; 67 allows for a held dip and the loop", kOcvLandsS == 67u * 60u && kOcvLandsS > ocvw::kW2EndMs / 1000u && kOcvLandsS - kCalmS == 420u);
    yes("a rest that old, or older, or not known, asks for the hour and no more", calmNeedS(kOcvLandsS) == kCalmS && calmNeedS(3u * 86400u) == kCalmS && calmNeedS(kRestNotKnown) == kCalmS);
    yes("a younger rest asks for the reading", calmNeedS(0) == kOcvLandsS && calmNeedS(3600) == kOcvLandsS && calmNeedS(kOcvLandsS - 1) == kOcvLandsS);
    EntryInputs door = ok; door.armed = true; door.idleS = 0; door.calmS = 3600; door.sinceLinkS = 3600; door.restedS = 3600;
    yes("a door an hour ago (the rest began again with it): 7 minutes more, for the reading", entry(door, c).hold == Hold::Calm && entry(door, c).inS == 420);
    door.calmS = door.sinceLinkS = door.restedS = kOcvLandsS - 1;
    yes("...66:59 into that rest: one second", entry(door, c).hold == Hold::Calm && entry(door, c).inS == 1);
    door.calmS = door.sinceLinkS = door.restedS = kOcvLandsS;
    yes("...67:00: asleep", entry(door, c).hold == Hold::None);
    EntryInputs phone = ok; phone.armed = true; phone.idleS = 0; phone.calmS = 3600; phone.sinceLinkS = 3600; phone.restedS = 3u * 86400u;
    yes("a phone an hour ago, the car at rest for three days: the hour is enough, as before", entry(phone, c).hold == Hold::None);
    EntryInputs both = ok; both.armed = true; both.idleS = 0; both.restedS = 95u * 60u; both.calmS = 95u * 60u; both.sinceLinkS = 45u * 60u;
    yes("a door 95 min ago and a phone that left 45 min ago: the reading has landed, 15 min of the hour left", entry(both, c).hold == Hold::Calm && entry(both, c).inS == 900);
    EntryInputs stuck = ok; stuck.armed = true; stuck.idleS = 0; stuck.restedS = 0; stuck.calmS = stuck.sinceLinkS = kOcvLandsS;
    yes("a rest clock that never starts cannot hold the board up: it sleeps at 67 min of quiet", entry(stuck, c).hold == Hold::None);
    EntryInputs first = ok; first.restedS = 47u * 3600u;
    yes("the first sleep is unchanged: 48 h, its last hour quiet", entry(first, c).hold == Hold::None);
    yes("what a connected phone is told allows for the reading too", [&] { EntryInputs p = door; p.connected = true; p.restedS = 600; return entryAfterPhone(p, c).hold == Hold::Calm && entryAfterPhone(p, c).inS == kOcvLandsS; }());
    {
      const std::string sa = readAll("src/SleepAuto.cpp");
      yes("SleepAuto gives entry() the rest the OCV windows run on", has(body(sa, "EntryInputs SleepAutoClass::entryInputs(car::State st) const {"), "in.restedS    = live::raw().resting ? live::raw().restedS : 0u;"));
      yes("...and main.cpp's restedS is that clock, carried rest included", has(readAll("src/main.cpp"), "rs.restedS      = g_resting_since_ms ? (millis() - g_resting_since_ms) / 1000u : 0u;"));
    }
  }

  std::puts("\n-- the rules, start to finish, with the defaults ------------------------------------------");
  {
    const Config c;
    const uint32_t H = 3600, kNever = UINT32_MAX;
    struct Car {
      Idle i;
      uint32_t link = 1000000;   // s since the last connect or disconnect
      void spend(CS st, bool phone, uint32_t secs) {
        for (uint32_t k = 0; k < secs; ++k) { i.update(st, phone, 1.0f); link = phone ? 0u : link + 1u; }
      }
      uint32_t untilSleep(const Config& cfg) {   // left alone from here: seconds until it sleeps
        for (uint32_t s = 0; s <= 72 * 3600u; ++s) {
          EntryInputs in; in.st = CS::Resting; in.measuring = in.maySleep = true;
          in.armed = i.armed(); in.idleS = i.idleS(); in.calmS = i.calmS(); in.sinceLinkS = link;
          if (entry(in, cfg).hold == Hold::None) return s;
          spend(CS::Resting, false, 1);
        }
        return UINT32_MAX;
      }
    };
    Car a; a.spend(CS::Charging, false, 600);
    yes("parked after a drive: the first sleep comes 48 h later", a.untilSleep(c) == 48 * H);
    a = Car(); a.spend(CS::Resting, false, 47 * H); a.spend(CS::Resting, true, 300);
    yes("...a phone at 47 h starts the 48 h again", a.untilSleep(c) == 48 * H);
    bool all = true;
    for (CS s : { CS::ParkedActive, CS::KeyOn, CS::Cranking, CS::Charging, CS::RunningNotCharging }) {
      a = Car(); a.spend(CS::Resting, false, 47 * H); a.spend(s, false, 1); all = all && a.untilSleep(c) == 48 * H;
    }
    yes("...and so does any change in the car's state", all);
    a = Car(); a.spend(CS::Resting, false, 47 * H); a.spend(CS::Unknown, false, 5);
    yes("...but not a few seconds with no reading", a.untilSleep(c) == H);

    // A wake is a boot: the clocks come back from NVS and RTC SRAM, then fullWake() arms it.
    auto woken = [&]() { Car w; w.i.restore(50 * H); w.i.arm(true); return w; };
    Car b = woken();
    yes("after a wake: asleep again after 1 h", b.untilSleep(c) == H);
    b = woken(); b.spend(CS::Resting, true, 600);
    yes("...with a phone there for 10 minutes: 1 h after it leaves, not 48", b.untilSleep(c) == H);
    b.spend(CS::Resting, false, 59 * 60); b.spend(CS::Resting, true, 30);
    yes("...and the hour starts again when a phone connects again", b.untilSleep(c) == H);
    b = woken(); b.spend(CS::Resting, true, 3 * H);
    EntryInputs held; held.st = CS::Resting; held.measuring = held.maySleep = held.connected = true;
    held.armed = b.i.armed(); held.idleS = b.i.idleS(); held.calmS = b.i.calmS();
    yes("...never while a phone is connected, 3 h of it here", entry(held, c).hold == Hold::Phone && b.untilSleep(c) == H);
    b = woken(); b.spend(CS::Resting, false, 59 * 60); b.spend(CS::ParkedActive, false, 60);
    yes("a door at 59 minutes: another hour, not 48", b.i.armed() && b.untilSleep(c) == H);
    all = true;
    for (CS s : { CS::KeyOn, CS::Cranking, CS::Charging, CS::RunningNotCharging }) {
      b = woken(); b.spend(CS::ParkedActive, false, 60); b.spend(s, false, 1);
      all = all && !b.i.armed() && b.untilSleep(c) == 48 * H;
    }
    yes("the key, a start, the engine or a charger: 48 h again", all);
    b = woken(); b.spend(CS::Charging, false, 60); b.spend(CS::Resting, true, 60); b.spend(CS::ParkedActive, false, 60);
    yes("...and a phone or a door after that does not shorten it", b.untilSleep(c) == 48 * H);

    // The same through the real classifier: what a load on a parked car is taken for.
    auto after = [&](float volts, float amps) {
      Car w = woken(); car::Classifier k;
      for (int s = 0; s < 60; ++s) w.spend(k.update(12.60f, -0.02f, 1.0f), false, 1);
      for (int s = 0; s < 20; ++s) w.spend(k.update(volts, amps, 1.0f), false, 1);
      return w.untilSleep(c);
    };
    yes("0.2 A: nothing happened, the hour runs on", after(12.595f, -0.2f) == H - 80);
    yes("0.5, 0.7 (a dome light) and 1.9 A: a door, the hour again",
        after(12.59f, -0.5f) == H && after(12.58f, -0.7f) == H && after(12.55f, -1.9f) == H);
    yes("2 A and 8 A: the key, 48 h", after(12.55f, -2.0f) == 48 * H && after(12.45f, -8.0f) == 48 * H);
    yes("a start, and 13.2 V: 48 h", after(10.5f, -300.0f) == 48 * H && after(13.2f, 5.0f) == 48 * H);
    Config off = c; off.enabled = false;
    yes("switched off: never", woken().untilSleep(off) == kNever);
  }

  std::puts("\n-- the idle clock ---------------------------------------------------------------------------");
  {
    Idle i;
    for (int k = 0; k < 36000; ++k) i.update(CS::Resting, false, 0.1f);
    yes("an hour in 0.1 s steps is an hour, and is due for saving", i.idleS() >= 3595 && i.idleS() <= 3605 && i.calmS() >= 3590);
    const uint32_t was = i.idleS();
    i.update(CS::Unknown, false, 60.0f);
    yes("no reading: the calm starts again, the 48 h neither count nor reset", i.calmS() == 0 && i.idleS() == was && was > 3500);
    i.markSaved(); yes("saved: not due", !i.saveDue());
    i.update(CS::Resting, true, 1.0f);
    yes("a phone resets it, and that is saved", i.idleS() == 0 && i.saveDue());
    i.markSaved(); i.restore(100); i.credit(3600); yes("time asleep is credited and due", i.idleS() == 3700 && i.saveDue());
    i.credit(UINT32_MAX); yes("...and saturates", i.idleS() == UINT32_MAX);
    for (CS s : { CS::ParkedActive, CS::KeyOn, CS::Cranking, CS::Charging, CS::RunningNotCharging }) {
      const bool door = s == CS::ParkedActive;
      i.restore(9999); i.arm(true); i.update(s, false, 1.0f);
      yes(car::name(s), i.idleS() == 0 && i.armed() == door && inUse(s) == !door);
    }
    yes("resting and no reading are not use", !inUse(CS::Resting) && !inUse(CS::Unknown));
    i.arm(false); i.restore(0);
    uint32_t writes = 0;
    for (int k = 0; k < 86400; ++k) {   // a load every 10 minutes for a day
      i.update(k % 600 == 0 ? CS::ParkedActive : CS::Resting, false, 1.0f);
      if (i.saveDue()) { ++writes; i.markSaved(); }
    }
    yes("a car that keeps waking its own electronics does not wear the flash", writes == 0);
    i.restore(5); i.update(CS::Resting, false, N); i.update(CS::Resting, false, -3.0f);
    yes("a NaN or negative step adds nothing", i.idleS() == 5);
    park::Tracker t; t.restore(1000, NAN, NAN); t.credit(3600);
    yes("park::Tracker::credit adds, and leaves the hourly save due", t.quietSeconds() == 4600 && t.saveDue());
  }

  std::puts("\n-- RTC SRAM -----------------------------------------------------------------------------------");
  {
    uint32_t s = 0, ms = 0;
    for (int k = 0; k < 1440; ++k) { addMs(&s, &ms, 53000); addMs(&s, &ms, 7400); }
    yes("a day of 60.4 s wakes loses nothing to rounding", s == 86976 && ms == 0);
    Carry c; std::memset(&c, 0, sizeof c); c.magic = kCarryMagic; c.active = 1; c.crc = 42;
    yes("sane with the right CRC", carrySane(c, 42) && !carrySane(c, 43));
    Carry r; std::memset(&r, 0xA5, sizeof r); yes("power-on noise is not", !carrySane(r, r.crc));
    std::memset(&r, 0, sizeof r); yes("all zero is not", !carrySane(r, 0));
    c.magic = 0; yes("a spent one is not", !carrySane(c, 42));
    c.magic = kCarryMagic; c.haveSoc = 2; yes("nor one whose state-of-charge flag is not 0 or 1", !carrySane(c, 42));
    yes("SCY2: a record written before the state of charge was carried is not read as one", kCarryMagic == 0x53435932u);
  }

  std::puts("\n-- the state of charge goes down with the board (review, 0.50.0) --------------------------------");
  {
    // THE FAULT: a sleep the car's use ended left no state of charge for the whole drive after it. The NVS
    // snapshot was as old as the sleep (refused past 12 h), a timed wake's own anchor died with the wake,
    // and a wake by a door or the key cannot take a new rested reading.
    auto note = [](bool anchored, bool restored, float soc, uint8_t kind = 2, uint32_t epoch = 1790000000u, uint32_t uncountedS = 0) {
      SocNote n = noSoc();
      n.anchored = anchored; n.restored = restored; n.soc = soc; n.kind = kind; n.epoch = epoch; n.refusedAs = 12.5f; n.refusedS = 3.0f;
      n.uncountedS = uncountedS;
      return n;
    };
    Carry c; std::memset(&c, 0, sizeof c);
    SocNote got = noSoc();
    yes("nothing carried: nothing to resume", !carriedSoc(c, 60, &got));

    // The cycle's first sleep takes the count as it stands - here anchored at hour 12 of the park, counted since.
    carrySoc(&c, note(true, false, 81.4f), true);
    yes("the first sleep carries the count as it stood, with no sleep behind it yet", c.haveSoc == 1 && c.soc == 81.4f && c.socKind == 2 && c.socEpoch == 1790000000u && c.socSleptS == 0);
    yes("...and the first wake resumes it: 81.4 %, marked restored, with its refusals and the minute it slept", carriedSoc(c, 60, &got) && got.soc == 81.4f && got.anchored && got.restored && got.kind == 2 &&
        got.epoch == 1790000000u && got.refusedAs == 12.5f && got.refusedS == 3.0f && got.uncountedS == 60);
    socSlept(&c, 55);

    // A timed wake that re-anchored from the rested voltage (TrueRested) replaces it, and its age starts again.
    for (int k = 0; k < 3 * 1440; ++k) socSlept(&c, 55);
    carrySoc(&c, note(true, false, 79.9f, 2, 0u), false);
    yes("a wake that re-anchored replaces the figure, and the time asleep starts again", c.soc == 79.9f && c.socSleptS == 0 && c.socEpoch == 0);
    socSlept(&c, 55);
    yes("...so three days into a sleep, the wake a door causes resumes a figure one minute old", carriedSoc(c, 0, &got) && got.soc == 79.9f && got.uncountedS == 55);

    // A wake that did not re-anchor (no temperature in its few seconds) still holds the RESUMED figure:
    // it must not be written back as if it were fresh.
    carrySoc(&c, note(true, true, 79.9f), false);
    yes("a wake that only resumed leaves the carried figure and its time asleep alone", c.soc == 79.9f && c.socSleptS == 55);
    carrySoc(&c, note(false, false, NAN), false);
    yes("...and so does one with no anchored count at all", c.haveSoc == 1 && c.soc == 79.9f && c.socSleptS == 55);

    // Nothing is counted while the board sleeps, so the figure ages by its time asleep: 12 h and no more.
    Carry o; std::memset(&o, 0, sizeof o);
    carrySoc(&o, note(true, false, 70.0f), true);
    socSlept(&o, kSocMaxAgeS);
    yes("12 h asleep: still resumed", carriedSoc(o, 0, &got));
    socSlept(&o, 1);
    yes("12 h and a second: refused, as SocStore refuses its own snapshot", !carriedSoc(o, 0, &got));
    Carry o2; std::memset(&o2, 0, sizeof o2);
    carrySoc(&o2, note(true, false, 70.0f), true);
    socSlept(&o2, kSocMaxAgeS - 30);
    yes("the sleep just ended counts too: 30 s under 12 h plus a 60 s period is over", !carriedSoc(o2, 60, &got) && carriedSoc(o2, 30, &got));
    yes("12 h is SocStore's own figure", kSocMaxAgeS == 12u * 3600u);
    Carry sat; std::memset(&sat, 0, sizeof sat);
    carrySoc(&sat, note(true, false, 70.0f), true); sat.socSleptS = UINT32_MAX - 5; socSlept(&sat, 60);
    yes("the tally saturates, it does not wrap back to young", sat.socSleptS == UINT32_MAX && !carriedSoc(sat, 0, &got));

    // ⚠️ THE TIME ASLEEP CARRIES OVER A FULL WAKE (found in the review of this fix). A board that cannot
    // re-anchor - a stuck temperature sensor - woken by a phone every evening: 11 h asleep, a quiet hour
    // awake, asleep again. SocStore saves the resumed figure as fresh at each full wake, so a tally that
    // started again with each cycle would show last week's figure for ever.
    Carry n1; std::memset(&n1, 0, sizeof n1);
    carrySoc(&n1, note(true, false, 77.0f), true);                  // night 1: a figure anchored that day
    socSlept(&n1, 11 * 3600);
    yes("night 1, 11 h asleep, the phone comes home: resumed", carriedSoc(n1, 0, &got) && got.uncountedS == 11u * 3600u);
    const uint32_t kept = got.uncountedS;                           // what SleepAuto keeps through the awake hour
    Carry n2; std::memset(&n2, 0, sizeof n2);
    carrySoc(&n2, note(true, true, 77.0f, 2, 1790000000u, kept), true);   // night 2: still the resumed figure
    yes("night 2 starts with night 1's 11 h behind it, not at 0", n2.socSleptS == 11u * 3600u);
    socSlept(&n2, 3600);
    yes("...an hour in, 12 h asleep in all: the last wake that still resumes it", carriedSoc(n2, 0, &got));
    socSlept(&n2, 60);
    yes("...a minute later: refused, and the board goes unanchored as it did before 0.50.0", !carriedSoc(n2, 0, &got));
    Carry n3; std::memset(&n3, 0, sizeof n3);
    carrySoc(&n3, note(true, false, 76.0f, 2, 1790000000u, kept), true);  // but a figure ANCHORED in the awake hour is fresh
    yes("a figure anchored while awake starts the next cycle at 0, whatever was kept", n3.socSleptS == 0);

    // The cycle's first sleep with no anchored count carries none; a later wake's anchor is then the first.
    Carry u; std::memset(&u, 0, sizeof u);
    carrySoc(&u, note(false, false, NAN), true);
    yes("an unanchored board carries nothing", u.haveSoc == 0 && !carriedSoc(u, 0, &got));
    socSlept(&u, 13 * 3600);
    yes("...and time asleep is not tallied against nothing", u.socSleptS == 0);
    carrySoc(&u, note(true, false, 64.0f), false);
    yes("...until a timed wake anchors (the rest carried passed 12 h): then that is carried", u.haveSoc == 1 && carriedSoc(u, 60, &got) && got.soc == 64.0f);

    // What is never believed.
    Carry b; std::memset(&b, 0, sizeof b);
    carrySoc(&b, note(true, false, 101.0f), true); yes("101 % is not a state of charge: not carried", b.haveSoc == 0);
    carrySoc(&b, note(true, false, 50.0f, 3), true); yes("an anchor kind that does not exist: not carried", b.haveSoc == 0);
    carrySoc(&b, note(true, false, 50.0f), true); b.soc = NAN; yes("NaN in RTC memory: not resumed", !carriedSoc(b, 0, &got));
    b.soc = 50.0f; b.haveSoc = 0; yes("the flag clear: not resumed", !carriedSoc(b, 0, &got));
    yes("a null out pointer only asks", carriedSoc(c, 0, nullptr));
  }

  std::puts("\n-- the idle clock after the reset a start is most likely to cause (fourth review, 0.50.0) ---------");
  {
    // The key puts the idle clock back to zero, but that zero reaches NVS only once the flash is no longer
    // held, and it is held through the crank. A weak battery that browns the board out on that crank left
    // NVS saying "72 h with nothing happening": back up, one quiet hour, asleep - and the jump start missed.
    const uint32_t h72 = 72u * 3600u;
    yes("an ordinary restart (a crash, a watchdog, a deep-sleep wake): what NVS holds", idleAtBoot(h72, false, false) == h72);
    yes("a power-on, a brownout or the reset pin: zero - losing the supply is the car's state changing", idleAtBoot(h72, true, false) == 0);
    yes("a zero that never reached NVS (RTC memory says so): zero, whatever the reset was", idleAtBoot(h72, false, true) == 0);
    Idle i; i.restore(h72);
    yes("(72 h restored: the first sleep's 48 h are long done)", i.idleS() == h72 && !i.zeroPending());
    i.update(CS::KeyOn, false, 0.02f);
    yes("the key: back to zero, and NVS has not been told yet", i.idleS() == 0 && i.zeroPending() && i.saveDue());
    i.markSaved();
    yes("...saved: nothing pending", !i.zeroPending());
    Idle b; b.restore(h72); b.zero();
    yes("zero() at boot leaves the saved figure alone, so the zero is still due a write", b.idleS() == 0 && b.savedS() == h72 && b.saveDue());
    EntryInputs in; in.st = CS::Resting; in.measuring = true; in.maySleep = true; in.calmS = 3600; in.sinceLinkS = 3600;
    in.idleS = h72;
    yes("(with NVS's stale 72 h the board would sleep after one quiet hour)", entry(in, Config()).hold == Hold::None);
    in.idleS = 3600;
    yes("with the zero kept, an hour after the failed start it is still 47 hours from sleeping", entry(in, Config()).hold == Hold::Waiting && entry(in, Config()).inS == 47u * 3600u);
  }

  std::puts("\n-- the park's sums go down with the board too (third review, 0.50.0) ------------------------------");
  {
    // They lived in RAM and every boot's first classification starts them from zero: a phone that woke a
    // board six days into a park read "parked 5 s" and the mean of those five seconds as the parked draw.
    ParkNote p = noPark();
    Carry c; std::memset(&c, 0, sizeof c);
    ParkNote got = noPark();
    yes("no park carried: nothing to go on with", !carriedPark(c, &got));
    p.open = true; p.as = -7400.0f; p.restAs = -6900.0f; p.seconds = 172800.0f; p.restSeconds = 171000.0f;   // 48 h parked, 40 mA
    carryPark(&c, p);
    yes("48 h of park at about 40 mA goes down with the board", c.havePark == 1 && c.parkAs == -7400.0f && c.parkSumS == 172800.0f);
    yes("...and comes back whole at the wake", carriedPark(c, &got) && got.open && got.as == -7400.0f && got.restAs == -6900.0f && got.seconds == 172800.0f && got.restSeconds == 171000.0f);
    // Each wake adds its few seconds and carries the park on; time asleep adds nothing.
    ParkNote next = got; next.seconds += 4.0f; next.restSeconds += 4.0f; next.as += -0.16f; next.restAs += -0.16f;
    carryPark(&c, next);
    yes("a wake's own four seconds are added, not put in its place", carriedPark(c, &got) && got.seconds == 172804.0f && std::fabs(got.as + 7400.16f) < 0.01f);
    yes("the mean over the whole park is still the car's 40 mA, not five seconds of it", std::fabs(-got.restAs / got.restSeconds - 0.0404f) < 0.001f);
    ParkNote closed = next; closed.open = false;
    carryPark(&c, closed);
    yes("no park open as the board goes down (the engine ran): none carried", c.havePark == 0 && !carriedPark(c, &got));
    ParkNote bad = next; bad.as = NAN; carryPark(&c, bad); yes("NaN in a sum: not carried", c.havePark == 0);
    bad = next; bad.restSeconds = bad.seconds + 1.0f; carryPark(&c, bad); yes("more seconds at rest than parked: not carried", c.havePark == 0);
    carryPark(&c, next); c.parkSumS = -1.0f; yes("a negative time in RTC memory: not resumed", !carriedPark(c, &got));
    c.parkSumS = 172804.0f; c.havePark = 2; yes("a flag that is not 0 or 1 fails the record's own check", !carrySane(c, c.crc));
    soc::Tracker t; t.setCapacity(625.0f, 50.0f);
    t.restorePark(-7400.0, -6900.0, 172800.0, 171000.0);
    t.startPark();                                                 // what the boot's first parked classification calls
    yes("soc::Tracker::restorePark: the park is open, so startPark() does not start it from zero", t.parkOpen() && t.parkAs() == -7400.0 && t.parkRestSeconds() == 171000.0);
    yes("...and the mean it reports is the whole park's", std::fabs(t.parkRestMeanAmps() - 0.04035f) < 0.0002f);
    soc::Tracker u; u.restorePark(NAN, 0.0, 10.0, 5.0);
    yes("NaN is not restored", !u.parkOpen());
  }

  std::puts("\n-- on the air -----------------------------------------------------------------------------------");
  {
    const Config c;
    uint8_t b[kAdvBytes];
    const uint8_t want[kAdvBytes] = { 0xFF, 0xFF, 0xB5, 0x01, 0x03, 0x3C, 0x00, 0x05 };
    packAdv(b, true, c);
    yes("manufacturer data, in a window: ffffb501033c0005", std::memcmp(b, want, sizeof b) == 0);
    packAdv(b, false, c); yes("SleepNow with automatic sleep off: flags 02", b[4] == 0x02);
    yes("name (11) + manufacturer data fit the 31-byte scan response", 11 + 2 + kAdvBytes <= 31);
    wire::SleepStateInputs in = {};
    in.state = 2; in.autoOn = true; in.lastWake = 1; in.afterH = 48; in.periodS = 60; in.windowS = 5; in.deltaMv = 10;
    in.sleepsInS = 3600; in.sleptS = 7200; in.wakes = 136; in.hold = 5;
    uint8_t f[wire::SIZE_SLEEP_STATE]; wire::packSleepState(in, f);
    char h[64] = {}; for (size_t k = 0; k < sizeof f; ++k) std::snprintf(h + 2 * k, 3, "%02x", f[k]);
    std::printf("sleepStateArmed %s\n", h);
    yes("sleepStateArmed: golden bytes", std::string(h, 48) == "0102010130003c00050a100e0000201c0000880000000500");
    yes("CRC at 24-25", wire::crc16_ccitt(f, 24) == (uint16_t)(f[24] | (f[25] << 8)));
    yes("wire codes: Phone 1, Reset 9, Blocked 10; Hold Off 1, Busy 8; State Window 1, Armed 2",
        (int)Wake::Phone == 1 && (int)Wake::Reset == 9 && (int)Wake::Blocked == 10 && (int)Hold::Off == 1
        && (int)Hold::Busy == 8 && (int)State::Window == 1 && (int)State::Armed == 2);
    const uint8_t cmds[2][11] = { { 0x1d, 0x07, 0x01, 48, 0, 60, 0, 5, 10 }, { 0x1e, 0x00 } };
    std::printf("cmdSetSleepConfig 1d070130003c00050a crc %04x (LE on the wire)\n", wire::crc16_ccitt(cmds[0], 9));
    std::printf("cmdSleepNow 1e00 crc %04x\n", wire::crc16_ccitt(cmds[1], 2));
  }

  std::puts("\n-- wiring (source text) ---------------------------------------------------------------------------");
  {
    const std::string m = readAll("src/main.cpp"), a = readAll("src/SleepAuto.cpp"), s = readAll("src/SleepMode.cpp"),
                      b = readAll("lib/Ble/src/Ble.cpp"), soc = readAll("src/SocStore.cpp");
    const std::string setupB = body(m, "void setup() {"), loopB = body(m, "void loop() {"), pollB = body(m, "static void pollEstimators() {");
    yes("sources readable (run from the root)", !setupB.empty() && !loopB.empty() && !pollB.empty() && !a.empty() && !b.empty());
    yes("load() before socstore::begin(), so a timed wake is not counted as a restart",
        before(setupB, "SleepAuto.load();", "socstore::skipBootCount();") && before(setupB, "socstore::skipBootCount();", "socstore::begin();"));
    yes("...which begin() honours", has(soc, "if (!skip_boot_count_) prefs.putUInt(kBoots, ++snap_.reboots);"));
    yes("load() before BLE.begin(), so the window advertises fast from the start", before(setupB, "SleepAuto.load();", "BLE.begin();"));
    yes("probed() after SleepMode.begin(), before Sampler.begin()",
        before(setupB, "SleepMode.begin(", "SleepAuto.probed();") && before(setupB, "SleepAuto.probed();", "Sampler.begin();"));
    yes("poll() after SleepMode.poll()", before(loopB, "SleepMode.poll();", "SleepAuto.poll();"));
    yes("no estimator NVS save in a window", has(pollB, "if (!SleepAuto.inWindow()) socstore::poll("));
    yes("the window is timed from the timer firing: ROM and bootloader by the RTC, then the app's clock",
        has(a, "in.onMs         = SleepMode.onMs();") && has(s, "return woke_ ? preAppMs_ + clampU32(")
        && before(body(s, "void SleepModeClass::enter("), "last_.onMs      = onMs();", "esp_deep_sleep_start();"));
    yes("advertising is timed from the controller's start event, not from the first loop pass",
        has(b, "if (kind == 1) g_adv_on_ms = now;") && has(b, "if (!g_adv.running()) return 0;")
        && has(a, "adv_ms_ = now - advFor;"));
    yes("no green LED in a window, from the first pass on; a fault still shows (StatusLed::read)",
        before(setupB, "if (SleepAuto.inWindow()) {", "StatusLed.setParked(true);")
        && has(m, "StatusLed.setParked(tier != park::Tier::Awake || SleepAuto.inWindow());"));
    const std::string start = body(a, "void SleepAutoClass::startCycle("), poll = body(a, "void SleepAutoClass::poll() {");
    yes("a cycle is counted as one restart, when it begins", before(start, "socstore::countSleep();", "goSleep();"));
    yes("a phone arriving as advertising stops wakes it instead of being dropped",
        before(poll, "if (BLE.lastCall()) fullWake(Wake::Phone);", "goSleep();") && has(start, "if (!asked && BLE.lastCall()) return;"));
    {
      // The state of charge through the cycle (review, 0.50.0).
      const std::string go = body(a, "void SleepAutoClass::goSleep() {");
      yes("goSleep() takes the count down with it, after the time on is in elapsedS, before the record is sealed",
          before(go, "addMs(&carry_.elapsedS, &carry_.elapsedMs, on);", "carrySoc(&carry_, soc_, first);")
          && before(go, "carrySoc(&carry_, soc_, first);", "carry_.crc    = carryCrc(carry_);"));
      yes("...the cycle's first sleep being the one with no decision time yet", has(go, "const bool first = carry_.decidedMs == 0;"));
      const std::string take = body(a, "bool SleepAutoClass::takeCarriedSoc(SocNote* out) {");
      yes("takeCarriedSoc(): only on a cycle's wake, once, with a whole period allowed for the sleep just ended",
          has(take, "if (!in_window_ || soc_taken_ || out == nullptr) return false;") && has(take, "if (!carriedSoc(carry_, cfg_.periodS, out)) return false;"));
      // ⚠️ RE-PINNED IN THE FIFTH REVIEW, THE BEHAVIOUR KEPT AND WIDENED. The tally was SleepAuto's own
      // (soc_uncounted_s_, in RAM), which kept it through a full wake and lost it at any ordinary restart
      // between two cycles. It is the tracker's now (soc::Tracker::uncountedS), saved by SocStore with the
      // figure: main.cpp hands it over at the resume and reads it back every pass.
      yes("...and the figure's time asleep is kept for the next cycle's first sleep: given to the tracker at the resume",
          before(setupB, "g_soc.restoreSoc(n.soc, static_cast<soc::AnchorKind>(n.kind), n.epoch);", "g_soc.restoreUncounted(n.uncountedS);")
          && before(setupB, "g_soc.restoreUncounted(n.uncountedS);", "BLE.begin();"));
      yes("...read back from it every pass, before the cycle is told", before(loopB, "n.uncountedS = g_soc.uncountedS();", "SleepAuto.noteSoc(n);"));
      yes("...and SleepAuto has no copy of its own to lose at a restart", !has(a, "soc_uncounted_s_") && !has(readAll("src/SleepAuto.h"), "soc_uncounted_s_")
          && has(readAll("src/SleepAuto.h"), "void noteSoc(const sleepcycle::SocNote& n) { soc_ = n; }"));
      {
        // The same three nights as above, with the tally where it now lives: through the tracker, and
        // through SocStore's snapshot when the board restarts in the awake hour.
        Carry n1; std::memset(&n1, 0, sizeof n1);
        SocNote a1 = noSoc(); a1.anchored = true; a1.restored = false; a1.soc = 77.0f; a1.kind = 2; a1.epoch = 1790000000u;
        carrySoc(&n1, a1, true);
        socSlept(&n1, 11 * 3600);
        SocNote got1 = noSoc();
        soc::Tracker t; t.setCapacity(625.0f, 50.0f);
        const bool resumed = carriedSoc(n1, 0, &got1);
        t.restoreSoc(got1.soc, static_cast<soc::AnchorKind>(got1.kind), got1.epoch); t.restoreUncounted(got1.uncountedS);
        yes("night 1's 11 h reach the tracker with the figure", resumed && t.uncountedS() == 11u * 3600u);
        // The restart in the awake hour: SocStore saved the tracker's tally, and gives it to the new tracker.
        soc::Tracker t2; t2.setCapacity(625.0f, 50.0f);
        const uint32_t saved = t.uncountedS();
        yes("(a restart ten minutes after the save is within the 12 h: restored)", !socstore::tooStaleToRestore(600, saved));
        t2.restoreSoc(77.0f, soc::AnchorKind::Rested12h, 1790000000u); t2.restoreUncounted(saved);
        SocNote a2 = noSoc(); a2.anchored = t2.anchored(); a2.restored = t2.anchorRestored(); a2.soc = t2.soc(); a2.kind = 2; a2.uncountedS = t2.uncountedS();
        Carry n2; std::memset(&n2, 0, sizeof n2);
        carrySoc(&n2, a2, true);
        yes("night 2 after that restart still starts with night 1's 11 h behind it", n2.socSleptS == 11u * 3600u);
        socSlept(&n2, 3660);
        yes("...and is refused an hour and a minute in, as with no restart", !carriedSoc(n2, 0, &got1));
        yes("a figure the cycle has refused is refused by SocStore too, whatever its stamp says", socstore::tooStaleToRestore(3660, saved));
      }
      yes("each timed wake adds the sleep just ended to it", has(body(a, "void SleepAutoClass::probed() {"), "socSlept(&carry_, (sleptMs + 500u) / 1000u);"));
      yes("setup() resumes it right after socstore::applyTo, with restoreSoc (reported as restored), before BLE.begin()",
          before(setupB, "socstore::applyTo(g_soc, Store.epochNow());", "if (SleepAuto.takeCarriedSoc(&n)) {")
          && before(setupB, "if (SleepAuto.takeCarriedSoc(&n)) {", "g_soc.restoreSoc(n.soc, static_cast<soc::AnchorKind>(n.kind), n.epoch);")
          && before(setupB, "g_soc.restoreSoc(n.soc, static_cast<soc::AnchorKind>(n.kind), n.epoch);", "BLE.begin();"));
      yes("the log's first row of a boot - a timed wake's only row - carries the resumed figure: Store.setSoc in setup()",
          before(setupB, "g_soc.restoreSoc(n.soc, static_cast<soc::AnchorKind>(n.kind), n.epoch);", "refreshCapacity();")
          && before(setupB, "refreshCapacity();", "Store.setSoc(g_soc.soc(), g_soc.anchored() && g_soc.capacityAh() > 0.0f);"));
      yes("the park's sums: resumed in setup() beside the count, noted every pass, taken down at every sleep",
          before(setupB, "if (SleepAuto.takeCarriedPark(&pk)) g_soc.restorePark(pk.as, pk.restAs, pk.seconds, pk.restSeconds);", "BLE.begin();")
          && before(loopB, "SleepAuto.notePark(pk);", "SleepAuto.poll();") && has(go, "carryPark(&carry_, park_);"));
      yes("loop() tells the cycle what the count is before SleepAuto.poll() can sleep",
          before(loopB, "n.restored = g_soc.anchorRestored();", "SleepAuto.noteSoc(n);") && before(loopB, "SleepAuto.noteSoc(n);", "SleepAuto.poll();"));
      yes("on a cycle's wake the carry is the newer word: a figure it refuses is not kept from NVS either",
          before(setupB, "if (SleepAuto.takeCarriedSoc(&n)) {", "} else if (SleepAuto.inWindow() && g_soc.anchored()) {")
          && before(setupB, "} else if (SleepAuto.inWindow() && g_soc.anchored()) {", "g_soc.dropAnchor();"));
      {
        soc::Tracker t; t.setCapacity(625.0f, 50.0f); t.restoreSoc(71.0f, soc::AnchorKind::Rested12h, 1790000000u);
        t.dropAnchor();
        yes("soc::Tracker::dropAnchor: unanchored, not restored, no kind and no stamp", !t.anchored() && !t.anchorRestored() && t.anchorKind() == soc::AnchorKind::None && t.anchorEpoch() == 0 && t.wireKindBit() == 0);
      }
      const std::string ld = body(a, "void SleepAutoClass::load() {"), pl = body(a, "void SleepAutoClass::poll() {");
      yes("load(): the idle clock is zero after a power loss or with a zero RTC memory still holds",
          has(ld, "why == ESP_RST_POWERON || why == ESP_RST_BROWNOUT || why == ESP_RST_EXT")
          && has(ld, "if (idleAtBoot(savedIdle, powerLost, g_idle_zero == kIdleZeroMark) == 0u) idle_.zero();"));
      yes("poll(): the zero is marked in RTC memory until NVS has it", has(pl, "if (idle_.zeroPending()) g_idle_zero = kIdleZeroMark;")
          && before(pl, "idle_.markSaved();", "g_idle_zero = 0;"));
      yes("the 12 h is tied to SocStore's by a static_assert", has(a, "sleepcycle::kSocMaxAgeS == static_cast<uint32_t>(socstore::kMaxRestoreAgeS)"));
      yes("still exactly one g_soc.setSoc( in main.cpp: resuming is never anchoring", [&m] { size_t n = 0, at = 0; while ((at = m.find("g_soc.setSoc(", at)) != std::string::npos) { ++n; ++at; } return n == 1; }());
    }
    const std::string load = body(a, "void SleepAutoClass::load() {");
    yes("the carried state is spent before it is believed, and only a deep-sleep wake resumes",
        before(load, "g_carry.magic = 0;", "in_window_ = true;") && has(load, "esp_reset_reason() == ESP_RST_DEEPSLEEP"));
    const std::string ent = body(s, "void SleepModeClass::enter(");
    yes("a refused wake timer restarts the board instead of sleeping for ever",
        has(ent, "* 1000000ULL) != ESP_OK) {") && before(ent, "esp_restart();", "esp_deep_sleep_start();"));
    yes("a window advertises fast whatever the car state", has(b, "if (g_sleep_window) return park::advFast();"));
    yes("the BLE task only queues", has(b, "SleepAuto.queueConfig(arg, arglen)") && has(b, "SleepAuto.queueNow();")
        && !has(b, "SleepAuto.poll"));
    yes("only a window sends the mark: an awake board advertises what 0.47.0 did",
        has(a, "BLE.setSleepAdvert(in_window_, in_window_ ? b : nullptr, in_window_ ? sizeof b : 0);"));
    yes("a wake arms the one-hour rule; only a reset in the sleep does not", has(a, "idle_.arm(cfg_.enabled && why != Wake::Reset);"));
    yes("with nothing to say the scan response is left alone", has(b, "g_sleep_mfr_n == 0 && !g_scan_rsp_custom)) return;"));
  }

  std::printf("\n%s (%d failing)\n", fails ? "SLEEPCYCLE VECTORS: FAIL" : "SLEEPCYCLE VECTORS: PASS", fails);
  return fails ? 1 : 0;
}
