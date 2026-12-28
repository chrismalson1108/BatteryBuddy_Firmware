// Park sleep (0.47.0): tiers, the decline signal, the alert override and the
// wake walk, driven through whole multi-week parks on a host.
//   c++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib -o /tmp/psv test/parksleep_vectors.cpp && /tmp/psv
//   (run from the repository root: the last section reads Ble.cpp and main.cpp)
//
// What these CANNOT show: that the radio really stops and restarts on a board,
// what any tier draws from the battery, or that `park adcduty on` brings the
// ADS131M02 back with real readings. Those are bench measurements (docs/
// PLAN_PARK_SLEEP.md section 7).

#include "../src/ParkSleep.h"
#include <cstdio>
#include <cstring>
#include <string>

static int fails = 0;
static void yes(const char* what, bool ok) {
  if (!ok) fails++;
  std::printf("%-84s %s\n", what, ok ? "ok" : "FAIL");
}

using car::State;
using park::Tier;

static const State kAll[] = { State::Unknown, State::Resting, State::ParkedActive, State::KeyOn,
                              State::Cranking, State::Charging, State::RunningNotCharging };
static const Tier kTiers[] = { Tier::Awake, Tier::Light, Tier::Silent };

/** Board inputs for a healthy, measuring, disconnected park at a steady rest SOC. */
static park::Inputs parked(State st, float dt, float voltSoc = 80.0f, float countSoc = NAN) {
  park::Inputs in;
  in.st = st; in.dtS = dt; in.connected = false; in.sinceLinkS = 100000u;
  in.measuring = true; in.alert = false; in.voltSoc = voltSoc; in.countSoc = countSoc;
  return in;
}
/** Run `seconds` of `in` in dt steps; returns the last tier. */
static Tier run(park::Tracker& t, const park::Config& c, park::Inputs in, double seconds) {
  Tier last = t.tier();
  for (double s = 0; s < seconds; s += in.dtS) last = t.update(c, in);
  return last;
}
static constexpr double kDay = 86400.0;

static std::string readAll(const char* path) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return std::string();
  std::string all; char b[4096]; size_t n;
  while ((n = std::fread(b, 1, sizeof b, f)) > 0) all.append(b, n);
  std::fclose(f);
  return all;
}
static std::string functionBody(const std::string& all, const char* sig) {
  const size_t at = all.find(sig);
  if (at == std::string::npos) return std::string();
  const size_t end = all.find("\n}\n", at);
  return end == std::string::npos ? std::string() : all.substr(at, end - at);
}
static bool has(const std::string& s, const char* n) { return s.find(n) != std::string::npos; }
static bool before(const std::string& s, const char* a, const char* b) {
  const size_t x = s.find(a), y = s.find(b);
  return x != std::string::npos && y != std::string::npos && x < y;
}

int main() {
  const park::Config def;

  std::puts("-- Awake is today's advertising table, cell for cell (Ble.cpp before 0.47.0) --");
  {
    yes("fast 160/240 (100-150 ms)",   park::advFast()   == park::Adv{160, 240});
    yes("medium 800/1200 (500-750 ms)", park::advMedium() == park::Adv{800, 1200});
    yes("slow 3200/4000 (2.0-2.5 s)",  park::advSlow()   == park::Adv{3200, 4000});
    const park::Adv want[] = { park::advSlow(), park::advSlow(), park::advMedium(), park::advFast(),
                               park::advFast(), park::advFast(), park::advFast() };
    for (int i = 0; i < 7; ++i)
      for (bool w : { false, true }) {
        char what[96]; std::snprintf(what, sizeof what, "Awake %-20s watch=%d -> today's interval", car::name(kAll[i]), w);
        yes(what, park::advFor(kAll[i], Tier::Awake, w) == want[i]);
      }
    yes("Light is 5.0-6.0 s, inside the 10.24 s spec ceiling", park::advLight() == park::Adv{8000, 9600} && park::kAdvLightMax <= 16384);
    yes("only advOff() is off", park::advOff().off() && !park::advSlow().off() && !park::advLight().off());
  }

  std::puts("\n-- C: an active state or an alert overrides every sleep tier's interval --");
  {
    const State active[] = { State::KeyOn, State::Cranking, State::Charging, State::RunningNotCharging };
    for (State s : active)
      for (Tier t : kTiers)
        for (bool w : { false, true }) {
          char what[96]; std::snprintf(what, sizeof what, "%-20s in %-6s watch=%d -> FAST, never off", car::name(s), park::tierName(t), w);
          yes(what, park::advFor(s, t, w) == park::advFast());
        }
    for (Tier t : kTiers) {
      char what[96]; std::snprintf(what, sizeof what, "parked-active in %-6s -> medium (a load: maybe a person)", park::tierName(t));
      yes(what, park::advFor(State::ParkedActive, t, false) == park::advMedium());
    }
    yes("Resting, Light, watch (alert/decline/low) -> medium, not stretched", park::advFor(State::Resting, Tier::Light, true) == park::advMedium());
    yes("Resting, Silent, watch -> medium (a watch can never be silent)", park::advFor(State::Resting, Tier::Silent, true) == park::advMedium());
    yes("Unknown (boot) is never off in any tier",
        !park::advFor(State::Unknown, Tier::Silent, false).off() && !park::advFor(State::Unknown, Tier::Light, false).off());
    yes("ONLY Resting + Silent + no watch is off", park::advFor(State::Resting, Tier::Silent, false).off());
    int offCells = 0;
    for (State s : kAll) for (Tier t : kTiers) for (bool w : { false, true }) offCells += park::advFor(s, t, w).off();
    yes("exactly one of the 42 cells is off", offCells == 1);
  }

  std::puts("\n-- C (tracker): a fault, a Rin alarm or an active state takes the board out of Silent --");
  {
    park::Tracker t;
    yes("8 days resting -> Silent", run(t, def, parked(State::Resting, 10.0f), 8 * kDay) == Tier::Silent);
    park::Inputs a = parked(State::Resting, 1.0f); a.alert = true;
    yes("a fault raised: Light at once (same pass)", t.update(def, a) == Tier::Light && t.watch());
    yes("...and the interval is medium", park::advFor(State::Resting, t.tier(), t.watch()) == park::advMedium());
    yes("...hold says why", t.hold() == park::Hold::Alert);
    a.alert = false;
    t.update(def, a);
    yes("fault cleared: silent again (alert is not latched)", t.tier() == Tier::Silent && !t.watch());
    park::Inputs m = parked(State::Resting, 1.0f); m.measuring = false;
    yes("ADC stops measuring: out of Silent at once", t.update(def, m) == Tier::Light && t.hold() == park::Hold::NotMeasuring);
    yes("...and advertising is back (Light 5-6 s)", park::advFor(State::Resting, t.tier(), t.watch()) == park::advLight());
    t.update(def, parked(State::Resting, 1.0f));
    yes("ADC back: Silent", t.tier() == Tier::Silent);
    yes("parked-active (a door, 0.5 A+) -> Light, never Silent", t.update(def, parked(State::ParkedActive, 1.0f)) == Tier::Light);
    yes("...back to Resting needs 15 calm minutes first", t.update(def, parked(State::Resting, 1.0f)) == Tier::Light
        && t.hold() == park::Hold::Recent);
    yes("...and is Silent after them", run(t, def, parked(State::Resting, 10.0f), 901) == Tier::Silent);
    park::Inputs c = parked(State::Resting, 1.0f); c.connected = true;
    yes("a phone on the link: never Silent", t.update(def, c) == Tier::Light && t.hold() == park::Hold::Link);
    c.connected = false; c.sinceLinkS = 899;
    yes("a link 899 s ago: still not Silent", t.update(def, c) == Tier::Light);
    c.sinceLinkS = 900;
    yes("900 s: Silent", t.update(def, c) == Tier::Silent);
  }

  std::puts("\n-- D: the wake walk - deep park -> key-on -> crank -> charge is today's board --");
  {
    park::Tracker t;
    run(t, def, parked(State::Resting, 10.0f), 10 * kDay);
    yes("10 days: Silent, advertising off", t.tier() == Tier::Silent && park::advFor(State::Resting, t.tier(), t.watch()).off());
    const State walk[] = { State::KeyOn, State::Cranking, State::Charging, State::Charging };
    bool allAwake = true, allFast = true, allCont = true;
    for (State s : walk) {
      const Tier tr = t.update(def, parked(s, 0.05f));
      allAwake &= tr == Tier::Awake;
      allFast  &= park::advFor(s, tr, t.watch()) == park::advFast();
      for (bool optIn : { false, true }) {
        const car::Duty d = park::duty(s, tr, optIn);
        allCont &= d.periodMs == 0 && d.awakeMs == 0;
      }
    }
    yes("key-on, crank, charge: Awake on the FIRST pass of each", allAwake);
    yes("...fast advertising on every one of them", allFast);
    yes("...ADC continuous on every one (opt-in or not)", allCont);
    yes("the crank reset the no-drive clock", t.quietSeconds() == 0 && !t.declined());
    yes("...and asked for an NVS write", t.saveDue());
    yes("parking again starts from Awake / today's 2.0-2.5 s",
        t.update(def, parked(State::Resting, 1.0f)) == Tier::Awake
        && park::advFor(State::Resting, t.tier(), t.watch()) == park::advSlow());
    yes("park-sleep state matches a board that never slept: duty == car::dutyFor",
        park::duty(State::Resting, t.tier(), false).periodMs == car::dutyFor(State::Resting).periodMs);
    // key-on alone (radio, no start) is not a drive
    park::Tracker k;
    run(k, def, parked(State::Resting, 10.0f), 8 * kDay);
    const uint32_t q = k.quietSeconds();
    yes("key-on without a crank: Awake while it lasts", k.update(def, parked(State::KeyOn, 1.0f)) == Tier::Awake);
    yes("...but it is not a drive: the clock is kept", k.quietSeconds() == q);
    yes("...RunningNotCharging is one (the engine ran)",
        (k.update(def, parked(State::RunningNotCharging, 1.0f)), k.quietSeconds() == 0));
  }

  std::puts("\n-- B: tier thresholds (defaults 3 / 7 days) --");
  {
    park::Tracker t;
    yes("2.9 days: Awake", run(t, def, parked(State::Resting, 10.0f), 2.9 * kDay) == Tier::Awake);
    yes("3.0 days: Light", run(t, def, parked(State::Resting, 10.0f), 0.11 * kDay) == Tier::Light);
    yes("...the snapshot was taken at Light entry", t.snapVolt() == 80.0f);
    yes("6.9 days: still Light", run(t, def, parked(State::Resting, 10.0f), 3.89 * kDay) == Tier::Light);
    yes("7.01 days: Silent", run(t, def, parked(State::Resting, 10.0f), 0.11 * kDay) == Tier::Silent);
    park::Config off = def; off.enabled = false;
    park::Tracker t2; run(t2, off, parked(State::Resting, 10.0f), 30 * kDay);
    yes("park off: Awake after 30 days (today's board)", t2.tier() == Tier::Awake && t2.hold() == park::Hold::Disabled);
    park::Config noSilent = def; noSilent.silentEnabled = false;
    park::Tracker t3; run(t3, noSilent, parked(State::Resting, 10.0f), 30 * kDay);
    yes("silent off: Light is the deepest tier", t3.tier() == Tier::Light && t3.hold() == park::Hold::SilentOff);
    park::Config quick = def; quick.lightDays = 1; quick.silentDays = 2;
    park::Tracker t4;
    yes("light 1 / silent 2: Light at 1 day", run(t4, quick, parked(State::Resting, 10.0f), 1.01 * kDay) == Tier::Light);
    yes("...Silent at 2 days", run(t4, quick, parked(State::Resting, 10.0f), 1.0 * kDay) == Tier::Silent);
    park::Tracker t5;
    yes("ParkedActive counts toward the clock (a 0.5 A drain is still a park)",
        run(t5, def, parked(State::ParkedActive, 10.0f), 3.01 * kDay) == Tier::Light);
    park::Tracker t6;
    run(t6, def, parked(State::Resting, 0.05f), 3600);
    yes("the clock carries sub-second passes (3600 s at 50 ms -> 3600 +/- 1)",
        t6.quietSeconds() >= 3599 && t6.quietSeconds() <= 3600);
  }

  std::puts("\n-- the decline signal: rest-voltage SOC first, coulomb SOC can only add --");
  {
    park::Tracker t;
    run(t, def, parked(State::Resting, 10.0f, 80.0f), 3.01 * kDay);
    yes("snapshot 80 % at Light entry", t.snapVolt() == 80.0f);
    run(t, def, parked(State::Resting, 10.0f, 76.5f), 5 * kDay);
    yes("a 3.5-point drop (under 5): Silent", t.tier() == Tier::Silent && !t.declined());
    yes("a 5.0-point drop: out of Silent, watch, medium advertising",
        t.update(def, parked(State::Resting, 1.0f, 75.0f)) == Tier::Light && t.watch() && t.declined()
        && park::advFor(State::Resting, t.tier(), t.watch()) == park::advMedium());
    yes("the decline latches: a warm afternoon reading 78 % does not re-silence it",
        run(t, def, parked(State::Resting, 10.0f, 78.0f), kDay) == Tier::Light && t.hold() == park::Hold::Declined);
    t.update(def, parked(State::Cranking, 0.05f));
    yes("...until the next drive", !t.declined() && !t.watch() && t.quietSeconds() == 0);

    park::Tracker c;
    run(c, def, parked(State::Resting, 10.0f, 80.0f, 90.0f), 8 * kDay);
    yes("counted SOC steady: Silent", c.tier() == Tier::Silent);
    yes("counted SOC down 6 points, voltage steady: declined (the safe direction)",
        c.update(def, parked(State::Resting, 1.0f, 80.0f, 84.0f)) == Tier::Light && c.declined());
    park::Tracker u;
    run(u, def, parked(State::Resting, 10.0f, 80.0f, 70.0f), 8 * kDay);
    yes("counted SOC RISING 30 points cannot hide nothing / cannot block: Silent",
        u.update(def, parked(State::Resting, 1.0f, 80.0f, 100.0f)) == Tier::Silent);

    park::Tracker n;
    run(n, def, parked(State::Resting, 10.0f, NAN), 10 * kDay);
    yes("no rest-voltage SOC at all: never Silent (nothing could bring it back)",
        n.tier() == Tier::Light && n.hold() == park::Hold::NoSoc);
    park::Tracker l;
    run(l, def, parked(State::Resting, 10.0f, 49.0f), 10 * kDay);
    yes("rest-voltage SOC under 50 %: watch, never Silent", l.tier() == Tier::Light && l.watch() && l.low());
    park::Tracker l2;
    run(l2, def, parked(State::Resting, 10.0f, 80.0f), 2 * kDay);
    yes("low before Light (day 2): Awake - today's board until the tiers begin",
        l2.update(def, parked(State::Resting, 1.0f, 40.0f)) == Tier::Awake && !l2.watch()
        && park::advFor(State::Resting, l2.tier(), l2.watch()) == park::advSlow());
  }

  std::puts("\n-- the ADC duty opt-in: default off is car::dutyFor; on, Light only --");
  {
    bool sameAsToday = true;
    for (State s : kAll) for (Tier t : kTiers) {
      const car::Duty a = park::duty(s, t, false), b = car::dutyFor(s);
      sameAsToday &= a.awakeMs == b.awakeMs && a.periodMs == b.periodMs;
    }
    yes("opt-in off: every state x tier is car::dutyFor (continuous)", sameAsToday);
    yes("Config default: adcDutyOptIn false", !def.adcDutyOptIn);
    const car::Duty lr = park::duty(State::Resting, Tier::Light, true);
    yes("opt-in on, Light, Resting: dutyForWhenProven {250,1000}", lr.awakeMs == 250 && lr.periodMs == 1000);
    const car::Duty sr = park::duty(State::Resting, Tier::Silent, true);
    yes("opt-in on, SILENT: continuous (Silent's wake path is the classifier)", sr.periodMs == 0);
    const car::Duty ar = park::duty(State::Resting, Tier::Awake, true);
    yes("opt-in on, Awake: continuous", ar.periodMs == 0);
    const car::Duty lk = park::duty(State::KeyOn, Tier::Light, true);
    yes("opt-in on, Light, KeyOn: continuous", lk.periodMs == 0);
    yes("car::dutyFor is still {0,0} for Resting (2026-09-25 untouched)",
        car::dutyFor(State::Resting).periodMs == 0 && car::dutyFor(State::Resting).awakeMs == 0);
  }

  std::puts("\n-- persistence: hourly while growing, at once on a drive or a snapshot --");
  {
    park::Tracker t;
    t.restore(5 * 86400u, 81.2f, NAN);
    yes("restore: clock and snapshot", t.quietSeconds() == 5 * 86400u && t.snapVolt() == 81.2f);
    yes("...nothing due right after restore", !t.saveDue());
    run(t, def, parked(State::Resting, 10.0f, 81.0f), 3590);
    yes("59 min 50 s later: not due", !t.saveDue());
    run(t, def, parked(State::Resting, 10.0f, 81.0f), 20);
    yes("an hour later: due", t.saveDue());
    t.markSaved();
    yes("marked: not due", !t.saveDue());
    t.update(def, parked(State::Charging, 0.05f));
    yes("a charge: due at once", t.saveDue());
    t.markSaved();
    t.update(def, parked(State::Charging, 0.05f));
    yes("a second charge pass with nothing to reset: not due again", !t.saveDue());
    yes("snap encode/decode 81.2 %", park::decodeSnap(park::encodeSnap(81.2f)) == 81.2f);
    yes("NaN -> 0xFFFF -> NaN", park::encodeSnap(NAN) == 0xFFFF && std::isnan(park::decodeSnap(0xFFFF)));
    yes("out of range clamps (120 -> 100.0)", park::encodeSnap(120.0f) == 1000);
    park::Tracker r; r.restore(UINT32_MAX - 5, NAN, NAN);
    run(r, def, parked(State::Resting, 10.0f), 100);
    yes("the clock saturates, never wraps to 0", r.quietSeconds() == UINT32_MAX);
  }

  std::puts("\n-- sanitize: what NVS or a typed command can hand it --");
  {
    park::Config c; c.lightDays = 0; c.silentDays = 0; c.declinePct = 0; c.lowSocPct = 200;
    const park::Config s = park::sanitize(c);
    yes("light 0 -> 1, silent 0 -> light, decline 0 -> 2, low 200 -> 90",
        s.lightDays == 1 && s.silentDays == 1 && s.declinePct == 2 && s.lowSocPct == 90);
    c.lightDays = 500; c.silentDays = 3; c.declinePct = 99;
    const park::Config s2 = park::sanitize(c);
    yes("light 500 -> 120, silent 3 -> 120 (>= light), decline 99 -> 50",
        s2.lightDays == 120 && s2.silentDays == 120 && s2.declinePct == 50);
  }

  std::puts("\n-- the wiring no host can run, pinned as source text --");
  {
    const std::string ble  = readAll("lib/Ble/src/Ble.cpp");
    const std::string main = readAll("src/main.cpp");
    const std::string ar = functionBody(ble, "void Ble::applyAdvertisingRate() {");
    yes("Ble.cpp: the table is park::advFor (via currentAdv)",
        has(functionBody(ble, "park::Adv Ble::currentAdv() const {"), "park::advFor((car::State)live::get().carState, g_park_tier, g_park_watch)"));
    yes("applyAdvertisingRate: a changed interval STOPS then STARTS the advertiser",
        before(ar, "if (want == g_adv_applied) return;", "adv->stop();") && before(ar, "adv->setMaxInterval(want.maxU);", "adv->start();"));
    yes("...never while a phone is connected", before(ar, "if (g_connected) return;", "adv->stop();"));
    yes("...off returns before any start", before(ar, "if (want.off()) {", "adv->start();"));
    const std::string sa = functionBody(ble, "void Ble::startAdvertising() {");
    yes("startAdvertising: keeps the service UUID, honours Silent", has(sa, "adv->addServiceUUID(SVC_UUID);")
        && before(sa, "if (want.off()) {", "BLEDevice::startAdvertising();"));
    const std::string pe = functionBody(main, "static void pollEstimators() {");
    yes("main: pollPark runs BEFORE the no-reading return (an ADC that stops leaves Silent)",
        before(pe, "pollPark(st, a, haveReading);", "if (!haveReading) return;"));
    yes("...and before the state-edge applyAdvertisingRate",
        before(pe, "pollPark(st, a, haveReading);", "BLE.applyAdvertisingRate();"));
    const std::string pp = functionBody(main, "static void pollPark(car::State st, const Aggregates& a, bool haveReading) {");
    yes("pollPark: policy to BLE, then re-apply on a change",
        before(pp, "BLE.setParkPolicy((uint8_t)tier, watch);", "BLE.applyAdvertisingRate();"));
    yes("pollPark: alert is Fault.any() or the Rin jump latch", has(pp, "Fault.any() || socstore::rinBaseline().jumped"));
    yes("pollPark: measuring needs a reading above 1 V, ADC online, sampler running",
        has(pp, "haveReading && a.volts > 1.0f && AdcSense.isOnline() && Sampler.running()"));
    yes("pollPark: the NVS write waits for the flash hold", has(pp, "parkstore::poll(Store.flashHeld());"));
    yes("applyDuty: park::duty with the opt-in, not dutyForWhenProven directly",
        has(functionBody(main, "static void applyDuty(car::State st) {"), "park::duty(st, g_park_tier, parkstore::config().adcDutyOptIn)")
        && !has(functionBody(main, "static void applyDuty(car::State st) {"), "dutyForWhenProven"));
    const std::string con = readAll("src/Console.cpp");
    yes("Console: `park` dispatches to parkstore::console", has(con, "if (is(line, \"park\")) { parkstore::console(arg); return; }"));
    const std::string ps = readAll("src/ParkStore.cpp");
    yes("ParkStore: adcduty prints the 2026-09-25 warning when turned on", has(ps, "ADC DUTY OPT-IN ON. UNPROVEN"));
  }

  std::printf("\n%s (%d failing)\n", fails ? "PARKSLEEP VECTORS: FAIL" : "PARKSLEEP VECTORS: PASS", fails);
  return fails ? 1 : 0;
}
