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
#include <deque>
#include <vector>
#include <cmath>
#include <cstdint>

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

  std::puts("\n-- EVERY WAY OUT OF SILENT: each ends Silent on the same pass, advertising back on --");
  {
    struct Exit { const char* what; park::Inputs in; };
    const park::Inputs base = parked(State::Resting, 0.05f);
    std::vector<Exit> exits;
    { park::Inputs x = base; x.st = State::ParkedActive; exits.push_back({"door / interior light (>= 0.5 A: ParkedActive)", x}); }
    { park::Inputs x = base; x.st = State::KeyOn;        exits.push_back({"key to ACC (KeyOn)", x}); }
    { park::Inputs x = base; x.st = State::Cranking;     exits.push_back({"crank", x}); }
    { park::Inputs x = base; x.st = State::Charging;     exits.push_back({"charge (alternator)", x}); }
    { park::Inputs x = base; x.st = State::RunningNotCharging; exits.push_back({"running, alternator dead", x}); }
    { park::Inputs x = base; x.measuring = park::measuringOf(false, 12.6f, true, true); exits.push_back({"ADC: no reading this pass", x}); }
    { park::Inputs x = base; x.measuring = park::measuringOf(true, 0.0f, true, true);   exits.push_back({"ADC: all-zero frames (0 V)", x}); }
    { park::Inputs x = base; x.measuring = park::measuringOf(true, 0.9f, true, true);   exits.push_back({"ADC: under 1 V", x}); }
    { park::Inputs x = base; x.measuring = park::measuringOf(true, NAN, true, true);    exits.push_back({"ADC: NaN volts", x}); }
    { park::Inputs x = base; x.measuring = park::measuringOf(true, 12.6f, false, true); exits.push_back({"ADC: offline (fault)", x}); }
    { park::Inputs x = base; x.measuring = park::measuringOf(true, 12.6f, true, false); exits.push_back({"sampler stopped", x}); }
    { park::Inputs x = base; x.alert = park::alertOf(true, false);  exits.push_back({"a fault raised (Fault.any)", x}); }
    { park::Inputs x = base; x.alert = park::alertOf(false, true);  exits.push_back({"Rin jump latched", x}); }
    { park::Inputs x = base; x.voltSoc = 75.0f;                     exits.push_back({"SOC down 5 points since the snapshot (80 -> 75)", x}); }
    { park::Inputs x = base; x.voltSoc = NAN; x.countSoc = NAN;     exits.push_back({"rest-voltage SOC lost", x}); }
    { park::Inputs x = base; x.connected = true;                    exits.push_back({"a phone connects (beacon window)", x}); }
    { park::Inputs x = base; x.advFault = true;                     exits.push_back({"an advertising start failed", x}); }
    for (const Exit& e : exits) {
      park::Tracker t;
      run(t, def, parked(State::Resting, 10.0f, 80.0f), 8 * kDay);
      const bool wasSilent = t.tier() == Tier::Silent;
      const Tier tr = t.update(def, e.in);
      char what[110]; std::snprintf(what, sizeof what, "out of Silent: %s", e.what);
      yes(what, wasSilent && tr != Tier::Silent && !park::advFor(e.in.st, tr, t.watch() || t.beacon()).off());
    }
    // SOC under 50 % - its own snapshot, since an 80 -> 49 drop is also a decline
    {
      park::Tracker t;
      run(t, def, parked(State::Resting, 10.0f, 52.0f), 8 * kDay);
      const bool wasSilent = t.tier() == Tier::Silent;
      const Tier tr = t.update(def, parked(State::Resting, 0.05f, 49.5f));
      yes("out of Silent: SOC under 50 % (52 -> 49.5, a 2.5-point drop - LOW, not decline)",
          wasSilent && tr == Tier::Light && t.low() && !t.declined() && t.watch());
    }
  }

  std::puts("\n-- failsafe 1: the beacon - 30 s of medium advertising every 30 min in Silent --");
  {
    park::Tracker t;
    run(t, def, parked(State::Resting, 1.0f), 7 * kDay + 3600);   // Silent for a while
    yes("Silent", t.tier() == Tier::Silent);
    long on = 0, windows = 0; bool prev = t.beacon();
    long longestGap = 0, gap = 0;
    for (int i = 0; i < 86400; ++i) {
      t.update(def, parked(State::Resting, 1.0f));
      const bool b = t.beacon();
      on += b;
      if (b && !prev) { ++windows; if (gap > longestGap) longestGap = gap; gap = 0; }
      if (!b) ++gap;
      prev = b;
    }
    char what[110];
    std::snprintf(what, sizeof what, "a day of Silent: %ld s of beacon, %ld windows opened (want 1440, 48)", on, windows);
    yes(what, on == 1440 && windows == 48);
    yes("no gap between windows longer than 30 min", longestGap <= 1800 - 30 + 1);
    yes("beacon advertising is medium (500-750 ms), never off", park::advFor(State::Resting, Tier::Silent, true) == park::advMedium());
    park::Tracker u;
    run(u, def, parked(State::Resting, 1.0f), 7 * kDay + 60);
    yes("Silent starts with its window open (first 30 s advertise)", u.tier() == Tier::Silent);
    park::Tracker v;
    run(v, def, parked(State::Resting, 10.0f), 5 * kDay);
    yes("no beacon outside Silent", !v.beacon() && v.tier() == Tier::Light);
  }

  std::puts("\n-- failsafe 2: the hard cap - Silent ends for good after 7 + 14 = 21 days --");
  {
    park::Tracker t;
    yes("day 20.9: Silent", run(t, def, parked(State::Resting, 10.0f), 20.9 * kDay) == Tier::Silent);
    yes("day 21.0: Light, Capped", run(t, def, parked(State::Resting, 10.0f), 0.11 * kDay) == Tier::Light
        && t.hold() == park::Hold::Capped);
    yes("...and it stays Light (5-6 s advertising) at day 60",
        run(t, def, parked(State::Resting, 100.0f), 39 * kDay) == Tier::Light
        && park::advFor(State::Resting, t.tier(), t.watch() || t.beacon()) == park::advLight());
    park::Tracker r; r.restore(25 * 86400u, 80.0f, NAN);
    yes("a reboot cannot extend it (restored on day 25: Light)",
        run(r, def, parked(State::Resting, 10.0f), 3600) == Tier::Light && r.hold() == park::Hold::Capped);
    t.update(def, parked(State::Cranking, 0.05f));
    yes("a drive clears it: the next park can be Silent again at day 7",
        run(t, def, parked(State::Resting, 10.0f), 7.01 * kDay) == Tier::Silent);
    park::Config longSilent = def; longSilent.silentDays = 30;
    park::Tracker l;
    yes("silent 30 days: cap at 44", run(l, longSilent, parked(State::Resting, 100.0f), 43.9 * kDay) == Tier::Silent
        && run(l, longSilent, parked(State::Resting, 100.0f), 0.2 * kDay) == Tier::Light);
  }

  std::puts("\n-- failsafe 3/4: an advertiser fault, and a reboot, both mean advertising --");
  {
    park::Tracker t;
    run(t, def, parked(State::Resting, 10.0f), 8 * kDay);
    park::Inputs f = parked(State::Resting, 1.0f); f.advFault = true;
    yes("a start failure: out of Silent", t.update(def, f) == Tier::Light && t.hold() == park::Hold::AdvFault);
    yes("...latched: the input clearing does not re-silence it",
        run(t, def, parked(State::Resting, 10.0f), kDay) == Tier::Light && t.advFault());
    t.update(def, parked(State::Charging, 0.05f));
    yes("...until a drive", !t.advFault());

    park::Tracker r;
    r.restore(10 * 86400u, 80.0f, NAN);          // the board rebooted on day 10, in Silent
    park::Inputs boot = parked(State::Resting, 0.05f); boot.sinceLinkS = 0;
    const Tier first = r.update(def, boot);
    yes("REBOOT IN SILENT: the first pass is Light, advertising 5-6 s",
        first == Tier::Light && park::advFor(State::Resting, first, r.watch() || r.beacon()) == park::advLight());
    park::Inputs b2 = boot;
    bool silentEarly = false;
    for (int i = 0; i < 899; ++i) { b2.sinceLinkS = (uint32_t)i; b2.dtS = 1.0f; silentEarly |= r.update(def, b2) == Tier::Silent; }
    yes("...and stays advertising for the whole first 15 minutes", !silentEarly);
    yes("...the calm clock started from 0 at the reboot too (restore)", r.hold() == park::Hold::Link);
    b2.sinceLinkS = 100000;
    yes("...then Silent again once 15 minutes have passed since the boot", run(r, def, b2, 2) == Tier::Silent);
  }

  std::puts("\n-- NVS bbpark missing or corrupt --");
  {
    park::StoredConfig none;
    const park::Config d = park::loadConfig(none);
    yes("namespace empty: the defaults (on, 3 d, silent on, 7 d, 5, 50, opt-in off)",
        d.enabled && d.lightDays == 3 && d.silentEnabled && d.silentDays == 7 && d.declinePct == 5
        && d.lowSocPct == 50 && !d.adcDutyOptIn);
    park::StoredConfig bad;
    bad.hasEn = bad.hasLd = bad.hasSe = bad.hasSd = bad.hasDp = bad.hasLp = bad.hasAd = true;
    bad.en = 0xA5; bad.ld = 0xFFFF; bad.se = 0x5A; bad.sd = 0; bad.dp = 0xFF; bad.lp = 0xFF; bad.ad = 0x7E;
    const park::Config c = park::loadConfig(bad);
    yes("garbage bytes: in range (light 120, silent 120, decline 50, low 90)",
        c.lightDays == 120 && c.silentDays == 120 && c.declinePct == 50 && c.lowSocPct == 90);
    yes("...and the ADC opt-in stays OFF unless the byte is exactly 1", !c.adcDutyOptIn);
    bad.ad = 1;
    yes("ad == 1: on (what `park adcduty on` writes)", park::loadConfig(bad).adcDutyOptIn);
    yes("corrupt snapshot (0xBEEF > 1000) decodes as none", std::isnan(park::decodeSnap(0xBEEF)));
    park::Tracker q; q.restore(0xFFFFFFF0u, park::decodeSnap(0xBEEF), park::decodeSnap(0x1234));
    park::Inputs b = parked(State::Resting, 10.0f);
    run(q, def, b, 2 * kDay);
    yes("a corrupt no-drive clock (~136 years) can never be Silent: Capped", q.tier() == Tier::Light && q.hold() == park::Hold::Capped);
    yes("...and the clock saturates rather than wrapping", q.quietSeconds() == UINT32_MAX);
    park::Tracker z; z.restore(0, NAN, NAN);
    yes("clock lost (NVS would not open): starts from 0 - Awake", z.update(def, parked(State::Resting, 1.0f)) == Tier::Awake);
  }

  std::puts("\n-- millis() wraps mid-park (49.7 days): the clock keeps counting --");
  {
    yes("elapsedS across the wrap: 0xFFFFFF00 -> 0x00000100 is 0.512 s",
        std::fabs(park::elapsedS(0x00000100u, 0xFFFFFF00u) - 0.512f) < 1e-4f);
    park::Tracker t;
    uint32_t ms = 0xFFFFFFFFu - (uint32_t)(3.5 * kDay * 1000.0);   // wraps half way through day 3.5
    uint32_t last = ms;
    bool silentAt7 = false, silentBefore7 = false;
    for (long pass = 0; pass < (long)(8 * kDay / 10.0); ++pass) {
      ms += 10000u;                                           // 10 s passes, wrapping once
      park::Inputs in = parked(State::Resting, park::elapsedS(ms, last));
      last = ms;
      const Tier tr = t.update(def, in);
      const double days = (pass + 1) * 10.0 / kDay;
      if (tr == Tier::Silent && days < 7.0) silentBefore7 = true;
      if (tr == Tier::Silent && days >= 7.0) silentAt7 = true;
    }
    yes("8 days across the wrap: Silent at day 7, not before", silentAt7 && !silentBefore7);
    yes("...the clock reads 8 days", t.quietSeconds() == (uint32_t)(8 * kDay));
  }

  std::puts("\n-- fuzz: 400 random 30-day sequences against the Silent invariants --");
  {
    uint32_t rng = 12345;
    auto rnd = [&rng]() { rng = rng * 1664525u + 1013904223u; return rng >> 8; };
    long silentPasses = 0, violations = 0, offNonResting = 0, driveNotReset = 0;
    std::string firstViolation;
    for (int seq = 0; seq < 400; ++seq) {
      park::Tracker t;
      park::Config c = def;
      if (seq % 5 == 0) { c.lightDays = 1 + rnd() % 3; c.silentDays = c.lightDays + rnd() % 3; }
      float soc = 60.0f + (rnd() % 400) / 10.0f;
      for (int pass = 0; pass < 2600; ++pass) {        // ~1000 s passes: 30 days
        park::Inputs in;
        const uint32_t r = rnd() % 1000;
        in.st = r < 900 ? State::Resting : r < 960 ? State::ParkedActive : r < 975 ? State::KeyOn
              : r < 985 ? State::Unknown : r < 990 ? State::Cranking : r < 995 ? State::Charging : State::RunningNotCharging;
        if (seq % 3 == 0 && in.st != State::Resting && in.st != State::ParkedActive) in.st = State::Resting;  // long parks too
        in.dtS = (float)(rnd() % 2000);
        in.connected = rnd() % 100 == 0;
        in.sinceLinkS = rnd() % 50 == 0 ? rnd() % 900 : 100000u;
        in.measuring = rnd() % 200 != 0;
        in.alert = rnd() % 300 == 0;
        in.advFault = rnd() % 2000 == 0;
        soc += ((float)(rnd() % 100) - 52.0f) / 400.0f;   // a slow drift down with noise
        in.voltSoc = rnd() % 400 == 0 ? NAN : soc;
        in.countSoc = rnd() % 2 ? NAN : soc + 3.0f;
        const Tier tr = t.update(c, in);
        if (park::isDrive(in.st) && t.quietSeconds() != 0) ++driveNotReset;
        if (in.st != State::Resting && park::advFor(in.st, tr, t.watch() || t.beacon()).off()) ++offNonResting;
        if (tr == Tier::Silent) {
          ++silentPasses;
          const bool ok = in.st == State::Resting && in.measuring && !in.alert && !in.connected
                       && in.sinceLinkS >= park::kLinkGraceS && std::isfinite(in.voltSoc)
                       && in.voltSoc >= (float)c.lowSocPct && !t.watch() && !t.advFault()
                       && t.quietSeconds() >= (uint32_t)c.silentDays * 86400u
                       && t.quietSeconds() < ((uint32_t)c.silentDays + park::kSilentMaxDays) * 86400u;
          if (!ok && !violations++) {
            char b[160]; std::snprintf(b, sizeof b, "seq %d pass %d st %s meas %d alert %d conn %d link %u soc %.1f",
                                       seq, pass, car::name(in.st), in.measuring, in.alert, in.connected, in.sinceLinkS, in.voltSoc);
            firstViolation = b;
          }
        }
      }
    }
    char what[120];
    std::snprintf(what, sizeof what, "%ld Silent passes, every one with every gate true", silentPasses);
    yes(what, silentPasses > 1000 && violations == 0);
    if (violations) std::printf("    first: %s\n", firstViolation.c_str());
    yes("advertising never off outside Resting, in any sequence", offNonResting == 0);
    yes("every drive pass zeroes the clock", driveNotReset == 0);
  }

  std::puts("\n-- AdvGate: the advertiser trusts the controller's events, not its own calls --");
  {
    using G = park::AdvGate;
    G g;
    yes("first step starts at the wanted interval", g.step(park::advSlow(), false, 0) == G::kStart && g.pending());
    yes("...and is not 'running' until the controller says so", !g.running());
    g.onStartComplete(true, 10);
    yes("start complete (ok): running", g.running() && g.failStreak() == 0);
    yes("nothing to do while nothing changes", g.step(park::advSlow(), false, 20) == 0);
    yes("a new interval: stop then start", g.step(park::advFast(), false, 30) == (G::kStop | G::kStart));
    g.onStopped(); g.onStartComplete(true, 40);
    yes("want off: stop, nothing started", g.step(park::advOff(), false, 50) == G::kStop && !g.running() && !g.pending());
    yes("off stays off", g.step(park::advOff(), false, 60) == 0);
    yes("off -> slow: start (with a stop first: no STOP_COMPLETE has proved it idle)",
        g.step(park::advSlow(), false, 70) == (G::kStop | G::kStart));
    G h; h.step(park::advSlow(), false, 0); h.onStartComplete(true, 1);
    h.step(park::advOff(), false, 2); h.onStopped();
    yes("off -> slow after a confirmed stop: a plain start", h.step(park::advSlow(), false, 3) == G::kStart);
    G lost; lost.step(park::advSlow(), false, 0);     // start; its completion never arrives
    lost.step(park::advSlow(), false, 2000);          // timeout
    yes("LOST completion, then Silent: a stop is sent anyway", (lost.step(park::advOff(), false, 2100) & G::kStop) != 0);
    yes("...and re-sent every 10 s until a STOP_COMPLETE", lost.step(park::advOff(), false, 12099) == 0
        && lost.step(park::advOff(), false, 12100) == G::kStop);
    lost.onStopped();
    yes("...then nothing", lost.step(park::advOff(), false, 30000) == 0);

    G f;
    f.step(park::advSlow(), false, 0);
    f.onStartComplete(false, 100);
    yes("a refused start: not running, fault latched, streak 1", !f.running() && f.everFailed() && f.failStreak() == 1);
    yes("retry waits 1 s", f.step(park::advSlow(), false, 1099) == 0);
    yes("...then stop+start (controller state unknown)", f.step(park::advSlow(), false, 1100) == (G::kStop | G::kStart));
    uint32_t now = 1100; uint32_t prevGap = 0; bool doubling = true;
    for (int i = 2; i <= 8; ++i) {
      f.onStartComplete(false, now);
      uint32_t t0 = now;
      while (f.step(park::advSlow(), false, ++now) == 0) {}
      const uint32_t gap = now - t0;
      if (i <= 6 && prevGap && gap != prevGap * 2) doubling = false;
      if (gap > park::kRetryMaxMs) doubling = false;
      prevGap = gap;
    }
    yes("backoff doubles 1, 2, 4 ... and caps at 32 s", doubling && prevGap == park::kRetryMaxMs);
    yes("8 failures, up 9 min: no reboot yet (boot-loop guard)", f.failStreak() >= 8 && !f.shouldReboot(540000));
    yes("...up 10 min: reboot", f.shouldReboot(600000));
    f.onStartComplete(true, now);
    yes("one success clears the streak, not the latch", f.failStreak() == 0 && !f.shouldReboot(9999999) && f.everFailed());
    f.clearEverFailed();
    yes("a drive clears the latch", !f.everFailed());

    G t;
    t.step(park::advSlow(), false, 0);
    yes("no completion in 2 s: a timeout is a failure", t.step(park::advSlow(), false, 1999) == 0 && t.pending()
        && t.step(park::advSlow(), false, 2000) == 0 && t.failStreak() == 1 && t.everFailed());
    yes("...and is retried", t.step(park::advSlow(), false, 3000) == (G::kStop | G::kStart));

    std::puts("   (a phone connected during a tier change)");
    G c;
    c.step(park::advSlow(), false, 0); c.onStartComplete(true, 5);
    yes("connected: the controller stopped advertising; a stale 'running' is stopped once",
        c.step(park::advFast(), true, 10) == G::kStop);
    yes("tier changes while connected: nothing started (Light, Silent, Awake)",
        c.step(park::advLight(), true, 20) == 0 && c.step(park::advOff(), true, 30) == 0 && c.step(park::advFast(), true, 40) == 0);
    c.onDisconnect(50);
    yes("disconnect: starts at the interval wanted NOW (fast), at once", (c.step(park::advFast(), false, 50) & G::kStart) != 0);
    G r;
    r.step(park::advSlow(), false, 0);                   // start issued ...
    r.step(park::advSlow(), true, 1);                    // ... a phone connects first
    r.onStartComplete(true, 2);                          // ... and the start completes beside the link
    yes("RACE: a start completing beside a live connection is stopped on the next pass",
        r.step(park::advSlow(), true, 3) == G::kStop && !r.running());
    G s;
    s.step(park::advSlow(), false, 0);
    s.step(park::advOff(), false, 1);                    // silent before the start completed
    s.onStartComplete(true, 2);                          // late completion
    yes("RACE: a late start completing after Silent began is stopped", s.step(park::advOff(), false, 3) == G::kStop);
    G w;
    w.step(park::advOff(), false, 0);
    yes("never reboots while Silent wants off", !w.shouldReboot(UINT32_MAX));
  }

  std::puts("\n-- fuzz: the gate against a simulated controller (failures, lost events, connects, delays) --");
  {
    struct Ev { long at; uint8_t kind; };
    uint32_t rng = 777;
    auto rnd = [&rng]() { rng = rng * 1103515245u + 12345u; return (rng >> 8) & 0xFFFFFF; };
    long settleFails = 0, beside = 0, checks = 0;
    std::string first;
    const park::Adv wants[] = { park::advFast(), park::advMedium(), park::advSlow(), park::advLight(), park::advOff() };
    for (int seq = 0; seq < 1000; ++seq) {
      park::AdvGate g;
      bool ctlAdv = false, connected = false; park::Adv ctlInt = park::advOff();
      long besideSince = -1;
      std::deque<Ev> q;
      park::Adv want = park::advSlow();
      const int failPct = (int)(rnd() % 40), lostPct = (int)(rnd() % 10);
      const long chaos = 4000;                              // passes of chaos, then a healthy settle
      for (long pass = 0; pass < chaos + 3000; ++pass) {
        const uint32_t now = (uint32_t)(pass * 25);
        const bool calm = pass >= chaos;
        // the newest due event, as Ble.cpp reads it
        int newest = -1;
        while (!q.empty() && q.front().at <= pass) { newest = q.front().kind; q.pop_front(); }
        if (newest == 1) g.onStartComplete(true, now);
        else if (newest == 2) g.onStartComplete(false, now);
        else if (newest == 3) g.onStopped();
        if (!calm) {
          if (rnd() % 300 == 0) want = wants[rnd() % 5];
          if (!connected && ctlAdv && rnd() % 400 == 0) { connected = true; ctlAdv = false; }
          else if (connected && rnd() % 200 == 0) { connected = false; g.onDisconnect(now); }
        } else if (pass == chaos) {
          if (connected) { connected = false; g.onDisconnect(now); }
          want = wants[seq % 5];
        }
        const uint8_t act = g.step(want, connected, now);
        const long delay = 1 + (long)(rnd() % 4);
        if (act & park::AdvGate::kStop) {
          ctlAdv = false;
          if (calm || (int)(rnd() % 100) >= lostPct) q.push_back({pass + delay, 3});   // stops' events get lost too
        }
        if (act & park::AdvGate::kStart) {
          const bool fail = !calm && (int)(rnd() % 100) < failPct;
          const bool lost = !calm && (int)(rnd() % 100) < lostPct;
          if (!fail) { ctlAdv = true; ctlInt = want; }
          if (!lost) q.push_back({pass + delay, (uint8_t)(fail ? 2 : 1)});
        }
        // advertising beside a live connection must end within a few passes of the start's event
        if (connected && ctlAdv) { if (besideSince < 0) besideSince = pass; if (pass - besideSince > 8) ++beside; }
        else besideSince = -1;
      }
      ++checks;
      const bool ok = want.off() ? !ctlAdv : (ctlAdv && ctlInt == want);
      if (!ok && !settleFails++) {
        char b[140]; std::snprintf(b, sizeof b, "seq %d want %u/%u ctlAdv %d int %u/%u fails %u", seq, want.minU, want.maxU,
                                   ctlAdv, ctlInt.minU, ctlInt.maxU, g.failStreak());
        first = b;
      }
    }
    char what[130];
    std::snprintf(what, sizeof what, "%ld chaotic sequences (lost starts AND stops): after 75 s healthy, the controller runs exactly what is wanted", checks);
    yes(what, settleFails == 0);
    if (settleFails) std::printf("    first: %s\n", first.c_str());
    yes("never advertising beside a live connection for more than 8 passes", beside == 0);
  }

  std::puts("\n-- the wiring no host can run, pinned as source text --");
  {
    const std::string ble  = readAll("lib/Ble/src/Ble.cpp");
    const std::string main = readAll("src/main.cpp");
    const std::string ar = functionBody(ble, "void Ble::applyAdvertisingRate() {");
    yes("Ble.cpp: the table is park::advFor (via currentAdv)",
        has(functionBody(ble, "park::Adv Ble::currentAdv() const {"), "park::advFor((car::State)live::get().carState, g_park_tier, g_park_watch)"));
    yes("applyAdvertisingRate: GAP events first, then the gate decides, then stop before start",
        before(ar, "g_adv.onStartComplete(true, now);", "g_adv.step(want, g_connected, now)")
        && before(ar, "if (act & park::AdvGate::kStop) adv->stop();", "adv->start();")
        && before(ar, "adv->setMaxInterval(want.maxU);", "adv->start();"));
    yes("...a disconnect reaches the gate before step()", before(ar, "g_adv.onDisconnect(now);", "g_adv.step(want, g_connected, now)"));
    yes("...no adv->start() outside the gate's kStart", ble.find("adv->start()") == ble.rfind("adv->start()")
        && !has(ble, "BLEDevice::startAdvertising()"));
    const std::string gap = functionBody(ble, "static void onGap(esp_gap_ble_cb_event_t event, esp_ble_gap_cb_param_t *param) {");
    yes("onGap: START_COMPLETE status and STOP_COMPLETE, recorded under the spinlock only",
        has(gap, "ESP_GAP_BLE_ADV_START_COMPLETE_EVT") && has(gap, "ESP_BT_STATUS_SUCCESS") && has(gap, "ESP_GAP_BLE_ADV_STOP_COMPLETE_EVT")
        && has(gap, "portENTER_CRITICAL(&g_adv_mux);") && !has(gap, "LOG("));
    const std::string sa = functionBody(ble, "void Ble::startAdvertising() {");
    yes("startAdvertising: once, from begin() - service UUID, GAP handler, then the gate",
        has(sa, "adv->addServiceUUID(SVC_UUID);") && before(sa, "BLEDevice::setCustomGapHandler(onGap);", "applyAdvertisingRate();"));
    yes("startAdvertising is called exactly once (begin), never per disconnect",
        ble.find("  startAdvertising();") != std::string::npos && ble.find("  startAdvertising();") == ble.rfind("  startAdvertising();"));
    const std::string bp = functionBody(ble, "void Ble::poll() {");
    yes("Ble::poll: the advertiser every pass, then the reboot last resort",
        before(bp, "applyAdvertisingRate();", "g_adv.shouldReboot(millis())") && has(bp, "esp_restart();"));
    yes("...the reboot never during a key/crank/drive state", has(bp, "cs == car::State::Resting || cs == car::State::ParkedActive || cs == car::State::Unknown"));
    const std::string pe = functionBody(main, "static void pollEstimators() {");
    yes("main: pollPark runs BEFORE the no-reading return (an ADC that stops leaves Silent)",
        before(pe, "pollPark(st, a, haveReading);", "if (!haveReading) return;"));
    yes("...and before the state-edge applyAdvertisingRate",
        before(pe, "pollPark(st, a, haveReading);", "BLE.applyAdvertisingRate();"));
    const std::string pp = functionBody(main, "static void pollPark(car::State st, const Aggregates& a, bool haveReading) {");
    yes("pollPark: policy (watch OR beacon) to BLE, then re-apply on a change",
        has(pp, "const bool advUp = watch || t.beacon();") && before(pp, "BLE.setParkPolicy((uint8_t)tier, advUp);", "BLE.applyAdvertisingRate();"));
    yes("pollPark: alert = park::alertOf(Fault.any(), Rin jump)", has(pp, "park::alertOf(Fault.any(), socstore::rinBaseline().jumped)"));
    yes("pollPark: measuring = park::measuringOf(reading, volts, ADC online, sampler running)",
        has(pp, "park::measuringOf(haveReading, a.volts, AdcSense.isOnline(), Sampler.running())"));
    yes("pollPark: the advertiser fault is an input, cleared by a drive",
        before(pp, "if (park::isDrive(st)) BLE.clearAdvertiserFault();", "in.advFault   = BLE.advertiserFaulted();"));
    yes("pollPark: dt is wrap-safe (park::elapsedS)", has(pp, "park::elapsedS(now, g_park_ms)"));
    yes("pollPark: the NVS write waits for the flash hold", has(pp, "parkstore::poll(Store.flashHeld());"));
    yes("applyDuty: park::duty with the opt-in, not dutyForWhenProven directly",
        has(functionBody(main, "static void applyDuty(car::State st) {"), "park::duty(st, g_park_tier, parkstore::config().adcDutyOptIn)")
        && !has(functionBody(main, "static void applyDuty(car::State st) {"), "dutyForWhenProven"));
    const std::string con = readAll("src/Console.cpp");
    yes("Console: `park` dispatches to parkstore::console", has(con, "if (is(line, \"park\")) { parkstore::console(arg); return; }"));
    const std::string ps = readAll("src/ParkStore.cpp");
    yes("ParkStore: adcduty prints the 2026-09-25 warning when turned on", has(ps, "ADC DUTY OPT-IN ON. UNPROVEN"));
    yes("ParkStore: config goes through park::loadConfig", has(ps, "cfg_ = park::loadConfig(st);"));
  }

  std::printf("\n%s (%d failing)\n", fails ? "PARKSLEEP VECTORS: FAIL" : "PARKSLEEP VECTORS: PASS", fails);
  return fails ? 1 : 0;
}
