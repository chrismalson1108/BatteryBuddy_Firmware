// Charging diagnostics (0.50.0): the voltage window, ripple, charge acceptance and
// sag, over whole MADE-UP drives run through the real car::Classifier; and the
// frame the app reads.
//   c++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib -o /tmp/chv test/chargediag_vectors.cpp && /tmp/chv
//   (run from the repository root: the last section reads source files and test/fixtures)
//
// What these CANNOT show: what a failing alternator, a slipping belt or a bad diode
// really looks like at this board. No faulty charging system has been recorded.
// The healthy figures are from the four real starts in test/fixtures.

#include "../src/ChargeDiag.h"
#include "../src/CrankDiag.h"
#include "../lib/Ble/src/BleWire.h"
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

using namespace chargediag;

static int fails = 0;
static void yes(const char* what, bool ok) {
  if (!ok) fails++;
  std::printf("%-104s %s\n", what, ok ? "ok" : "FAIL");
}
static std::string readAll(const char* path) {
  std::ifstream f(path, std::ios::binary);
  std::stringstream s; s << f.rdbuf();
  std::string t = s.str(), out;
  for (char ch : t) if (ch != '\r') out += ch;
  return out;
}
static bool has(const std::string& s, const char* what) { return s.find(what) != std::string::npos; }
static bool before(const std::string& s, const char* a, const char* b) {
  const size_t i = s.find(a), j = s.find(b);
  return i != std::string::npos && j != std::string::npos && i < j;
}
static std::string hex(const uint8_t* b, size_t n) {
  std::string s; char t[3];
  for (size_t i = 0; i < n; ++i) { std::snprintf(t, sizeof t, "%02x", b[i]); s += t; }
  return s;
}

static const float N = NAN;
// A frame whose last finished drive is PARTIAL: resumed after a restart (fifth review).
static const char* const kPartialFrame =
    "0104" "0000000000000000000000000000000000000000000000000000"
    "1f000000b0040000fffff43362344c0400000000142178009600ffffff7fff7fff7f000000000000"
    "00000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "5f5d";
static uint32_t g_rng = 5;
static float rnd() { g_rng = g_rng * 1664525u + 1013904223u; return (g_rng >> 8) / 16777216.0f; }

/** A car, one second at a time: the real classifier, and 61 ripple windows a second. */
struct Sim {
  car::Classifier car;
  Watch w;
  int closes = 0;
  car::State st = car::State::Unknown;
  bool sec(float v, float a, float T = 30.0f, float ppV = 0.120f, float ppA = 15.0f) {
    st = car.update(v, a, 1.0f);
    ripple::Stats rs = ripple::none();
    for (int k = 0; k < 61; ++k) ripple::fold(&rs, ppV * (0.9f + 0.2f * rnd()), ppA * (0.9f + 0.2f * rnd()), v);
    Pass p;
    p.dtS = 1.0f; p.have = true; p.volts = v; p.amps = a; p.tempC = T; p.st = st; p.rip = &rs;
    const bool c = w.pass(p);
    if (c) ++closes;
    return c;
  }
  void rest(int s) { for (int k = 0; k < s; ++k) sec(12.60f, -0.03f, 20.0f, 0.004f, 0.2f); }
  void crank(uint32_t seq) { for (int k = 0; k < 2; ++k) sec(9.8f, -250.0f, 20.0f, 0.5f, 60.0f); w.started(seq); }
  void charge(int s, float v, float T = 30.0f, float a0 = 40.0f, float ppV = 0.120f) {
    for (int k = 0; k < s; ++k) sec(v, 3.0f + (a0 - 3.0f) * std::exp(-k / 90.0f), T, ppV);
  }
  Sim() { rest(120); }
};

int main() {
  std::puts("-- the lines, and where they move with temperature -----------------------------------------------------------");
  {
    yes("the low line is 13.4 V at 25 degC and below", std::fabs(lowLineV(25.0f) - 13.4f) < 1e-6f && std::fabs(lowLineV(-10.0f) - 13.4f) < 1e-6f && std::fabs(lowLineV(N) - 13.4f) < 1e-6f);
    yes("...13.04 V at 45 degC (733a charged at 13.3-13.5 V on hot drives: the app's rule R4)", std::fabs(lowLineV(45.0f) - 13.04f) < 1e-4f);
    yes("...and never under 13.0 V", std::fabs(lowLineV(90.0f) - 13.0f) < 1e-6f);
    yes("the high line is 14.8 V at 25 degC and above", std::fabs(highLineV(25.0f) - 14.8f) < 1e-6f && std::fabs(highLineV(60.0f) - 14.8f) < 1e-6f && std::fabs(highLineV(N) - 14.8f) < 1e-6f);
    yes("...15.25 V at 0 degC, and never over 15.3 V", std::fabs(highLineV(0.0f) - 15.25f) < 1e-4f && std::fabs(highLineV(-30.0f) - 15.3f) < 1e-6f);
  }

  std::puts("\n-- ripple: one window, and the median of many ------------------------------------------------------------");
  {
    ripple::Windower win; bool closed = false; int closes = 0;
    for (int k = 0; k < 64; ++k) { closed = win.add(14.0f + (k == 10 ? 0.12f : 0.0f) - (k == 40 ? 0.05f : 0.0f), 20.0f + (k % 2 ? 5.0f : -5.0f)); if (closed) ++closes; }
    yes("64 conversions close one window: peak-to-peak 170 mV and 10 A", closes == 1 && closed && std::fabs(win.ppV() - 0.170f) < 1e-4f && std::fabs(win.ppA() - 10.0f) < 1e-4f && std::fabs(win.meanV() - 14.0011f) < 1e-3f);
    ripple::Hist h; ripple::clear(&h);
    yes("no windows: no median", std::isnan(ripple::median(h, ripple::kVoltBin, 1)));
    ripple::Stats s = ripple::none();
    for (int k = 0; k < 95; ++k) ripple::fold(&s, 0.130f, 12.0f, 14.0f);
    for (int k = 0; k < 5; ++k) ripple::fold(&s, 0.239f, 41.0f, 14.0f);          // the real starts' worst single window
    ripple::add(&h, s.v);
    yes("95 windows at 130 mV and 5 at 239 mV: the median is 130 mV, not 239", std::fabs(ripple::median(h, ripple::kVoltBin, 50) - 0.130f) < 0.011f);
    yes("...and under a minimum of 1800 windows there is none yet", std::isnan(ripple::median(h, ripple::kVoltBin, 1800)));
    ripple::Stats big = ripple::none();
    for (int k = 0; k < 10; ++k) ripple::fold(&big, 2.0f, 500.0f, 14.0f);
    yes("2 V and 500 A go in the top bins (620 mV and 62 A, or more)", big.v[ripple::kBins - 1] == 10 && big.a[ripple::kBins - 1] == 10);
    for (int k = 0; k < 400; ++k) ripple::fold(&big, 0.01f, 1.0f, 14.0f);
    yes("a bin stops at 255, the count at what it is", big.v[0] == 255 && big.n == 410);
    ripple::fold(&big, N, 1.0f, 14.0f);
    yes("NaN is not a window", big.n == 410);
  }

  std::puts("\n-- a healthy drive ----------------------------------------------------------------------------------------");
  {
    g_rng = 5; Sim s;
    s.crank(41);
    s.charge(1200, 14.10f);                                   // 20 minutes at 14.1 V, 30 degC
    Drive d = s.w.current();
    yes("20 min at 14.1 V after start 41: in progress, nothing flagged", d.valid && s.w.open() && d.seq == 41 && d.flags == 0);
    yes("...mean 14.10 V, 1200 s charging, none under 13.4 V or over 14.8 V", std::fabs(d.meanV - 14.10f) < 0.005f && std::fabs(d.chargeS - 1200.0f) < 1.5f && d.underS == 0.0f && d.highS == 0.0f);
    yes("...13.4 V reached within 2 s of the start's record", d.toGoodS >= 0.0f && d.toGoodS <= 2.0f);
    yes("...ripple median about 120 mV and 15 A", std::fabs(d.rippleV - 0.120f) < 0.015f && std::fabs(d.rippleA - 15.0f) < 1.5f);
    yes("...acceptance: about 36 A at 10 s, 22 A at 60 s, 4 A at 300 s", std::fabs(d.i10 - 36.1f) < 1.5f && std::fabs(d.i60 - 22.0f) < 1.5f && std::fabs(d.i300 - 4.3f) < 0.6f);
    yes("...and about 1.1 Ah back in the first five minutes", d.ah300 > 0.9f && d.ah300 < 1.3f);
    std::printf("    acceptance: %.1f A at 10 s, %.1f A at 60 s, %.1f A at 300 s, %.2f Ah in 300 s; ripple %.0f mV, %.1f A\n", d.i10, d.i60, d.i300, d.ah300, d.rippleV * 1000.0f, d.rippleA);
    s.rest(119);
    yes("119 s after switching off: still the same drive", s.w.open() && s.closes == 0);
    s.rest(2);
    yes("121 s: closed, and kept as the last drive", !s.w.open() && s.closes == 1 && s.w.haveLast() && s.w.last().seq == 41 && s.w.last().flags == 0);
    yes("...nothing is in progress now", !s.w.current().valid);
  }

  std::puts("\n-- the voltage window ---------------------------------------------------------------------------------------");
  {
    Sim hot; hot.crank(1); hot.charge(1200, 13.35f, 47.0f);
    yes("20 min at 13.35 V with the board at 47 degC: NOT low (the line there is 13.00 V) - 733a's hot drives", !(hot.w.current().flags & kFlagVoltLow));
    Sim cool; cool.crank(2); cool.charge(1200, 13.35f, 20.0f);
    yes("the same 13.35 V at 20 degC: LOW", (cool.w.current().flags & kFlagVoltLow) != 0);
    yes("...with all 1200 s counted under 13.4 V", std::fabs(cool.w.current().underS - 1200.0f) < 1.5f);
    Sim brief; brief.crank(3); brief.charge(540, 13.30f, 20.0f);
    yes("only 9 min of it: not judged yet (ten are needed)", !(brief.w.current().flags & kFlagVoltLow));
    Sim over; over.crank(4); over.charge(300, 14.2f); over.charge(61, 15.0f); over.charge(300, 14.2f);
    yes("61 s at 15.0 V in one stretch: HIGH", (over.w.current().flags & kFlagVoltHigh) != 0 && std::fabs(over.w.current().highS - 61.0f) < 1.5f && std::fabs(over.w.current().overS - 61.0f) < 1.5f);
    Sim peaks; peaks.crank(5);
    for (int m = 0; m < 60; ++m) { peaks.charge(55, 14.2f); peaks.charge(5, 14.9f); }
    yes("5 s at 14.9 V in every minute for an hour (300 s in all): counted, NOT high - no stretch reaches a minute",
        !(peaks.w.current().flags & kFlagVoltHigh) && std::fabs(peaks.w.current().highS - 300.0f) < 3.0f && peaks.w.current().overS == 0.0f);
    Sim cold; cold.crank(6); cold.charge(300, 15.0f, 0.0f);
    yes("5 min at 15.0 V with the board at 0 degC: NOT high (the line there is 15.25 V)", !(cold.w.current().flags & kFlagVoltHigh));
    Sim cold2; cold2.crank(7); cold2.charge(120, 15.4f, 0.0f);
    yes("...15.4 V is, whatever the temperature", (cold2.w.current().flags & kFlagVoltHigh) != 0);
    Sim notemp; notemp.crank(8); notemp.charge(1200, 13.35f, N);
    yes("no board temperature: the 13.4 V line with no allowance - LOW", (notemp.w.current().flags & kFlagVoltLow) != 0 && std::isnan(notemp.w.current().tempC));
  }

  std::puts("\n-- ripple -----------------------------------------------------------------------------------------------");
  {
    Sim bad; bad.crank(1); bad.charge(600, 14.1f, 30.0f, 40.0f, 0.300f);
    yes("10 min with a median ripple of 300 mV: RIPPLE", (bad.w.current().flags & kFlagRipple) != 0 && std::fabs(bad.w.current().rippleV - 0.300f) < 0.02f);
    Sim spell; spell.crank(2); spell.charge(600, 14.1f); spell.charge(20, 14.1f, 30.0f, 3.0f, 0.300f); spell.charge(600, 14.1f);
    yes("20 s of it inside a healthy 20 minutes: the median does not move, no flag", !(spell.w.current().flags & kFlagRipple) && std::fabs(spell.w.current().rippleV - 0.120f) < 0.015f);
    Sim early; early.crank(3); early.charge(25, 14.1f, 30.0f, 40.0f, 0.300f);
    yes("25 s into a drive: no median yet, so no flag (30 s of windows are needed)", std::isnan(early.w.current().rippleV) && !(early.w.current().flags & kFlagRipple));
    Sim edge; edge.crank(4); edge.charge(600, 14.1f, 30.0f, 40.0f, 0.239f);
    yes("a median of 239 mV - the worst single window on the real healthy starts - is under the line", !(edge.w.current().flags & kFlagRipple));
  }

  std::puts("\n-- sag: belt slip or a weak alternator, and the two things that look like it --------------------------------");
  {
    Sim s; s.crank(1); s.charge(300, 14.1f);
    for (int k = 0; k < 40; ++k) s.sec(12.70f, -18.0f, 40.0f, 0.080f);
    s.charge(300, 14.1f);
    Drive d = s.w.current();
    yes("charging, then 40 s at 12.7 V with 18 A out and the alternator still making ripple: SAG", (d.flags & kFlagSag) != 0 && std::fabs(d.sagS - 40.0f) < 1.5f && std::fabs(d.sagMinV - 12.70f) < 0.005f);
    yes("...not called NOT CHARGING, and the voltage window is not blamed", !(d.flags & (kFlagNotCharging | kFlagVoltLow)));
    Sim key; key.crank(2); key.charge(300, 14.1f);
    for (int k = 0; k < 65; ++k) key.sec(12.38f, -13.0f, 40.0f, 0.008f);       // the Camry, 2026-11-09: engine stopped, key on
    d = key.w.current();
    yes("the engine stopped with the key on (12.38 V, 13 A out, 8 mV of ripple): counted, NOT a sag - nothing is turning", std::fabs(d.sagS - 65.0f) < 1.5f && !(d.flags & kFlagSag) && d.rippleSagV < 0.02f);
    Sim blip; blip.crank(3); blip.charge(300, 14.1f);
    for (int k = 0; k < 6; ++k) blip.sec(12.8f, -25.0f, 40.0f, 0.080f);
    blip.charge(300, 14.1f);
    yes("a 6 s dip under a big load: nothing (ten seconds at a stretch are needed)", blip.w.current().sagS == 0.0f && std::isnan(blip.w.current().sagMinV) && blip.w.current().flags == 0);
    Sim eco; eco.crank(4); eco.charge(180, 14.6f);
    for (int m = 0; m < 15; ++m) { for (int k = 0; k < 60; ++k) eco.sec(12.90f, -4.0f, 40.0f, 0.030f); eco.charge(60, 14.4f, 40.0f, 10.0f); }
    d = eco.w.current();
    yes("a car that lowers its alternator to 12.9 V on purpose, 4 A out, a minute at a time: no flag at all", d.flags == 0 && d.sagS == 0.0f);
    yes("...its time not charging is counted (900 s), for the app to show", std::fabs(d.notChargeS - 900.0f) < 20.0f);
    Sim dead; dead.crank(5);
    for (int k = 0; k < 360; ++k) dead.sec(12.30f, -14.0f, 30.0f, 0.015f);
    d = dead.w.current();
    yes("six minutes after a start at 12.3 V with 14 A out, never charging: NOT CHARGING (or the key was left on)", (d.flags & kFlagNotCharging) != 0 && d.chargeS == 0.0f && std::fabs(d.notChargeS - 360.0f) < 3.0f);
    yes("...its ripple while not charging is reported (15 mV here), so the app can tell the two apart", std::fabs(d.rippleNotV - 0.015f) < 0.011f && !(d.flags & kFlagSag));
  }

  std::puts("\n-- drives: opened, closed, kept ------------------------------------------------------------------------------");
  {
    Sim s; s.crank(9);
    for (int k = 0; k < 130; ++k) s.sec(12.5f, -0.03f, 20.0f, 0.004f);
    yes("a start that did not catch (nothing ran for 120 s): no drive is kept", !s.w.open() && !s.w.haveLast() && s.closes == 0);
    Sim b; b.charge(300, 14.1f);
    Drive d = b.w.current();
    yes("the board did not see the start (it woke with the engine running): a drive opens at the first charging voltage", d.valid && d.seq == 0 && std::isnan(d.toGoodS) && std::fabs(d.chargeS - 300.0f) < 1.5f);
    Sim two; two.crank(10); two.charge(300, 14.1f); two.crank(11); two.charge(60, 14.2f);
    yes("a second start with a drive still open: the first is closed and kept, the second is in progress", two.w.haveLast() && two.w.last().seq == 10 && two.w.current().seq == 11 && std::fabs(two.w.last().chargeS - 300.0f) < 3.0f);
    Sim r; r.crank(12); r.charge(120, 14.1f);
    Pass gap; gap.dtS = 1.0f; gap.have = false; gap.volts = N; gap.amps = N; gap.tempC = N; gap.st = car::State::Charging; gap.rip = nullptr;
    for (int k = 0; k < 10; ++k) r.w.pass(gap);
    yes("ten seconds with no reading: nothing counted, the drive stays open", r.w.open() && std::fabs(r.w.current().chargeS - 120.0f) < 1.5f);
    Drive keep = noDrive(); keep.valid = true; keep.seq = 77; keep.chargeS = 900.0f;
    Watch w2; w2.restoreLast(keep);
    yes("the last drive comes back after a restart", w2.haveLast() && w2.last().seq == 77 && !w2.open());
    Drive q = noDrive();
    yes("an empty drive judges to nothing", judge(q) == 0 && !q.valid);
  }

  std::puts("\n-- a battery charger on a parked car is not a drive to judge (review, 0.50.0) ------------------------------------");
  {
    // The classifier calls 13.2 V or more Charging whatever is doing it. Before this rule an hour on a maintainer at
    // 13.3 V was "ten minutes of charging under the low line", and the app would have blamed the alternator of a car
    // that was never started.
    g_rng = 5;
    Sim m; m.charge(3600, 13.30f, 20.0f, 4.0f, 0.010f);
    Drive d = m.w.current();
    yes("an hour on a maintainer at 13.3 V, no start seen: measured - mean 13.30 V, all 3600 s under 13.4 V",
        d.valid && d.seq == 0 && std::fabs(d.meanV - 13.30f) < 0.005f && std::fabs(d.underS - 3600.0f) < 3.0f);
    yes("...and NOT judged: no flag", d.flags == 0 && !judged(d));
    Sim ms; ms.crank(20); ms.charge(3600, 13.30f, 20.0f, 4.0f, 0.010f);
    yes("the same hour after start 20 IS low: the start the board saw is the only difference", (ms.w.current().flags & kFlagVoltLow) != 0 && judged(ms.w.current()));
    Sim ab; ab.charge(600, 14.90f, 20.0f, 6.0f, 0.300f);
    d = ab.w.current();
    yes("a charger's absorption stage, ten minutes at 14.9 V with 300 mV of ripple, no start seen: no flag",
        d.flags == 0 && d.highS > 590.0f && d.highRunS > 590.0f && std::fabs(d.rippleV - 0.300f) < 0.02f);
    m.rest(121);
    yes("unplugged: it closes and is kept as the last 'drive', still with seq 0 and no flag", m.w.haveLast() && m.w.last().seq == 0 && m.w.last().flags == 0);
    Drive all = noDrive(); all.valid = true;
    all.chargeS = 1200.0f; all.meanV = 13.0f; all.tempC = 20.0f; all.highRunS = 100.0f; all.rippleV = 0.400f; all.sagS = 30.0f; all.rippleSagV = 0.100f;
    yes("judge(): with seq 0 nothing is flagged, whatever the figures", judge(all) == 0);
    all.seq = 5;
    yes("...and with a start the same figures flag all four", judge(all) == (kFlagVoltLow | kFlagVoltHigh | kFlagRipple | kFlagSag));
    Drive nc = noDrive(); nc.valid = true; nc.notChargeS = 400.0f; nc.chargeS = 0.0f;
    yes("NOT CHARGING the same: only after a start", judge(nc) == 0 && (nc.seq = 6, judge(nc) == kFlagNotCharging));
    yes("crank numbers start at 1, so seq 0 can only be 'no start seen' (StorePolicy.h nextSeq)", has(readAll("src/StorePolicy.h"), "return (floor > lastSeq ? floor : lastSeq) + 1u;"));
    const std::string ds = readAll("src/DiagStore.cpp");
    yes("`diag` says so instead of 'after start #0'", has(ds, "if (chargediag::judged(d))") && has(ds, "NOT JUDGED"));
  }

  std::puts("\n-- a restart in the middle of a drive does not cost it its start (review, 0.50.0) -----------------------------------");
  {
    // This board resets - on some phones about once per sync. Without this, the rest of the drive opened with
    // seq 0 and, since a drive with no start is never judged, no drive with a phone in the car was judged.
    g_rng = 5;
    Sim pre; pre.crank(31); pre.charge(200, 14.1f);
    yes("(start 31, 200 s of charging: the start a restart must not lose is 31)", pre.w.resumableSeq() == 31);
    Sim after;                                           // the restart: a new Watch, RAM gone
    after.w.resume(pre.w.resumableSeq());
    yes("resumed, nothing open yet, and the start is still the one to keep", !after.w.open() && after.w.resumableSeq() == 31);
    after.charge(1200, 13.30f, 20.0f);
    Drive d = after.w.current();
    yes("charging shows again: the drive is start 31's, and it is judged (20 min at 13.3 V: LOW)", d.valid && d.seq == 31 && judged(d) && (d.flags & kFlagVoltLow) != 0);
    yes("...its time from the start's record to 13.4 V is not known: the record was before the restart", std::isnan(d.toGoodS));
    // ⚠️ THAT DRIVE IS PARTIAL, AND SAYS SO (fifth review). It holds only what came after the restart, under
    // the start's number. "Amps 10 s after charging began" would be 10 s after the RESTART: about 4 A on a
    // battery that took 40 A twenty minutes earlier, printed by the app as start 31's charge acceptance.
    yes("...it is marked partial, and the mark is not a finding", d.partial && (d.flags & kFlagPartial) != 0 && (kFlagFindings & kFlagPartial) == 0);
    yes("...its acceptance is not given: the amps at 10, 60 and 300 s, and the Ah", std::isnan(d.i10) && std::isnan(d.i60) && std::isnan(d.i300) && std::isnan(d.ah300));
    yes("(the drive seen from its start does give them, and is not partial)",
        !std::isnan(pre.w.current().i10) && !std::isnan(pre.w.current().i60) && !pre.w.current().partial && (pre.w.current().flags & kFlagPartial) == 0);
    // NOT CHARGING is "five minutes running without charging, having charged under 30 s". After a restart the
    // 30 s cannot see the charging before it: 20 minutes of charging, the restart, 20 s more, then the engine
    // stopped with the key left on for six minutes was "the battery was not being charged".
    Sim key; key.w.resume(31); key.charge(20, 14.1f);
    for (int k = 0; k < 360; ++k) key.sec(12.3f, -14.0f, 30.0f, 0.010f, 0.5f);
    const Drive kd = key.w.current();
    yes("(a resumed drive: 20 s of charging, then six minutes under 13.0 V with 14 A out)", kd.seq == 31 && kd.chargeS < kNotChargingMaxChargeS && kd.notChargeS >= kNotChargingS);
    yes("...NOT CHARGING is not flagged on it: how long it charged before the restart is not known", (kd.flags & kFlagNotCharging) == 0 && (kd.flags & kFlagPartial) != 0);
    Sim whole; whole.crank(33); whole.charge(20, 14.1f);
    for (int k = 0; k < 360; ++k) whole.sec(12.3f, -14.0f, 30.0f, 0.010f, 0.5f);
    yes("...the same seen from its start IS flagged, as before", (whole.w.current().flags & kFlagNotCharging) != 0 && !whole.w.current().partial);
    Drive pj = noDrive(); pj.valid = true; pj.seq = 6; pj.notChargeS = 400.0f; pj.chargeS = 10.0f;
    yes("judge(): NOT CHARGING for a whole drive; for a partial one only the mark", judge(pj) == kFlagNotCharging && (pj.partial = true, judge(pj) == kFlagPartial));
    pj.chargeS = 1200.0f; pj.meanV = 13.30f; pj.tempC = 20.0f; pj.highRunS = 90.0f; pj.rippleV = 0.300f; pj.sagS = 20.0f; pj.rippleSagV = 0.060f;
    yes("...every other finding stands on a partial drive: it describes the stretch it was measured over",
        judge(pj) == (kFlagVoltLow | kFlagVoltHigh | kFlagRipple | kFlagSag | kFlagPartial));
    pj.seq = 0;
    yes("...and a drive with no start is not judged and carries no mark", judge(pj) == 0);
    Sim again; again.w.resume(31); again.charge(60, 14.1f); again.crank(34); again.charge(60, 14.1f);
    yes("a new start after a resumed drive begins a whole one", again.w.current().seq == 34 && !again.w.current().partial && again.w.last().seq == 31 && again.w.last().partial);
    Sim late; late.w.resume(31); late.rest(119); late.charge(60, 14.1f);
    yes("charging 119 s after the restart: still start 31's drive", late.w.current().seq == 31);
    Sim gone; gone.w.resume(31); gone.rest(121);
    yes("no charging within 120 s of the restart: that drive is over, nothing waits", gone.w.resumableSeq() == 0 && !gone.w.open());
    gone.charge(3600, 13.30f, 20.0f, 4.0f, 0.010f);
    yes("...so a charger connected later is a charger: seq 0, not judged", gone.w.current().seq == 0 && gone.w.current().flags == 0);
    Sim two; two.w.resume(31); two.crank(32); two.charge(60, 14.1f);
    yes("a new start before the engine showed: the new start's drive, and nothing left waiting", two.w.current().seq == 32 && two.w.resumableSeq() == 32);
    Sim none; none.charge(60, 14.1f);
    yes("nothing to resume: charging opens a drive with no start, as before", none.w.current().seq == 0 && none.w.resumableSeq() == 0);

    // Which start, at boot: the open drive's, or a record that reached flash moments before the board went down.
    const uint32_t E = 1790000000u;
    yes("a drive was open (31), the newest crank on flash is that one: 31", resumeSeq(31, 31, E - 900, E) == 31);
    yes("no drive open, the newest crank is hours old: nothing", resumeSeq(0, 31, E - 7200, E) == 0);
    yes("no drive open, a crank saved 20 s before the boot (a brownout on the crank itself): that start", resumeSeq(0, 32, E - 20, E) == 32);
    yes("a drive open (31) and a newer record 20 s old (32): the newer start", resumeSeq(31, 32, E - 20, E) == 32);
    yes("...121 s old is not fresh: the open drive stays", resumeSeq(31, 32, E - 121, E) == 31 && resumeSeq(31, 32, E - 120, E) == 32);
    yes("a record with no time, or no clock, or stamped in the future, proves nothing", resumeSeq(0, 32, 0, E) == 0 && resumeSeq(0, 32, E - 20, 0) == 0 && resumeSeq(0, 32, E + 5, E) == 0);
    yes("an older record never replaces the open drive", resumeSeq(31, 30, E - 5, E) == 31);

    // A drive that a new start closes is kept, like one that ends by itself.
    Sim k; k.crank(40); k.charge(2400, 14.1f);
    for (int i = 0; i < 2; ++i) k.sec(9.8f, -250.0f, 20.0f, 0.5f, 60.0f);
    const bool keptIt = k.w.started(41);
    yes("a 40-minute drive closed by the next start: started() says a drive was closed and kept", keptIt && k.w.haveLast() && k.w.last().seq == 40 && std::fabs(k.w.last().chargeS - 2400.0f) < 3.0f);
    Watch fresh;
    yes("no drive open: started() closes nothing", !fresh.started(1));

    // ⚠️ A DRIVE THE BOARD COULD JUDGE IS NOT DISPLACED BY ONE IT COULD NOT (sixth review). One slot, and the
    // phone has usually left before a drive closes: it reads that drive at its next visit. A maintainer
    // overnight finished in between as seq 0 and the verdict was gone before anything had read it.
    g_rng = 5;
    Sim m; m.crank(5); m.charge(1200, 13.30f, 20.0f);
    m.rest(130);
    yes("(a 20-minute drive at 13.3 V has closed: start 5, LOW)", m.closes == 1 && m.w.last().seq == 5 && (m.w.last().flags & kFlagVoltLow) != 0);
    m.charge(3600, 13.30f, 20.0f, 4.0f, 0.010f);
    yes("(an hour on a maintainer: the drive in progress, with no start)", m.w.open() && m.w.current().seq == 0);
    const int closesBefore = m.closes;
    m.rest(130);
    yes("the maintainer's session ends: the judged drive is still the last one, verdict and all", !m.w.open() && m.w.last().seq == 5 && (m.w.last().flags & kFlagVoltLow) != 0);
    yes("...and pass() did not say the last drive changed (DiagStore keeps its RTC copy as it was)", m.closes == closesBefore);
    m.crank(6); m.charge(1200, 14.10f, 20.0f); m.rest(130);
    yes("the next drive the board can judge replaces it", m.w.last().seq == 6 && m.w.last().flags == 0);
    Sim only; only.charge(3600, 13.30f, 20.0f, 4.0f, 0.010f); only.rest(130);
    yes("with no judged drive to keep, a charger's session is kept (and not judged)", only.closes == 1 && only.w.last().valid && only.w.last().seq == 0 && only.w.last().flags == 0);
    only.charge(600, 13.40f, 20.0f, 4.0f, 0.010f); only.rest(130);
    yes("...and replaced by the next such session", only.closes == 2 && std::fabs(only.w.last().chargeS - 600.0f) < 3.0f);
    Sim nx; nx.charge(3600, 13.30f, 20.0f, 4.0f, 0.010f); nx.crank(7);
    yes("a start that closes an unjudged session with nothing judged before it keeps that session", nx.w.last().valid && nx.w.last().seq == 0);
    Sim jx; jx.crank(8); jx.charge(1200, 14.1f); jx.rest(130); jx.charge(600, 13.3f, 20.0f, 4.0f, 0.010f);
    yes("...but one that closes an unjudged session after a judged drive does not say a drive was kept", !jx.w.started(9) && jx.w.last().seq == 8);
    Watch brief; brief.started(2);
    yes("a start that did not catch, then another: nothing worth keeping", !brief.started(3) && !brief.haveLast());
    const std::string ds = readAll("src/DiagStore.cpp");
    yes("DiagStore keeps and prints the drive a new start closed", before(ds, "if (watch_.started(m.seq)) {", "keep(watch_.last());"));
    yes("DiagStore keeps the open drive's start in RTC memory, and writes it only on a change",
        has(ds, "RTC_NOINIT_ATTR Open g_open;") && has(ds, "const uint32_t seq = watch_.resumableSeq();") && has(ds, "if (seq == openKept_) return;"));
    yes("...and resumes it at boot through resumeSeq(), with the newest crank on flash", has(ds, "chargediag::resumeSeq(open, m.seq, m.epoch_s, Store.epochNow())") && has(ds, "watch_.resume(resume);"));
    yes("`diag` says a drive is partial, and 'nothing flagged' looks at the findings only",
        has(ds, "if (d.partial) LOG(\"  PARTIAL:") && has(ds, "(f & chargediag::kFlagFindings) ? \"\" : \"nothing flagged\""));
  }

  std::puts("\n-- the frame the app reads: CHR_DIAG, 110 bytes ----------------------------------------------------------------");
  {
    wire::DiagInputs in;
    std::memset(&in, 0, sizeof in);
    in.crank = crankdiag::none(); in.last = noDrive(); in.current = noDrive();
    uint8_t b[wire::SIZE_DIAG];
    wire::packDiag(in, b);
    yes("nothing known: version 1, flags 0, every block zero, sealed", b[0] == 1 && b[1] == 0 && wire::crc16_ccitt(b, 108) == (uint16_t)(b[108] | (b[109] << 8)));
    bool zero = true; for (int k = 2; k < 108; ++k) zero = zero && b[k] == 0;
    yes("...106 zero bytes between them", zero);

    in.crankValid = true; in.crankSeq = 0x0102; in.crank.valid = true;
    in.crank.flags = crankdiag::kFlagUneven; in.crank.attempts = 1; in.crank.restrikes = 0; in.crank.dropouts = 2; in.crank.strokes = 12;
    in.crank.strokeMs = 120.04f; in.crank.weakestPct = 52; in.crank.weakStride = 4; in.crank.barCount = 12;
    const uint8_t bars[12] = { 131, 100, 52, 101, 99, 100, 51, 100, 102, 99, 53, 97 };
    std::memcpy(in.crank.bars, bars, 12);
    Drive d = noDrive();
    d.valid = true; d.seq = 0x0102; d.chargeS = 1200.0f; d.notChargeS = 45.0f; d.toGoodS = 1.4f; d.meanV = 14.102f; d.maxV = 14.31f;
    d.underS = 12.0f; d.highS = 0.0f; d.overS = 0.0f; d.tempC = 31.4f; d.rippleV = 0.1204f; d.rippleA = 15.26f; d.rippleNotV = N;
    d.i10 = 36.12f; d.i60 = 22.04f; d.i300 = 4.31f; d.ah300 = 1.107f; d.sagS = 0.0f; d.sagMinV = N; d.flags = 0;
    in.last = d;
    Drive c = noDrive();
    c.valid = true; c.seq = 0x0103; c.chargeS = 75.0f; c.meanV = 13.31f; c.maxV = 13.52f; c.underS = 60.0f; c.tempC = -3.6f;
    c.rippleV = 0.3101f; c.rippleA = 30.0f; c.i10 = -2.5f; c.i60 = 1.0f; c.ah300 = -0.02f; c.sagS = 22.0f; c.sagMinV = 12.71f;
    c.flags = kFlagRipple | kFlagSag; c.toGoodS = N;
    in.current = c;
    wire::packDiag(in, b);
    const std::string got = hex(b, wire::SIZE_DIAG);
    // The same bytes are in docs/APP_DIAGNOSTICS_INTEGRATION.md for the app's contractVectors.test.ts.
    const char* golden =
        "010f" "02010000" "04" "01" "00" "02" "0c" "b004" "34" "04" "0c" "836434656364336466633561"      // the start
        "02010000" "b004" "2d00" "0e00" "1637" "e637" "0c00" "0000" "0000" "1f" "00" "7800" "9900" "ffff"  // the last drive...
        "6901" "dc00" "2b00" "6f00" "0000" "0000"
        "03010000" "4b00" "0000" "ffff" "fe33" "d034" "3c00" "0000" "0000" "fc" "0c" "3601" "2c01" "ffff"  // the one in progress...
        "e7ff" "0a00" "ff7f" "feff" "1600" "a631"
        "c0c7";                                                                                           // CRC
    std::string want;
    for (const char* p = golden; *p; ++p) if (*p != ' ') want += *p;
    std::printf("    frame: %s\n", got.c_str());
    yes("the frame, byte for byte, CRC included (110 bytes)", got == want && want.size() == 220);
    yes("...sealed with CRC-16/CCITT-FALSE over bytes 0-107", wire::crc16_ccitt(b, 108) == (uint16_t)(b[108] | (b[109] << 8)));
    yes("flags 0x0f: a start, its bars, a finished drive, a drive in progress", b[1] == 0x0F);
    in.crank.barCount = 0; wire::packDiag(in, b);
    yes("a start read back from flash has no bars: flag bit 1 clear, bar count 0", b[1] == 0x0D && b[15] == 0 && b[16] == 0);
    Drive sat = noDrive(); sat.valid = true; sat.chargeS = 1e9f; sat.meanV = 99.0f; sat.i10 = 1e6f; sat.i60 = -1e6f; sat.tempC = 500.0f;
    uint8_t blk[wire::SIZE_DIAG_DRIVE];
    wire::packDiagDrive(sat, blk);
    yes("out-of-range figures saturate (65534 s, 32766 and -32767 tenths of an amp, 127 degC), and never read as 'none'",
        blk[4] == 0xFE && blk[5] == 0xFF && blk[28] == 0xFE && blk[29] == 0x7F && blk[30] == 0x01 && blk[31] == 0x80 && blk[20] == 127);
    yes("a drive that is not there packs as 40 zero bytes", ([&] { wire::packDiagDrive(noDrive(), blk); for (uint8_t x : blk) if (x) return false; return true; })());
    // A partial drive (fifth review): byte 21 bit 5, and bytes 28-35 "not measured".
    Drive part = noDrive();
    part.valid = true; part.seq = 31; part.chargeS = 1200.0f; part.notChargeS = 0.0f; part.meanV = 13.30f; part.maxV = 13.41f; part.underS = 1100.0f;
    part.tempC = 20.0f; part.rippleV = 0.120f; part.rippleA = 15.0f; part.partial = true; part.flags = judge(part);
    wire::packDiagDrive(part, blk);
    const std::string pgot = hex(blk, wire::SIZE_DIAG_DRIVE);
    std::printf("    partial block: %s\n", pgot.c_str());
    yes("a partial drive: byte 21 is VOLT_LOW | PARTIAL (0x21), acceptance 7FFF 7FFF 7FFF and 0 Ah",
        blk[21] == (kFlagVoltLow | kFlagPartial) && blk[21] == 0x21 && blk[28] == 0xFF && blk[29] == 0x7F && blk[30] == 0xFF && blk[31] == 0x7F
        && blk[32] == 0xFF && blk[33] == 0x7F && blk[34] == 0 && blk[35] == 0);
    // The same 40 bytes are in the app's __tests__/diagFrame.test.ts and docs/APP_DIAGNOSTICS_INTEGRATION.md.
    yes("...the block, byte for byte",
        pgot == "1f000000" "b004" "0000" "ffff" "f433" "6234" "4c04" "0000" "0000" "14" "21" "7800" "9600" "ffff" "ff7f" "ff7f" "ff7f" "0000" "0000" "0000");
    yes("the mark is bit 5, clear of the five findings", kFlagPartial == 0x20 && kFlagFindings == 0x1F);
    // ...and a whole frame holding it as the last finished drive, for the app's decoder test.
    wire::DiagInputs pin;
    std::memset(&pin, 0, sizeof pin);
    pin.crank = crankdiag::none(); pin.last = part; pin.current = noDrive();
    wire::packDiag(pin, b);
    const std::string pframe = hex(b, wire::SIZE_DIAG);
    std::printf("    partial frame: %s\n", pframe.c_str());
    yes("a frame with only that drive: flags 0x04, the block at byte 28, sealed",
        b[1] == 0x04 && pframe.substr(56, 80) == pgot && wire::crc16_ccitt(b, 108) == (uint16_t)(b[108] | (b[109] << 8)));
    yes("...the frame, byte for byte (the same hex is in the app's diagFrame.test.ts)", pframe == std::string(kPartialFrame));
  }

  std::puts("\n-- wiring (source text) -----------------------------------------------------------------------------------");
  {
    const std::string smp = readAll("src/Sampler.cpp"), ds = readAll("src/DiagStore.cpp"), mainc = readAll("src/main.cpp"),
                      ble = readAll("lib/Ble/src/Ble.cpp"), con = readAll("src/Console.cpp"), sh = readAll("scripts/run_host_tests.sh");
    yes("the sources are readable", !smp.empty() && !ds.empty() && !mainc.empty() && !ble.empty() && !con.empty() && !sh.empty());
    yes("the sampler folds ripple only outside a crank, and shares the histogram under its lock",
        has(smp, "if (!g_in_crank) {") && before(smp, "g_rip_win.add(v, a)", "ripple::fold(&g_rip,") && has(smp, "void SamplerClass::rippleTake(ripple::Stats *out)"));
    yes("DiagStore takes the windows every pass and hands them to the watch", before(ds, "Sampler.rippleTake(&rs);", "watch_.pass(p)"));
    yes("main.cpp: diagstore::begin() in setup, a finished crank is handed over, and every pass is polled",
        has(mainc, "diagstore::begin();") && has(mainc, "diagstore::crankFinished(m);") && has(mainc, "diagstore::poll("));
    yes("Ble.cpp publishes CHR_DIAG b0a70010, read-only, from diagstore::pack", has(ble, "BB_UUID(\"0010\")") && has(ble, "diagstore::pack(b);") && has(ble, "g_diag = svc->createCharacteristic(CHR_DIAG, BLECharacteristic::PROPERTY_READ);"));
    yes("Console: `diag` prints the report", has(con, "diagstore::console("));
    yes("Ripple.h and ChargeDiag.h are in the gnu++11 header check", has(sh, "src/Ripple.h") && has(sh, "src/ChargeDiag.h"));
  }

  std::printf("\n%s\n", fails ? "CHARGEDIAG VECTORS: FAIL" : "CHARGEDIAG VECTORS: PASS");
  return fails ? 1 : 0;
}
