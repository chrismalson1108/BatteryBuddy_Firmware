// Calibration provenance (0.34.0, plan B3.6): the rules in src/CalibPolicy.h,
// which Calib.cpp runs on one calpol::Provenance, plus the wiring no host build
// can execute (Calib.cpp, Console.cpp, AdcSense.cpp and Ble.cpp include
// Arduino), pinned as SOURCE TEXT the way mainwiring_vectors.cpp pins main.cpp.
//
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/calib_vectors.cpp -o /tmp/cv && /tmp/cv
//   (run from the repository root: it reads src/Calib.cpp, src/Console.cpp, src/AdcSense.cpp, lib/Ble/src/Ble.cpp)
//
// The Provenance struct IS the mock Calib: Calib.cpp holds one (prov_) and moves
// it only through calpol::onShunt / onZeroStored / onTrim / onSelf, so the
// transitions below are the board's. The source pins prove Calib.cpp calls them
// at the right places and that `zero measure` calls nothing that writes.

#include "../src/CalibPolicy.h"
#include "../src/TempStuck.h"   // tempstuck::stampable - which temperatures a zero may be stamped with (B5.2)
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <initializer_list>

static int fails = 0;
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-78s %s\n", what, got ? "ok" : "FAIL");
}
static void eqi(const char* what, long got, long want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-78s got %ld want %ld %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static std::string readAll(const char* path) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return std::string();
  std::string all;
  char chunk[4096];
  size_t n;
  while ((n = std::fread(chunk, 1, sizeof(chunk), f)) > 0) all.append(chunk, n);
  std::fclose(f);
  return all;
}
/** The text of one function, from its signature to the first "\n}\n". */
static std::string functionBody(const std::string& all, const char* signature) {
  const size_t at = all.find(signature);
  if (at == std::string::npos) return std::string();
  const size_t end = all.find("\n}\n", at);
  return end == std::string::npos ? std::string() : all.substr(at, end - at);
}
static bool has(const std::string& s, const char* needle) { return s.find(needle) != std::string::npos; }
static size_t count(const std::string& s, const char* needle) {
  size_t c = 0;
  for (size_t at = s.find(needle); at != std::string::npos; at = s.find(needle, at + 1)) ++c;
  return c;
}
static bool before(const std::string& s, const char* a, const char* b) {
  const size_t ia = s.find(a), ib = s.find(b);
  return ia != std::string::npos && ib != std::string::npos && ia < ib;
}
/** The text from `from` up to (not including) the next `to` after it. */
static std::string between(const std::string& s, const char* from, const char* to) {
  const size_t a = s.find(from);
  if (a == std::string::npos) return std::string();
  const size_t b = s.find(to, a + std::strlen(from));
  return b == std::string::npos ? std::string() : s.substr(a, b - a);
}

int main() {
  const uint32_t E = 1792500000u;   // 2026-10-20, a synced clock's epoch

  std::puts("-- calibratedAt: stamped by a calibration, refused (0) while the clock is unsynced --");
  eqi("synced this boot: the epoch", (long)calpol::stampEpoch(true, E), (long)E);
  eqi("NOT synced this boot (restored floor, plausible): 0, never the epoch", (long)calpol::stampEpoch(false, E), 0);
  eqi("synced but below 2020 (never really set): 0", (long)calpol::stampEpoch(true, 1500000000u), 0);
  eqi("2020-01-01T00:00:00Z exactly: stamped", (long)calpol::stampEpoch(true, calpol::kMinStampEpoch), (long)calpol::kMinStampEpoch);
  {
    // A board calibrated on a synced clock, then re-zeroed after a reboot before the app synced:
    // the record says "no date", not the OLD date (which would date this zero to the earlier one).
    calpol::Provenance p;
    calpol::onTrim(p, calpol::stampEpoch(true, E));
    eqi("cal volts on a synced clock: calAt = the epoch", (long)p.calAt, (long)E);
    calpol::onZeroStored(p, zeroguard::Verdict::Accept, calpol::stampEpoch(false, E + 86400u));
    eqi("a zero after a reboot, clock not yet synced: calAt = 0 (refused, not the old date)", (long)p.calAt, 0);
    calpol::onTrim(p, calpol::stampEpoch(true, E + 90000u));
    eqi("cal itc once synced again: calAt = that epoch", (long)p.calAt, (long)(E + 90000u));
  }

  std::puts("\n-- SHUNT_VERIFIED: set only by `cal shunt <ohm> --ref`, cleared by a plain one --");
  {
    calpol::Provenance p;
    yes("a fresh record: not verified", !p.shuntVerified);
    calpol::onShunt(p, true, E);
    yes("cal shunt 0.0001 --ref: verified", p.shuntVerified);
    eqi("...and dated", (long)p.calAt, (long)E);
    calpol::onShunt(p, false, E + 60u);
    yes("cal shunt 0.0001 (no --ref): cleared", !p.shuntVerified);
    calpol::onTrim(p, E + 120u);
    calpol::onZeroStored(p, zeroguard::Verdict::Accept, E + 180u);
    yes("...a zero or a trim never sets it", !p.shuntVerified);
    calpol::onShunt(p, true, E + 240u);
    calpol::onZeroStored(p, zeroguard::Verdict::Accept, E + 300u);
    calpol::onTrim(p, E + 360u);
    yes("...nor clears it: only cal shunt moves it", p.shuntVerified);
  }

  std::puts("\n-- ZERO_FORCED: a zero stored only because of `zero force`; the next unforced zero clears it --");
  {
    calpol::Provenance p;
    calpol::onZeroStored(p, zeroguard::judge(5000, true), E);
    yes("zero force at 5000 counts (outside the band): AcceptForced -> forced", p.zeroForced);
    calpol::onZeroStored(p, zeroguard::judge(-726, true), E);
    yes("zero force at -726 counts (inside the band): the band accepts it -> NOT forced", !p.zeroForced);
    calpol::onZeroStored(p, zeroguard::judge(9000, true), E);
    calpol::onZeroStored(p, zeroguard::judge(1200, false), E);
    yes("a forced zero, then a plain zero: cleared", !p.zeroForced);
    yes("judge(5000, false) refuses (Calib stores nothing, no transition runs)",
        !zeroguard::stores(zeroguard::judge(5000, false)));
  }

  std::puts("\n-- ZeroMode (0.37.0): the no-temperature waiver split from the band override --");
  {
    using calpol::ZeroMode;
    yes("waivesBand: Force and BenchOverride only", !calpol::waivesBand(ZeroMode::Strict) && !calpol::waivesBand(ZeroMode::AllowNoTemp)
        && calpol::waivesBand(ZeroMode::Force) && calpol::waivesBand(ZeroMode::BenchOverride));
    yes("waivesTemp: AllowNoTemp, Force and BenchOverride, not Strict", !calpol::waivesTemp(ZeroMode::Strict)
        && calpol::waivesTemp(ZeroMode::AllowNoTemp) && calpol::waivesTemp(ZeroMode::Force)
        && calpol::waivesTemp(ZeroMode::BenchOverride));
    yes("waivesCeiling: BenchOverride ALONE (not Force, not AllowNoTemp, not Strict)",
        !calpol::waivesCeiling(ZeroMode::Strict) && !calpol::waivesCeiling(ZeroMode::AllowNoTemp)
        && !calpol::waivesCeiling(ZeroMode::Force) && calpol::waivesCeiling(ZeroMode::BenchOverride));

    // (a) no usable temperature, an offset inside the band: AllowNoTemp stores it,
    //     unstamped and ZERO_FORCED - what `zero force` did for this case.
    const int32_t inBand[] = { 0, -726, 1200, 3226, -3472, zeroguard::kMaxPlausibleZeroCounts,
                               -zeroguard::kMaxPlausibleZeroCounts };
    bool a = true;
    for (int32_t c : inBand) {
      const calpol::ZeroDecision d = calpol::decideZero(c, false, ZeroMode::AllowNoTemp);
      if (!(d.stores && d.temp == calpol::ZeroTemp::ForcedNoTemp && d.band == zeroguard::Verdict::Accept && d.zeroForced)) a = false;
    }
    yes("(a) no temperature, in band: AllowNoTemp STORES it - ForcedNoTemp, band Accept, ZERO_FORCED", a);
    bool strictRefuses = true;
    for (int32_t c : inBand) if (calpol::decideZero(c, false, ZeroMode::Strict).stores) strictRefuses = false;
    yes("...where Strict (console `zero`, BLE ZeroCurrent 0x10) refuses every one", strictRefuses);
    const calpol::ZeroDecision withT = calpol::decideZero(-726, true, ZeroMode::AllowNoTemp);
    yes("...and WITH a usable temperature AllowNoTemp is plain Strict: stamped, not ZERO_FORCED",
        withT.stores && withT.temp == calpol::ZeroTemp::Stamp && !withT.zeroForced);

    // (b) the band: over EVERY count from -20000 to 20000 (past the 2 A ceiling both
    //     ways), with and without a temperature, AllowNoTemp's band verdict and whether
    //     the band lets it through are Strict's exactly - and never AcceptForced.
    size_t n = 0, outOfBand = 0, differs = 0, forcedBand = 0, storedOutOfBand = 0, forceStoresOutOfBand = 0;
    for (int32_t c = -20000; c <= 20000; ++c) {
      for (int st = 0; st < 2; ++st) {
        const calpol::ZeroDecision nt = calpol::decideZero(c, st == 1, ZeroMode::AllowNoTemp);
        const calpol::ZeroDecision sx = calpol::decideZero(c, true, ZeroMode::Strict);   // Strict WITH a temperature
        const calpol::ZeroDecision fx = calpol::decideZero(c, true, ZeroMode::Force);
        ++n;
        if (nt.band != sx.band || nt.band != zeroguard::judge(c, false)) ++differs;
        if (nt.band == zeroguard::Verdict::AcceptForced) ++forcedBand;
        const bool out = zeroguard::magnitude(c) > zeroguard::kMaxPlausibleZeroCounts;
        if (out) { ++outOfBand; if (nt.stores) ++storedOutOfBand; if (fx.stores) ++forceStoresOutOfBand; }
        if (!out && nt.stores != true) ++differs;   // in band, AllowNoTemp always stores
      }
    }
    char what[160];
    std::snprintf(what, sizeof what, "(b) %zu decisions, %zu out of band: AllowNoTemp's band verdict == Strict's == judge(c, false), every one",
                  n, outOfBand);
    yes(what, differs == 0 && outOfBand > 0);
    yes("(b) AllowNoTemp NEVER reaches AcceptForced, and stores NO out-of-band offset (0x18 cannot be replicated)",
        forcedBand == 0 && storedOutOfBand == 0);
    yes("...while Force (console `zero force`) does store some - the sweep reaches the band override",
        forceStoresOutOfBand > 0);
    yes("(b) a 5000-count offset with no temperature: AllowNoTemp passes the temperature gate and Calib refuses it (Refuse)",
        calpol::decideZero(5000, false, ZeroMode::AllowNoTemp).temp == calpol::ZeroTemp::ForcedNoTemp
        && calpol::decideZero(5000, false, ZeroMode::AllowNoTemp).band == zeroguard::Verdict::Refuse
        && !calpol::decideZero(5000, false, ZeroMode::AllowNoTemp).stores);
    yes("Strict and Force reproduce the old bool exactly (force false / true)",
        calpol::decideZero(5000, false, ZeroMode::Force).stores && calpol::decideZero(5000, false, ZeroMode::Force).zeroForced
        && calpol::decideZero(20000, false, ZeroMode::Force).band == zeroguard::Verdict::RefuseCeiling
        && !calpol::decideZero(100, false, ZeroMode::Strict).stores && calpol::decideZero(100, true, ZeroMode::Strict).stores);
  }

  std::puts("\n-- ZeroMode::BenchOverride (0.38.0, BLE 0x1B): no shunt installed, nothing checked --");
  {
    using calpol::ZeroMode;
    // Every count from -20000 to 20000, then out to the 24-bit rail and past it,
    // with and without a temperature: BenchOverride stores every one, ZERO_FORCED.
    size_t n = 0, bad = 0, pastCeiling = 0;
    auto one = [&](int32_t c, bool st) {
      const calpol::ZeroDecision d = calpol::decideZero(c, st, ZeroMode::BenchOverride);
      ++n;
      if (zeroguard::magnitude(c) > zeroguard::kForceCeilingCounts) ++pastCeiling;
      if (!(d.stores && d.zeroForced && d.band == zeroguard::Verdict::AcceptBenchOverride
            && d.temp == (st ? calpol::ZeroTemp::Stamp : calpol::ZeroTemp::ForcedNoTemp))) ++bad;
    };
    for (int32_t c = -20000; c <= 20000; ++c) { one(c, true); one(c, false); }
    for (int64_t c = -9000000; c <= 9000000; c += 4999) { one((int32_t)c, true); one((int32_t)c, false); }
    one(-8017509, true); one(-8017509, false);   // -1146.997 A apparent, Chris's no-shunt bench on 0.37.0
    one(INT32_MIN, false); one(INT32_MAX, false);
    char what[160];
    std::snprintf(what, sizeof what, "%zu decisions, %zu past the 2 A ceiling: BenchOverride stores EVERY one, ZERO_FORCED", n, pastCeiling);
    yes(what, bad == 0 && pastCeiling > 0);
    yes("...where Force refuses -1146.997 A apparent at the ceiling (RefuseCeiling), stores nothing",
        calpol::decideZero(-8017509, true, ZeroMode::Force).band == zeroguard::Verdict::RefuseCeiling
        && !calpol::decideZero(-8017509, true, ZeroMode::Force).stores);
    yes("...an in-band, stamped bench-override zero is still ZERO_FORCED (nothing was checked)",
        calpol::decideZero(-726, true, ZeroMode::BenchOverride).zeroForced);
    calpol::Provenance p;
    calpol::onZeroStored(p, zeroguard::judge(-8017509, true, true), E);
    yes("onZeroStored(AcceptBenchOverride): ZERO_FORCED on the wire", p.zeroForced);
    calpol::onZeroStored(p, zeroguard::judge(-726, false), E);
    yes("...the next plain zero clears it", !p.zeroForced);
  }

  std::puts("\n-- the queued BLE zero: the LAST request wins, not the widest (Chris, 2026-10-26) --");
  {
    using calpol::ZeroMode;
    // What one loop pass runs, given the requests queued since the last one,
    // oldest first: the slot starts with the first and is overwritten by each.
    auto pass = [](std::initializer_list<ZeroMode> queued) {
      ZeroMode slot = *queued.begin();
      for (ZeroMode m : queued) slot = calpol::latestQueuedZero(slot, m);
      return slot;
    };
    yes("plain-then-override: Strict, then BenchOverride -> the pass applies BenchOverride",
        pass({ ZeroMode::Strict, ZeroMode::BenchOverride }) == ZeroMode::BenchOverride);
    // THE CASE PR #39 FIRST GOT WRONG (it ran the widest): the guarded zero must not be silently widened.
    yes("override-then-plain: BenchOverride, then Strict -> Strict (the guarded zero must not be silently widened)",
        pass({ ZeroMode::BenchOverride, ZeroMode::Strict }) == ZeroMode::Strict);
    yes("override-then-no-temp: BenchOverride, then AllowNoTemp -> AllowNoTemp (still band-checked)",
        pass({ ZeroMode::BenchOverride, ZeroMode::AllowNoTemp }) == ZeroMode::AllowNoTemp);
    yes("no-temp-then-plain: AllowNoTemp, then Strict -> Strict",
        pass({ ZeroMode::AllowNoTemp, ZeroMode::Strict }) == ZeroMode::Strict);
    yes("three in a pass: Strict, BenchOverride, AllowNoTemp -> AllowNoTemp",
        pass({ ZeroMode::Strict, ZeroMode::BenchOverride, ZeroMode::AllowNoTemp }) == ZeroMode::AllowNoTemp);
    yes("one request: itself", pass({ ZeroMode::BenchOverride }) == ZeroMode::BenchOverride);
    bool every = true;
    const ZeroMode ble3[] = { ZeroMode::Strict, ZeroMode::AllowNoTemp, ZeroMode::BenchOverride };
    for (ZeroMode a : ble3) for (ZeroMode b : ble3) if (calpol::latestQueuedZero(a, b) != b) every = false;
    yes("every ordered pair of the three BLE modes: the incoming one, however wide the previous", every);
  }

  std::puts("\n-- a zero with no usable temperature (0.34.0, B5.2; OPEN_WORK E4 hand-off from B4.3) --");
  {
    yes("stampable temperature: Stamp (forced or not)",
        calpol::zeroTempVerdict(true, false) == calpol::ZeroTemp::Stamp
        && calpol::zeroTempVerdict(true, true) == calpol::ZeroTemp::Stamp);
    yes("NaN / stuck / stale, not forced: Refuse (console `zero` and BLE ZeroCurrent)",
        calpol::zeroTempVerdict(false, false) == calpol::ZeroTemp::Refuse);
    yes("NaN / stuck / stale, `zero force`: ForcedNoTemp",
        calpol::zeroTempVerdict(false, true) == calpol::ZeroTemp::ForcedNoTemp);
    // The three temperatures the hand-off names, through the board's own stampable().
    yes("tempstuck::stampable refuses NaN, a stuck reading and one older than 5 s",
        !tempstuck::stampable(NAN, false, 100) && !tempstuck::stampable(24.5f, true, 100)
        && !tempstuck::stampable(24.5f, false, tempstuck::kStampMaxAgeMs + 1) && tempstuck::stampable(24.5f, false, 100));
    calpol::Provenance p;
    calpol::onZeroStored(p, zeroguard::judge(-726, true), E, true);
    yes("forced past a missing temperature, INSIDE the band: ZERO_FORCED set", p.zeroForced);
    calpol::onZeroStored(p, zeroguard::judge(-726, false), E);
    yes("...the next plain (stamped) zero clears it", !p.zeroForced);
    calpol::onZeroStored(p, zeroguard::judge(5000, true), E, true);
    yes("forced past both the band and the temperature: set", p.zeroForced);
  }

  std::puts("\n-- self-current: measured by P7, and SELF_CURRENT_SET only with a recorded bypass (C15) --");
  {
    calpol::Provenance p;
    yes("not measured: bit clear", !calpol::selfCurrentSet(p));
    yes("cal self 13.2 (no --bypass): stored", calpol::onSelf(p, 0.0132f, false) && p.selfA == 0.0132f);
    yes("...but SELF_CURRENT_SET stays CLEAR: the path is an assumption", !calpol::selfCurrentSet(p));
    yes("cal self 13.2 --bypass: stored, bit SET", calpol::onSelf(p, 0.0132f, true) && calpol::selfCurrentSet(p));
    yes("cal self 0 --bypass: cleared, bypass record cleared with it",
        calpol::onSelf(p, 0.0f, true) && p.selfA == 0.0f && !p.selfBypass && !calpol::selfCurrentSet(p));
    calpol::onSelf(p, 0.0132f, true);
    yes("cal self 250 (over 200 mA): refused, nothing changed", !calpol::onSelf(p, 0.25f, true) && p.selfA == 0.0132f && p.selfBypass);
    yes("cal self -5: refused", !calpol::onSelf(p, -0.005f, false) && p.selfA == 0.0132f);
    yes("cal self NaN: refused", !calpol::onSelf(p, NAN, false) && p.selfA == 0.0132f);
    yes("200 mA exactly: accepted (the bound)", calpol::selfCurrentOk(0.2f));
    calpol::onSelf(p, 0.0132f, true);
    calpol::onShunt(p, true, E); calpol::onZeroStored(p, zeroguard::Verdict::Accept, E); calpol::onTrim(p, E);
    yes("...and no calibration step touches it", p.selfA == 0.0132f && p.selfBypass);
  }

  std::puts("\n-- `zero measure`: a report from read values, no stamp, nothing stored --");
  {
    // tc = 77 counts/degC (the measured board), stored zero -726 at 25 degC; read at 37.5 degC
    // the offset should be -726 + 12.5 x 77 = 236.5 counts.
    const int32_t z = -726;
    const int64_t sum = (int64_t)236 * 512 + (int64_t)237 * 512;   // mean 236.5 over 1024 frames
    const calpol::ZeroMeasure m = calpol::measureReport(sum, 1024u, z, 37.5f, 25.0f);
    yes("mean counts 236.5", std::fabs(m.counts - 236.5) < 1e-9);
    yes("relative to the stored zero: +962.5 counts", std::fabs(m.relCounts - 962.5) < 1e-9);
    yes("|T - T0| = 12.5 degC >= 10: implied itc 77.0 counts/degC", std::fabs(m.impliedItc - 77.0f) < 1e-4f);
    const calpol::ZeroMeasure near = calpol::measureReport(sum, 1024u, z, 34.9f, 25.0f);
    yes("|T - T0| = 9.9 degC: no itc implied (NaN)", std::isnan(near.impliedItc));
    yes("...10.0 degC exactly: implied", std::isfinite(calpol::measureReport(sum, 1024u, z, 35.0f, 25.0f).impliedItc));
    yes("no stamp on the zero (T0 NaN): no itc", std::isnan(calpol::measureReport(sum, 1024u, z, 37.5f, NAN).impliedItc));
    yes("no usable board temperature (T NaN): no itc", std::isnan(calpol::measureReport(sum, 1024u, z, NAN, 25.0f).impliedItc));
    yes("cold side: 5 degC with the zero at 25: -20 degC, itc = rel / -20",
        std::fabs(calpol::measureReport((int64_t)(-2266) * 4, 4u, z, 5.0f, 25.0f).impliedItc - 77.0f) < 1e-4f);
    yes("no frames: NaN counts, no itc", std::isnan(calpol::measureReport(0, 0u, z, 37.5f, 25.0f).counts));
  }

  std::puts("\n-- wiring (source text): Calib.cpp ------------------------------------------------");
  const std::string cal = readAll("src/Calib.cpp");
  const std::string calh = readAll("src/Calib.h");
  yes("src/Calib.cpp and src/Calib.h readable", !cal.empty() && !calh.empty());
  {
    const std::string volts = functionBody(cal, "bool CalibClass::setVoltGain(float g) {");
    const std::string shunt = functionBody(cal, "bool CalibClass::setShuntOhms(float r, bool verified) {");
    const std::string zero  = functionBody(cal, "bool CalibClass::setCurrentZero(int32_t counts, float tempC, bool force, bool forcedNoTemp, bool benchOverride) {");
    const std::string itc   = functionBody(cal, "bool CalibClass::setCurrentTcCountsPerC(float c) {");
    const std::string self  = functionBody(cal, "bool CalibClass::setSelfCurrent(float amps, bool bypassConfirmed) {");
    const std::string stamp = functionBody(cal, "uint32_t CalibClass::stampNow() const {");
    yes("the four setters, setSelfCurrent and stampNow found",
        !volts.empty() && !shunt.empty() && !zero.empty() && !itc.empty() && !self.empty() && !stamp.empty());
    yes("stampNow = stampEpoch(synced since power-on, the clock)",
        has(stamp, "calpol::stampEpoch(clk::confidence() != clk::Confidence::Never, clk::epochNow())"));
    yes("cal volts: dated (onTrim(prov_, stampNow())) BEFORE save(), after the refusal",
        before(volts, "return false;", "calpol::onTrim(prov_, stampNow());")
        && before(volts, "calpol::onTrim(prov_, stampNow());", "const bool ok = save();"));
    yes("cal shunt: onShunt(prov_, verified, stampNow()) BEFORE save(), after the refusal",
        before(shunt, "return false;", "calpol::onShunt(prov_, verified, stampNow());")
        && before(shunt, "calpol::onShunt(prov_, verified, stampNow());", "save()"));
    yes("zero: onZeroStored(prov_, v, stampNow(), forcedNoTemp) only past both refusals, BEFORE save()",
        before(zero, "Verdict::Refuse)", "calpol::onZeroStored(prov_, v, stampNow(), forcedNoTemp);")
        && before(zero, "calpol::onZeroStored(prov_, v, stampNow(), forcedNoTemp);", "return save();"));
    yes("zero: the bench override goes to judge() as its third argument, and is logged as unchecked",
        has(zero, "zeroguard::judge(counts, force, benchOverride)")
        && has(zero, "if (v == zeroguard::Verdict::AcceptBenchOverride) {") && has(zero, "NOTHING was checked"));
    yes("cal itc: dated BEFORE save(), after the refusal",
        before(itc, "return false;", "calpol::onTrim(prov_, stampNow());")
        && before(itc, "calpol::onTrim(prov_, stampNow());", "const bool ok = save();"));
    yes("cal self: onSelf first (its refusal returns before save), never stamps",
        before(self, "calpol::onSelf(prov_, amps, bypassConfirmed)", "const bool ok = save();") && !has(self, "stampNow()"));
    yes("no other write of calAt in Calib.cpp (only load and reset)",
        cal.find("prov_.calAt =") == cal.rfind("prov_.calAt =") && has(cal, "prov_.calAt    = prefs.getUInt(kKeyCalAt, 0);"));
    const std::string save = functionBody(cal, "bool CalibClass::save() {");
    yes("save() writes shver, izforce, iself, ibypass BEFORE the magic",
        before(save, "putBool (kKeyShVer,  prov_.shuntVerified)", "putUInt(kKeyMagic, kMagic)")
        && before(save, "putBool (kKeyZForce, prov_.zeroForced)", "putUInt(kKeyMagic, kMagic)")
        && before(save, "putFloat(kKeyISelf,  prov_.selfA)", "putUInt(kKeyMagic, kMagic)")
        && before(save, "putBool (kKeyIBypas, prov_.selfBypass)", "putUInt(kKeyMagic, kMagic)"));
    yes("the new keys are the spec's names and fit NVS's 15 characters",
        has(cal, "kKeyShVer  = \"shver\"") && has(cal, "kKeyZForce = \"izforce\"") && has(cal, "kKeyISelf  = \"iself\"")
        && has(cal, "kKeyIBypas = \"ibypass\""));
    const std::string load = functionBody(cal, "void CalibClass::load() {");
    yes("load(): a missing key reads false / 0 (isKey first), an out-of-range iself reads 0",
        has(load, "prefs.isKey(kKeyShVer)  && prefs.getBool(kKeyShVer, false)")
        && has(load, "prefs.isKey(kKeyZForce) && prefs.getBool(kKeyZForce, false)")
        && has(load, "prefs.isKey(kKeyIBypas) && prefs.getBool(kKeyIBypas, false)")
        && has(load, "calpol::selfCurrentOk(self) ? self : 0.0f"));
    yes("reset() clears the whole provenance", has(functionBody(cal, "bool CalibClass::reset() {"), "prov_         = calpol::Provenance{};"));
    yes("Calib.h: selfCurrentSet() is calpol::selfCurrentSet (the C15 gate)",
        has(calh, "bool  selfCurrentSet() const { return calpol::selfCurrentSet(prov_); }"));
  }

  std::puts("\n-- wiring (source text): `zero measure` stores nothing; --ref; the BLE zero ---------");
  {
    const std::string con = readAll("src/Console.cpp");
    const std::string adc = readAll("src/AdcSense.cpp");
    const std::string ble = readAll("lib/Ble/src/Ble.cpp");
    yes("Console.cpp, AdcSense.cpp, Ble.cpp readable", !con.empty() && !adc.empty() && !ble.empty());
    const std::string zm = between(con, "if (arg && is(arg, \"measure\")) {", "// `zero force` is console-only");
    yes("the `zero measure` branch found, and it calls AdcSense.measureZero",
        !zm.empty() && has(zm, "AdcSense.measureZero(static_cast<uint16_t>(nn));"));
    yes("...and nothing that writes (no Calib., zeroCurrent, save, prefs)",
        !has(zm, "Calib.") && !has(zm, "zeroCurrent") && !has(zm, "save(") && !has(zm, "prefs"));
    yes("...ahead of the storing `zero` path, which it returns before",
        before(con, "AdcSense.measureZero(static_cast<uint16_t>(nn));", "AdcSense.zeroCurrent(256, force ? calpol::ZeroMode::Force : calpol::ZeroMode::Strict);")
        && has(zm, "AdcSense.measureZero(static_cast<uint16_t>(nn));\n      if (was) Sampler.start();\n      return;"));
    // B5.2: a zero with no usable temperature is refused unless forced, BEFORE Calib stores anything.
    const std::string zc = functionBody(adc, "bool AdcSenseClass::zeroCurrent(uint16_t n, calpol::ZeroMode mode) {");
    yes("zeroCurrent: decideZero(zero, stampOk, mode) decides, its temperature Refuse returns before setCurrentZero",
        has(zc, "const calpol::ZeroDecision zd = calpol::decideZero(zero, stampOk, mode);")
        && has(zc, "const bool    stampOk = isfinite(t);")
        && before(zc, "if (zd.temp == calpol::ZeroTemp::Refuse) {", "Calib.setCurrentZero(")
        && has(between(zc, "if (zd.temp == calpol::ZeroTemp::Refuse) {", "Calib.setCurrentZero("), "return false;"));
    yes("...and Calib's band override is waivesBand(mode), its ceiling override waivesCeiling(mode)",
        has(zc, "Calib.setCurrentZero(zero, t, calpol::waivesBand(mode), zd.temp == calpol::ZeroTemp::ForcedNoTemp,\n                            calpol::waivesCeiling(mode))")
        && count(zc, "Calib.setCurrentZero(") == 1 && !has(zc, "bool force"));
    // `zero force` is console-only: NO forced zero anywhere in Ble.cpp. A draft
    // of 0.36.0 added one behind opcode 0x18; Chris removed it before merge.
    // 0.37.0: ZeroCurrentNoTemp (0x1A) waives the temperature only. 0.38.0:
    // ZeroCurrentBenchOverride (0x1B) is BenchOverride, Chris's 2026-10-26 no-shunt
    // bench decision - a NEW mode, not Force. The mode Ble.cpp passes is Strict,
    // AllowNoTemp or BenchOverride - never Force, the console's `zero force`.
    const std::string z10 = between(ble, "case CMD_ZERO_CURRENT:", "break;");
    const std::string z1a = between(ble, "case CMD_ZERO_CURRENT_NO_TEMP:", "break;");
    yes("the BLE zero is never Force: 0x10 queues Strict, 0x1A AllowNoTemp, 0x1B BenchOverride - nothing else",
        has(z10, "queueZero(calpol::ZeroMode::Strict);")
        && has(z1a, "queueZero(calpol::ZeroMode::AllowNoTemp);")
        && has(between(ble, "case CMD_ZERO_CURRENT_BENCH_OVERRIDE:", "break;"), "queueZero(calpol::ZeroMode::BenchOverride);")
        && count(ble, "queueZero(calpol::ZeroMode::") == 3   // the three cases, nothing else queues
        && count(ble, "g_zero_pending_mode = ") == 3   // the declaration, queueZero, takeZero's reset
        && has(ble, "const bool ok = AdcSense.zeroCurrent(256, mode);")
        && !has(ble, "ZeroMode::Force") && !has(ble, "zeroCurrent(256, true)") && !has(ble, "waivesBand"));
    size_t zeroCalls = 0;
    for (size_t at = ble.find("AdcSense.zeroCurrent("); at != std::string::npos; at = ble.find("AdcSense.zeroCurrent(", at + 1)) ++zeroCalls;
    yes("...it is Ble.cpp's ONLY AdcSense.zeroCurrent call: no BLE path to `zero force` at all", zeroCalls == 1);
    const std::string z18 = between(ble, "case CMD_RETIRED_ZERO_FORCE:", "break;");
    const std::string z1b = between(ble, "case CMD_ZERO_CURRENT_BENCH_OVERRIDE:", "break;");
    yes("opcode 0x1B only overwrites the pending slot - no Calib/AdcSense on the BLE task",
        has(z1b, "queueZero(calpol::ZeroMode::BenchOverride);") && !has(z1b, "Calib.") && !has(z1b, "AdcSense."));
    // The latest-wins MECHANISM: queueZero writes through calpol::latestQueuedZero (the
    // contract, tested above), mode before flag, and takeZero takes both in one step -
    // each under g_zero_mux, so one request can never run twice.
    const std::string qz = functionBody(ble, "static void queueZero(calpol::ZeroMode m) {");
    const std::string tz = functionBody(ble, "static bool takeZero(calpol::ZeroMode *out) {");
    yes("queueZero: under g_zero_mux, the slot = latestQueuedZero(slot, m), mode BEFORE the flag",
        before(qz, "portENTER_CRITICAL(&g_zero_mux);", "calpol::latestQueuedZero(g_zero_pending_mode, m)")
        && before(qz, "calpol::latestQueuedZero(g_zero_pending_mode, m)", "g_zero_pending      = true;")
        && before(qz, "g_zero_pending      = true;", "portEXIT_CRITICAL(&g_zero_mux);"));
    yes("takeZero: flag and mode read and cleared together under g_zero_mux; the mode resets to Strict",
        before(tz, "portENTER_CRITICAL(&g_zero_mux);", "const bool pending = g_zero_pending;")
        && before(tz, "*out = g_zero_pending_mode;", "portEXIT_CRITICAL(&g_zero_mux);")
        && has(tz, "g_zero_pending      = false;") && has(tz, "g_zero_pending_mode = calpol::ZeroMode::Strict;")
        && before(tz, "g_zero_pending_mode = calpol::ZeroMode::Strict;", "portEXIT_CRITICAL(&g_zero_mux);"));
    yes("the only writes of the flag are queueZero's and takeZero's; the old three flags are gone",
        count(ble, "g_zero_pending = ") + count(ble, "g_zero_pending      = ") == 3   // the declaration, queueZero, takeZero
        && !has(ble, "g_zero_request") && !has(ble, "g_zero_notemp_request") && !has(ble, "g_zero_bench_override_request"));
    yes("poll() runs exactly the mode takeZero returned",
        before(ble, "if (takeZero(&mode)) {", "const bool ok = AdcSense.zeroCurrent(256, mode);"));
    yes("opcode 0x18 (the retired zero force) only logs a refusal: no flag, no queue, no Calib/AdcSense",
        has(z18, "LOG(\"BLE: zero force is console-only - opcode 0x18 refused, nothing done\");")
        && !has(z18, "= true") && !has(z18, "Calib.") && !has(z18, "AdcSense.") && !has(z18, "g_cal_"));
    const std::string mz = functionBody(adc, "bool AdcSenseClass::measureZero(uint16_t n) {");
    yes("AdcSense::measureZero found", !mz.empty());
    yes("...it reads Calib and writes nothing: no Calib.set, save, zeroNow_ =, prefs",
        !has(mz, "Calib.set") && !has(mz, "save(") && !has(mz, "zeroNow_ =") && !has(mz, "zeroNow_=") && !has(mz, "prefs"));
    yes("...its report is calpol::measureReport on a stampable temperature",
        has(mz, "calpol::measureReport(sum, got, Calib.currentZeroCounts(), t,")
        && has(mz, "tempstuck::stampable(tc, TempSense.stuck(), TempSense.cachedAgeMs()) ? tc : NAN"));
    const std::string sh = between(con, "if (is(arg, \"shunt\")) {", "if (is(arg, \"self\")) {");
    yes("cal shunt: --ref is taken off the value and passed as `verified`",
        has(sh, "const bool ref = takeFlag(val, \"--ref\");") && has(sh, "Calib.setShuntOhms(static_cast<float>(num), ref);")
        && before(sh, "takeFlag(val, \"--ref\")", "parseNumber(val, &num)"));
    const std::string se = between(con, "if (is(arg, \"self\")) {", "if (is(arg, \"itc\")) {");
    yes("cal self: mA -> A, --bypass passed as the path record",
        has(se, "const bool bypass = takeFlag(val, \"--bypass\");")
        && has(se, "Calib.setSelfCurrent(static_cast<float>(num / 1000.0), bypass);"));
    yes("console `cal` prints the zero-hold seconds", has(con, "AdcSense.zeroHeldS()"));
    yes("BLE ZeroCurrent averages 256 frames, as the console (it was 64)",
        has(ble, "AdcSense.zeroCurrent(256, mode);") && !has(ble, "AdcSense.zeroCurrent(64"));
    yes("publishConfig reports itc and the three flags, ITC_REPORTED always",
        has(ble, "in.itcReported     = true;") && has(ble, "in.itcCountsPerC   = Calib.currentTcCountsPerC();")
        && has(ble, "in.shuntVerified   = Calib.shuntVerified();") && has(ble, "in.zeroForced      = Calib.zeroForced();")
        && has(ble, "in.selfCurrentSet  = Calib.selfCurrentSet();"));
  }

  std::puts("\n-- wiring (source text): `cal temp` / CalTemp 0x1C (0.39.0) ------------------------");
  {
    const std::string ts  = readAll("src/TempSense.cpp");
    const std::string cal = readAll("src/Calib.cpp");
    const std::string ble = readAll("lib/Ble/src/Ble.cpp");
    const std::string con = readAll("src/Console.cpp");
    yes("TempSense.cpp, Calib.cpp, Ble.cpp, Console.cpp readable", !ts.empty() && !cal.empty() && !ble.empty() && !con.empty());
    // No calpol vector: calibrateTemp, like calibrateVolts, is I2C-bound. These pin its wiring.
    const std::string fit = functionBody(ts, "bool TempSenseClass::calibrateTemp(float appliedC) {");
    yes("calibrateTemp fits against the UNCORRECTED median (lastC_), never cachedCelsius/readCelsius/the offset",
        has(fit, "const float median = lastC_;") && has(fit, "readTempReg(&reg)")
        && !has(fit, "cachedCelsius(") && !has(fit, "readCelsius(") && !has(fit, "tempOffsetC()"));
    yes("...refuses while stuck, offline, outside -45..85, or a fresh read off the median, then setTempOffsetC(applied - median)",
        has(fit, "appliedC >= -45.0f && appliedC <= 85.0f && !stuck_") && has(fit, "fabsf(raw - median) <= tempstuck::kSpikeC")
        && before(fit, "if (!ok) {", "return Calib.setTempOffsetC(appliedC - median);"));
    yes("cachedCelsius() and readCelsius() add Calib.tempOffsetC(); readRaw() does not",
        has(functionBody(ts, "float TempSenseClass::cachedCelsius() const {"), "return lastC_ + Calib.tempOffsetC();")
        && has(functionBody(ts, "float TempSenseClass::readCelsius() {"), "tempstuck::celsiusFromReg(reg) + Calib.tempOffsetC();")
        && !has(functionBody(ts, "int16_t TempSenseClass::readRaw() {"), "tempOffsetC"));
    const std::string set = functionBody(cal, "bool CalibClass::setTempOffsetC(float c) {");
    yes("setTempOffsetC: refuses non-finite or |c| > 10, then onTrim (date only) BEFORE save()",
        has(set, "!isfinite(c) || fabsf(c) > kMaxTempOffsetC") && has(cal, "constexpr float kMaxTempOffsetC = 10.0f;")
        && before(set, "return false;", "calpol::onTrim(prov_, stampNow());")
        && before(set, "calpol::onTrim(prov_, stampNow());", "const bool ok = save();"));
    yes("setTempOffsetC rebases the zero's T0 by the change BEFORE storing it (itc's T - T0 unchanged)",
        before(set, "if (isfinite(i_zero_c_)) i_zero_c_ += c - t_off_c_;", "t_off_c_ = c;"));
    yes("save() writes toff BEFORE the magic; reset() zeroes it; load() reads it only if present and in range",
        before(functionBody(cal, "bool CalibClass::save() {"), "putFloat(kKeyTOff,   t_off_c_)", "putUInt(kKeyMagic, kMagic)")
        && has(functionBody(cal, "bool CalibClass::reset() {"), "t_off_c_  = 0.0f;")
        && has(functionBody(cal, "void CalibClass::load() {"), "prefs.isKey(kKeyTOff)")
        && has(functionBody(cal, "void CalibClass::load() {"), "fabsf(toff) <= kMaxTempOffsetC"));
    const std::string calCase = between(ble, "case CMD_CAL_TEMP: {", "break;\n      }");
    yes("Ble.cpp: CalTemp takes its own slot BEFORE the 0x13-0x17 index math ever runs",
        before(calCase, "if (op == CMD_CAL_TEMP) {", "const uint8_t i = op - CMD_CAL_VOLTS;")
        && has(between(calCase, "if (op == CMD_CAL_TEMP) {", "} else {"), "g_cal_temp_request = true;")
        && !has(between(calCase, "if (op == CMD_CAL_TEMP) {", "} else {"), "g_cal_request["));
    yes("...serviceCalibration runs TempSense.calibrateTemp from that slot; no takeCal(CMD_CAL_TEMP)",
        has(ble, "const bool ok = TempSense.calibrateTemp(t);") && !has(ble, "takeCal(CMD_CAL_TEMP"));
    yes("console `cal temp` calls TempSense.calibrateTemp and stops no sampler",
        has(between(con, "if (is(arg, \"temp\")) {\n      // An I2C read", "if (is(arg, \"reset\"))"), "TempSense.calibrateTemp(static_cast<float>(num));")
        && !has(between(con, "if (is(arg, \"temp\")) {\n      // An I2C read", "if (is(arg, \"reset\"))"), "Sampler.running()"));
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
