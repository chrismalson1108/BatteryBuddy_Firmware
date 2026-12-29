// ZeroStore - see ZeroStore.h.

#include "ZeroStore.h"

#include <Arduino.h>
#include <Log.h>
#include <Preferences.h>
#include <math.h>
#include <string.h>
#include <strings.h>

#include "AdcSense.h"
#include "Calib.h"
#include "Crc32.h"
#include "Sampler.h"
#include "Store.h"

using namespace autozero;

namespace zerostore {
namespace {
constexpr const char* kNs    = "bbzero";
constexpr const char* kEn    = "en";     // u8 auto zero on
constexpr const char* kTc    = "tc";     // u8 apply the fitted tempco
constexpr const char* kDraw  = "draw";   // float A: the standing draw, 0 = not measured
constexpr const char* kFit   = "fit";    // blob: FitBlob
constexpr const char* kMz    = "mz";     // i32: the last zero taken by hand
constexpr const char* kMzT   = "mzt";    // float degC: its stamp (NaN: none)
constexpr const char* kMzTc  = "mztc";   // float counts/degC: the tempco in use with it
constexpr const char* kMzF   = "mzf";    // u8: bit 0 saved, bit 1 it was forced

struct FitBlob { FitState fit; uint32_t crc; };
uint32_t fitCrc(const FitBlob& b) {
  return ota::crc32Update(0, reinterpret_cast<const uint8_t*>(&b.fit), sizeof b.fit);
}
constexpr uint32_t kFitSaveEveryMs = 3600000u;

Preferences prefs;
bool     open_ = false;
Config   cfg_;
Tracker  trk_;
bool     running_ = false;
uint32_t lastGen_ = 0;
uint32_t fitSavedMs_ = 0;

// The last window and the last known rest, for `zero auto`.
Calm     lastCalm_ = Calm::NoData;
bool     anyWindow_ = false;
Decision last_;
float    lastTempC_ = NAN;
uint32_t lastEpoch_ = 0;
bool     anyEvent_ = false;
bool     restLoad_ = false;
Verdict  logged_ = Verdict::None;
uint32_t stores_ = 0;

bool is(const char* a, const char* b) { return a && strcasecmp(a, b) == 0; }

void saveManual() {
  if (!open_) return;
  prefs.putInt  (kMz,   Calib.currentZeroCounts());
  prefs.putFloat(kMzT,  Calib.currentZeroTempC());
  prefs.putFloat(kMzTc, Calib.itcAuto() ? 0.0f : Calib.currentTcCountsPerC());
  prefs.putUChar(kMzF,  static_cast<uint8_t>(1u | (Calib.zeroForced() ? 2u : 0u)));
}
bool haveManual() { return open_ && prefs.isKey(kMzF) && (prefs.getUChar(kMzF, 0) & 1u); }

void saveFit(uint32_t nowMs) {
  if (!open_ || !trk_.fitDirty() || Store.flashHeld()) return;
  if (fitSavedMs_ && nowMs - fitSavedMs_ < kFitSaveEveryMs) return;
  FitBlob b;
  memset(&b, 0, sizeof b);
  b.fit = trk_.fit().state();
  b.crc = fitCrc(b);
  prefs.putBytes(kFit, &b, sizeof b);
  trk_.fitSaved();
  fitSavedMs_ = nowMs ? nowMs : 1u;
}

void act(const Action& a, soc::Tracker& soc, float ampsPerCount) {
  const Verdict v = a.decision.v;
  last_ = a.decision;
  lastTempC_ = a.tempC;
  lastEpoch_ = Store.epochNow();
  anyEvent_ = true;
  restLoad_ = v == Verdict::Load;
  const float mA = a.decision.residualA * 1000.0f;
  if (v == Verdict::Store && !Store.flashHeld()) {
    // The zero taken by hand is kept before the first of ours replaces it.
    if (Calib.hasZero() && !Calib.zeroAuto()) saveManual();
    if (a.setTc && Calib.setCurrentTcAuto(a.tc))
      LOG("Zero: tempco fitted from rest -", a.tc, "counts/degC (", a.tc * ampsPerCount * 1000.0f, "mA/degC )");
    if (Calib.setCurrentZeroAuto(a.decision.zeroCounts, a.tempC, a.decision.beyondBand)) {
      AdcSense.refreshZeroForTemperature(a.tempC);
      ++stores_;
      LOG("Zero: set at rest -", a.decision.zeroCounts, "counts at", a.tempC, "degC; the reading was off by", mA, "mA",
          a.decision.beyondBand ? "(past the offset band, by small steps)" : "");
    } else {
      LOG("Zero: NOT stored - Calib refused", a.decision.zeroCounts, "counts at", a.tempC, "degC");
    }
  } else if (v != logged_ && v != Verdict::Keep && v != Verdict::Store) {
    if (v == Verdict::Load)
      LOG("Zero: at rest the car draws", -mA, "mA more than the zero allows (gate", a.decision.gateA * 1000.0f,
          "mA) - a load, NOT absorbed");
    else
      LOG("Zero: known rest, but", verdictName(v), "-", a.decision.zeroCounts, "counts at", a.tempC, "degC");
  }
  logged_ = v;
  // Known rest: what the count integrated there is replaced by the standing draw
  // (and a bypassing self-current, which sample() takes off the same way).
  if (a.retract)
    soc.replaceRestCharge(a.chgAs, a.dsgAs, -static_cast<double>(cfg_.drawA + soc.selfCurrent()) * a.seconds, a.tempC);
}

void printStatus() {
  const float apc = AdcSense.ampsPerCount();
  LOG("auto zero", cfg_.enabled ? "ON" : "OFF", "- tempco from rest", cfg_.tempco ? "on" : "off");
  if (cfg_.drawA > 0.0f) LOG("  standing draw:", cfg_.drawA * 1000.0f, "mA (typed in) - the rest reading is set to minus this");
  else LOG("  standing draw: NOT MEASURED - rest reads 0, so the count runs high by what the car really draws");
  LOG("  quiet for", trk_.windows() * 10u, "min; known rest after", kRestWindows * 10u, "min;",
      anyWindow_ ? "last window:" : "no window yet", anyWindow_ ? calmName(lastCalm_) : "");
  if (anyEvent_)
    LOG("  last known rest:", verdictName(last_.v), "-", last_.residualA * 1000.0f, "mA against the zero, gate",
        last_.gateA * 1000.0f, "mA, at", lastTempC_, "degC,", Utc(lastEpoch_));
  else
    LOG("  last known rest: none since this boot");
  LOG("  zero:", (long)Calib.currentZeroCounts(), "counts at", Calib.currentZeroTempC(), "degC -",
      !Calib.hasZero() ? "NEVER ZEROED" : Calib.zeroAuto() ? "from rest" : "by hand", "; written", stores_, "times this boot");
  LOG("  tempco:", Calib.currentTcCountsPerC(), "counts/degC -",
      Calib.currentTcCountsPerC() == 0.0f ? "none" : Calib.itcAuto() ? "fitted from rest" : "typed in");
  const Fit& f = trk_.fit();
  LOG("  fit:", f.slope(), "counts/degC (", f.slope() * apc * 1000.0f, "mA/degC ), +/-", f.stdErr(), ", points", f.state().n,
      ", spread", (float)f.state().sxx, "degC^2 -", f.trusted() ? "trusted" : "not trusted yet");
  if (haveManual())
    LOG("  zero by hand, kept:", (long)prefs.getInt(kMz, 0), "counts at", prefs.getFloat(kMzT, NAN), "degC (`zero auto restore`)");
}

void usage() {
  LOG("usage: zero auto                  status");
  LOG("       zero auto on | off         take the zero from 6 h of rest (on by default)");
  LOG("       zero auto tempco on | off  apply the tempco fitted from rest");
  LOG("       zero auto draw <mA>        the car's measured standing draw (0..500; 0 = not measured)");
  LOG("       zero auto restore          put the last zero taken by hand back, and auto off");
  LOG("       zero auto forget           drop the tempco fit's data");
}

void saveConfig() {
  bool ok = open_;
  if (open_) {
    ok &= prefs.putUChar(kTc, cfg_.tempco ? 1 : 0) > 0;
    ok &= prefs.putFloat(kDraw, cfg_.drawA) > 0;
    ok &= prefs.putUChar(kEn, cfg_.enabled ? 1 : 0) > 0;
  }
  LOG("auto zero", cfg_.enabled ? "ON" : "OFF", "- tempco", cfg_.tempco ? "on" : "off", "- standing draw",
      cfg_.drawA * 1000.0f, "mA", ok ? "(saved)" : "(NOT SAVED: NVS)");
}

}  // namespace

const Config& config() { return cfg_; }
bool restLoad() { return cfg_.enabled && restLoad_; }

void begin() {
  last_.v = Verdict::None; last_.zeroCounts = 0; last_.beyondBand = false; last_.residualA = 0.0f; last_.gateA = 0.0f;
  open_ = prefs.begin(kNs, false);
  if (!open_) {
    LOG.field("auto zero", "NVS would not open - defaults, the fit not kept");
    return;
  }
  // isKey() first: an absent key logs a Preferences NOT_FOUND error (SocStore.cpp does the same).
  cfg_ = loadConfig(prefs.isKey(kEn) ? prefs.getUChar(kEn, 1) : (kEnabledByDefault ? 1 : 0),
                    prefs.isKey(kTc) ? prefs.getUChar(kTc, 1) : 1,
                    prefs.isKey(kDraw) ? prefs.getFloat(kDraw, 0.0f) : 0.0f);
  FitBlob b;
  if (prefs.isKey(kFit) && prefs.getBytes(kFit, &b, sizeof b) == sizeof b && b.crc == fitCrc(b)) trk_.restoreFit(b.fit);
  LOG.field("auto zero", cfg_.enabled ? "on" : "OFF", "- from 6 h of rest; standing draw", cfg_.drawA * 1000.0f,
            "mA; tempco fit", trk_.fit().slope(), "counts/degC,", trk_.fit().trusted() ? "trusted" : "not trusted yet");
}

void poll(const PollInputs& in, soc::Tracker& soc) {
  const uint32_t now = millis();
  if (!cfg_.enabled) { running_ = false; restLoad_ = false; return; }
  if (!running_) { trk_.restart(now); running_ = true; lastGen_ = soc.anchorGeneration(); }
  // The count was set from a voltage reading: what it integrated before is not owed back.
  if (soc.anchorGeneration() != lastGen_) { lastGen_ = soc.anchorGeneration(); trk_.reanchored(); }

  const float apc = AdcSense.ampsPerCount();
  Pass p = noPass();
  p.active = in.active;
  p.volts = in.volts;
  if (in.integrated && !in.refused && in.dtS > 0.0f && isfinite(in.amps) && apc > 0.0f && Sampler.running()) {
    p.usable = true;
    p.dtS = in.dtS;
    // RAW counts: the zero in use goes back on, so a wrong zero cannot hide the rest.
    p.counts = static_cast<double>(AdcSense.effectiveZeroCounts()) + static_cast<double>(in.amps) / apc;
    p.tempC = in.tempC;
  }
  if (in.integrated && soc.anchored() && soc.capacityAh() > 0.0f)
    p.countedAs = static_cast<double>(in.amps - soc.selfCurrent()) * in.dtS;

  Standing s;
  s.zeroed = Calib.hasZero();
  s.zeroCounts = Calib.currentZeroCounts();
  s.zeroTempC = Calib.currentZeroTempC();
  s.tcCountsPerC = Calib.currentTcCountsPerC();
  s.tcTrusted = s.tcCountsPerC != 0.0f;
  const Action a = trk_.pass(p, now, s, cfg_, apc);
  if (a.windowClosed) { lastCalm_ = a.calm; anyWindow_ = true; }
  if (a.event) act(a, soc, apc);
  saveFit(now);
}

void console(const char *arg) {
  if (!arg || !*arg) { printStatus(); return; }
  char buf[32];
  strncpy(buf, arg, sizeof buf - 1);
  buf[sizeof buf - 1] = '\0';
  char* val = strchr(buf, ' ');
  if (val) { *val++ = '\0'; while (*val == ' ') ++val; }
  const bool none = !val || !*val;

  if ((is(buf, "on") || is(buf, "off")) && none) { cfg_.enabled = is(buf, "on"); saveConfig(); return; }
  if (is(buf, "tempco") && (is(val, "on") || is(val, "off"))) { cfg_.tempco = is(val, "on"); saveConfig(); return; }
  if (is(buf, "draw") && !none) {
    char* end = nullptr;
    const float mA = strtof(val, &end);
    if (end != val && *end == '\0' && drawOk(mA / 1000.0f)) { cfg_.drawA = mA / 1000.0f; saveConfig(); return; }
  }
  if (is(buf, "forget") && none) {
    trk_.clearFit();
    fitSavedMs_ = 0;
    saveFit(millis());
    LOG("auto zero: the tempco fit's data dropped. The tempco in use is unchanged (`cal itc 0` clears it).");
    return;
  }
  if (is(buf, "restore") && none) {
    if (!haveManual()) { LOG("auto zero: no zero taken by hand is kept"); return; }
    const uint8_t f = prefs.getUChar(kMzF, 0);
    const float   t = prefs.getFloat(kMzT, NAN);
    cfg_.enabled = false;
    saveConfig();
    Calib.setCurrentTcCountsPerC(prefs.getFloat(kMzTc, 0.0f));
    // As it was stored: a forced one goes back forced, an unstamped one unstamped.
    const bool ok = Calib.setCurrentZero(prefs.getInt(kMz, 0), t, (f & 2u) != 0, (f & 2u) != 0 && isnan(t));
    AdcSense.refreshZeroForTemperature();
    LOG("auto zero:", ok ? "the zero taken by hand is back, and auto zero is OFF" : "Calib REFUSED the kept zero");
    return;
  }
  usage();
}

}  // namespace zerostore
