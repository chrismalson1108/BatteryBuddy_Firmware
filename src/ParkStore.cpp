// ParkStore - see ParkStore.h.

#include "ParkStore.h"

#include <Arduino.h>
#include <Log.h>
#include <Preferences.h>
#include <stdlib.h>
#include <string.h>
#include <strings.h>

namespace parkstore {
namespace {

constexpr const char *kNs = "bbpark";
// Configuration.
constexpr const char *kEn = "en";    // u8 park sleep on
constexpr const char *kLd = "ld";    // u16 light days
constexpr const char *kSe = "se";    // u8 silent tier on
constexpr const char *kSd = "sd";    // u16 silent days
constexpr const char *kDp = "dp";    // u8 decline points
constexpr const char *kLp = "lp";    // u8 low SOC percent
constexpr const char *kAd = "ad";    // u8 ADC duty opt-in (console only, unproven)
// State.
constexpr const char *kQ  = "q";     // u32 no-drive seconds
constexpr const char *kSv = "sv";    // u16 rest-voltage SOC snapshot, 0.1 %; 0xFFFF none
constexpr const char *kSc = "sc";    // u16 coulomb SOC snapshot, 0.1 %; 0xFFFF none

Preferences   prefs;
bool          open_ = false;
park::Config  cfg_;
park::Tracker trk_;

void saveConfig() {
  if (!open_) return;
  prefs.putUChar (kEn, cfg_.enabled ? 1 : 0);
  prefs.putUShort(kLd, cfg_.lightDays);
  prefs.putUChar (kSe, cfg_.silentEnabled ? 1 : 0);
  prefs.putUShort(kSd, cfg_.silentDays);
  prefs.putUChar (kDp, cfg_.declinePct);
  prefs.putUChar (kLp, cfg_.lowSocPct);
  prefs.putUChar (kAd, cfg_.adcDutyOptIn ? 1 : 0);
}

bool is(const char *a, const char *b) { return a && strcasecmp(a, b) == 0; }

/** A whole number in [lo, hi], digits only. */
bool parseNum(const char *s, long lo, long hi, long *out) {
  if (!s || !*s) return false;
  for (const char *p = s; *p; ++p) if (*p < '0' || *p > '9') return false;
  if (strlen(s) > 6) return false;
  const long v = atol(s);
  if (v < lo || v > hi) return false;
  *out = v;
  return true;
}

void printStatus() {
  const park::Tracker &t = trk_;
  LOG("park sleep", cfg_.enabled ? "ON" : "OFF", "- tier", park::tierName(t.tier()),
      t.watch() ? "(WATCH: advertising kept up)" : "");
  LOG("  parked without a drive", t.quietSeconds() / 3600u, "h (", t.quietSeconds() / 86400u, "days )");
  LOG("  light after", cfg_.lightDays, "days; silent after", cfg_.silentDays, "days -",
      cfg_.silentEnabled ? "silent tier on" : "silent tier OFF");
  LOG("  not silent because:", park::holdName(t.hold()), t.beacon() ? "- BEACON window open" : "");
  LOG("  silent ends for good after", cfg_.silentDays + park::kSilentMaxDays, "days parked; beacon",
      park::kBeaconWindowS, "s every", park::kBeaconPeriodS / 60u, "min;", t.advFault() ? "ADVERTISER FAULT latched" : "");
  LOG("  snapshot: rest-voltage SOC", t.snapVolt(), "%, counted SOC", t.snapCount(), "% (nan = none yet)");
  LOG("  drop since snapshot", t.dropPct(), "points (watch at", cfg_.declinePct, ");",
      "low under", cfg_.lowSocPct, "%;", t.declined() ? "DECLINED" : "", t.low() ? "LOW" : "");
  LOG("  ADC duty opt-in:", cfg_.adcDutyOptIn ? "ON - UNPROVEN ON HARDWARE (Light tier only)" : "off (continuous)");
}

void usage() {
  LOG("usage: park                      status: tier, days parked, why not silent");
  LOG("       park on | off             park sleep at all (off = today's board)");
  LOG("       park light <days>         Light tier after this many days (1..120, default 3)");
  LOG("       park silent <days>|on|off BLE-silent tier after this many days (>= light, default 7)");
  LOG("       park decline <points>     SOC drop since the snapshot that keeps BLE up (2..50, default 5)");
  LOG("       park low <pct>            SOC under this keeps BLE up (0..90, default 50)");
  LOG("       park reset                start the no-drive clock again");
  LOG("       park adcduty on|off       ADC STANDBY duty in Light - UNPROVEN, console only");
}

}  // namespace

park::Tracker&      tracker() { return trk_; }
const park::Config& config()  { return cfg_; }

void begin() {
  if (!prefs.begin(kNs, false)) {
    LOG.field("park sleep", "NVS would not open - defaults, clock not kept");
    return;
  }
  open_ = true;
  // isKey() first: an absent key logs a Preferences NOT_FOUND error (SocStore.cpp does the same).
  // park::loadConfig decides (pure, test/parksleep_vectors.cpp): missing keys
  // are defaults, any stored value is brought into range, and only exactly 1
  // turns the ADC opt-in on - a corrupted namespace cannot make a bad config.
  park::StoredConfig st;
  if ((st.hasEn = prefs.isKey(kEn))) st.en = prefs.getUChar(kEn, 1);
  if ((st.hasLd = prefs.isKey(kLd))) st.ld = prefs.getUShort(kLd, 3);
  if ((st.hasSe = prefs.isKey(kSe))) st.se = prefs.getUChar(kSe, 1);
  if ((st.hasSd = prefs.isKey(kSd))) st.sd = prefs.getUShort(kSd, 7);
  if ((st.hasDp = prefs.isKey(kDp))) st.dp = prefs.getUChar(kDp, 5);
  if ((st.hasLp = prefs.isKey(kLp))) st.lp = prefs.getUChar(kLp, 50);
  if ((st.hasAd = prefs.isKey(kAd))) st.ad = prefs.getUChar(kAd, 0);
  cfg_ = park::loadConfig(st);

  const uint32_t q  = prefs.isKey(kQ)  ? prefs.getUInt(kQ, 0) : 0u;
  const uint16_t sv = prefs.isKey(kSv) ? prefs.getUShort(kSv, 0xFFFF) : 0xFFFF;
  const uint16_t sc = prefs.isKey(kSc) ? prefs.getUShort(kSc, 0xFFFF) : 0xFFFF;
  trk_.restore(q, park::decodeSnap(sv), park::decodeSnap(sc));

  LOG.field("park sleep", cfg_.enabled ? "on" : "OFF", "- light", cfg_.lightDays, "d, silent",
            cfg_.silentEnabled ? "" : "OFF", cfg_.silentDays, "d; parked", q / 3600u, "h");
  if (cfg_.adcDutyOptIn) LOG.field("", "ADC DUTY OPT-IN IS ON - unproven on hardware");
}

void poll(bool flashHeld) {
  if (!open_ || flashHeld || !trk_.saveDue()) return;
  prefs.putUInt  (kQ,  trk_.quietSeconds());
  prefs.putUShort(kSv, park::encodeSnap(trk_.snapVolt()));
  prefs.putUShort(kSc, park::encodeSnap(trk_.snapCount()));
  trk_.markSaved();
}

void console(const char *arg) {
  if (!arg || !*arg || is(arg, "status")) { printStatus(); return; }
  // "<sub> [value]"
  char buf[48];
  strncpy(buf, arg, sizeof buf - 1); buf[sizeof buf - 1] = '\0';
  char *val = strchr(buf, ' ');
  if (val) { *val = '\0'; ++val; while (*val == ' ') ++val; }
  const char *sub = buf;
  long n = 0;

  if (is(sub, "on") || is(sub, "off")) {
    cfg_.enabled = is(sub, "on");
    saveConfig();
    LOG("park sleep", cfg_.enabled ? "ON" : "OFF (today's behaviour: no tiers)");
    return;
  }
  if (is(sub, "reset")) {
    trk_.resetClock();
    LOG("park: no-drive clock reset to 0");
    return;
  }
  if (is(sub, "light") && parseNum(val, park::kMinDays, park::kMaxDays, &n)) {
    cfg_.lightDays = (uint16_t)n;
    cfg_ = park::sanitize(cfg_);
    saveConfig();
    LOG("park: light after", cfg_.lightDays, "days; silent after", cfg_.silentDays, "days");
    return;
  }
  if (is(sub, "silent") && (is(val, "on") || is(val, "off"))) {
    cfg_.silentEnabled = is(val, "on");
    saveConfig();
    LOG("park: silent tier", cfg_.silentEnabled ? "ON" : "OFF (Light is the deepest tier)");
    return;
  }
  if (is(sub, "silent") && parseNum(val, park::kMinDays, park::kMaxDays, &n)) {
    if ((uint16_t)n < cfg_.lightDays) { LOG("park: silent days must be >= light days (", cfg_.lightDays, ")"); return; }
    cfg_.silentDays = (uint16_t)n;
    saveConfig();
    LOG("park: silent after", cfg_.silentDays, "days");
    return;
  }
  if (is(sub, "decline") && parseNum(val, park::kMinDeclinePct, park::kMaxDeclinePct, &n)) {
    cfg_.declinePct = (uint8_t)n;
    saveConfig();
    LOG("park: a drop of", cfg_.declinePct, "SOC points since the snapshot keeps BLE up");
    return;
  }
  if (is(sub, "low") && parseNum(val, 0, park::kMaxLowSocPct, &n)) {
    cfg_.lowSocPct = (uint8_t)n;
    saveConfig();
    LOG("park: SOC under", cfg_.lowSocPct, "% keeps BLE up");
    return;
  }
  // ⚠️ CONSOLE ONLY (rcon::kConsoleOnly refuses it over BLE). See park::duty().
  if (is(sub, "adcduty") && (is(val, "on") || is(val, "off"))) {
    cfg_.adcDutyOptIn = is(val, "on");
    saveConfig();
    if (cfg_.adcDutyOptIn) {
      LOG("park: ADC DUTY OPT-IN ON. UNPROVEN: STANDBY/WAKEUP has returned ALL-ZERO counts on a real");
      LOG("      board (2026-09-25, CarState.h). Bench soak only: many park/wake cycles, real readings after each.");
    } else {
      LOG("park: ADC duty opt-in off - continuous in every tier");
    }
    return;
  }
  usage();
}

}  // namespace parkstore
