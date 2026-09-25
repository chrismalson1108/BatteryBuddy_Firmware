// Calib - NVS-backed calibration (see Calib.h).

#include "Calib.h"

#include "VoltScale.h"   // kPgaLoadingTrim, for the v1 -> v2 migration

#include <Preferences.h>
#include <math.h>
#include <Log.h>

CalibClass Calib;

namespace {

// NVS namespace and keys. ⚠️ NVS keys are capped at 15 characters and a longer
// one fails SILENTLY - the write returns 0 and the read comes back as the
// default, so the calibration looks like it saved and is gone after a reboot.
// Every key here is short on purpose; keep it that way.
constexpr const char *kNs = "bbcal";
constexpr const char *kKeyVGain  = "vgain";
constexpr const char *kKeyVOff   = "voff";
constexpr const char *kKeyShunt  = "shunt";
constexpr const char *kKeyIZero  = "izero";
constexpr const char *kKeyIZeroC = "izeroc";
constexpr const char *kKeyITc    = "itc";
constexpr const char *kKeyZeroed = "izset";
constexpr const char *kKeyMagic  = "magic";
constexpr const char *kKeyCalAt  = "calat";   // epoch of the last full calibration
constexpr const char *kKeyVCal   = "vcal";    // has voltage ever been calibrated

// Bumped only if the stored layout changes meaning. A board carrying an older
// magic is reset to defaults rather than reinterpreted, because silently
// reading an old number under a new meaning is how a calibrated board starts
// lying.
constexpr uint32_t kMagic = 0x42420003;

// v1 stored a voltage trim measured against a kVoltageScale that did NOT
// include the ADC's PGA loading correction, so every v1 board carries
// v_gain_ ~= 1.0055 that is now compiled in. See migrateV1ToV2().
constexpr uint32_t kMagicV1 = 0x42420001;
// v2 stored a trim fitted against kVoltageScale = 15.3845, i.e. the divider
// read as 14.3k/1k. R4 is 14.0k (VoltScale.h has the BOM evidence), so the
// scale is now 15.0828 and a v2 trim is 2.00% out against it. See migrate().
constexpr uint32_t kMagicV2 = 0x42420002;

const char *const kRule = "----------------------------------------";

Preferences prefs;

}  // namespace

void CalibClass::begin() {
  if (!prefs.begin(kNs, false)) {
    LOG("Calib: NVS would not open - running on defaults, nothing will persist");
    stored_ = false;
    return;
  }
  load();
  print();
}

void CalibClass::load() {
  const uint32_t magic = prefs.getUInt(kKeyMagic, 0);

  // !! A v1 BOARD IS MIGRATED, NOT DISCARDED. The generic "wrong magic ->
  // defaults" path is right when the stored numbers have become
  // uninterpretable, and wrong here: a v1 voltage trim is perfectly good, it
  // is simply expressed against the old scale. Throwing it away would silently
  // un-calibrate every board already in a car, and the replacement default
  // reads plausibly - which is the failure mode this module exists to avoid.
  const bool migrating = (magic == kMagicV1 || magic == kMagicV2);
  if (magic != kMagic && !migrating) {
    stored_ = false;
    if (magic != 0)
      LOG("Calib: stored layout", magic, "is not", kMagic, "- ignoring it, using defaults");
    return;
  }
  stored_   = true;
  v_gain_   = prefs.getFloat(kKeyVGain,  v_gain_);
  v_off_    = prefs.getFloat(kKeyVOff,   v_off_);
  shunt_    = prefs.getFloat(kKeyShunt,  shunt_);
  i_zero_   = prefs.getInt  (kKeyIZero,  i_zero_);
  i_zero_c_ = prefs.getFloat(kKeyIZeroC, i_zero_c_);
  i_tc_     = prefs.getFloat(kKeyITc,    i_tc_);
  cal_at_        = prefs.getUInt(kKeyCalAt, 0);
  v_calibrated_  = prefs.getBool(kKeyVCal, false);
  zeroed_   = prefs.getUChar(kKeyZeroed, 0) != 0;

  if (migrating) migrateStoredTrim(magic);
}

/**
 * Re-express a stored `cal volts` trim against today's kVoltageScale.
 *
 * A trim is fitted by comparing the board against a meter, so it absorbs
 * whatever the compiled scale was wrong by AT THAT MOMENT. Change the scale and
 * the trim is no longer a correction for anything - the product of the two is
 * what the board actually reads, so the scale change lands in full on every
 * calibrated board unless the trim moves the other way by the same factor.
 *
 *   v1  kVoltageScale = 15.30     bare divider ratio, no PGA loading
 *   v2  kVoltageScale = 15.3845   PGA loading compiled in, divider read 14.3k
 *   v3  kVoltageScale = 15.0828   divider corrected to 14.0k (the BOM part)
 *
 * Multiplying by old/new leaves the TOTAL correction bit-identical, so nothing
 * needs recalibrating and the update is invisible in the readings. That is the
 * point: an uncalibrated board gains 2.00% accuracy, and a calibrated one does
 * not move at all, because it was already right.
 *
 * !! THIS REPLACED migrateV1ToV2(), WHICH DIVIDED BY kPgaLoadingTrim - a LIVE
 * constant. That worked only while the constant still held the value the v1
 * trim had been fitted against; correcting the divider changed it, and the v1
 * path would then have applied a number that was never compiled into any
 * firmware. The historical scales are frozen literals in VoltScale.h for
 * exactly this reason, and a v1 board is taken all the way to v3 in one step
 * rather than chained through an intermediate that no longer exists.
 *
 * It writes back immediately: a migration that lives only in RAM re-runs on
 * every boot from the stored value, which is harmless - but a HALF-written one
 * is not, and that is what the rollback below is for.
 *
 * !! THE PARTIAL WRITE IS THE DANGEROUS CASE, AND IT IS CREATED BY save()'s
 * OWN ORDERING. save() commits the magic LAST on purpose (see the note on it)
 * so that an interrupted write cannot leave a valid magic over junk. Here that
 * ordering inverts the risk: if the trim persists and the magic does not, the
 * store holds an ALREADY-SCALED trim under the old magic, and the next boot
 * scales it a second time - same magnitude, invisible, and now compounding.
 *
 * So a failed save is rolled back. The store stays consistently at its old
 * version, the retry next boot is clean, and this boot's readings are correct
 * either way because v_gain_ in RAM is already migrated.
 */
void CalibClass::migrateStoredTrim(uint32_t from) {
  const float was = (from == kMagicV1) ? kVoltageScaleV1 : kVoltageScaleV2;
  const float before = v_gain_;
  v_gain_ = before * (was / kVoltageScale);
  LOG("Calib: migrating", from, "->", kMagic, "voltage trim", before, "->",
      v_gain_, "(scale", was, "->", kVoltageScale, "total correction unchanged)");
  if (save()) return;

  // Put the old value back so the store cannot be left half-migrated. If this
  // write fails too the store is untouched anyway - the trim only ever got
  // there through save(), which just told us it did not complete.
  const bool reverted = prefs.putFloat(kKeyVGain, before) > 0;
  LOG("Calib: !! MIGRATION DID NOT PERSIST -", reverted
          ? "stored trim rolled back, will retry next boot"
          : "ROLLBACK ALSO FAILED - run `cal` and check the stored trim");
  LOG("Calib:    readings this boot are correct; v_gain_ in RAM is migrated");
}

// ⚠️ THE MAGIC KEY IS WRITTEN LAST, AND THAT ORDERING IS THE WHOLE POINT.
// Every Preferences put() commits INDIVIDUALLY, so there is no transaction: if
// the magic goes first and a later write fails - or the board browns out
// mid-crank, which is a thing this product is specifically built to sit
// through - the next boot finds a valid magic, declares the store good, and
// silently substitutes compiled defaults for whatever did not land. A lost
// `cal shunt` would revert to 100 uOhm while print() reports it as loaded from
// NVS, and the shunt scales every amp reading. Writing the magic last makes a
// half-written store look like NO store, which is recoverable and honest.
bool CalibClass::save() {
  // Short-circuit on the first failure rather than piling writes onto a store
  // that is full or closed.
  bool ok = prefs.putFloat(kKeyVGain,  v_gain_)
         && prefs.putFloat(kKeyVOff,   v_off_)
         && prefs.putFloat(kKeyShunt,  shunt_)
         && prefs.putInt  (kKeyIZero,  i_zero_)
         && prefs.putFloat(kKeyIZeroC, i_zero_c_)
         && prefs.putFloat(kKeyITc,    i_tc_)
         && prefs.putUChar(kKeyZeroed, zeroed_ ? 1 : 0)
         && prefs.putUInt (kKeyCalAt,  cal_at_)
         && prefs.putBool (kKeyVCal,   v_calibrated_);

  // Read one value back before stamping the magic. A commit can report success
  // and still not land; this costs a single NVS read on a path that only runs
  // when a human types a command.
  if (ok && prefs.getInt(kKeyIZero, INT32_MIN) != i_zero_) {
    LOG("Calib: NVS read-back did not match - NOT marking the store valid");
    ok = false;
  }

  ok = ok && prefs.putUInt(kKeyMagic, kMagic);   // LAST. See above.

  if (!ok) LOG("Calib: SAVE FAILED - this calibration will be lost on reboot");
  stored_ = ok;
  return ok;
}

bool CalibClass::reset() {
  v_gain_   = 1.0f;
  v_off_    = 0.0f;
  shunt_    = kDefaultShuntOhms;
  i_zero_   = 0;
  i_zero_c_ = NAN;
  i_tc_     = 0.0f;
  zeroed_   = false;
  // A failed clear followed by a successful magic is the worst of both, so
  // both halves are checked.
  const bool cleared = prefs.clear();
  const bool saved   = save();
  if (cleared && saved) LOG("Calib: reset to defaults and saved");
  else LOG("Calib: reset in RAM but NVS did not cooperate (clear", cleared,
           "save", saved, ") - defaults are live but will not persist");
  return cleared && saved;
}

// Each setter saves immediately. The alternative - edit now, `cal save` later -
// reads as safer and is not: the one thing a person does after calibrating is
// unplug the board, and a calibration that has to be confirmed is a
// calibration that gets lost. Every change says so in the log instead.
bool CalibClass::setCalibratedAt(uint32_t epoch) {
  cal_at_ = epoch;
  return save();
}

bool CalibClass::setVoltGain(float g) {
  if (!(g > 0.5f && g < 2.0f)) {        // also rejects NAN
    LOG("Calib: refusing a voltage gain of", g, "- expected near 1.0.");
    LOG("       A trim this large means the DIVIDER constant is wrong, not the");
    LOG("       calibration. Check kDividerTopOhms against the fitted R4.");
    return false;
  }
  v_gain_ = g;
  const bool ok = save();
  LOG("Calib: voltage gain =", v_gain_, ok ? "(saved)" : "(NOT SAVED)");
  return ok;
}

bool CalibClass::setVoltOffset(float v) {
  if (!isfinite(v) || fabsf(v) > 1.0f) {
    LOG("Calib: refusing a voltage offset of", v, "V - expected well under 1 V");
    return false;
  }
  v_off_ = v;
  const bool ok = save();
  LOG("Calib: voltage offset =", v_off_, ok ? "V (saved)" : "V (NOT SAVED)");
  return ok;
}

bool CalibClass::setShuntOhms(float r) {
  if (!isfinite(r) || !(r > 0.0f) || r > 1.0f) {
    LOG("Calib: refusing a shunt of", r, "ohm - expected something like 0.0001");
    return false;
  }
  shunt_ = r;
  const bool ok = save();
  LOG("Calib: shunt =", r * 1e6f, ok ? "uOhm (saved)" : "uOhm (NOT SAVED)",
      "- full scale is now", 1.2f / (10.0f * r), "A");
  return ok;
}

// The one setter that had no validation at all, guarding the one number this
// whole module exists to protect. A zero far outside the amplifier's possible
// offset is not an offset - it is current flowing while somebody typed `zero`.
bool CalibClass::setCurrentZero(int32_t counts, float tempC) {
  if (counts > kMaxPlausibleZeroCounts || counts < -kMaxPlausibleZeroCounts) {
    LOG("Calib: refusing a current zero of", counts, "counts - the amplifier's");
    LOG("       worst-case offset is about 1400 counts, so this is real current");
    LOG("       flowing through the shunt. Disconnect the load and zero again.");
    return false;
  }
  i_zero_   = counts;
  // Only a REAL temperature is stored as the stamp. A garbage reading from a
  // half-dead sensor would poison every later drift correction, so anything
  // outside the automotive range is recorded as "no stamp" instead.
  i_zero_c_ = (isfinite(tempC) && tempC > -45.0f && tempC < 130.0f) ? tempC : NAN;
  zeroed_   = true;            // separate from the stamp, deliberately
  return save();
}

bool CalibClass::setCurrentTcCountsPerC(float c) {
  if (!isfinite(c) || fabsf(c) > 1000.0f) {
    LOG("Calib: refusing a tempco of", c, "counts/degC - expected tens");
    return false;
  }
  i_tc_ = c;
  const bool ok = save();
  LOG("Calib: current tempco =", i_tc_,
      ok ? "counts/degC (saved)" : "counts/degC (NOT SAVED)");
  return ok;
}

void CalibClass::print() const {
  LOG(kRule);
  LOG("Calibration", stored_ ? "(loaded from NVS)" : "(DEFAULTS - nothing stored yet)");
  LOG("  voltage gain  ", v_gain_, "   offset", v_off_, "V");
  LOG("  shunt         ", shunt_ * 1e6f, "uOhm");
  if (!zeroed_)
    LOG("  current zero   ", i_zero_, "counts   - NEVER ZEROED, run 'zero'");
  else if (isnan(i_zero_c_))
    LOG("  current zero   ", i_zero_, "counts   - zeroed, but no temperature was",
        "recorded (sensor offline), so drift cannot be corrected");
  else
    LOG("  current zero   ", i_zero_, "counts   taken at", i_zero_c_, "degC");
  if (i_tc_ == 0.0f)
    LOG("  current tempco  off - offset drift is NOT corrected. See 'cal itc'.");
  else
    LOG("  current tempco ", i_tc_, "counts/degC");
  LOG(kRule);
}
