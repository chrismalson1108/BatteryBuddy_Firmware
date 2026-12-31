// Calib - NVS-backed calibration (see Calib.h).

#include "Calib.h"

#include "VoltScale.h"   // the historical scales and migratedVoltTrim()
#include "ZeroTemp.h"    // zerotemp::usable: the stamp an automatic zero must have (0.49.0)
#include "Clock.h"       // stampNow(): synced since power-on, and the epoch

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
// 0.34.0 (B3.6). Same magic: a store from 0.33 has none of them and reads as
// not verified, not forced, no self-current - the true state of every board
// calibrated before these were recorded.
constexpr const char *kKeyShVer  = "shver";   // bool: `cal shunt --ref`
constexpr const char *kKeyZForce = "izforce"; // bool: the zero rests on `zero force` (band or no temperature)
constexpr const char *kKeyISelf  = "iself";   // float A, 0..0.2: `cal self`, 0 = not measured
constexpr const char *kKeyIBypas = "ibypass"; // bool: P7's path test says it bypasses the shunt (C15)
// 0.39.0: the board-temperature offset, degC added to the P3T1755's reading.
constexpr const char *kKeyTOff   = "toff";    // float degC, |x| <= kMaxTempOffsetC; absent = 0
constexpr const char *kKeyZAuto  = "izauto";  // bool: the zero was taken from rest (0.49.0, AutoZero.h)
constexpr const char *kKeyTcAuto = "itcauto"; // bool: the tempco was fitted from rest
constexpr float kMaxTempOffsetC = 10.0f;

// Bumped only if the stored layout changes meaning. A board carrying an older
// magic is reset to defaults rather than reinterpreted, because silently
// reading an old number under a new meaning is how a calibrated board starts
// lying.
//
// The values live in VoltScale.h, beside the scales they name, so the host
// vectors test the migration against the same numbers NVS holds.
constexpr uint32_t kMagic = kCalibMagicV3;

// v1 stored a voltage trim measured against a kVoltageScale that did NOT
// include the ADC's PGA loading correction, so every calibrated v1 board
// carries v_gain_ ~= 1.0055 that is now compiled in. See migrateStoredTrim().
constexpr uint32_t kMagicV1 = kCalibMagicV1;
// v2 stored a trim fitted against kVoltageScale = 15.3845, i.e. the divider
// read as 14.3k/1k. R4 is 14.0k (VoltScale.h has the BOM evidence), so the
// scale is now 15.0828 and a fitted v2 trim is 2.00% out against it.
constexpr uint32_t kMagicV2 = kCalibMagicV2;
// The literals NVS actually holds on boards in the field. Moving the constants
// must never move these.
static_assert(kMagic == 0x42420003 && kMagicV1 == 0x42420001 &&
              kMagicV2 == 0x42420002, "Calib NVS magics are on-flash values");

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
  prov_.calAt    = prefs.getUInt(kKeyCalAt, 0);
  v_calibrated_  = prefs.getBool(kKeyVCal, false);
  zeroed_   = prefs.getUChar(kKeyZeroed, 0) != 0;
  // isKey() first: a 0.33 store lacks these, and reading an absent key logs a
  // NOT_FOUND error on the UART. Absent = false / 0.
  prov_.shuntVerified = prefs.isKey(kKeyShVer)  && prefs.getBool(kKeyShVer, false);
  prov_.zeroForced    = prefs.isKey(kKeyZForce) && prefs.getBool(kKeyZForce, false);
  prov_.selfBypass    = prefs.isKey(kKeyIBypas) && prefs.getBool(kKeyIBypas, false);
  prov_.zeroAuto      = prefs.isKey(kKeyZAuto)  && prefs.getBool(kKeyZAuto, false);
  prov_.itcAuto       = prefs.isKey(kKeyTcAuto) && prefs.getBool(kKeyTcAuto, false);
  const float self    = prefs.isKey(kKeyISelf) ? prefs.getFloat(kKeyISelf, 0.0f) : 0.0f;
  prov_.selfA = calpol::selfCurrentOk(self) ? self : 0.0f;
  // isKey() first, as above: no 0.38 store has it. Out of range reads 0 - the
  // setter could never have stored it, so it is not a calibration.
  const float toff    = prefs.isKey(kKeyTOff) ? prefs.getFloat(kKeyTOff, 0.0f) : 0.0f;
  t_off_c_ = (isfinite(toff) && fabsf(toff) <= kMaxTempOffsetC) ? toff : 0.0f;

  if (migrating) migrateStoredTrim(magic);
  else           repairMigratedDefault();
}

/**
 * Undo the old migration on a board that has ALREADY been through it.
 *
 * migrateStoredTrim() only sees a board still on a v1/v2 magic. The v3 magic
 * shipped in 0.14.0, so a board zeroed under 0.13 or older and updated since
 * carries 1.020005 (from v2) or 1.014403 (from v1) under the CURRENT magic and
 * reads that much high for ever - including, quite possibly, the board in the
 * car today. repairedVoltTrim() (VoltScale.h, host-tested) recognises exactly
 * those values on a trim nobody flagged as fitted, and nothing a person could
 * have fitted lands on them. Idempotent: a repaired store no longer matches.
 * A failed save only means the repair re-runs next boot; it cannot compound.
 */
void CalibClass::repairMigratedDefault() {
  const float before = v_gain_;
  v_gain_ = repairedVoltTrim(before, v_calibrated_);
  if (v_gain_ == before) return;
  LOG("Calib: stored trim", before, "is what pre-0.28 firmware made of an UNFITTED");
  LOG("       default when it changed the voltage scale - the board read",
      (before - 1.0f) * 100.0f, "% high. Trim reset to 1.0 (compiled scale).");
  if (!save())
    LOG("Calib:    NOT SAVED - correct in RAM this boot, repaired again next boot");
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
 * needs recalibrating and the update is invisible in the readings of a
 * calibrated board, because it was already right.
 *
 * !! BUT ONLY A FITTED TRIM IS MULTIPLIED. Until 0.28 this ran on every stored
 * board, including the ones that were only ever ZEROED - save() writes every
 * key together, so their store holds the 1.0 default under the old magic - and
 * "preserved" a correction nobody made: v_gain_ became 1.020005 and the board
 * read 2.00% HIGH, while this comment claimed an uncalibrated board "gains
 * 2.00% accuracy". It gained it only if it had never stored anything at all.
 * migratedVoltTrim() (VoltScale.h, host-tested) now leaves an unfitted 1.0 at
 * 1.0, so such a board adopts the corrected scale. It cannot use
 * v_calibrated_ alone: setVoltGain() never set it before 0.28, so it is false
 * on calibrated boards too, and gating on it would leave them 2% low.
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
  const float was = voltScaleForMagic(from);
  const float before = v_gain_;
  // Repair as well as migrate: a v1 default that went through 0.13's v1 -> v2
  // migration is stored under the v2 magic as 0.994509, not 1.0, and only
  // reaches the recognisable 1.014405 once re-expressed.
  v_gain_ = repairedVoltTrim(migratedVoltTrim(from, before, v_calibrated_),
                             v_calibrated_);
  // Say which branch ran. Both change what the board reads relative to the
  // last firmware on SOME board, and a reading that moves on an update has to
  // be explainable from the console.
  if (!v_calibrated_ && v_gain_ == 1.0f)
    LOG("Calib: migrating", from, "->", kMagic, "- unfitted trim, scale adopted:",
        "trim", before, "-> 1.0, scale", was, "->", kVoltageScale,
        "(an uncalibrated board's reading moves by the scale correction)");
  else
    LOG("Calib: migrating", from, "->", kMagic, "- fitted trim re-expressed:",
        before, "->", v_gain_, "(scale", was, "->", kVoltageScale,
        "total correction unchanged)");
  // The magic is bumped in BOTH cases, so this runs once per board.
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
         && prefs.putUInt (kKeyCalAt,  prov_.calAt)
         && prefs.putBool (kKeyVCal,   v_calibrated_)
         && prefs.putBool (kKeyShVer,  prov_.shuntVerified)
         && prefs.putBool (kKeyZForce, prov_.zeroForced)
         && prefs.putFloat(kKeyISelf,  prov_.selfA)
         && prefs.putBool (kKeyIBypas, prov_.selfBypass)
         && prefs.putFloat(kKeyTOff,   t_off_c_)
         && prefs.putBool (kKeyZAuto,  prov_.zeroAuto)
         && prefs.putBool (kKeyTcAuto, prov_.itcAuto);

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
  t_off_c_  = 0.0f;
  zeroed_   = false;
  // Defaults are not a calibration. Left in RAM, these would be written
  // straight back by save() below, and a reset board would go on reporting a
  // fitted trim (now that setVoltGain() sets the flag) and a calibration date
  // it no longer has.
  v_calibrated_ = false;
  prov_         = calpol::Provenance{};   // no date, nothing verified, forced or measured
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
uint32_t CalibClass::stampNow() const {
  return calpol::stampEpoch(clk::confidence() != clk::Confidence::Never, clk::epochNow());
}

bool CalibClass::setVoltGain(float g) {
  if (!(g > 0.5f && g < 2.0f)) {        // also rejects NAN
    LOG("Calib: refusing a voltage gain of", g, "- expected near 1.0.");
    LOG("       A trim this large means the DIVIDER constant is wrong, not the");
    LOG("       calibration. Check kDividerTopOhms against the fitted R4.");
    return false;
  }
  v_gain_ = g;
  // ⚠️ THE FLAG IS THE RECORD THAT A TRIM WAS FITTED, AND NOTHING SET IT.
  // load() read it, save() wrote it, complete() and Config byte 28 bit 0
  // reported it - and this, the one place a trim is fitted, never set it, so
  // every board said "voltage never calibrated" for ever and the app's
  // commissioning gate could not be reached.
  v_calibrated_ = true;
  calpol::onTrim(prov_, stampNow());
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

bool CalibClass::setTempOffsetC(float c) {
  // An offset this large means the SENSOR or its wiring is wrong, not the
  // calibration - or the reference is not at the board.
  if (!isfinite(c) || fabsf(c) > kMaxTempOffsetC) {
    LOG("Calib: refusing a temperature offset of", c, "degC - over 10 means the sensor is wrong");
    return false;
  }
  // ⚠️ THE ZERO'S STAMP MOVES WITH THE OFFSET. i_zero_c_ was cachedCelsius()
  // when the zero was taken, i.e. on the OLD offset; left alone, every later
  // T - T0 would carry the change and, with itc set, the drift correction
  // would jump by itc x it. Rebased, T - T0 is unchanged and so is the zero.
  if (isfinite(i_zero_c_)) i_zero_c_ += c - t_off_c_;
  t_off_c_ = c;
  calpol::onTrim(prov_, stampNow());
  const bool ok = save();
  LOG("Calib: temperature offset =", c, ok ? "degC (saved)" : "degC (NOT SAVED)");
  return ok;
}

bool CalibClass::setShuntOhms(float r, bool verified) {
  if (!isfinite(r) || !(r > 0.0f) || r > 1.0f) {
    LOG("Calib: refusing a shunt of", r, "ohm - expected something like 0.0001");
    return false;
  }
  shunt_ = r;
  calpol::onShunt(prov_, verified, stampNow());
  const bool ok = save();
  LOG("Calib: shunt =", r * 1e6f, ok ? "uOhm (saved)" : "uOhm (NOT SAVED)",
      "- full scale is now", 1.2f / (10.0f * r), "A");
  return ok;
}

bool CalibClass::setSelfCurrent(float amps, bool bypassConfirmed) {
  if (!calpol::onSelf(prov_, amps, bypassConfirmed)) {
    LOG("Calib: refusing a self-current of", amps * 1000.0f, "mA - expected 0..200");
    return false;
  }
  const bool ok = save();
  LOG("Calib: self-current", ok ? "saved" : "NOT SAVED - see 'cal'");
  return ok;
}

// The one setter that had no validation at all, guarding the one number this
// whole module exists to protect. A zero far outside the amplifier's possible
// offset is not an offset - it is current flowing while somebody typed `zero`.
bool CalibClass::setCurrentZero(int32_t counts, float tempC, bool force, bool forcedNoTemp, bool benchOverride) {
  const zeroguard::Verdict v = zeroguard::judge(counts, force, benchOverride);
  if (v == zeroguard::Verdict::RefuseCeiling) {
    LOG("Calib: refusing a current zero of", counts, "counts - past even the forced");
    LOG("       ceiling of", zeroguard::kForceCeilingCounts, "counts (2 A). No offset is");
    LOG("       that large. Something is drawing current through the shunt.");
    return false;
  }
  if (v == zeroguard::Verdict::Refuse) {
    LOG("Calib: refusing a current zero of", counts, "counts - the most an offset");
    LOG("       can be is", zeroguard::kMaxPlausibleZeroCounts, "counts (amplifier plus ADC,");
    LOG("       measured), so this looks like real current through the shunt.");
    LOG("       Disconnect the load and zero again. On a bench where you can SEE");
    LOG("       nothing is connected, `zero force` stores it anyway.");
    return false;
  }
  if (v == zeroguard::Verdict::AcceptForced)
    LOG("Calib: FORCED zero of", counts, "counts - outside the offset band. Every"
        " current reading now assumes this was taken with nothing connected.");
  if (v == zeroguard::Verdict::AcceptBenchOverride) {
    LOG("Calib: BENCH OVERRIDE zero of", counts, "counts - NOTHING was checked: not the");
    LOG("       offset band, not the 2 A ceiling. This is NOT a measured offset; it is");
    LOG("       for a board with no shunt installed. Every current reading is bogus");
    LOG("       until a real shunt is fitted and the board is zeroed again.");
  }
  i_zero_   = counts;
  // Only a REAL temperature is stored as the stamp. A garbage reading from a
  // half-dead sensor would poison every later drift correction, so anything
  // outside the automotive range is recorded as "no stamp" instead.
  i_zero_c_ = (isfinite(tempC) && tempC > -45.0f && tempC < 130.0f) ? tempC : NAN;
  zeroed_   = true;            // separate from the stamp, deliberately
  // ZERO_FORCED for AcceptForced, and for a zero forced past a missing temperature (B5.2).
  calpol::onZeroStored(prov_, v, stampNow(), forcedNoTemp);
  return save();
}

// A zero from the car's own rest (0.49.0). autozero::judge has already decided
// it; these are the bounds nothing may pass whatever it decided.
bool CalibClass::setCurrentZeroAuto(int32_t counts, float tempC, bool beyondBand) {
  if (!zerotemp::usable(tempC)) return false;
  const int32_t m = zeroguard::magnitude(counts);
  if (m > zeroguard::kForceCeilingCounts) return false;
  if (m > zeroguard::kMaxPlausibleZeroCounts && !beyondBand) return false;
  i_zero_   = counts;
  i_zero_c_ = tempC;
  zeroed_   = true;
  calpol::onAutoZero(prov_);   // the calibration date is NOT moved: see CalibPolicy.h
  return save();
}

// The automatic tempco leaves the calibration date alone for the same reason the
// automatic zero does (calpol::onAutoZero): no calpol::onTrim here.
bool CalibClass::setCurrentTcAuto(float c) {
  if (!isfinite(c) || fabsf(c) > 1000.0f) return false;
  i_tc_ = c;
  prov_.itcAuto = true;
  return save();
}

bool CalibClass::setCurrentTcCountsPerC(float c) {
  if (!isfinite(c) || fabsf(c) > 1000.0f) {
    LOG("Calib: refusing a tempco of", c, "counts/degC - expected tens");
    return false;
  }
  i_tc_ = c;
  prov_.itcAuto = false;   // typed in
  calpol::onTrim(prov_, stampNow());
  const bool ok = save();
  LOG("Calib: current tempco =", i_tc_,
      ok ? "counts/degC (saved)" : "counts/degC (NOT SAVED)");
  return ok;
}

void CalibClass::print() const {
  char v[64];
  LOG.field("source", stored_ ? "loaded from NVS" : "DEFAULTS - nothing stored yet");
  snprintf(v, sizeof(v), "gain %.4f   offset %.3f V", v_gain_, v_off_);
  LOG.field("voltage", v);
  if (!v_calibrated_) {
    // Two different states share the clear flag, and they mean different
    // things: a 1.0 trim is the compiled scale and nothing else; any other
    // trim was fitted by a firmware older than 0.28, which did not record it.
    if (v_gain_ == 1.0f)
      LOG.field("voltage trim", "NOT fitted (compiled scale) - 'cal volts' is a check");
    else
      LOG.field("voltage trim", "stored but not flagged as fitted (pre-0.28 firmware did",
                "not record it) - 'cal volts' against a reference re-fits it");
  } else {
    LOG.field("voltage trim", "fitted against a reference");
  }
  snprintf(v, sizeof(v), "%.2f uOhm", shunt_ * 1e6f);
  LOG.field("shunt", v);
  if (!zeroed_)
    LOG.field("current zero", (long)i_zero_, "counts - NEVER ZEROED, run 'zero'");
  else if (isnan(i_zero_c_))
    LOG.field("current zero", (long)i_zero_, "counts - zeroed, but no temperature was recorded",
              "(sensor offline), so drift cannot be corrected");
  else
    LOG.field("current zero", (long)i_zero_, "counts, taken at", i_zero_c_, "degC");
  if (i_tc_ == 0.0f)
    LOG.field("current tempco", "off - offset drift is NOT corrected, see 'cal itc'");
  else
    LOG.field("current tempco", i_tc_, "counts/degC");
  const float toff = t_off_c_;
  LOG.field("temp offset degC", toff);
  // 0.34.0 (B3.6): what the values rest on. Utc(0) prints "never": no date, or
  // the clock was not synced when the last step ran.
  LOG.field("provenance", prov_.shuntVerified ? "shunt verified (--ref)" : "shunt NOT verified",
            prov_.zeroForced ? "| zero FORCED" : "", prov_.zeroAuto ? "| zero from rest (auto)" : "",
            prov_.itcAuto ? "| tempco fitted from rest" : "");
  LOG.field("self-current mA", prov_.selfA * 1000.0f,
            selfCurrentSet() ? "bypass confirmed (P7)" : "- not used (unmeasured or path unconfirmed)");
  LOG.field("calibrated at", Utc(prov_.calAt));
}
