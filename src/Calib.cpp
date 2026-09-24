// Calib - NVS-backed calibration (see Calib.h).

#include "Calib.h"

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
constexpr const char *kKeyMagic  = "magic";

// Bumped only if the stored layout changes meaning. A board carrying an older
// magic is reset to defaults rather than reinterpreted, because silently
// reading an old number under a new meaning is how a calibrated board starts
// lying.
constexpr uint32_t kMagic = 0x42420001;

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
  if (magic != kMagic) {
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
}

void CalibClass::save() {
  prefs.putUInt (kKeyMagic,  kMagic);
  prefs.putFloat(kKeyVGain,  v_gain_);
  prefs.putFloat(kKeyVOff,   v_off_);
  prefs.putFloat(kKeyShunt,  shunt_);
  prefs.putInt  (kKeyIZero,  i_zero_);
  prefs.putFloat(kKeyIZeroC, i_zero_c_);
  prefs.putFloat(kKeyITc,    i_tc_);
  stored_ = true;
}

void CalibClass::reset() {
  v_gain_   = 1.0f;
  v_off_    = 0.0f;
  shunt_    = 0.000100f;
  i_zero_   = 0;
  i_zero_c_ = NAN;
  i_tc_     = 0.0f;
  prefs.clear();
  save();
  LOG("Calib: reset to defaults and saved");
}

// Each setter saves immediately. The alternative - edit now, `cal save` later -
// reads as safer and is not: the one thing a person does after calibrating is
// unplug the board, and a calibration that has to be confirmed is a
// calibration that gets lost. Every change says so in the log instead.
void CalibClass::setVoltGain(float g) {
  if (!(g > 0.5f && g < 2.0f)) {        // also rejects NAN
    LOG("Calib: refusing a voltage gain of", g, "- expected near 1.0.");
    LOG("       A trim this large means the DIVIDER constant is wrong, not the");
    LOG("       calibration. Check kDividerTopOhms against the fitted R4.");
    return;
  }
  v_gain_ = g; save();
  LOG("Calib: voltage gain =", v_gain_, "(saved)");
}

void CalibClass::setVoltOffset(float v) {
  if (isnan(v) || fabsf(v) > 1.0f) {
    LOG("Calib: refusing a voltage offset of", v, "V - expected well under 1 V");
    return;
  }
  v_off_ = v; save();
  LOG("Calib: voltage offset =", v_off_, "V (saved)");
}

void CalibClass::setShuntOhms(float r) {
  if (!(r > 0.0f) || r > 1.0f) {
    LOG("Calib: refusing a shunt of", r, "ohm - expected something like 0.0001");
    return;
  }
  shunt_ = r; save();
  LOG("Calib: shunt =", r * 1e6f, "uOhm (saved) - full scale is now",
      1.2f / (10.0f * r), "A");
}

void CalibClass::setCurrentZero(int32_t counts, float tempC) {
  i_zero_ = counts;
  i_zero_c_ = tempC;
  save();
}

void CalibClass::setCurrentTcCountsPerC(float c) {
  if (isnan(c) || fabsf(c) > 1000.0f) {
    LOG("Calib: refusing a tempco of", c, "counts/degC - expected tens");
    return;
  }
  i_tc_ = c; save();
  LOG("Calib: current tempco =", i_tc_, "counts/degC (saved)");
}

void CalibClass::print() const {
  LOG(kRule);
  LOG("Calibration", stored_ ? "(loaded from NVS)" : "(DEFAULTS - nothing stored yet)");
  LOG("  voltage gain  ", v_gain_, "   offset", v_off_, "V");
  LOG("  shunt         ", shunt_ * 1e6f, "uOhm");
  if (isnan(i_zero_c_))
    LOG("  current zero   ", i_zero_, "counts   - NEVER ZEROED, run 'zero'");
  else
    LOG("  current zero   ", i_zero_, "counts   taken at", i_zero_c_, "degC");
  if (i_tc_ == 0.0f)
    LOG("  current tempco  off - offset drift is NOT corrected. See 'cal itc'.");
  else
    LOG("  current tempco ", i_tc_, "counts/degC");
  LOG(kRule);
}
