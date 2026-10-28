// RinTrend - a sharp rise in internal resistance between cranks (audit item 17).
//
// PURE, NO ARDUINO: test/rintrend_vectors.cpp runs it on a host, and
// scripts/run_host_tests.sh compiles it as gnu++11.
//
// Luke's first priority: an early warning that a battery is dying. A lead-acid
// battery's resistance creeps up over seasons; a cell that shorts, a plate
// that sheds or a connection that corrodes moves it in one step. SOH smooths
// that step away on purpose (est::smoothR0, 5 % new / 95 % old since 0.40.0),
// so the number the app shows moves a twentieth of the way and nobody is told why.
// This compares each qualifying crank against the running baseline BEFORE the
// smoothing absorbs it, and says so when the step is large.
//
// ⚠️ PERSISTED, AND SINCE 0.40.0 IT IS ALSO WHAT SOH READS. Up to 0.39 SOH
// had its own RAM-only copy of the filter (g_r0_smoothed) that re-seeded from
// the first crank after every boot - and this board resets about once per app
// sync (RESET_INVESTIGATION_2026-10-01). At 0.25 new that was a wobble; at
// 0.05 new it would have pinned SOH to the first crank after each reset, so
// the filter is this one baseline, persisted in NVS by SocStore.
//
// ⚠️ A NEW BATTERY LEARNS ITS OWN R_new (0.40.0, req #14). After a battery
// swap (recommission() Cleared on a new install date) the first kNewReadings
// gated cranks are AVERAGED - weight 1/N for the Nth, a running mean, so the
// 20th counts as much as the first - and at the 20th that mean is frozen as
// this battery's measured new resistance, rNew, which SOH then reads in
// place of the 2.268/CCA rule of thumb (rNewOf). Only after that does the
// 5 % EMA track it. A board on its first commissioning, a baseline from
// before 0.40.0, and a rating-only correction never learn one: none of them
// says the battery is new, and a "new" R measured on a worn battery would
// publish 100 % SOH for it - a wrong number that looks right.
//
// ⚠️ INPUT IS THE TEMPERATURE-NORMALISED R25, AND ONLY FROM A CRANK THAT
// PASSED est::sohGate. A cold morning raises raw r_int by up to 55 %
// (tempFactor), which is weather, not a dying battery; a re-crank or a loaded
// rest is refused by the gate before it can get here.

#pragma once
#include <math.h>
#include <stdint.h>
#include "Estimate.h"

namespace rintrend {

/**
 * A rise of more than this, in percent of the baseline, is "sharp".
 *
 * ⚠️ PROVISIONAL - SET FROM THE SCATTER WE HAVE, NOT FROM A FAILURE WE HAVE
 * SEEN. Three consecutive gated cranks on one car spread 5.06-5.37 mOhm, about
 * +/-3 % (audit item 1), and the temperature normalisation is a published
 * curve rather than one fitted to this battery, worth perhaps another 5-10 %
 * at the edges of its range. 20 % is clear of both and is about 20 points of
 * SOH on the CDR's scale (SOH 0 at 2 x R_new). Revisit once field data has a
 * real failure in it.
 */
constexpr float kJumpPct = 20.0f;

/**
 * A step is judged only between readings this close in temperature (0.40.0,
 * req #2). Beyond it the verdict is Steady whatever the step - the reading is
 * still folded in, it just cannot raise the alarm.
 *
 * Why 10 C: R25 is already normalised (est::tempFactor), so this guards the
 * normalisation's own error, not the temperature. Gated cranks are above 0 C
 * (est::sohGate), where the curve's steepest slope is 0.8 %/C - 10 C of
 * separation is at most an 8 % correction. Even if the published curve were
 * half wrong for this battery, that leaves 4 % plus the ~3 % crank-to-crank
 * scatter, well inside kJumpPct; at 25 C apart it is 20 % of correction, and
 * the error alone could fake the alarm. A daily driver's cranks are mostly
 * within 10 C of each other within a season, so the alarm still has its data.
 */
constexpr float kJumpMaxTempDeltaC = 10.0f;

/** Gated cranks averaged into a new battery's measured rNew (req #14). */
constexpr uint8_t kNewReadings = 20;
/** Baseline::newN when no rNew is being or was learned (the rule of thumb). */
constexpr uint8_t kNewNone = 0xFF;

/** The persisted filter. r25 NaN = no baseline yet. */
struct Baseline {
  float    r25 = NAN;       // ohms, the CDR-smoothed R25 over gated cranks
  uint32_t seq = 0;         // the crank last folded in: seq AND epoch, so the
  uint32_t epoch = 0;       //   boot-time re-evaluation of the same record is
                            //   recognised, and a cleared ring's seq 1 is not.
                            //   After recommission() cleared it, seq is the
                            //   newest crank then, and fold() judges none <= it
  float    cca = 0.0f;      // the rating it was built under; a new one rebases
  uint32_t installedAt = 0; // 0.31.1: the install date it was built under (the
                            //   app's commissioning write); 0 = not yet known
  bool     jumped = false;  // the last folded crank rose more than kJumpPct
  float    jumpPct = NAN;   // and by how much (signed; NaN when seeded)
  // 0.40.0:
  float    tempC = NAN;     // the baseline's temperature, folded with the SAME
                            //   weights as r25; NaN = unknown (a 0.39 baseline)
  uint8_t  newN = kNewNone; // a new battery's readings averaged so far,
                            //   0..kNewReadings (kNewReadings = rNew frozen);
                            //   kNewNone = not learning (rule of thumb)
  float    rNew = NAN;      // the measured new-battery R25, frozen at reading
                            //   kNewReadings; NaN until then
};

/** True while a new battery's first kNewReadings cranks are being averaged. */
inline bool learningNew(const Baseline& b) { return b.newN < kNewReadings; }

/**
 * The R_new SOH divides by: this battery's measured new R25 once learned,
 * else the 2.268/CCA rule of thumb.
 */
inline float rNewOf(const Baseline& b, float cca) {
  if (b.newN == kNewReadings && isfinite(b.rNew) && b.rNew > 0.0f) return b.rNew;
  return est::rNewRuleOfThumb(cca);
}

enum class Verdict : uint8_t {
  Seeded,      // first crank (or first since a re-commission): nothing to compare
  Steady,      // within kJumpPct either way
  Jump,        // rose more than kJumpPct - the alert
  Drop,        // fell more than kJumpPct - logged, not alerted (a new battery
               //   fitted without re-commissioning reads like this)
  Duplicate,   // this crank was already folded in; nothing changed
};

inline const char* verdictName(Verdict v) {
  switch (v) {
    case Verdict::Seeded:    return "baseline seeded";
    case Verdict::Steady:    return "steady";
    case Verdict::Jump:      return "SHARP RISE";
    case Verdict::Drop:      return "sharp drop";
    case Verdict::Duplicate: return "already counted";
  }
  return "?";
}

struct Result {
  Verdict  v = Verdict::Duplicate;
  float    deltaPct = NAN;   // r25 vs the PREVIOUS baseline, signed
  float    prevR25  = NAN;   // the baseline before this crank
  float    perDay   = NAN;   // est::dR0PerDay of the baseline, ohms/day; NaN
                             //   without two clocked cranks an hour apart
  bool     tempApart = false; // > kJumpMaxTempDeltaC from the baseline: not judged
};

/**
 * Fold one gated crank's R25 into the baseline and judge the step.
 *
 * Every verdict except Duplicate changed `b` and wants persisting. A
 * non-finite or non-positive r25 comes back Duplicate with `b` untouched - it
 * cannot be judged and must not poison the filter.
 */
inline Result fold(Baseline& b, float r25, uint32_t seq, uint32_t epoch, float cca,
                   float tempC = NAN) {
  Result r;
  if (!isfinite(r25) || !(r25 > 0.0f)) return r;
  if (isfinite(b.r25) && seq == b.seq && epoch == b.epoch) return r;
  // ⚠️ A BASELINE recommission() EMPTIED JUDGES NO CRANK THE OLD BATTERY TOOK.
  // Its seq is the newest crank on the board at the re-commission, and crank
  // seq never repeats (Sampler seeds it from both rings and the NVS floor
  // store::seqSeed, and a ClearCranks does not reset it), so the boot-time
  // re-evaluation of the OLD battery's newest crank - folded or not: the SOH
  // gate depends on the commissioned chemistry, so a crank the old settings
  // refused can pass under the new ones - is not the new battery's seed. By
  // seq, not time: the board's clock restarts from its NVS floor after the
  // power cut a swap is, and a phone can set it wrong. A virgin baseline
  // (seq 0) refuses nothing - crank seq starts at 1.
  if (!isfinite(b.r25) && b.seq && seq <= b.seq) return r;

  // A different battery rating means a different battery, or a corrected
  // one: either way the old baseline describes something else.
  const bool rebase = !isfinite(b.r25) || !(b.r25 > 0.0f)
                   || (cca > 0.0f && b.cca > 0.0f && cca != b.cca);
  if (rebase) {
    // A rating change on a live baseline is not a swap (recommission() saw
    // no new date), so it stops any learning; an emptied one keeps it.
    if (isfinite(b.r25)) { b.newN = kNewNone; b.rNew = NAN; }
    if (b.newN == 0) b.newN = 1;      // a new battery's first reading
    b.r25 = r25; b.seq = seq; b.epoch = epoch; b.cca = cca; b.tempC = tempC;
    b.jumped = false; b.jumpPct = NAN;
    r.v = Verdict::Seeded;
    return r;
  }

  r.prevR25  = b.r25;
  r.deltaPct = (r25 - b.r25) / b.r25 * 100.0f;
  // The baseline's weight on this reading: a running mean while a new battery
  // is learning its rNew (1/N for the Nth), else the EMA's kR0NewWeight.
  const bool learning = learningNew(b);
  const uint8_t n = learning ? (uint8_t)(b.newN + 1) : 0;
  const float w = learning ? 1.0f / (float)n : est::kR0NewWeight;
  const float next = learning ? b.r25 + (r25 - b.r25) * w : est::smoothR0(r25, b.r25);
  if (epoch && b.epoch && epoch > b.epoch)
    r.perDay = est::dR0PerDay(next, b.r25, (float)(epoch - b.epoch));
  // An unknown temperature on either side is judged as before 0.40.0.
  r.tempApart = isfinite(tempC) && isfinite(b.tempC) && fabsf(tempC - b.tempC) > kJumpMaxTempDeltaC;
  r.v = r.tempApart                 ? Verdict::Steady
      : r.deltaPct >  kJumpPct ? Verdict::Jump
      : r.deltaPct < -kJumpPct ? Verdict::Drop
      : Verdict::Steady;

  b.r25 = next; b.seq = seq; b.epoch = epoch;
  if (isfinite(tempC)) b.tempC = isfinite(b.tempC) ? b.tempC + (tempC - b.tempC) * w : tempC;
  if (learning) {
    b.newN = n;
    if (n == kNewReadings) b.rNew = next;   // frozen: this battery's R_new
  }
  if (cca > 0.0f) b.cca = cca;
  b.jumped  = (r.v == Verdict::Jump);
  b.jumpPct = r.deltaPct;
  return r;
}

/** What recommission() did to the baseline. */
enum class Recommission : uint8_t {
  Same,       // nothing changed
  Adopted,    // first sight of the install date (a 0.31.0 baseline, or a fresh one): recorded, nothing cleared
  Cleared,    // a different battery: the baseline and the jump latch are gone
};

/**
 * The app's commissioning, compared with what the baseline was built under -
 * called on every estimator pass, so a re-commission takes effect AT ONCE.
 *
 * ⚠️ fold()'s CCA rebase alone left the old battery's verdict standing until
 * the next GATED crank: kRawRinJump stayed set across a battery swap, so the
 * app warned about a battery that was already in the bin - and a swap to the
 * SAME rating never rebased at all. The install date is the swap signal: the
 * app's replace flow starts the new battery at today's date, while an edit of
 * the same battery sends its stored date back unchanged. Correcting the date
 * also clears it, as correcting the CCA always did - it costs one crank of
 * comparison, and a baseline nobody can vouch for is not worth keeping.
 *
 * 0 on either side is "not known", never a difference: an uncommissioned pass
 * (rating 0, date 0) must not wipe a baseline, and a 0.31.0 baseline has no
 * date until this adopts one. A clear moves seq to `newestSeq` (the newest
 * crank on the board) - see fold().
 *
 * Returns Same when `b` is untouched; anything else wants persisting.
 */
inline Recommission recommission(Baseline& b, float cca, uint32_t installedAt, uint32_t newestSeq) {
  const bool otherCca  = cca > 0.0f && b.cca > 0.0f && cca != b.cca;
  const bool otherDate = installedAt != 0 && b.installedAt != 0 && installedAt != b.installedAt;
  if (otherCca || otherDate) {
    // The clear remembers the newest crank the board had taken - the old
    // battery's last - so fold() refuses every crank up to it. Never below the
    // last crank folded.
    const uint32_t seq = newestSeq > b.seq ? newestSeq : b.seq, epoch = b.epoch;
    b = Baseline{};
    b.seq = seq; b.epoch = epoch;
    // A new install date is the app's battery-swap signal: learn this
    // battery's rNew from its first kNewReadings cranks. A rating-only
    // correction is the same battery - back to the rule of thumb.
    if (otherDate) b.newN = 0;
    // installedAt stays 0 and is adopted on the next pass, so a pass that
    // caught the commissioning write half-applied (new rating, old date)
    // cannot record the old date against the new battery.
    return Recommission::Cleared;
  }
  if (installedAt != 0 && b.installedAt == 0) {
    b.installedAt = installedAt;
    return Recommission::Adopted;
  }
  return Recommission::Same;
}

/**
 * Boot only: the board's crank numbering has restarted BELOW what a cleared
 * baseline is waiting past - LittleFS reformatted a corrupt partition, or the
 * NVS seq floor would not open - so fold() would refuse every new crank until
 * the count climbed back, weeks at a few starts a day. There is then no older
 * crank on the board to protect against, so the marker comes down to the
 * newest crank that exists. Returns true when `b` changed (persist it).
 */
inline bool renumbered(Baseline& b, uint32_t newestSeq) {
  if (isfinite(b.r25) || b.seq <= newestSeq) return false;
  b.seq = newestSeq;
  return true;
}

}  // namespace rintrend
