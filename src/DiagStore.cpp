// DiagStore - see DiagStore.h.

#include "DiagStore.h"

#include <Arduino.h>
#include <Log.h>
#include <math.h>
#include <stddef.h>
#include <string.h>

#include "../lib/Ble/src/BleWire.h"
#include "ChargeDiag.h"
#include "CrankDiag.h"
#include "Crc32.h"
#include "Ripple.h"
#include "Sampler.h"
#include "Store.h"

namespace diagstore {
namespace {

// ⚠️ A POD, NEVER INITIALISED: it must survive a reset, and a constructor would
// wipe it. Random after a power-on, hence the magic and the CRC.
struct Keep { uint32_t magic; chargediag::Drive drive; uint32_t crc; };
constexpr uint32_t kKeepMagic = 0x44475631u;   // "DGV1"
RTC_NOINIT_ATTR Keep g_keep;
uint32_t keepCrc(const Keep &k) {
  return ota::crc32Update(0, reinterpret_cast<const uint8_t *>(&k.drive), sizeof k.drive);
}

// The start of the drive in progress, the same way: a restart in the middle of a
// drive must not cost the drive its start (ChargeDiag.h, Watch::resume).
struct Open { uint32_t magic; uint32_t seq; uint32_t crc; };
constexpr uint32_t kOpenMagic = 0x44474F31u;   // "DGO1"
RTC_NOINIT_ATTR Open g_open;
uint32_t openCrc(const Open &o) {
  return ota::crc32Update(0, reinterpret_cast<const uint8_t *>(&o), offsetof(Open, crc));
}
uint32_t openKept_ = 0;   // what g_open holds, so RTC memory is written only on a change

chargediag::Watch watch_;
crankdiag::Result crank_ = crankdiag::none();
uint32_t          crankSeq_ = 0;
bool              crankValid_ = false;
uint32_t          lastMs_ = 0;

void keep(const chargediag::Drive &d) {
  memset(&g_keep, 0, sizeof g_keep);
  g_keep.drive = d;
  g_keep.magic = kKeepMagic;
  g_keep.crc = keepCrc(g_keep);
}

/** RTC memory follows the watch: the open drive's start, or the one waiting to be resumed. */
void keepOpen() {
  const uint32_t seq = watch_.resumableSeq();
  if (seq == openKept_) return;
  Open o;
  memset(&o, 0, sizeof o);
  o.magic = kOpenMagic;
  o.seq = seq;
  o.crc = openCrc(o);
  memcpy(&g_open, &o, sizeof o);
  openKept_ = seq;
}

/** "restrike dropouts" - what was flagged, or "nothing flagged". */
void crankWords(uint8_t f, char *out, size_t n) {
  snprintf(out, n, "%s%s%s%s", (f & crankdiag::kFlagRestrike) ? "RESTRIKE " : "", (f & crankdiag::kFlagDropouts) ? "DROPOUTS " : "",
           (f & crankdiag::kFlagUneven) ? "UNEVEN-COMPRESSION " : "",
           (f & (crankdiag::kFlagRestrike | crankdiag::kFlagDropouts | crankdiag::kFlagUneven)) ? "" : "nothing flagged");
}
void driveWords(uint8_t f, char *out, size_t n) {
  snprintf(out, n, "%s%s%s%s%s%s", (f & chargediag::kFlagVoltLow) ? "VOLTAGE-LOW " : "", (f & chargediag::kFlagVoltHigh) ? "VOLTAGE-HIGH " : "",
           (f & chargediag::kFlagRipple) ? "RIPPLE " : "", (f & chargediag::kFlagSag) ? "SAG " : "",
           (f & chargediag::kFlagNotCharging) ? "NOT-CHARGING " : "", (f & chargediag::kFlagFindings) ? "" : "nothing flagged");
}

void printCrank() {
  if (!crankValid_) { LOG("start: none analysed yet"); return; }
  char w[64], v[224];
  crankWords(crank_.flags, w, sizeof w);
  snprintf(v, sizeof v, "start #%lu: %u turn(s) of the key, %u restrike(s), %u dropout(s)%s - %s", (unsigned long)crankSeq_,
           crank_.attempts, crank_.restrikes, crank_.dropouts, crank_.resolved ? "" : " (not looked for: record too coarse)", w);
  LOG(v);
  if (crank_.strokeMs > 0.0f)
    snprintf(v, sizeof v, "  %u compression strokes, %.1f ms apart = %.0f a minute (engine rpm = that x 2 / cylinders)", crank_.strokes,
             crank_.strokeMs, crankdiag::strokesPerMinute(crank_));
  else
    snprintf(v, sizeof v, "  %u compression stroke(s): too few for a speed", crank_.strokes);
  LOG(v);
  if (crank_.weakestPct)
    snprintf(v, sizeof v, "  compression: weakest stroke %u %% of the median%s", crank_.weakestPct, crank_.weakStride ? ", repeating" : "");
  else
    snprintf(v, sizeof v, "  compression: NOT judged - %u strokes, %u are needed (crank longer)", crank_.strokes, crankdiag::kMinStrokes);
  LOG(v);
  if (crank_.weakStride) LOG("  every", crank_.weakStride, "strokes: one weak cylinder, if the engine has that many");
  if (crank_.barCount) {
    size_t at = (size_t)snprintf(v, sizeof v, "  each stroke, %% of the median:");
    for (uint8_t j = 0; j < crank_.barCount && at + 6 < sizeof v; ++j) at += (size_t)snprintf(v + at, sizeof v - at, " %u", crank_.bars[j]);
    LOG(v);
  }
}

void printDrive(const char *which, const chargediag::Drive &d) {
  if (!d.valid) { LOG(which, "none"); return; }
  char w[72], v[256];
  driveWords(d.flags, w, sizeof w);
  if (chargediag::judged(d))
    snprintf(v, sizeof v, "%s after start #%lu: charging %.0f s, running without charging %.0f s - %s", which, (unsigned long)d.seq,
             d.chargeS, d.notChargeS, w);
  else
    // No start seen: a battery charger looks the same from here (ChargeDiag.h).
    snprintf(v, sizeof v, "%s no start seen (a battery charger, or a start the board missed): %.0f s at charging voltage - NOT JUDGED",
             which, d.chargeS);
  LOG(v);
  // Resumed after a restart (ChargeDiag.h, kFlagPartial): say so before the figures.
  if (d.partial) LOG("  PARTIAL: the board restarted during this drive - only what came after is here; no acceptance, NOT-CHARGING not judged");
  snprintf(v, sizeof v, "  voltage: mean %.2f V, highest %.2f V, board %.0f degC (low line %.2f V); under 13.4 V %.0f s, 14.8 V or more %.0f s",
           d.meanV, d.maxV, d.tempC, chargediag::lowLineV(d.tempC), d.underS, d.highS);
  LOG(v);
  snprintf(v, sizeof v, "  ripple (median in 16 ms): %.0f mV, %.1f A; while not charging %.0f mV   (nan = too few windows)",
           d.rippleV * 1000.0f, d.rippleA, d.rippleNotV * 1000.0f);
  LOG(v);
  snprintf(v, sizeof v, "  acceptance: %.1f A at 10 s, %.1f A at 60 s, %.1f A at 300 s; %.2f Ah in the first 300 s; 13.4 V after %.1f s",
           d.i10, d.i60, d.i300, d.ah300, d.toGoodS);
  LOG(v);
  snprintf(v, sizeof v, "  sag (under 13.0 V with over 10 A out, 10 s or more): %.0f s, lowest %.2f V", d.sagS, d.sagMinV);
  LOG(v);
}

}  // namespace

void begin() {
  CrankMeta m{};
  if (Store.loadCrankMeta(0, &m)) {
    crank_ = crankdiag::load(m.reserved);
    crankSeq_ = m.seq;
    crankValid_ = crank_.valid;
  }
  Keep k;
  memcpy(&k, &g_keep, sizeof k);
  const bool kept = k.magic == kKeepMagic && k.crc == keepCrc(k) && k.drive.valid;
  if (kept) watch_.restoreLast(k.drive);
  // A drive was open when the board went down, or a start reached flash moments
  // before it did: the drive that shows in the next two minutes is that start's.
  Open o;
  memcpy(&o, &g_open, sizeof o);
  const uint32_t open = (o.magic == kOpenMagic && o.crc == openCrc(o)) ? o.seq : 0u;
  const uint32_t resume = chargediag::resumeSeq(open, m.seq, m.epoch_s, Store.epochNow());
  openKept_ = open;
  if (resume != 0u) watch_.resume(resume);
  keepOpen();
  LOG.field("diagnostics", crankValid_ ? "newest start analysed" : "no analysed start on flash", "-",
            kept ? "last drive kept through the reset" : "no drive kept");
  if (resume != 0u) LOG.field("", "a drive after start", resume, "was open at the restart - resumed if charging shows within 2 min");
}

void crankFinished(const CrankMeta &m) {
  crankdiag::Result r = crankdiag::none();
  uint32_t seq = 0;
  // The sampler's own copy has the bars; flash has only the eight bytes.
  if (Sampler.lastDiag(&r, &seq) && seq == m.seq) crank_ = r;
  else crank_ = crankdiag::load(m.reserved);
  crankSeq_ = m.seq;
  crankValid_ = crank_.valid;
  // Every start opens a drive. One that did not catch leaves nothing, and is not kept.
  // A drive still open is closed by this start: kept and printed as when one ends by itself.
  if (watch_.started(m.seq)) {
    keep(watch_.last());
    printDrive("drive ended,", watch_.last());
  }
  keepOpen();
  printCrank();
}

void poll(const PollInputs &in) {
  const uint32_t now = millis();
  const float dt = lastMs_ ? (now - lastMs_) / 1000.0f : 0.0f;
  lastMs_ = now ? now : 1u;
  ripple::Stats rs;
  Sampler.rippleTake(&rs);
  chargediag::Pass p;
  p.dtS = dt;
  p.have = in.have;
  p.volts = rs.n ? rs.sumV / rs.n : in.volts;   // the mean of this pass's windows, when there are any
  p.amps = in.amps;
  p.tempC = in.tempC;
  p.st = in.st;
  p.rip = rs.n ? &rs : nullptr;
  if (watch_.pass(p)) {
    keep(watch_.last());
    printDrive("drive ended,", watch_.last());
  }
  keepOpen();
}

void pack(uint8_t *b) {
  wire::DiagInputs in;
  in.crankValid = crankValid_;
  in.crankSeq = crankSeq_;
  in.crank = crank_;
  in.last = watch_.last();
  in.current = watch_.current();
  wire::packDiag(in, b);
}

void console(const char *arg) {
  (void)arg;
  printCrank();
  printDrive("last drive,", watch_.last());
  printDrive("this drive,", watch_.current());
  LOG("These are provisional: set from four healthy starts and no faulty one. docs/DIAGNOSTICS.md");
}

}  // namespace diagstore
