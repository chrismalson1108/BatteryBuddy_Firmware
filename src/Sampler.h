// Sampler - continuous acquisition, running aggregates, and crank capture.
//
// ⚠️ THIS EXISTS BECAUSE poll() THREW AWAY 3905 OF EVERY 3906 SAMPLES. The ADC
// produces 3906 conversions a second and the bring-up firmware read ONE of them
// per second and discarded the rest. A crank dip bottoms out for 15-20 ms, so
// at 1 Hz you would have to be extraordinarily lucky to land a sample inside
// the event this product exists to measure. You would see 12.6 V, then 12.4 V a
// second later, and nothing in between.
//
//   void setup() { Sampler.begin(); }
//
// HOW IT RUNS. DRDY (GPIO4) falls at fCLKIN/2/OSR = 3906 Hz. That edge raises an
// interrupt which notifies a task pinned to core 1; the task does the SPI read.
// The read must not happen in the ISR - a 12-byte transfer at 2 MHz is ~48 us
// and SPI takes a mutex - so the ISR only notifies. Core 1 is chosen because the
// BLE stack lives on core 0, and a radio that stalls the sampler would put
// gaps in the one recording that has to be continuous.
//
// ⚠️ THE SAMPLER OWNS THE ADC WHILE IT RUNS. Nothing else may touch SPI or call
// AdcSense::sample() concurrently. The bring-up diagnostics (selftest, bridge,
// bitbang, probe) need the bus to themselves, so they stop() first and start()
// after. Console::dispatch does that for them.

#pragma once
#include <Arduino.h>
// The record types, their flash layout and the CFlag bits live in a pure
// header so the host suites can include them; see CrankRecord.h.
#include "CrankRecord.h"
#include "CrankDiag.h"      // crankdiag::Result: what the newest start's waveform says (0.50.0)
#include "Ripple.h"         // ripple::Stats: peak-to-peak inside 16 ms windows (0.50.0)

// How close to the pre-crank rest voltage counts as recovered. Shared by the
// state machine's own close condition and by t_recover_ms, so the number the
// record reports is the number the firmware actually acted on.
constexpr float kRecoverBandV = 0.4f;

// Current must cross this far POSITIVE (into the battery) to call the engine
// caught, having first drawn at least kCatchFromA out. Two thresholds rather
// than a zero crossing because the current rings either side of zero as the
// starter disengages, and a bare sign test fires on the first wobble.
constexpr float kCatchAmps  = 5.0f;
constexpr float kCatchFromA = 50.0f;

// A consistent snapshot of everything the slow consumers want. Taken under a
// critical section so volts and amps always come from the SAME conversion -
// which is the entire reason this board has a simultaneous-sampling ADC, and
// what makes a dV/dI internal-resistance number meaningful rather than a
// division of two readings taken at different instants.
struct Aggregates {
  float    volts;         // most recent
  float    amps;
  float    v_min, v_max;  // since the window was last reset
  float    i_min, i_max;
  float    v_mean;
  double   net_as;        // coulomb counter, amp-SECONDS since anchored
  uint32_t samples;       // conversions folded in since reset
  uint32_t dropped;       // conversions the task did not get to in time
  bool     cranking;
};

class SamplerClass {
 public:
  // Creates the task and attaches the DRDY interrupt. Call after
  // AdcSense.configure() has proved the part answers.
  bool begin();

  // The diagnostics need the SPI bus to themselves. stop() blocks until the
  // task has actually parked, so a caller can assume exclusive access when it
  // returns.
  void stop();
  void start();
  bool running() const { return running_; }

  Aggregates snapshot() const;

  // Mean volts and amps since the LAST call, then resets the accumulator - so
  // each caller gets the average over its own reporting interval.
  //
  // ⚠️ TELEMETRY MUST USE THIS, NOT snapshot(). snapshot().amps is the single
  // most recent conversion, and one conversion carries the full 5.35 uVrms of
  // the ADC's noise - which through a 100 uOhm shunt is 5.35 mA rms and about
  // 35 mA peak to peak. Pushed at 2 Hz that reads as a current that will not
  // sit still, when the underlying measurement is fine. Averaging the 1953
  // conversions between pushes divides the noise by sqrt(1953) = 44, taking it
  // to 0.12 mA rms. The samples are already being taken; throwing 1952 of them
  // away and sending the last one is the whole of the problem.
  void intervalMean(float *volts, float *amps, uint32_t *n);
  // Amp-seconds and the seconds they cover, integrated at the FULL conversion
  // rate since the LAST call, then reset - the state-of-charge counter's own
  // accumulator (audit item 18, 2026-10-09). Either pointer may be null.
  //
  // ⚠️ ITS OWN ACCUMULATOR, NOT g_net_as AND NOT intervalMean(). intervalMean
  // is drained by telemetry and g_net_as is the cumulative figure telemetry
  // and the console report; a second consumer of either would steal samples
  // from the first. Seconds come back separately so the caller divides by the
  // time the sampler actually covered - gaps of 100 ms or more are left out of
  // both, exactly as g_net_as leaves them out - and an interval the sampler
  // did not run at all reads seconds == 0 rather than "zero amps".
  //
  // ⚠️ 0.34.0 (B4.7, SOC-2): amp_seconds/seconds cover ONLY conversions the
  // current guard accepted (CurrentGuard.h). refused_as/refused_s are the rest -
  // a rail, a negative rail with no voltage collapse, a charge the battery
  // could not accept, or a conversion blanked after a start or a failed frame -
  // so the caller can leave that time unfilled instead of crediting it with
  // the accepted mean (main.cpp). Any pointer may be null; all four drain
  // together under one lock.
  void chargeInterval(double *amp_seconds, double *seconds, double *refused_as, double *refused_s);
  // The start/re-init blanked part of the refused amp-seconds/seconds the LAST
  // chargeInterval() returned (drained in the same critical section, so the two
  // always agree). That time is unfilled like any refusal, but it is the filter
  // settling, not current the guard judged implausible, so CURRENT_REFUSED
  // leaves it out. Blanking after a CRC-failed or non-finite frame is NOT in
  // it: those holes count toward the flag (CurrentGuard.h Accumulator).
  void lastBlanked(double *amp_seconds, double *seconds) const;
  // Conversions per iguard::IVerdict since boot (Accept, PosRail,
  // NegRailNoCollapse, ChargeImplausible, Blanked) - the console's `soc`.
  void guardCounts(uint32_t out[5]) const;
  // The engine-run reference REST_8H is judged against (crank::EngineClock::
  // refForCrankNow), published by main.cpp every pass; latched at a trigger.
  // One 32-bit word: written by loopTask, read by the sampler task. 0 = unknown.
  void setRestReference(uint32_t epoch);
  void resetWindow();          // clears min/max/mean, keeps the coulomb counter
  void anchorCoulomb(double amp_seconds = 0.0);

  // ---- crank capture -------------------------------------------------------
  // TOTAL cranks recorded since boot, not the ring depth. The app compares it
  // against what it already holds to decide whether to fetch, so it has to keep
  // counting past the point the ring starts overwriting.
  uint16_t crankCount() const;
  uint32_t lastSeq() const;        // the newest crank's seq, untruncated (rintrend::recommission)
  uint8_t  cranksStored() const;   // how many are actually retrievable
  // Newest first; index 0 is the most recent. Returns nullptr past the end.
  // ⚠️ SUMMARY ONLY - no waveform. Read a waveform through Store.loadCrank().
  const CrankMeta *crank(uint8_t index_from_newest) const;
  // The summary of the crank that finished since the last call, exactly once:
  // true and *out filled if one did, false otherwise. Safe from any task - the
  // copy is taken under the sampler's lock, so it is never half-written. Only
  // records that passed the crank gate are ever posted. This is how the
  // estimator learns of a NEW crank; it must not infer one from crankCount()
  // and then read "the newest" off flash - the count moves before the record
  // is written, so that read returns the PREVIOUS crank.
  bool takeFinishedCrank(CrankMeta *out);
  // 0.50.0: what the newest finished start's waveform says (CrankDiag.h), with
  // its bars, and the seq it belongs to. False until a start has finished this
  // boot. Copied under the sampler's lock.
  bool lastDiag(crankdiag::Result *out, uint32_t *seq) const;
  // 0.50.0: the ripple windows closed since the last call (Ripple.h), then
  // cleared. None are folded during a crank. loopTask, every pass.
  void rippleTake(ripple::Stats *out);
  // What the sampler noted but may not print from its own task. loopTask only.
  void printDeferredLog();
  // Forgets the RAM ring of summaries. ⚠️ ONLY REQUESTS IT: the sampler task
  // performs the clear at the top of its next pass when no crank is
  // recording, because it is the task that writes the ring. Returns at once,
  // so a caller cannot assume the ring is empty when it does. Flash is
  // Store.clearCranks()'s business.
  void clearCranks();
  // True from the trigger until finishCrank - including the flash write - has
  // returned. What Store waits on before deleting the crank file.
  bool inCrank() const;

  // A crank is a FAST FALL: the 80 ms average dropping more than dipVolts()
  // below the 3 s average, while the voltage is under triggerVolts(). That
  // ceiling only says "the engine is not already running"; it is not a
  // description of how deep a crank goes, because that depends on the battery,
  // the starter and the weather.
  void setTrigger(float v_trigger, float v_release, uint32_t hold_ms);
  void setDipVolts(float v);

  // Drop the rest tracker onto the present reading. The contract's
  // Command.ForceOcv; the app's diagnostics screen has always offered the
  // button and the firmware had no case for the opcode, so it logged
  // "unhandled command" and the button did nothing.
  void forceOcv();

  // Command.ZeroCoulomb carries a u16 soc_permille - "anchor AT this state of
  // charge" - which the firmware used to discard. Nothing computes SoC yet, so
  // this is recorded rather than acted on, and reported so the value the app
  // sent is visible instead of silently dropped.
  void setSocAnchorPermille(uint16_t permille);
  uint16_t socAnchorPermille() const { return soc_anchor_permille_; }
  float triggerVolts() const { return v_trigger_; }
  float dipVolts()     const { return dip_v_; }

  // The deepest dip below the tracked rest voltage seen since the window was
  // reset, whether or not it triggered. This is the number that says why a
  // crank was missed, and it did not exist the first time one was.
  float deepestDipV() const;
  float restVolts() const;

  void printStatus() const;
  // Full detail for one crank, including its waveform, between CSV markers.
  void printCrank(uint8_t index_from_newest) const;
  // One row per stored crank - the summary table for the report.
  void printCrankCsv() const;

 private:
  volatile bool running_ = false;
  float    v_trigger_ = 12.6f;   // a ceiling, below any charging voltage
  float    dip_v_     = 0.4f;    // fall of the fast average below the slow one
  float    v_release_ = 12.0f;
  uint32_t hold_ms_   = 500;
  uint16_t soc_anchor_permille_ = 0;
};

extern SamplerClass Sampler;
