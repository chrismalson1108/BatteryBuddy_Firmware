// Sampler - continuous acquisition, aggregates and crank capture (see Sampler.h).

#include "Sampler.h"

#include <math.h>
#include <string.h>
#include <Log.h>
#include <Fault.h>
#include <esp_task_wdt.h>

#include "AdcSense.h"
#include "Calib.h"          // the shunt that sets the current channel's full scale (CurrentGuard.h)
#include "Clock.h"          // REST_8H needs a synced clock and its residual (crank::rest8h)
#include "CrankAnalysis.h"
#include "CrankGate.h"
#include "CurrentGuard.h"   // which conversions the SOC counter may integrate (0.34.0, B4.7)
#include "Soc.h"            // soc::clockAllowanceS / clockAllowanceReadS
#include "CrashReport.h"   // the sampler's feed stamp and phase crumbs for the watchdog ISR
#include "SamplerBudget.h"  // the bound that keeps core 1 for loopTask (0.45.3, stage C)
#include "TempSense.h"
#include "Store.h"

SamplerClass Sampler;

namespace {

const char *const kRule = "----------------------------------------";

TaskHandle_t  g_task = nullptr;
portMUX_TYPE  g_mux  = portMUX_INITIALIZER_UNLOCKED;
volatile bool g_want_run = false;
volatile bool g_parked   = true;

// ---- shared state, all touched under g_mux ---------------------------------
volatile float  g_volts = NAN, g_amps = NAN;
volatile float  g_vmin = NAN, g_vmax = NAN, g_imin = NAN, g_imax = NAN;
volatile double g_vsum = 0.0;
// Separate from the min/max window on purpose: resetWindow() is the operator's
// to call, and telemetry must not disturb it.
volatile double g_isum_t = 0.0, g_vsum_t = 0.0;
volatile uint32_t g_n_t = 0;
volatile double g_net_as = 0.0;          // amp-seconds
// The SOC counter's full-rate accumulator, drained by chargeInterval(). See
// Sampler.h: separate from g_net_as so neither consumer steals the other's.
// ⚠️ 0.34.0 (B4.7, SOC-2): ONLY CONVERSIONS THE CURRENT GUARD ACCEPTS. g_guard
// holds the accepted amp-seconds and seconds (the old g_soc_as / g_soc_s), the
// refused ones beside them (blanked included, and the blanked part apart), and
// lifetime counts per verdict. Touched under g_mux, except blankLeft, which only
// this task reads or writes. g_net_as still integrates every conversion: it is
// the cumulative figure the console and telemetry show, not the SOC count.
iguard::Accumulator g_guard;
// Set by start() (any task), consumed by samplerTask: the first conversions
// after a start are blanked (CurrentGuard.h kBlankConversions).
volatile bool g_blank_request = true;
// The blanked part of the last chargeInterval(), handed out by lastBlanked().
double g_last_blanked_as = 0.0, g_last_blanked_s = 0.0;
volatile uint32_t g_samples = 0, g_dropped = 0;

// ---- crank capture ---------------------------------------------------------
// ⚠️ THE RECORD IS DECIMATED ON THE WAY IN, NOT AFTER. There is one live
// record and no second full-rate buffer behind it: each bucket keeps the
// LOWEST voltage it saw and the current from that same conversion. A mean
// would average the trough away, and the trough is the entire point of the
// record. At kBucketSampInit a bucket is TWO conversions (see CrankRecord.h for
// why), so the first 2.097 s (8192 x 256 us) is held at that width.
// ⚠️ THE WIDTH IS NOT A CONSTANT. It starts at kBucketSampInit and DOUBLES each
// time the 8192 points fill (compressWave), so the stored resolution is the
// finest the event's own length allows instead of one width chosen for the
// longest crank anybody might ever take: a 4 s crank ends at 4 conversions
// (512 us) per point.
// Mean current over the quiet pre-trigger window, set at trigger and read by
// finishCrank's load gate. NAN when there was not enough history to judge.
float g_pre_rest_amps = NAN;

uint16_t g_bucket_samp = kBucketSampInit;   // conversions per stored point
uint16_t g_bucket_fill = 0;                 // conversions into the current one
inline uint32_t bucketUs() { return (uint32_t)g_bucket_samp * kAdcPeriodUs; }

// The continuously-running pre-trigger history. See kPreBuckets in CrankRecord.h
// for why a record that begins when the detector fires begins too late.
WaveformPoint g_pre[kPreBuckets];
uint16_t g_pre_head = 0, g_pre_used = 0;
uint16_t g_pre_points = 0;    // how many of them ended up in the live record

CrankMeta g_cranks[kCrankCapacity];   // summaries only - see CrankMeta
uint8_t     g_crank_head = 0;             // next slot to write
uint8_t     g_crank_used = 0;

// ⚠️ VOLATILE BECAUSE OTHER TASKS ASK. inCrank() is read from loopTask (Store
// waits on it before deleting the crank file) while this task writes it. It
// stays true until finishCrank - including Store.saveCrank - has returned.
volatile bool g_in_crank = false;
// ⚠️ A REQUEST, NOT A CLEAR. The RAM ring is written by finishCrank on this
// task; clearCranks() is called from the console on loopTask and from a BLE
// command, and zeroing g_crank_used/g_crank_head from there could land between
// finishCrank's three stores to the same two variables - leaving crank(0)
// pointing at a stale or zeroed slot that is then packed as a real record. So
// the caller only raises this, and samplerTask does the clear itself, at the
// top of a pass and only when no crank is recording.
volatile bool g_clear_request = false;
uint32_t g_crank_start_us = 0;
uint16_t g_bucket = 0;
float    g_bucket_vmin = NAN;
float    g_bucket_i    = NAN;
uint32_t g_above_since_ms = 0;
CrankRecord g_live;                        // the one being filled
uint32_t    g_seq = 0;                     // monotonic crank sequence number

// ⚠️ THE CRANK THAT JUST FINISHED, HANDED TO loopTask BY VALUE. The estimator
// used to notice crankCount() change and then read "the newest record" back
// off flash. But ++g_seq happens BEFORE Store.saveCrank, which takes seconds,
// so the newest record on flash at that moment was the PREVIOUS crank: every
// SOH figure was one crank behind, and the new crank was marked seen without
// ever being evaluated. finishCrank posts its own summary here
// under g_mux and takeFinishedCrank() collects it under the same lock, so the
// reader gets exactly the record that finished, whole, once. Both fields are
// touched only under g_mux; ready is set LAST.
CrankMeta g_crank_mail;
bool      g_crank_mail_ready = false;

// Rest voltage: a slow trailing average so a crank has something to be
// measured against. Time constant of a few seconds - long enough not to follow
// the dip, short enough to track a real change in the battery.
volatile float g_v_rest = NAN;

// ⚠️ A CRANK IS A FAST FALL, NOT A LOW LEVEL. The first detector wanted the
// voltage below an absolute 11.0 V AND more than 0.8 V under rest, and a warm
// Toyota with a decent battery dips to about 11.3 V - failing both, twice, on a
// real car. Absolute thresholds cannot work here: where the dip bottoms out
// depends on the battery, the starter, the oil temperature and the weather, and
// any level low enough to catch a healthy crank is a level a tired battery
// sits at all day.
//
// What actually separates a crank from everything else is HOW FAST the voltage
// falls. So run two averages of the same signal - one that follows in about
// 80 ms and one that takes 3 s - and trigger on the gap between them. A starter
// drags the fast one down while the slow one is still up at rest: large gap. A
// slow discharge moves both together: no gap. The alternator coming up moves
// the fast one the wrong way: no gap. Two floats and no thresholds that depend
// on the make of car.
volatile float g_v_fast = NAN;
constexpr float kFastAlpha = (float)kAdcPeriodUs * 1e-6f / 0.08f;   // ~80 ms, per conversion

// Deepest (rest - v) seen, triggered or not, plus the voltage at that moment.
// ⚠️ A crank that does not fire the trigger used to leave NO TRACE AT ALL: the
// console said nothing, the app said "no crank events", and there was no way
// to tell "the detector missed it" from "the engine never turned". These two
// make the miss legible.
volatile float g_deepest_dip = 0.0f;
volatile float g_deepest_v   = NAN;
uint32_t       g_last_miss_ms = 0;

// ⚠️ THE THREE QUALITY FLAGS WERE DECLARED AND NEVER SET, AND THE APP TRUSTS
// THEM. isMeasurementGrade() in the app refuses a crank carrying NO_START or
// REST_UNCERTAIN, and the comment above it says "the firmware is the authority
// here - it can see the crank, we only see the summary". It was not answering:
// every record came through with both bits clear, so a second attempt straight
// after a failed one - measured against a rest voltage still depressed by the
// first - counted as a clean reading and inflated the battery's apparent
// internal resistance. Fail-open on a quality bit reads as "all good", never as
// "not measured".
//
// When the rest tracker last had nothing to recover from. Its own time constant
// is about 3 s, so it needs roughly 3 tau of quiet before the average it
// reports is the battery's actual resting voltage rather than the tail of the
// last event.
uint32_t       g_rest_quiet_since_ms = 0;
constexpr uint32_t kRestSettleMs = 10000;

// The hard stop. With compression the window doubles as needed, so a record is
// bounded by TIME rather than by storage. 30 s is far past any real crank and
// short of a stuck detector recording for ever.
constexpr uint32_t kMaxCrankMs = 30000;
uint32_t g_crank_len_ms = 0;   // running length of the crank in progress

// Full scale for the ADC's signed 24-bit output (crank::kAdcClipCounts, now in
// CrankAnalysis.h so the host can see it). A reading pinned at the rail is a
// lower bound on the real current, not a measurement of it. ⚠️ A CLIPPED |I|
// UNDERSTATES dI, SO dV/dI READS HIGH (pessimistic) - this comment used to say
// the opposite. It is still refused, because the current is a bound, not a
// measurement: a resistance computed from a bound is not a resistance.
bool g_clipped_this_crank = false;
// ⚠️ REST_8H (0.34.0, B4.7 SOH-4/TEM-8, amendment C16). The engine-run
// reference main.cpp publishes every pass (crank::EngineClock::refForCrankNow:
// the latest engine evidence, the previous run's end while the current one is
// the start itself), the end of the last record this task kept, and the
// reference latched at the trigger - all epochs, 0 = unknown.
volatile uint32_t g_engine_ref = 0;
uint32_t g_last_crank_end = 0;
uint32_t g_rest_ref_at_trigger = 0;
// Three ChargeNotDraw records in a row above 300 A latch FaultId::CurrentSign.
crank::SignWatch g_sign_watch;
// Conversions this crank never saw - see CrankMeta::lost_samples. Counted from
// the gap between consecutive conversions that did arrive, so it sees every
// way of losing one: a DRDY the task was too late for (the notification
// count is cleared, not queued), a frame the ADC refused, a non-finite
// reading. SEEDED at the trigger from g_pre_loss - not zeroed - because the
// record opens with the pre-trigger history, and that is where the trough is.
uint32_t g_lost_this_crank = 0;
// Losses per pre-ring bucket, moved in step with g_pre: pushed beside it in
// closeBucket, emptied beside it when a crank finishes. See PreLossRing in
// CrankRecord.h for why the count cannot start at the trigger. 1.96 KB.
PreLossRing g_pre_loss;
RateWatch   g_rate_watch;
// ⚠️ SET HERE, READ ON loopTask (0.45.3). 0.43.0-0.44.0 read CLOCK - and on a
// mismatch re-initialised the ADC, with prints - from this task, inside the
// conversion path. Now this task only notes a run of late conversions; loop()
// stops the sampler, reads CLOCK and restarts it (main.cpp serviceRateWatch).
volatile bool g_rate_suspect = false;
// The bound (SamplerBudget.h): when this task last really blocked, and what its
// passes cost. g_pass has its own lock, g_pass_mux, so the measurement never
// takes g_mux - the conversion path's lock - outside the arithmetic it guards.
portMUX_TYPE g_pass_mux = portMUX_INITIALIZER_UNLOCKED;
uint32_t g_last_block_us = 0;
uint32_t g_pass_start_us = 0;
bool     g_pass_blocked = true;
sbudget::PassStats g_pass;
// ⚠️ THE CONVERSION PATH NEVER PRINTS (0.44.0, FD2). Every crank since 0.29 lost conversions at exactly two places,
// and they are the two lines that used to print from this task: the near miss, at the first conversion 0.3 V below
// rest, and the trigger. In 104 stored traces the step leaving each of those conversions is 3-6x its neighbours, and
// when the 0.3 V crossing lands on the dip's own fall the trace loses the fall outright (733a #94: 12.118 to 8.210 V
// in one point), trough included, reading r_int 2-4 % low. A line is dozens of driver writes while DRDY keeps firing,
// and the notification is cleared, not queued. So this task only notes what happened, under g_mux; loopTask prints
// it (printDeferredLog).
struct DeferredLog {
  bool  miss = false, miss_low = false, miss_fell = false;
  float miss_v = NAN, miss_rest = NAN, miss_fast = NAN;
  bool  trig = false;
  float trig_v = NAN, trig_rest = NAN;
};
DeferredLog g_deferred;
// Set once the draw has been real, so the catch test cannot fire on the
// current ringing either side of zero as the starter disengages.
bool g_catch_armed = false;

void IRAM_ATTR drdyIsr() {
  BaseType_t hp = pdFALSE;
  if (g_task) vTaskNotifyGiveFromISR(g_task, &hp);
  if (hp) portYIELD_FROM_ISR();
}

// Halve the point count and double the bucket width, keeping the voltage
// minimum. ⚠️ THE PAIR IS KEPT TOGETHER, NOT AVERAGED PER CHANNEL. Taking
// min(v) from one sample and mean(i) from two would report a voltage and a
// current that never coexisted - and simultaneity is the entire reason this
// board carries a two-channel simultaneous ADC rather than a muxed one. dV/dI
// off a mismatched pair is fiction.
void compressWave() {
  const uint16_t n = g_bucket;
  for (uint16_t k = 0; (uint32_t)k * 2 + 1 < n; ++k) {
    const WaveformPoint &a = g_live.wave[k * 2];
    const WaveformPoint &b = g_live.wave[k * 2 + 1];
    g_live.wave[k] = (a.v_mv <= b.v_mv) ? a : b;
  }
  g_bucket       = n / 2;
  g_bucket_samp *= 2;          // still an exact multiple of the ADC period
  g_pre_points  /= 2;
}

void closeBucket() {
  if (!isnan(g_bucket_vmin)) {
    const float mv = g_bucket_vmin * 1000.0f;
    const float da = isnan(g_bucket_i) ? 0.0f : g_bucket_i * 10.0f;
    WaveformPoint p;
    p.v_mv = (mv < 0) ? 0 : (mv > 65535.0f ? 65535 : (uint16_t)mv);
    p.i_da = (da < -32768.0f) ? -32768 : (da > 32767.0f) ? 32767 : (int16_t)da;

    if (g_in_crank) {
      // Out of room: halve the resolution rather than truncate the event. The
      // old code simply stopped storing at 256 points, so a long crank lost its
      // tail with nothing saying so.
      if (g_bucket >= kWaveformPoints) compressWave();
      g_live.wave[g_bucket++] = p;
    } else {
      g_pre[g_pre_head] = p;
      g_pre_head = (uint16_t)((g_pre_head + 1) % kPreBuckets);
      if (g_pre_used < kPreBuckets) ++g_pre_used;
      g_pre_loss.closeBucket();   // same bucket, same step - see g_pre_loss
    }
  }
  g_bucket_vmin = NAN;
  g_bucket_i    = NAN;
}

// Copy the pre-trigger history into the front of the record, oldest first.
void seedFromPreRing() {
  const uint16_t n = (g_pre_used < kWaveformPoints) ? g_pre_used : kWaveformPoints;
  const uint16_t first = (uint16_t)((g_pre_head + kPreBuckets - n) % kPreBuckets);
  for (uint16_t k = 0; k < n; ++k)
    g_live.wave[k] = g_pre[(first + k) % kPreBuckets];
  g_bucket      = n;
  g_pre_points  = n;
}

// The crank gate's thresholds and their reasons are in CrankGate.h, where
// test/crankgate_vectors.cpp can reach them.

void finishCrank() {
  // The one place this task does seconds of work: the crumbs name it, and the
  // I2C read and the LittleFS write inside it separately (CrashReport.h).
  crash::samplerPhase(crash::SP_FinishCrank);
  closeBucket();

  // ⚠️ IS THIS A CRANK AT ALL? Measured 2026-09-25 on a real drive: of eight
  // stored records, ONE was a crank. The other seven were recorded, synced,
  // shown to the user and fed into the health figure.
  //
  //   #1-3  v_min 0.002 V, i_at_vmin 0.2 A. The ADC had dropped to returning
  //         zero counts, so the detector saw the terminal "collapse" from
  //         12.06 V to nothing and called it the deepest crank imaginable.
  //         Three of them in thirteen seconds.
  //   #5-8  recorded WHILE DRIVING. v_rest 13.09-13.25 V is the alternator, not
  //         rest; draw 17-23 A where the real crank pulled 599. Load
  //         transients crossing the 0.5 V dip threshold, yielding 32-60 mOhm
  //         against the genuine 9.29.
  //
  // A starter is an enormous, unmistakable load. Three things are true of every
  // real crank and of none of those seven, so they are asserted here rather
  // than left to the detector's dip threshold, which is a sensitivity knob and
  // cannot express "this is not physically a start".
  //
  // ⚠️ REJECTED AT THE RECORD, NOT AT THE TRIGGER. The trigger must stay
  // generous - it fires on a fast fall and only the finished record knows the
  // peak draw, the rest level it was measured against and whether the voltage
  // was even real. Tightening the trigger instead would lose genuine weak-
  // battery cranks, which are the ones that matter most.
  const crank::Reject why = crank::gate(g_live.i_at_vmin, g_live.v_rest, g_live.v_min);
  // A board whose current sense reads backwards would stop recording starts
  // in silence: three ChargeNotDraw in a row above 300 A latch a Fault, and
  // only a kept record clears it (CrankGate.h SignWatch).
  Fault.set(FaultId::CurrentSign, g_sign_watch.note(why, g_live.i_at_vmin));
  if (why == crank::Reject::ChargeNotDraw) {
    LOG("CRANK REJECTED: current into battery - Idip", g_live.i_at_vmin, "A (a start draws; + is charge)",
        " Vrest", g_live.v_rest, "Vmin", g_live.v_min);
    return;
  }
  if (why != crank::Reject::None) {
    LOG("CRANK rejected:", crank::rejectName(why),
        " Vrest", g_live.v_rest, "Vmin", g_live.v_min,
        "Idip", fabsf(g_live.i_at_vmin), "A");
    return;   // nothing allocated yet: no seq consumed, no flash written
  }


  g_live.points       = g_bucket;
  g_live.bucket_us    = bucketUs();
  g_live.pre_points   = g_pre_points;
  g_live.duration_ms  = (micros() - g_crank_start_us) / 1000u;
  g_live.uptime_ms    = millis();
  g_live.seq          = ++g_seq;
  g_live.flags       |= kCflagWaveformStored;

  // ⚠️ THE CRANK'S OWN TIME, TAKEN NOW - not at transfer. See CrankRecord.
  g_live.epoch_s      = Store.epochNow();

  // ⚠️ NO_START IS ABOUT THE ENGINE, NOT ABOUT THE BUFFER. This keyed on
  // `g_bucket >= kWaveformPoints` - running out of storage - so a crank that
  // filled the waveform was reported as a failure to start even when the engine
  // had caught and the alternator was already up. The record knows whether the
  // current reversed; that is the actual question.
  // ⚠️ THE CATCH TEST ALONE. A `|| duration >= 3 s` arm, and the kLongCrankMs
  // constant it used, are gone: the arm contradicted the comment directly
  // above it and mislabelled a SUCCESSFUL long start - a cold diesel, a
  // flooded engine that eventually fires, anything over three seconds got
  // NO_START even though the current had reversed and the alternator was up.
  // The app's isMeasurementGrade() then DISCARDS the record entirely - so the
  // hardest starts, which are the most diagnostic cranks a battery ever
  // produces, were the ones excluded from its health.
  if (g_live.t_catch_ms == 0) g_live.flags |= kCflagNoStart;

  // The rest voltage this record is measured against is only as good as the
  // quiet that preceded it. A re-crank seconds after a failed attempt is the
  // case this exists for.
  if (g_rest_quiet_since_ms == 0 ||
      (millis() - g_rest_quiet_since_ms) < kRestSettleMs)
    g_live.flags |= kCflagRestUncertain;

  // A SECOND WAY THE BASELINE CAN BE WRONG, AND THE CLOCK CANNOT SEE IT. The
  // test above asks how long the car has been quiet; this one asks whether it
  // actually WAS. A long key-on before cranking, headlights, a pump priming -
  // all leave the settle timer perfectly happy while the pre-window carries
  // real load, and a loaded terminal voltage is not a rest. Luke's re-crank
  // failed both tests; a cold morning with the lights on fails only this one.
  if (restWindowLoaded(g_pre_rest_amps))
    g_live.flags |= kCflagRestUncertain;

  if (g_clipped_this_crank) g_live.flags |= kCflagCurrentClipped;

  // ⚠️ A RECORD WITH A HOLE IN IT SAYS SO. The waveform closes over missing
  // conversions as though they were never there, so without this a crank that
  // lost its inrush edge reads exactly like a complete one - and its v_min and
  // dV/dI are whatever survived either side of the gap.
  g_live.lost_samples = (uint16_t)(g_lost_this_crank > 65535u ? 65535u : g_lost_this_crank);
  if (g_lost_this_crank > 0) g_live.flags |= kCflagSamplesLost;

  // The plateau resistance, beside r_int and NOT instead of it - see
  // crank::plateauResistance for why it is a second labelled figure and why
  // it does not feed state of health. NAN when the crank gave too little
  // plateau to stand behind a number.
  {
    float rp = NAN;
    crank::plateauResistance(g_live.wave, g_live.points, g_live.pre_points,
                             g_live.bucket_us, g_live.v_rest, &rp, nullptr);
    g_live.r_plateau = rp;
  }

  // Internal resistance from SIMULTANEOUS samples - this is the measurement the
  // board's whole architecture exists for. dV/dI is only meaningful because V
  // and I come out of the same conversion of a two-channel simultaneous ADC; on
  // a voltage-only monitor, or one that muxes, the number is fiction.
  // ⚠️ i_at_vmin, NOT i_peak. Both come from the same crank, but they are
  // latched by two independent argmin tests, so |i_peak| is whatever the
  // biggest draw was at some OTHER instant. Dividing this dip's voltage by that
  // instant's current is not a dV/dI of anything. i_at_vmin is the conversion
  // that produced v_min - the pairing the simultaneous ADC is for.
  // ⚠️ dI FROM THE PRE-CRANK CURRENT, NOT FROM ZERO (audit item 12): v_rest was
  // measured while g_pre_rest_amps was already flowing. See
  // crank::dipResistance.
  g_live.r_int = crank::dipResistance(g_live.v_rest, g_live.v_min,
                                      g_live.i_at_vmin, g_pre_rest_amps);

  // CCA estimate. Deliberately crude: the app recomputes it and prefers its
  // own (contract: "The app recomputes this too and prefers its own").
  // ⚠️ 0.9 V IS A PER-CELL ENDPOINT AND THIS IS A SIX-CELL PACK. `0.9 / r_int`
  // divided a cell voltage by a pack resistance, which is not amps of anything
  // - it returns 180 A for a perfectly healthy 5 mOhm battery. The SAE endpoint
  // is 1.2 V per cell, so 7.2 V across the pack, and the current that would
  // drag the terminals there is (Voc - 7.2) / R.
  //
  // ⚠️ THIS IS STILL NOT A RATED CCA AND MUST NOT BE PRINTED AS ONE. A CCA
  // rating is 30 seconds at -18 C; this is one room-temperature dV/dI. It is an
  // order-of-magnitude endpoint estimate, and the console says so.
  const float endpoint = g_live.v_rest - 7.2f;
  g_live.cca_est = (!isnan(g_live.r_int) && g_live.r_int > 0.0001f && endpoint > 0.0f)
                     ? (uint16_t)fminf(65535.0f, endpoint / g_live.r_int)
                     : 0;

  crash::samplerPhase(crash::SP_CrankTemp);
  // ⚠️ THE CACHED MEDIAN, NOT A FRESH READ (0.34.0, TEM-3). This was a blocking
  // readCelsius() on the sampler task, so one garbage transfer - the field's
  // 41.25 C - went straight into whichever crank read it, and a wedged bus
  // blocked the sampler under the watchdog. Now it is the value poll() publishes
  // to every consumer (median of the last 3 good reads), and TEMP_VALID needs
  // it finite, in range, not held stuck (0.33.0: a frozen 19.625 C went out on
  // every crank of a 55 h freeze flagged valid) and no more than
  // tempstuck::kStampMaxAgeMs (5 s) old. This changes the crank temperature
  // source, so cranks from 0.34.0 on are capture revision 4 (plan section 4.3).
  const float    t     = TempSense.cachedCelsius();
  const uint32_t t_age = TempSense.cachedAgeMs();
  if (tempstuck::stampable(t, TempSense.stuck(), t_age)) {
    g_live.temp_c = t;
    g_live.flags |= kCflagTempValid;
  }

  // ⚠️ THE 0.34.0 STAMPS, LAST, SO NOTHING ABOVE CAN OVERWRITE THEM (plan 4.1,
  // B4.7). Bits 7-15 of the flags: REST_8H, the capture revision and the
  // lost-sample class (CrankRecord.h). REST_8H needs a synced clock, a known
  // engine-run reference (latched at the trigger: the latest evidence before
  // this start, and the end of the last record kept) and 8 h between them
  // after the clock's residual since the last sync is taken off. Unknown is
  // clear, never set: the app reads a set bit as a rested start.
  {
    const uint32_t sinceSync = clk::secondsSinceSync();
    const bool synced = clk::confidence() != clk::Confidence::Never;
    const bool r8 = crank::rest8h(g_live.epoch_s, g_rest_ref_at_trigger,
                                  synced, soc::clockAllowanceS(sinceSync));
    g_live.flags = stampFlags(g_live.flags, r8, kCaptureRev, g_live.lost_samples);
    // This record is now engine evidence for the next one (a re-crank seconds
    // later is a restart), moved later by the clock residual like every stamp.
    // ⚠️ ONLY ON A CLOCK SYNCED THIS BOOT: an epoch on the restored floor clock
    // is hours early (crank::engineEvidenceEpoch), so it is 0 (unknown) instead.
    const uint32_t endEp = crank::engineEvidenceEpoch(synced, g_live.epoch_s);
    g_last_crank_end = endEp ? endEp + soc::clockAllowanceReadS(sinceSync) : 0u;
  }

  // Flash FIRST, RAM second. A deep crank can brown the board out moments
  // after the event, and the record of it is exactly what must not be lost to
  // the thing it recorded.
  crash::samplerPhase(crash::SP_SaveCrank);
  Store.saveCrank(g_live);
  crash::samplerPhase(crash::SP_FinishCrank);
  // The deepest this task's 4 KB stack goes is that save - LittleFS through the
  // VFS and newlib's stdio. Say what was left, so the margin is measured on the
  // board rather than estimated (ESP-IDF reports the high-water mark in bytes).
  LOG("Sampler: stack headroom after the save", (uint32_t)uxTaskGetStackHighWaterMark(nullptr), "bytes");

  // Posted whether or not the flash write succeeded: the crank happened, and
  // its summary is complete in g_live either way. A second crank finishing
  // before loopTask collects the first overwrites it - the newest is the one
  // the estimator wants.
  portENTER_CRITICAL(&g_mux);
  g_crank_mail       = static_cast<const CrankMeta &>(g_live);
  g_crank_mail_ready = true;
  portEXIT_CRITICAL(&g_mux);

  g_cranks[g_crank_head] = static_cast<const CrankMeta &>(g_live);
  g_crank_head = (g_crank_head + 1) % kCrankCapacity;
  if (g_crank_used < kCrankCapacity) ++g_crank_used;

  LOG("CRANK #", g_live.seq, " Vrest", g_live.v_rest, "Vmin", g_live.v_min,
      "Ipeak", g_live.i_peak, "A  ", g_live.duration_ms, "ms  Rint",
      g_live.r_int * 1000.0f, "mOhm  points", g_live.points);
}

}  // namespace

static void samplerTask(void *) {
  for (;;) {
    // ⚠️ FED AT THE TOP OF EVERY PASS, AND HONESTLY SO. Both paths below yield -
    // vTaskDelay when parked, ulTaskNotifyTake with a 100 ms timeout when
    // running - so this task cannot reach here without having given the
    // scheduler a chance. A reset placed after a blocking call would be a
    // watchdog that only proves the blocking call returned.
    esp_task_wdt_reset();
    crash::samplerFed();   // the same feed, in RTC memory, for the watchdog ISR's verdict (CrashReport.h)
    crash::samplerPhase(crash::SP_Top);
    // The pass that just ended, from its wake to here (SamplerBudget.h).
    if (g_pass_start_us) {
      const uint32_t us = micros() - g_pass_start_us;
      portENTER_CRITICAL(&g_pass_mux);
      g_pass.add(us, g_pass_blocked);
      portEXIT_CRITICAL(&g_pass_mux);
      g_pass_start_us = 0;
    }
    // Honoured here, before the parked check, so a stopped sampler still
    // clears - and never mid-crank, so a record cannot be half in the ring.
    if (g_clear_request && !g_in_crank) {
      g_crank_used = 0;
      g_crank_head = 0;
      g_clear_request = false;
      // g_seq is deliberately NOT reset. It is the app's "is there anything
      // new" handle; restarting it at zero would make old records look new.
      LOG("Sampler: crank records cleared");
    }
    if (!g_want_run) {
      g_parked = true;
      crash::samplerPhase(crash::SP_Parked);
      vTaskDelay(pdMS_TO_TICKS(5));
      g_last_block_us = micros();
      continue;
    }
    g_parked = false;

    // ⚠️ THE BOUND (SamplerBudget.h). Never more than kMaxBusyUs on core 1 without
    // blocking: past it, give loopTask the core. The conversions missed meanwhile
    // are counted from the gap like any other loss.
    if (sbudget::overBudget(micros(), g_last_block_us)) {
      portENTER_CRITICAL(&g_pass_mux);
      ++g_pass.yields;
      portEXIT_CRITICAL(&g_pass_mux);
      vTaskDelay(sbudget::kYieldTicks);
      g_last_block_us = micros();
    }

    // Wait for DRDY. The timeout is generous - if the ADC stops converting we
    // want to notice, not spin.
    // The phase crumbs below are set at step boundaries - one store each, four
    // per conversion at most - never inside the arithmetic.
    crash::samplerPhase(crash::SP_WaitDrdy);
    const uint32_t wait_us = micros();
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)) == 0) { g_last_block_us = micros(); continue; }
    g_pass_start_us = micros();
    g_pass_blocked = sbudget::blocked(g_pass_start_us - wait_us);
    if (g_pass_blocked) g_last_block_us = g_pass_start_us;
    if (!g_want_run) continue;

    crash::samplerPhase(crash::SP_Sample);
    // A refused frame - a CRC failure, or the sampler-path reinit, which
    // returns false - restarts the guard's blanking: the conversions after a
    // reinit are the filter settling, not current (CurrentGuard.h). Only a
    // CRC failure's blanking counts toward CURRENT_REFUSED: the plan blanks
    // after a start or a re-init, and each CRC blanking is a ~1.2 ms hole.
    if (!AdcSense.sampleNoWait()) { ++g_dropped; g_guard.restartBlanking(AdcSense.lastFailWasCrc()); continue; }
    crash::samplerPhase(crash::SP_Accumulate);
    if (g_blank_request) { g_blank_request = false; g_guard.restartBlanking(false); }

    const float v = AdcSense.volts();
    const float a = AdcSense.amps();
    if (!isfinite(v) || !isfinite(a)) { ++g_dropped; g_guard.restartBlanking(true); continue; }
    // Full scale follows the calibrated shunt (1200 A at 100 uOhm).
    const float fs = iguard::fullScaleAmps(Calib.shuntOhms());

    const uint32_t now_us = micros();
    static uint32_t last_us = 0;
    const uint32_t dt_us = last_us ? (now_us - last_us) : 0;
    last_us = now_us;

    portENTER_CRITICAL(&g_mux);
    g_volts = v; g_amps = a;
    if (isnan(g_vmin) || v < g_vmin) g_vmin = v;
    if (isnan(g_vmax) || v > g_vmax) g_vmax = v;
    if (isnan(g_imin) || a < g_imin) g_imin = a;
    if (isnan(g_imax) || a > g_imax) g_imax = a;
    g_vsum += v;
    g_vsum_t += v; g_isum_t += a; ++g_n_t;
    // Coulomb counting: integrate over the ACTUAL interval, not the nominal
    // one. A dropped frame or a stalled task makes the two differ, and a
    // counter that assumes a fixed period silently under-reports charge
    // whenever the system is busy - which is exactly when current is largest.
    // ⚠️ THE SOC COUNTER TAKES ONLY WHAT THE CURRENT GUARD ACCEPTS (0.34.0,
    // B4.7). A rail, a negative rail with no voltage collapse, a charge the
    // battery could not accept, or a conversion still inside the blanking goes
    // to the refused side WITH ITS SECONDS, so main.cpp neither counts it nor
    // fills its time with the accepted mean. g_net_as is unchanged.
    {
      const bool usable = dt_us > 0 && dt_us < 100000u;
      const double dt_s = usable ? dt_us * 1e-6 : 0.0;
      if (usable) g_net_as += (double)a * dt_s;
      g_guard.add(v, a, fs, dt_s);
    }
    ++g_samples;
    portEXIT_CRITICAL(&g_mux);

    // ---- conversions that never arrived, on EVERY pass ---------------------
    // ⚠️ BEFORE THE BUCKET BELOW CAN CLOSE, AND NOT ONLY WHILE RECORDING. The
    // gap ending at this conversion belongs to this conversion's bucket - the
    // trigger conversion's included - and the record will open with the
    // pre-trigger history, where every real crank's trough has been. Counting
    // only inside the crank missed a stall over the trough entirely.
    // A part back at OSR 1024 reads as no losses at all: see RateWatch. A reinit
    // is the filter settling, blanked as sampleNoWait's own reinit is.
    // Noted only: the CLOCK read happens on loopTask (g_rate_suspect, above).
    if (g_rate_watch.note(dt_us)) g_rate_suspect = true;

    if (g_in_crank)
      g_lost_this_crank = addLost(g_lost_this_crank, lostConversions(dt_us));
    else
      g_pre_loss.addGap(dt_us);

    // Two trackers of the same signal. Fast follows in ~80 ms; rest takes ~3 s
    // and is frozen during a crank so the dip cannot drag the reference down
    // with it.
    if (isnan(g_v_fast)) g_v_fast = v;
    else g_v_fast += (v - g_v_fast) * kFastAlpha;
    if (isnan(g_v_rest)) { g_v_rest = v; g_rest_quiet_since_ms = millis(); }
    // ~3 s, stepped once per 256 us point (kBucketSampInit is 2): a per-conversion
    // alpha of half this would double the float dead band to ~11 mV at 12 V, and
    // this is the fallback v_rest. The bucket width only moves during a crank.
    else if (!g_in_crank && g_bucket_fill == 0) g_v_rest += (v - g_v_rest) * 0.000085f;

    // ---- bucket accumulation, whether or not a crank is running -------------
    // ⚠️ THIS USED TO LIVE INSIDE THE in-crank BRANCH, which is why the record
    // could only ever begin at the trigger - and the trigger is ~80 ms late by
    // construction. Running it always costs one comparison per sample and keeps
    // kPreBuckets of history ready for the next crank.
    if (isnan(g_bucket_vmin) || v < g_bucket_vmin) { g_bucket_vmin = v; g_bucket_i = a; }
    // Counted, not timed - see kBucketSampInit. A conversion is 128 us, so this
    // closes on an exact boundary instead of the first sample past one.
    if (++g_bucket_fill >= g_bucket_samp) {
      g_bucket_fill = 0;
      closeBucket();
    }

    // ---- crank state machine ------------------------------------------------
    if (!g_in_crank && !isnan(g_v_rest)) {
      const float dip = g_v_rest - v;
      if (dip > g_deepest_dip) { g_deepest_dip = dip; g_deepest_v = v; }
    }

    if (!g_in_crank) {
      // ⚠️ A LEVEL ALONE IS NOT A CRANK. Triggering purely on "below 11.0 V"
      // means a battery that RESTS below the threshold - a flat one, which is
      // precisely the battery this product is bought for - trips the moment the
      // board boots, never recovers above the release level, and records a
      // 2-second waveform of nothing every time the buckets fill. The event is
      // a sudden FALL, so require a real drop below the tracked rest voltage as
      // well as the absolute level.
      // The absolute test is now only a CEILING, there to say "the engine is not
      // already running" - you cannot crank a turning engine, and a 14 V
      // alternator rail with a big load switching on would otherwise look like
      // a fall. It is not trying to describe how deep a crank goes.
      const bool low  = v < Sampler.triggerVolts();
      const bool fell = !isnan(g_v_rest) && !isnan(g_v_fast) &&
                        (g_v_fast < g_v_rest - Sampler.dipVolts());
      if (low && fell) {
        g_in_crank        = true;
        g_crank_start_us  = now_us;
        g_above_since_ms  = 0;
        memset(&g_live, 0, sizeof(g_live));
        // The history comes first, so the record opens before the event did.
        // g_bucket_samp is NOT reset here - it is reset when a record is
        // finished, so the pre-ring and the record share one width.
        seedFromPreRing();
        // The pre-trigger history is the record's own evidence of what the
        // terminal was doing, and it is already sitting in g_live.wave. Prefer
        // it to the filter; fall back only when there is not enough of it.
        // See restFromPreWindow in RestWindow.h for why this changed.
        g_pre_rest_amps = NAN;
        {
          const float pre = restFromPreWindow(g_live.wave, g_pre_points, &g_pre_rest_amps);
          g_live.v_rest = isfinite(pre) ? pre : (isnan(g_v_rest) ? v : g_v_rest);
        }
        g_live.v_min  = v;
        g_live.v_max  = v;
        g_live.i_peak = a;
        g_live.i_max  = a;
        g_live.i_at_vmin = a;
        // ⚠️ THE TIMES ARE CLEARED HERE, BEFORE THE PRE-TRIGGER SCAN, AND THE
        // ORDER IS THE WHOLE POINT. These four lines sat AFTER the loop below
        // and wiped the timestamps it had just worked out - so the scan found
        // the true minimum in the history, recorded when it happened, and then
        // had the answer overwritten with 0 two lines later. It is the second
        // independent cause of the same symptom Chris saw (t_vmin_ms,0); fixing
        // the integer division in the loop was necessary and, on its own,
        // changed nothing at all.
        g_live.t_vmin_ms    = 0;
        g_live.t_ipeak_ms   = 0;
        g_live.t_recover_ms = 0;
        g_live.t_catch_ms   = 0;
        // ⚠️ THE FALL BEGINS BEFORE THE TRIGGER DOES, SO THE EXTREMES HAVE TO
        // LOOK BACK. The detector needs ~80 ms of fall to fire and the ring
        // holds 250 ms, so the deepest point of a short sharp dip can already
        // be in the history that seedFromPreRing just copied in. Initialising
        // from the trigger sample alone reported the voltage at the moment we
        // noticed as the minimum of an event that had been under way for a
        // tenth of a second. (crank::scanPreTrigger multiplies before it
        // divides: `(k - pre) * (bucketUs()/1000)` was integer division on a
        // 256 us bucket and stamped every pre-trigger time 0 ms.)
        //
        // ⚠️ THE CLIP FLAG IS CLEARED BEFORE THE SCAN, NOT AFTER IT (0.34.0,
        // B4.7 SOH-2). It was reset here, after the loop - and the peak draw of
        // a real start is in this history, so a clipped inrush could never be
        // flagged. The scan now judges each stored point against 0.98 of the
        // clip in amps (the history is buckets, not raw counts).
        g_clipped_this_crank = false;
        crank::scanPreTrigger(g_live.wave, g_pre_points, bucketUs(),
                              crank::kPreClipFrac * fs, &g_live, &g_clipped_this_crank);
        // REST_8H's reference, latched NOW: main.cpp moves its own on to this
        // start within a pass or two, and the start is not a rest before itself.
        {
          const uint32_t ref = g_engine_ref;
          g_rest_ref_at_trigger = (ref == 0u) ? 0u : (g_last_crank_end > ref ? g_last_crank_end : ref);
        }
        g_live.temp_c = NAN;
        g_live.r_int  = NAN;
        // Every loss inside the history just copied into the record, plus the
        // trigger pass's own gap - see PreLossRing.
        g_lost_this_crank = g_pre_loss.seed(g_pre_points);
        g_catch_armed = false;
        g_crank_len_ms = 0;
        portENTER_CRITICAL(&g_mux);
        g_deferred.trig = true;
        g_deferred.trig_v = v;
        g_deferred.trig_rest = g_live.v_rest;
        portEXIT_CRITICAL(&g_mux);
      } else if (!isnan(g_v_rest) && (g_v_rest - v) > 0.3f) {
        // A NEAR MISS, reported once every few seconds so a real crank that
        // failed to trip the detector says so with the numbers needed to fix
        // it, instead of looking identical to nothing having happened.
        const uint32_t ms = millis();
        if (ms - g_last_miss_ms > 3000) {
          g_last_miss_ms = ms;
          portENTER_CRITICAL(&g_mux);
          g_deferred.miss = true;
          g_deferred.miss_low = low;
          g_deferred.miss_fell = fell;
          g_deferred.miss_v = v;
          g_deferred.miss_rest = g_v_rest;
          g_deferred.miss_fast = g_v_fast;
          portEXIT_CRITICAL(&g_mux);
        }
      }
    } else {
      // Each extreme stamps the time it was set. Taken here, at 7812 SPS, not
      // read back off the stored waveform buckets - see CrankMeta.
      const uint32_t since_ms = (now_us - g_crank_start_us) / 1000u;
      g_crank_len_ms = since_ms;

      if (v < g_live.v_min) {
        g_live.v_min      = v;
        g_live.i_at_vmin  = a;              // SAME conversion - see finishCrank
        g_live.t_vmin_ms  = (int32_t)since_ms;
      }
      if (v > g_live.v_max)    g_live.v_max = v;
      if (a < g_live.i_peak) { g_live.i_peak = a; g_live.t_ipeak_ms = (int32_t)since_ms; }
      if (a > g_live.i_max)    g_live.i_max = a;

      // The engine catching: current crosses from a real draw to a real charge.
      if (!g_catch_armed && a < -kCatchFromA) g_catch_armed = true;
      if (g_catch_armed && g_live.t_catch_ms == 0 && a > kCatchAmps)
        g_live.t_catch_ms = (int32_t)since_ms;

      // First return to within the recovery band of rest. The state machine
      // needs this held for 500 ms before it closes the record; the RECORD
      // wants the moment it was first reached, which is the number a human
      // means by "how long did it take to come back".
      // ⚠️ ONLY ONCE THE VOLTAGE HAS ACTUALLY FALLEN. This had no arming
      // condition, so on a shallow crank whose very first samples were already
      // back inside the band it latched at 0 ms and the summary reported a
      // crank that recovered before it started.
      if (g_live.v_min < (g_v_rest - kRecoverBandV) &&
          g_live.t_recover_ms == 0 && !isnan(g_v_rest) &&
          v > (g_v_rest - kRecoverBandV))
        g_live.t_recover_ms = (int32_t)since_ms;

      // Saturate: a uint16_t wraps after 8.4 s at 7812 SPS, and a 20-second
      // no-start would report a few hundred samples - which reads as a trivial
      // event rather than the worst one the battery has had.
      if (g_live.sample_count < 65535) ++g_live.sample_count;
      const int32_t raw_i = AdcSense.rawCurrentCounts();
      if (raw_i >= crank::kAdcClipCounts || raw_i <= -crank::kAdcClipCounts)
        g_clipped_this_crank = true;

      const uint32_t ms = millis();
      // Recovered = back to within 0.4 V of where it was before the dip. A
      // fixed 12.0 V would never be reached by a battery that was resting at
      // 11.6, so the record would only ever close by running out of buckets.
      const float back = isnan(g_v_rest) ? 12.0f : (g_v_rest - kRecoverBandV);
      if (v > back) {
        if (g_above_since_ms == 0) g_above_since_ms = ms;
      } else {
        g_above_since_ms = 0;
      }
      const bool recovered = g_above_since_ms && (ms - g_above_since_ms >= 500);
      // ⚠️ "THE BUFFER IS FULL" IS NO LONGER A REASON TO STOP, AND LEAVING IT
      // HERE MADE compressWave() DEAD CODE. closeBucket() halves the resolution
      // when g_bucket reaches kWaveformPoints - but it only tests that on
      // ENTRY, and this ran in the SAME sample iteration immediately after
      // closeBucket had incremented the count. So the record always closed on
      // the very sample that would have triggered the first compression: the
      // window was one bufferful and never doubled, and because
      // never_recovered keys on the same condition, every crank longer than
      // that was also stamped NO_START. On the 1 ms buckets this ships with,
      // that is a 1.02 s ceiling - Chris's crank catches at 1.064 s, so it
      // would have been truncated 24 ms before the engine started and then
      // reported as a failure to start.
      //
      // The bound is now TIME, and compression carries the window to it.
      const bool too_long = g_crank_len_ms >= kMaxCrankMs;
      if (recovered || too_long) {
        // ⚠️ finishCrank() FIRST, THEN CLEAR THE FLAG. closeBucket() routes on
        // g_in_crank, and finishCrank starts by calling it to flush the partial
        // bucket in progress. Clearing the flag first sent that last bucket -
        // part of THIS crank - into the pre-trigger ring instead of the record,
        // so every crank lost its final point and the next record opened with a
        // stray sample from the previous event in its history.
        finishCrank();
        crash::samplerPhase(crash::SP_Accumulate);   // finishCrank leaves its own phase; the rest of this conversion is accumulate
        g_in_crank = false;
        // Back to the finest width for the next event, and drop the history
        // that belongs to this one - it is already in the record, and carrying
        // it forward would put the tail of one crank in front of the next.
        g_bucket_samp = kBucketSampInit;
        g_bucket_fill = 0;
        g_pre_used   = 0;
        g_pre_head   = 0;
        g_pre_points = 0;
        g_pre_loss.reset();   // the losses go with the history they belong to
        // The rest tracker starts converging again from here, so the next
        // crank's REST_UNCERTAIN is timed from this moment.
        g_rest_quiet_since_ms = millis();
      }
    }
  }
}

bool SamplerClass::begin() {
  if (g_task) return true;

  // ⚠️ SEED THE SEQUENCE BEFORE THE ADC GATE, NOT AFTER IT. This sat below the
  // early return, so a board that booted with the ADC offline reported
  // crankCount 0 while holding real records on flash. That number is the app's
  // ONLY signal that there is anything to fetch - it compares the device's
  // counter against its own highest seq - so the phone saw 0, concluded there
  // was nothing new, and never downloaded the crank sitting on the board. The
  // console said "recorded since boot: 0 ... on flash: 1" and the two were both
  // right, which is what made it hard to see.
  // ⚠️ THE HIGHER OF THE TWO RINGS, NOT THE WAVEFORM RING ALONE (W2-019).
  // saveCrank writes the 96-byte summary FIRST and the 32.9 KB waveform
  // second, so a reset between the two leaves the summary ring one seq ahead
  // of the waveform ring. Seeding from the waveform ring alone then handed the
  // next start a seq the summary ring already holds - the collision the seed
  // exists to prevent, moved to the first boot after a torn save.
  {
    const uint32_t wave = Store.highestCrankSeq();
    const uint32_t meta = Store.highestMetaSeq();
    g_seq = wave > meta ? wave : meta;
    if (g_seq) {
      char v[112];
      snprintf(v, sizeof(v), "crank numbering continues from #%lu (waveform ring %lu, summary ring %lu)",
               (unsigned long)g_seq, (unsigned long)wave, (unsigned long)meta);
      LOG.field("sampler", v);
    }
  }

  if (!AdcSense.isOnline()) {
    LOG("Sampler: ADC offline - not starting. Fix the ADC, then reboot.");
    LOG("         Stored cranks are still readable and still reported to the app.");
    return false;
  }
  // Core 1: the BLE stack runs on core 0, and a radio that stalls the sampler
  // would put gaps in the one recording that must be continuous.
  const BaseType_t ok = xTaskCreatePinnedToCore(
      samplerTask, "sampler", 4096, nullptr, 5, &g_task, 1);
  if (ok != pdPASS) { LOG("Sampler: could not create the task"); return false; }

  // ⚠️ THE SAMPLER IS THE TASK MOST WORTH WATCHING. finishCrank() runs here, and
  // it writes 32.9 KB to LittleFS and does a blocking I2C read - so a flash or
  // bus fault hangs the highest-priority task on the core that also runs
  // loop(), while Bluedroid keeps advertising from core 0. That is a board
  // which looks alive over BLE and answers nothing.
  esp_task_wdt_add(g_task);
  crash::samplerSubscribed(true);   // the ISR blames a stale sampler stamp only while it is watched

  // ⚠️ Take the pin FROM THE DRIVER, never a literal. A hardcoded 4 here would
  // keep compiling after somebody moved DRDY in main.cpp, and the interrupt
  // would attach to whatever now lives on GPIO4 - so the sampler would either
  // never fire or fire on someone else's signal. This project has already lost
  // days to exactly that class of silent mismatch.
  attachInterrupt(digitalPinToInterrupt(AdcSense.drdyPin()), drdyIsr, FALLING);
  // ⚠️ SEED THE SEQUENCE FROM FLASH. g_seq started at 0 every boot, so the
  // second power cycle handed out seq 1, 2, 3 again for entirely different
  // events. The app fetches with listCranks(sinceSeq) and holds records by
  // seq, so after a reboot every new crank looks older than what the phone
  // already has: nothing is fetched, real events are stranded on the device,
  // and any record that IS pulled collides with a different crank under the
  // same id. A monitor that silently loses the events it was fitted to catch
  // is worse than one that never recorded them.

  resetWindow();
  start();
  LOG.field("sampler", "running at ~7812 SPS on core 1, DRDY interrupt on GPIO",
            AdcSense.drdyPin());
  return true;
}

void SamplerClass::stop() {
  if (!running_) return;
  g_want_run = false;
  running_   = false;
  // ⚠️ UNSUBSCRIBE BEFORE THE TASK PARKS. A parked task still loops and still
  // feeds, so this is not strictly required - but the console's selfTest drives
  // the ADC from loop() while the sampler is stopped, and leaving a subscribed
  // task in a tight park makes the watchdog's account of who is alive harder to
  // read rather than easier.
  esp_task_wdt_delete(g_task);
  crash::samplerSubscribed(false);
  // Wait for the task to actually park before handing the bus over. Returning
  // early would let a diagnostic drive SPI while the sampler is mid-frame.
  for (uint8_t i = 0; i < 50 && !g_parked; ++i) delay(2);
}

void SamplerClass::start() {
  // WARNING: RE-SUBSCRIBE. stop() calls esp_task_wdt_delete(g_task) and the
  // only esp_task_wdt_add was in begin(), which early-returns once the task
  // exists - so after ONE stop/start cycle the highest-priority task on core 1,
  // the one that runs finishCrank and writes 32.9 KB to LittleFS, was
  // permanently unwatched until the next reboot. Four stop/start pairs exist,
  // all in Console::dispatch. The task kept calling esp_task_wdt_reset() while
  // unsubscribed, which IDF answers ESP_ERR_NOT_FOUND - silently.
  // A second add on an already-subscribed task returns ESP_ERR_INVALID_ARG and
  // changes nothing, so this is safe to call unconditionally.
  if (g_task) esp_task_wdt_add(g_task);
  crash::samplerSubscribed(true);
  g_blank_request = true;   // the first conversions after a start are the filter settling (CurrentGuard.h)
  g_want_run = true;
  running_   = true;
}

Aggregates SamplerClass::snapshot() const {
  Aggregates a{};
  portENTER_CRITICAL(&g_mux);
  a.volts = g_volts; a.amps = g_amps;
  a.v_min = g_vmin;  a.v_max = g_vmax;
  a.i_min = g_imin;  a.i_max = g_imax;
  a.v_mean  = g_samples ? (float)(g_vsum / g_samples) : NAN;
  a.net_as  = g_net_as;
  a.samples = g_samples;
  a.dropped = g_dropped;
  portEXIT_CRITICAL(&g_mux);
  a.cranking = g_in_crank;
  return a;
}

void SamplerClass::intervalMean(float *volts, float *amps, uint32_t *n) {
  portENTER_CRITICAL(&g_mux);
  const uint32_t c = g_n_t;
  const double sv = g_vsum_t, si = g_isum_t;
  g_vsum_t = 0.0; g_isum_t = 0.0; g_n_t = 0;
  portEXIT_CRITICAL(&g_mux);
  if (n) *n = c;
  // No samples since the last call means the sampler is stopped or the ADC has
  // stopped converting. Report the last known value rather than zero, which
  // would look like a reading of nothing rather than an absence of readings.
  if (volts) *volts = c ? (float)(sv / c) : g_volts;
  if (amps)  *amps  = c ? (float)(si / c) : g_amps;
}

void SamplerClass::chargeInterval(double *amp_seconds, double *seconds,
                                  double *refused_as, double *refused_s) {
  portENTER_CRITICAL(&g_mux);
  const double as = g_guard.acceptedAs, sec = g_guard.acceptedS;
  const double ras = g_guard.refusedAs, rs = g_guard.refusedS;
  g_last_blanked_as = g_guard.blankedAs; g_last_blanked_s = g_guard.blankedS;
  g_guard.drain();
  portEXIT_CRITICAL(&g_mux);
  if (amp_seconds) *amp_seconds = as;
  if (seconds)     *seconds     = sec;
  if (refused_as)  *refused_as  = ras;
  if (refused_s)   *refused_s   = rs;
}

void SamplerClass::lastBlanked(double *amp_seconds, double *seconds) const {
  if (amp_seconds) *amp_seconds = g_last_blanked_as;
  if (seconds)     *seconds     = g_last_blanked_s;
}

void SamplerClass::guardCounts(uint32_t out[5]) const {
  portENTER_CRITICAL(&g_mux);
  for (int i = 0; i < 5; ++i) out[i] = g_guard.counts[i];
  portEXIT_CRITICAL(&g_mux);
}

void SamplerClass::setRestReference(uint32_t epoch) { g_engine_ref = epoch; }

float SamplerClass::deepestDipV() const { return g_deepest_dip; }
float SamplerClass::restVolts()   const { return g_v_rest; }

void SamplerClass::resetWindow() {
  g_deepest_dip = 0.0f; g_deepest_v = NAN;
  portENTER_CRITICAL(&g_mux);
  g_vmin = g_vmax = g_imin = g_imax = NAN;
  g_vsum = 0.0; g_samples = 0; g_dropped = 0;
  portEXIT_CRITICAL(&g_mux);
}

void SamplerClass::anchorCoulomb(double amp_seconds) {
  portENTER_CRITICAL(&g_mux);
  g_net_as = amp_seconds;
  portEXIT_CRITICAL(&g_mux);
}

// ⚠️ These were a member that nothing ever incremented, so crankCount() always
// returned 0 - telemetry told the app there had never been a crank, whatever
// the board had actually recorded, and the app had no reason to fetch one.
uint16_t SamplerClass::crankCount() const { return (uint16_t)g_seq; }
uint32_t SamplerClass::lastSeq() const { return g_seq; }
uint8_t  SamplerClass::cranksStored() const { return g_crank_used; }

bool SamplerClass::takeRateSuspect() {
  const bool s = g_rate_suspect;
  g_rate_suspect = false;
  return s;
}

void SamplerClass::printDeferredLog() {
  DeferredLog d;
  portENTER_CRITICAL(&g_mux);
  d = g_deferred;
  g_deferred.miss = false;
  g_deferred.trig = false;
  portEXIT_CRITICAL(&g_mux);
  if (d.miss) {
    LOG("CRANK MISSED: dipped to", d.miss_v, "V from a rest of", d.miss_rest,
        "V - a drop of", d.miss_rest - d.miss_v, "V");
    LOG("  fast average", d.miss_fast, "V vs rest", d.miss_rest,
        "V - needs a gap over", dipVolts(), "V");
    if (!d.miss_low)  LOG("  the CEILING test failed: above", triggerVolts(),
                          "V, so this looks like a running engine, not a crank.");
    if (!d.miss_fell) LOG("  the FALL was too small or too slow. Try: crank dip",
                          (float)((d.miss_rest - d.miss_fast) * 0.7f));
  }
  if (d.trig) LOG("CRANK: triggered at", d.trig_v, "V (rest", d.trig_rest, "V)");
}

bool SamplerClass::takeFinishedCrank(CrankMeta *out) {
  if (!out) return false;
  bool got = false;
  portENTER_CRITICAL(&g_mux);
  if (g_crank_mail_ready) {
    *out = g_crank_mail;            // 96 bytes - short enough for a spinlock
    g_crank_mail_ready = false;
    got = true;
  }
  portEXIT_CRITICAL(&g_mux);
  return got;
}

const CrankMeta *SamplerClass::crank(uint8_t i) const {
  if (i >= g_crank_used) return nullptr;
  const uint8_t slot = (uint8_t)((g_crank_head + kCrankCapacity - 1 - i) % kCrankCapacity);
  return &g_cranks[slot];
}

void SamplerClass::clearCranks() {
  // No task means nothing else ever writes the ring (begin() refused with the
  // ADC offline), so clearing here races nobody - and a request would wait for
  // a task that will never run.
  if (!g_task) {
    g_crank_used = 0;
    g_crank_head = 0;
    LOG("Sampler: crank records cleared");
    return;
  }
  g_clear_request = true;   // samplerTask clears, between cranks - see g_clear_request
}

bool SamplerClass::inCrank() const { return g_in_crank; }

void SamplerClass::setTrigger(float v_trigger, float v_release, uint32_t hold_ms) {
  v_trigger_ = v_trigger;
  v_release_ = v_release;
  hold_ms_   = hold_ms;
  LOG("Sampler: crank ceiling", v_trigger_, "V (above this, the engine is"
      " already running)");
}

void SamplerClass::setDipVolts(float v) {
  dip_v_ = v;
  LOG("Sampler: a crank is now a fall of more than", dip_v_,
      "V of the 80 ms average below the 3 s average");
}

void SamplerClass::forceOcv() {
  // Snap the 3 s tracker onto the present reading instead of waiting it out.
  // The quiet clock is NOT restarted: the value is now current but it has had
  // no settling time at all, so the next crank is honestly REST_UNCERTAIN.
  portENTER_CRITICAL(&g_mux);
  const float v = g_volts;
  portEXIT_CRITICAL(&g_mux);
  if (isfinite(v)) {
    g_v_rest = v;
    g_v_fast = v;
    g_rest_quiet_since_ms = millis();
    LOG("Sampler: rest voltage re-anchored to", v, "V");
  } else {
    LOG("Sampler: no finite reading yet - rest voltage left alone");
  }
}

void SamplerClass::setSocAnchorPermille(uint16_t permille) {
  soc_anchor_permille_ = permille;
  LOG("Sampler: SoC anchor recorded at", permille,
      "permille (nothing computes SoC yet - this is stored, not applied)");
}

void SamplerClass::printStatus() const {
  const Aggregates a = snapshot();
  LOG(kRule);
  LOG("Sampler:", running_ ? "running" : "STOPPED",
      " samples", a.samples, " dropped", a.dropped,
      a.cranking ? " *** CRANK IN PROGRESS ***" : "");
  LOG("  now     V", a.volts, "  I", a.amps, "A");
  LOG("  window  Vmin", a.v_min, " Vmax", a.v_max, " Vmean", a.v_mean);
  LOG("          Imin", a.i_min, " Imax", a.i_max);
  LOG("  charge  ", (float)(a.net_as / 3600.0), "Ah since anchored  (rest V",
      g_v_rest, ")");
  LOG("  cranks", g_seq, "recorded,", g_crank_used, "held of", kCrankCapacity);
  {
    // Since the last `sampler`: what a pass costs against the conversion period.
    sbudget::PassStats p;
    portENTER_CRITICAL(&g_pass_mux);
    p = g_pass;
    g_pass = sbudget::PassStats();
    portEXIT_CRITICAL(&g_pass_mux);
    LOG("  pass    mean", p.meanUs(), "us, max", p.maxUs, "us (period", kAdcPeriodUs, "us) over", p.passes,
        "passes;", p.unblocked, "never blocked;", p.yields, "yields to loopTask");
  }
  LOG("  rest", g_v_rest, "V   fast", g_v_fast, "V   gap",
      (isnan(g_v_rest) || isnan(g_v_fast)) ? 0.0f : (g_v_rest - g_v_fast), "V");
  LOG("  fires when the gap exceeds", dip_v_, "V and voltage is under",
      v_trigger_, "V");
  if (g_deepest_dip > 0.05f)
    LOG("  deepest dip since reset:", g_deepest_dip, "V, down to", g_deepest_v,
        "V -", (g_deepest_dip > 0.8f ? "deep enough" : "TOO SHALLOW to trigger"));
  else
    LOG("  no dip seen since reset - nothing has loaded this battery");
  LOG(kRule);
}

namespace {
// The phase summary. ⚠️ EVERY NUMBER HERE IS FROM THE FULL-RATE PASS, NOT FROM
// wave[] - once a long crank has compressed, the stored waveform is buckets of
// several conversions that preserve the voltage MINIMUM (8 ms on old records),
// so re-deriving Vmax or a transition time from it would quantise a 16 ms
// inrush to the bucket and report a bucket's extreme as a sample's. A record
// migrated from an older layout has no such measurements and says so rather
// than showing a derived number in the same column.
void printCrankPhases(const CrankMeta *c) {
  char b[104];
  LOG("  --- summary ---------------------------------------------------");

  const float sag = c->v_rest - c->v_min;
  snprintf(b, sizeof(b), "  voltage   rest %.3f V   min %.3f V   sag %.3f V (%.1f%%)",
           c->v_rest, c->v_min, sag,
           (c->v_rest > 0.01f) ? (sag / c->v_rest * 100.0f) : 0.0f);
  LOG(b);
  if (isfinite(c->v_max)) {
    snprintf(b, sizeof(b), "            max  %.3f V%s", c->v_max,
             (c->v_max > c->v_rest + 0.5f) ? "   (alternator, after the catch)" : "");
    LOG(b);
  } else {
    LOG("            max  not recorded - this record predates the summary fields");
  }

  snprintf(b, sizeof(b), "  current   peak draw %.1f A", c->i_peak);
  LOG(b);
  if (isfinite(c->i_max)) {
    snprintf(b, sizeof(b), "            peak charge %.1f A", c->i_max);
    LOG(b);
  } else {
    LOG("            peak charge not recorded");
  }
  if (c->flags & kCflagCurrentClipped)
    LOG("            ! CLIPPED - the peak draw is a lower bound, not a measurement");

  // Times. 0 means the event never happened, which is different from "at 0 ms"
  // - only t_vmin_ms can legitimately be 0, and only if the very first sample
  // was the minimum.
  // WARNING: %ld AND (long), BECAUSE THESE FOUR ARE int32_t AND ARE NORMALLY
  // NEGATIVE. Sampler.h says so in capitals - the dip starts BEFORE the trigger
  // does, because the detector is ~80 ms late by construction and the inrush is
  // over in ~16 ms. Printed as unsigned they wrapped to about 4.29e9 ms, and
  // printCrankCsv 160 lines below has always had it right, so `crank dump` has
  // been showing a wrong summary above a correct CSV. Measured on every crank
  // this project has ever recorded: t_vmin_ms of -4, -3, -6, -4, -4, -5, -4, -3
  // and t_ipeak_ms of -4, -3, -7, -5, -4, -5, -4, -3 on Luke's board alone.
  //
  // The GUARD also changes: four legitimately-zero times are not "not
  // recorded", they are four zeros. bucket_us is the discriminator for a
  // modern record, which is what printCrankCsv already uses.
  if (c->bucket_us) {
    snprintf(b, sizeof(b), "  timing    voltage bottomed at %ld ms   peak draw at %ld ms",
             (long)c->t_vmin_ms, (long)c->t_ipeak_ms);
    LOG(b);
    if (c->t_recover_ms) {
      snprintf(b, sizeof(b), "            back within %.1f V of rest after %ld ms"
               "  (%ld ms of recovery)", kRecoverBandV,
               (long)c->t_recover_ms,
               (long)(c->t_recover_ms - c->t_vmin_ms));
      LOG(b);
    } else {
      LOG("            never came back within the recovery band while recording");
    }
    if (c->t_catch_ms) {
      snprintf(b, sizeof(b), "            engine caught at %lu ms - current reversed,"
               " alternator up", (unsigned long)c->t_catch_ms);
      LOG(b);
      snprintf(b, sizeof(b), "            cranked for %lu ms before it caught",
               (unsigned long)c->t_catch_ms);
      LOG(b);
    } else {
      LOG("            no catch seen - current never reversed. The engine did NOT start.");
    }
  } else {
    LOG("  timing    not recorded - this record predates the summary fields");
  }

  snprintf(b, sizeof(b), "  total     %lu ms recorded, %u raw samples",
           (unsigned long)c->duration_ms, c->sample_count);
  LOG(b);

  if (isfinite(c->r_int)) {
    snprintf(b, sizeof(b), "  Rint      %.2f mOhm  = %.3f V / %.1f A (same conversion)",
             c->r_int * 1000.0f, c->v_rest - c->v_min, fabsf(c->i_at_vmin));
    LOG(b);
    if (c->cca_est) {
      snprintf(b, sizeof(b), "            ~%u A to reach 7.2 V at this temperature."
               " NOT a rated CCA (that is 30 s at -18 C).", c->cca_est);
      LOG(b);
    }
  }
  // 0.0 is a record older than the field; NAN is one that did not give enough
  // plateau. Neither is printed as a resistance.
  if (isfinite(c->r_plateau) && c->r_plateau > 0.0f) {
    snprintf(b, sizeof(b), "  Rplateau  %.2f mOhm  starter's draw 150-400 ms"
             " (second figure; SOH uses Rint)", c->r_plateau * 1000.0f);
    LOG(b);
  }
  if (c->flags & kCflagPreSignFix) {
    LOG("  ! CAPTURED BEFORE THE CURRENT-SIGN FIX. Discharge read positive, so");
    LOG("    i_peak measured the ALTERNATOR, not the starter - Rint and the");
    LOG("    endpoint estimate are withheld rather than shown wrong. The peak");
    LOG("    draw is in the waveform; the summary cannot recover it.");
  }
  // A 12 V battery that cannot hold 9.6 V under the starter is the standard
  // load-test failure, and it is the one line here a non-engineer can act on.
  if (c->v_min < 9.6f)
    LOG("  ! Vmin is below 9.6 V - the load-test floor a healthy 12 V battery holds"
        " while cranking.");
  LOG("  ---------------------------------------------------------------");
}
}  // namespace

void SamplerClass::printCrank(uint8_t i) const {
  // ⚠️ FLASH FIRST, AND THE ORDER MATTERS NOW. The RAM ring holds CrankMeta -
  // summaries with no waveform - so flash is the only source of a trace. RAM is
  // the fallback for a filesystem that did not mount, and the dump says so
  // instead of printing an empty CSV block.
  CrankRecord *from_flash = Store.scratch();   // shared heap buffer
  // ⚠️ nullptr HAS TWO MEANINGS AND THE OPERATOR NEEDS TO KNOW WHICH. The heap
  // could not give the 32.9 KB up - or a BLE waveform transfer HOLDS the one
  // buffer (W1-017: a dump typed during a download once spliced two cranks
  // into one trace). The first is a fault; the second is "come back in a few
  // seconds", and printing the summary without saying so reads as the record
  // having no waveform.
  if (!from_flash && Store.scratchBusy())
    LOG("  scratch busy with a BLE transfer - try again when the transfer ends"
        " (summary follows, waveform omitted)");
  const CrankMeta *c = nullptr;
  bool have_wave = false;
  if (from_flash && Store.loadCrank(i, from_flash)) { c = from_flash; have_wave = true; }
  else                                                c = crank(i);
  if (!c) { LOG("no crank record at index", i); return; }

  LOG(kRule);
  LOG("Crank #", c->seq, " at uptime", c->uptime_ms, "ms");
  LOG("  Vrest ", c->v_rest, "V   Vmin", c->v_min, "V   dip",
      c->v_rest - c->v_min, "V");
  LOG("  Ipeak ", c->i_peak, "A   duration", c->duration_ms, "ms");
  LOG("  Rint  ", c->r_int * 1000.0f, "mOhm   CCA est", c->cca_est, "A");
  if (c->flags & kCflagTempValid) LOG("  temp  ", c->temp_c, "degC");
  else                            LOG("  temp  not available for this record");
  if (c->flags & kCflagNoStart)        LOG("  ! NO START - the engine did not catch");
  if (c->flags & kCflagRestUncertain)  LOG("  ! rest voltage had not settled - Rint is soft");
  if (c->flags & kCflagCurrentClipped) LOG("  ! current CLIPPED - Ipeak is a lower bound");
  if (c->flags & kCflagSamplesLost)
    LOG("  ! LOST", c->lost_samples, "conversions in the span this record covers"
        " (pre-trigger history included) - the trace has a hole it does not"
        " show, and Vmin / Rint may miss the dip");
  LOG("  raw samples", c->sample_count, "  waveform points",
      have_wave ? c->points : 0);
  printCrankPhases(c);
  if (!have_wave) {
    if (Store.scratchBusy())
      LOG("  (summary only - scratch busy with a BLE transfer; the waveform is on flash)");
    else {
      LOG("  (summary only - this came from the RAM ring because the filesystem");
      LOG("   is not mounted or the scratch buffer could not be allocated, and the");
      LOG("   waveform lives only on flash)");
    }
    LOG(kRule);
    return;
  }
  const CrankRecord *full = from_flash;

  // Same markers printCsv uses, so this is a select-and-save rather than a
  // hand-trim. The temperature column is the record's own reading repeated -
  // the sensor is read once per crank, not per sample, and saying so in the
  // header is better than leaving a column the reader has to guess about.
  // A migrated record has no axis of its own; fall back to the old fixed width
  // and say so, rather than printing times computed from a zero.
  // Microseconds throughout, so a 1.024 ms bucket prints as 1.024 ms rather
  // than being rounded to 1 and quietly losing 2.4% across the trace.
  const uint32_t bucket_us = c->bucket_us ? c->bucket_us : 8192;
  if (!c->bucket_us)
    LOG("  (this record predates the stored time axis - assuming 8.192 ms"
        " buckets, no pre-trigger)");
  else {
    char hb[144];
    snprintf(hb, sizeof(hb), "  axis: %.3f ms per point (%u conversions), %u points"
             " before the trigger (%.0f ms of history)",
             bucket_us / 1000.0f, (unsigned)(bucket_us / kAdcPeriodUs),
             c->pre_points, c->pre_points * bucket_us / 1000.0f);
    LOG(hb);
  }
  LOG("---8<--- BEGIN CSV ---8<---");
  LOG("t_ms,volts,amps,temp_c");
  char tbuf[16];
  if (c->flags & kCflagTempValid) snprintf(tbuf, sizeof(tbuf), "%.2f", c->temp_c);
  else                            tbuf[0] = '\0';
  for (uint16_t n = 0; n < c->points; ++n) {
    char line[64];
    // Negative before the trigger. The record carries its own axis now, so this
    // no longer assumes one fixed bucket width for every crank ever taken.
    const float t_ms = ((long)n - (long)c->pre_points) * (bucket_us / 1000.0f);
    snprintf(line, sizeof(line), "%.3f,%.3f,%.2f,%s", t_ms,
             full->wave[n].v_mv / 1000.0f, full->wave[n].i_da / 10.0f, tbuf);
    LOG(line);
  }
  LOG("---8<--- END CSV ---8<---");
  LOG(kRule);
}

void SamplerClass::printCrankCsv() const {
  // One row per crank - the summary table, not the waveforms. This is what goes
  // into the report; 'crank dump <n>' is for plotting a single event.
  const uint8_t on_flash = (uint8_t)Store.crankCount();
  const uint8_t n = on_flash ? on_flash : cranksStored();
  if (!n) { LOG("no crank records yet"); return; }
  LOG(kRule);
  LOG("Copy everything between the markers into a .csv and open it in Excel.");
  LOG("---8<--- BEGIN CSV ---8<---");
  LOG("seq,epoch_s,uptime_ms,v_rest,v_min,v_max,dip_v,i_peak_a,i_max_a,"
      "t_vmin_ms,t_ipeak_ms,t_recover_ms,t_catch_ms,duration_ms,"
      "r_int_mohm,endpoint_a,temp_c,samples,no_start,rest_uncertain,clipped,"
      "pre_sign_fix,samples_lost,lost_samples,r_plateau_mohm");
  CrankMeta fb;                    // scalars only - see Store::loadCrankMeta
  for (uint8_t i = 0; i < n; ++i) {
    const CrankMeta *c = Store.loadCrankMeta(i, &fb) ? &fb : crank(i);
    if (!c) continue;
    char temp[16];
    if (c->flags & kCflagTempValid) snprintf(temp, sizeof(temp), "%.2f", c->temp_c);
    else                            temp[0] = '\0';
    char rint[16];
    if (isfinite(c->r_int)) snprintf(rint, sizeof(rint), "%.3f", c->r_int * 1000.0f);
    else                    rint[0] = '\0';
    // A field that was never measured is left EMPTY, not zero. Zero is a real
    // reading for every one of these, and a migrated record would otherwise
    // report a 0 ms inrush and a 0 V maximum as though they had been measured.
    char vmax[16], imax[16];
    if (isfinite(c->v_max)) snprintf(vmax, sizeof(vmax), "%.3f", c->v_max);
    else                    vmax[0] = '\0';
    if (isfinite(c->i_max)) snprintf(imax, sizeof(imax), "%.2f", c->i_max);
    else                    imax[0] = '\0';
    // ⚠️ THE TIMES AND i_peak NEED THE SAME BLANKING v_max AND r_int GET. A
    // migrated record carries 0 in all four times, and 0 ms is a LEGITIMATE
    // reading for t_vmin - so printing it puts a fabricated measurement in the
    // same column as a real one, which is exactly what the isfinite() guards
    // above exist to prevent. The times are blanked as a group because the
    // firmware that captured those records measured none of them.
    const bool has_times = c->bucket_us != 0;
    char tv[16], tp[16], tr[16], tc[16], ipk[16], cca[16];
    if (has_times) {
      snprintf(tv, sizeof(tv), "%ld", (long)c->t_vmin_ms);
      snprintf(tp, sizeof(tp), "%ld", (long)c->t_ipeak_ms);
      snprintf(tr, sizeof(tr), "%ld", (long)c->t_recover_ms);
      snprintf(tc, sizeof(tc), "%ld", (long)c->t_catch_ms);
    } else { tv[0] = tp[0] = tr[0] = tc[0] = '\0'; }
    // i_peak is NaN on a pre-sign-fix record - it measured the alternator.
    if (isfinite(c->i_peak)) snprintf(ipk, sizeof(ipk), "%.2f", c->i_peak);
    else                     ipk[0] = '\0';
    if (c->cca_est) snprintf(cca, sizeof(cca), "%u", c->cca_est);
    else            cca[0] = '\0';
    // Empty for 0.0 (older than the field) and NAN (not computable) alike.
    char rpl[16];
    if (isfinite(c->r_plateau) && c->r_plateau > 0.0f)
      snprintf(rpl, sizeof(rpl), "%.3f", c->r_plateau * 1000.0f);
    else rpl[0] = '\0';

    char line[320];
    snprintf(line, sizeof(line),
             "%lu,%lu,%lu,%.3f,%.3f,%s,%.3f,%s,%s,%s,%s,%s,%s,%lu,%s,%s,%s,%u,%d,%d,%d,%d,%d,%u,%s",
             (unsigned long)c->seq, (unsigned long)c->epoch_s,
             (unsigned long)c->uptime_ms, c->v_rest, c->v_min, vmax,
             c->v_rest - c->v_min, ipk, imax,
             tv, tp, tr, tc,
             (unsigned long)c->duration_ms,
             rint, cca, temp, c->sample_count,
             (c->flags & kCflagNoStart)        ? 1 : 0,
             (c->flags & kCflagRestUncertain)  ? 1 : 0,
             (c->flags & kCflagCurrentClipped) ? 1 : 0,
             (c->flags & kCflagPreSignFix)     ? 1 : 0,
             // ⚠️ APPENDED, so every earlier column keeps its position in a
             // spreadsheet built on the old header. lost_samples is 0 both for
             // "none lost" and for a record older than the count; samples_lost
             // is only ever 1 when the count was taken and was not zero.
             (c->flags & kCflagSamplesLost)    ? 1 : 0,
             (unsigned)c->lost_samples, rpl);
    LOG(line);
  }
  LOG("---8<--- END CSV ---8<---");
  LOG(kRule);
}
