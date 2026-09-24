// Sampler - continuous acquisition, aggregates and crank capture (see Sampler.h).

#include "Sampler.h"

#include <math.h>
#include <string.h>
#include <Log.h>

#include "AdcSense.h"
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
volatile uint32_t g_samples = 0, g_dropped = 0;

// ---- crank capture ---------------------------------------------------------
// ⚠️ NO FULL-RATE RING BUFFER, AND THAT IS DELIBERATE. Two seconds of both
// channels at 3906 SPS is 62 KB of RAM, and the app's contract only ever
// transports 256 points per crank. So the decimation happens ON THE WAY IN:
// each bucket keeps the LOWEST voltage it saw and the current from that same
// conversion. A mean would average the trough away, and the trough is the
// entire point of the record.
// ⚠️ NO LONGER A CONSTANT. The bucket starts at kBucketUsInit and DOUBLES each
// time the waveform fills, so the stored resolution is the finest the event's
// own length allows instead of one width chosen for the longest crank anybody
// might ever take. A 300 ms crank keeps 4 ms buckets; a 1.6 s crank ends up at
// 8 ms, which is what every crank used to get regardless.
uint32_t g_bucket_us = kBucketUsInit;

// The continuously-running pre-trigger history. See kPreBuckets in Sampler.h
// for why a record that begins when the detector fires begins too late.
WaveformPoint g_pre[kPreBuckets];
uint16_t g_pre_head = 0, g_pre_used = 0;
uint16_t g_pre_points = 0;    // how many of them ended up in the live record

CrankRecord g_cranks[kCrankCapacity];
uint8_t     g_crank_head = 0;             // next slot to write
uint8_t     g_crank_used = 0;

bool     g_in_crank      = false;
uint32_t g_crank_start_us = 0;
uint32_t g_bucket_start_us = 0;
uint16_t g_bucket = 0;
float    g_bucket_vmin = NAN;
float    g_bucket_i    = NAN;
uint32_t g_above_since_ms = 0;
CrankRecord g_live;                        // the one being filled
uint32_t    g_seq = 0;                     // monotonic crank sequence number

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
constexpr float kFastAlpha = 0.0032f;   // ~80 ms at 3906 SPS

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

// A crank that never recovered - it closed because the waveform buffer ran out
// rather than because the voltage came back - is an engine that did not catch.
constexpr uint32_t kLongCrankMs = 3000;

// Full scale for the ADC's signed 24-bit output. A reading pinned at the rail
// is a lower bound on the real current, not a measurement of it, and dV/dI
// computed from a clipped peak understates the internal resistance - which
// makes a tired battery look healthy, the one direction that matters.
constexpr int32_t kAdcClipCounts = 8380000;
bool g_clipped_this_crank = false;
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
  g_bucket      = n / 2;
  g_bucket_us  *= 2;
  g_pre_points /= 2;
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

void finishCrank() {
  closeBucket();
  g_live.points       = g_bucket;
  g_live.bucket_ms    = (uint16_t)(g_bucket_us / 1000u);
  g_live.pre_points   = g_pre_points;
  g_live.duration_ms  = (micros() - g_crank_start_us) / 1000u;
  g_live.uptime_ms    = millis();
  g_live.seq          = ++g_seq;
  g_live.flags       |= kCflagWaveformStored;

  // ⚠️ THE CRANK'S OWN TIME, TAKEN NOW - not at transfer. See CrankRecord.
  g_live.epoch_s      = Store.epochNow();

  // Closed by running out of buckets, or simply long: the starter kept turning
  // and the engine did not catch.
  const bool never_recovered = (g_bucket >= kWaveformPoints);
  if (never_recovered || g_live.duration_ms >= kLongCrankMs)
    g_live.flags |= kCflagNoStart;

  // The rest voltage this record is measured against is only as good as the
  // quiet that preceded it. A re-crank seconds after a failed attempt is the
  // case this exists for.
  if (g_rest_quiet_since_ms == 0 ||
      (millis() - g_rest_quiet_since_ms) < kRestSettleMs)
    g_live.flags |= kCflagRestUncertain;

  if (g_clipped_this_crank) g_live.flags |= kCflagCurrentClipped;

  // Internal resistance from SIMULTANEOUS samples - this is the measurement the
  // board's whole architecture exists for. dV/dI is only meaningful because V
  // and I come out of the same conversion of a two-channel simultaneous ADC; on
  // a voltage-only monitor, or one that muxes, the number is fiction.
  const float dv = g_live.v_rest - g_live.v_min;
  const float di = fabsf(g_live.i_peak);
  g_live.r_int = (di > 1.0f && dv > 0.0f) ? (dv / di) : NAN;

  // CCA estimate. Deliberately crude: the app recomputes it and prefers its
  // own (contract: "The app recomputes this too and prefers its own").
  g_live.cca_est = (!isnan(g_live.r_int) && g_live.r_int > 0.0001f)
                     ? (uint16_t)fminf(65535.0f, 0.9f / g_live.r_int)
                     : 0;

  const float t = TempSense.readCelsius();
  if (isfinite(t) && t > -45.0f && t < 130.0f) {
    g_live.temp_c = t;
    g_live.flags |= kCflagTempValid;
  }

  // Flash FIRST, RAM second. A deep crank can brown the board out moments
  // after the event, and the record of it is exactly what must not be lost to
  // the thing it recorded.
  Store.saveCrank(g_live);

  g_cranks[g_crank_head] = g_live;
  g_crank_head = (g_crank_head + 1) % kCrankCapacity;
  if (g_crank_used < kCrankCapacity) ++g_crank_used;

  LOG("CRANK #", g_live.seq, " Vrest", g_live.v_rest, "Vmin", g_live.v_min,
      "Ipeak", g_live.i_peak, "A  ", g_live.duration_ms, "ms  Rint",
      g_live.r_int * 1000.0f, "mOhm  points", g_live.points);
}

}  // namespace

static void samplerTask(void *) {
  for (;;) {
    if (!g_want_run) {
      g_parked = true;
      vTaskDelay(pdMS_TO_TICKS(5));
      continue;
    }
    g_parked = false;

    // Wait for DRDY. The timeout is generous - if the ADC stops converting we
    // want to notice, not spin.
    if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(100)) == 0) continue;
    if (!g_want_run) continue;

    if (!AdcSense.sampleNoWait()) { ++g_dropped; continue; }

    const float v = AdcSense.volts();
    const float a = AdcSense.amps();
    if (!isfinite(v) || !isfinite(a)) { ++g_dropped; continue; }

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
    if (dt_us > 0 && dt_us < 100000u) g_net_as += (double)a * (dt_us * 1e-6);
    ++g_samples;
    portEXIT_CRITICAL(&g_mux);

    // Two trackers of the same signal. Fast follows in ~80 ms; rest takes ~3 s
    // and is frozen during a crank so the dip cannot drag the reference down
    // with it.
    if (isnan(g_v_fast)) g_v_fast = v;
    else g_v_fast += (v - g_v_fast) * kFastAlpha;
    if (isnan(g_v_rest)) { g_v_rest = v; g_rest_quiet_since_ms = millis(); }
    else if (!g_in_crank) g_v_rest += (v - g_v_rest) * 0.000085f;

    // ---- bucket accumulation, whether or not a crank is running -------------
    // ⚠️ THIS USED TO LIVE INSIDE THE in-crank BRANCH, which is why the record
    // could only ever begin at the trigger - and the trigger is ~80 ms late by
    // construction. Running it always costs one comparison per sample and keeps
    // kPreBuckets of history ready for the next crank.
    if (isnan(g_bucket_vmin) || v < g_bucket_vmin) { g_bucket_vmin = v; g_bucket_i = a; }
    if (now_us - g_bucket_start_us >= g_bucket_us) {
      closeBucket();
      g_bucket_start_us = now_us;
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
        // g_bucket_us is NOT reset here - it is reset when a record is
        // finished, so the pre-ring and the record share one width.
        seedFromPreRing();
        g_live.v_rest = isnan(g_v_rest) ? v : g_v_rest;
        g_live.v_min  = v;
        g_live.v_max  = v;
        g_live.i_peak = a;
        g_live.i_max  = a;
        g_live.t_vmin_ms    = 0;
        g_live.t_ipeak_ms   = 0;
        g_live.t_recover_ms = 0;
        g_live.t_catch_ms   = 0;
        g_live.temp_c = NAN;
        g_live.r_int  = NAN;
        g_clipped_this_crank = false;
        g_catch_armed = false;
        LOG("CRANK: triggered at", v, "V (rest", g_live.v_rest, "V)");
      } else if (!isnan(g_v_rest) && (g_v_rest - v) > 0.3f) {
        // A NEAR MISS, reported once every few seconds so a real crank that
        // failed to trip the detector says so with the numbers needed to fix
        // it, instead of looking identical to nothing having happened.
        const uint32_t ms = millis();
        if (ms - g_last_miss_ms > 3000) {
          g_last_miss_ms = ms;
          LOG("CRANK MISSED: dipped to", v, "V from a rest of", g_v_rest,
              "V - a drop of", g_v_rest - v, "V");
          LOG("  fast average", g_v_fast, "V vs rest", g_v_rest,
              "V - needs a gap over", Sampler.dipVolts(), "V");
          if (!low)  LOG("  the CEILING test failed: above", Sampler.triggerVolts(),
                         "V, so this looks like a running engine, not a crank.");
          if (!fell) LOG("  the FALL was too small or too slow. Try: crank dip",
                         (float)((g_v_rest - g_v_fast) * 0.7f));
        }
      }
    } else {
      // Each extreme stamps the time it was set. Taken here, at 3906 SPS, not
      // read back off the 8 ms waveform buckets - see CrankRecord.
      const uint32_t since_ms = (now_us - g_crank_start_us) / 1000u;
      if (v < g_live.v_min)  { g_live.v_min = v;  g_live.t_vmin_ms  = since_ms; }
      if (v > g_live.v_max)    g_live.v_max = v;
      if (a < g_live.i_peak) { g_live.i_peak = a; g_live.t_ipeak_ms = since_ms; }
      if (a > g_live.i_max)    g_live.i_max = a;

      // The engine catching: current crosses from a real draw to a real charge.
      if (!g_catch_armed && a < -kCatchFromA) g_catch_armed = true;
      if (g_catch_armed && g_live.t_catch_ms == 0 && a > kCatchAmps)
        g_live.t_catch_ms = since_ms;

      // First return to within the recovery band of rest. The state machine
      // needs this held for 500 ms before it closes the record; the RECORD
      // wants the moment it was first reached, which is the number a human
      // means by "how long did it take to come back".
      if (g_live.t_recover_ms == 0 && !isnan(g_v_rest) &&
          v > (g_v_rest - kRecoverBandV))
        g_live.t_recover_ms = since_ms;

      ++g_live.sample_count;
      const int32_t raw_i = AdcSense.rawCurrentCounts();
      if (raw_i >= kAdcClipCounts || raw_i <= -kAdcClipCounts)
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
      const bool full      = (g_bucket >= kWaveformPoints);
      if (recovered || full) {
        g_in_crank = false;
        finishCrank();
        // Back to the finest width for the next event, and drop the history
        // that belongs to this one - it is already in the record, and carrying
        // it forward would put the tail of one crank in front of the next.
        g_bucket_us  = kBucketUsInit;
        g_pre_used   = 0;
        g_pre_head   = 0;
        g_pre_points = 0;
        // The rest tracker starts converging again from here, so the next
        // crank's REST_UNCERTAIN is timed from this moment.
        g_rest_quiet_since_ms = millis();
      }
    }
  }
}

bool SamplerClass::begin() {
  if (g_task) return true;
  if (!AdcSense.isOnline()) {
    LOG("Sampler: ADC offline - not starting. Fix the ADC, then reboot.");
    return false;
  }
  // Core 1: the BLE stack runs on core 0, and a radio that stalls the sampler
  // would put gaps in the one recording that must be continuous.
  const BaseType_t ok = xTaskCreatePinnedToCore(
      samplerTask, "sampler", 4096, nullptr, 5, &g_task, 1);
  if (ok != pdPASS) { LOG("Sampler: could not create the task"); return false; }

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
  g_seq = Store.highestCrankSeq();
  if (g_seq) LOG("Sampler: continuing crank numbering from #", g_seq);

  resetWindow();
  start();
  LOG("Sampler: running at ~3906 SPS on core 1, DRDY interrupt on GPIO",
      AdcSense.drdyPin());
  return true;
}

void SamplerClass::stop() {
  if (!running_) return;
  g_want_run = false;
  running_   = false;
  // Wait for the task to actually park before handing the bus over. Returning
  // early would let a diagnostic drive SPI while the sampler is mid-frame.
  for (uint8_t i = 0; i < 50 && !g_parked; ++i) delay(2);
}

void SamplerClass::start() {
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
uint8_t  SamplerClass::cranksStored() const { return g_crank_used; }

const CrankRecord *SamplerClass::crank(uint8_t i) const {
  if (i >= g_crank_used) return nullptr;
  const uint8_t slot = (uint8_t)((g_crank_head + kCrankCapacity - 1 - i) % kCrankCapacity);
  return &g_cranks[slot];
}

void SamplerClass::clearCranks() {
  g_crank_used = 0;
  g_crank_head = 0;
  // g_seq is deliberately NOT reset. It is the app's "is there anything new"
  // handle; restarting it at zero would make old records look new.
  LOG("Sampler: crank records cleared");
}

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
// wave[] - the stored waveform is decimated to 8 ms buckets that preserve the
// voltage MINIMUM, so re-deriving Vmax or a transition time from it would
// quantise a 16 ms inrush to the nearest 8 ms and report a bucket's extreme as
// a sample's. A record migrated from an older layout has no such measurements
// and says so rather than showing a derived number in the same column.
void printCrankPhases(const CrankRecord *c) {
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
  if (c->t_vmin_ms || c->t_ipeak_ms || c->t_recover_ms || c->t_catch_ms) {
    snprintf(b, sizeof(b), "  timing    voltage bottomed at %lu ms   peak draw at %lu ms",
             (unsigned long)c->t_vmin_ms, (unsigned long)c->t_ipeak_ms);
    LOG(b);
    if (c->t_recover_ms) {
      snprintf(b, sizeof(b), "            back within %.1f V of rest after %lu ms"
               "  (%lu ms of recovery)", kRecoverBandV,
               (unsigned long)c->t_recover_ms,
               (unsigned long)(c->t_recover_ms - c->t_vmin_ms));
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

  snprintf(b, sizeof(b), "  total     %lu ms recorded, %u raw samples at 3906 SPS",
           (unsigned long)c->duration_ms, c->sample_count);
  LOG(b);

  if (isfinite(c->r_int)) {
    snprintf(b, sizeof(b), "  Rint      %.2f mOhm  = %.3f V / %.1f A     CCA est %u A",
             c->r_int * 1000.0f, c->v_rest - c->v_min, fabsf(c->i_peak), c->cca_est);
    LOG(b);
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
  // ⚠️ RAM FIRST, THEN FLASH. This used to read Sampler.crank(i) alone, so only
  // the 8 records still in RAM could be dumped and everything from before the
  // last reboot - 32 of them on flash, which is the whole point of persisting
  // them - was unreachable from the console.
  CrankRecord from_flash;
  const CrankRecord *c = crank(i);
  if (!c && Store.loadCrank(i, &from_flash)) c = &from_flash;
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
  LOG("  raw samples", c->sample_count, "  waveform points", c->points);
  printCrankPhases(c);

  // Same markers printCsv uses, so this is a select-and-save rather than a
  // hand-trim. The temperature column is the record's own reading repeated -
  // the sensor is read once per crank, not per sample, and saying so in the
  // header is better than leaving a column the reader has to guess about.
  // A migrated record has no axis of its own; fall back to the old fixed width
  // and say so, rather than printing times computed from a zero.
  const uint16_t bucket_ms = c->bucket_ms ? c->bucket_ms : 8;
  if (!c->bucket_ms)
    LOG("  (this record predates the stored time axis - assuming 8 ms buckets,"
        " no pre-trigger)");
  else {
    char hb[96];
    snprintf(hb, sizeof(hb), "  axis: %u ms per point, %u points before the trigger"
             " (%u ms of history)", bucket_ms, c->pre_points,
             (unsigned)(c->pre_points * bucket_ms));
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
    const long t_ms = ((long)n - (long)c->pre_points) * (long)bucket_ms;
    snprintf(line, sizeof(line), "%ld,%.3f,%.2f,%s", t_ms,
             c->wave[n].v_mv / 1000.0f, c->wave[n].i_da / 10.0f, tbuf);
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
      "r_int_mohm,cca_est,temp_c,samples,no_start,rest_uncertain,clipped");
  CrankRecord fb;
  for (uint8_t i = 0; i < n; ++i) {
    const CrankRecord *c = crank(i);
    if (!c && Store.loadCrank(i, &fb)) c = &fb;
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
    char line[288];
    snprintf(line, sizeof(line),
             "%lu,%lu,%lu,%.3f,%.3f,%s,%.3f,%.2f,%s,%lu,%lu,%lu,%lu,%lu,%s,%u,%s,%u,%d,%d,%d",
             (unsigned long)c->seq, (unsigned long)c->epoch_s,
             (unsigned long)c->uptime_ms, c->v_rest, c->v_min, vmax,
             c->v_rest - c->v_min, c->i_peak, imax,
             (unsigned long)c->t_vmin_ms, (unsigned long)c->t_ipeak_ms,
             (unsigned long)c->t_recover_ms, (unsigned long)c->t_catch_ms,
             (unsigned long)c->duration_ms,
             rint, c->cca_est, temp, c->sample_count,
             (c->flags & kCflagNoStart)        ? 1 : 0,
             (c->flags & kCflagRestUncertain)  ? 1 : 0,
             (c->flags & kCflagCurrentClipped) ? 1 : 0);
    LOG(line);
  }
  LOG("---8<--- END CSV ---8<---");
  LOG(kRule);
}
