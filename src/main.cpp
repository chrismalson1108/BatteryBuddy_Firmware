// Battery Buddy - firmware entry point.
//
// One module per IC: each device's comms + helpers live in its own translation
// unit (TempSense, Ble, StatusLed, ...). This file owns the pin map and the
// config constants (from the pin map below), wires the modules together in
// setup(), and in loop() pumps each module and runs the estimators
// (pollEstimators: car state, coulomb counting, OCV anchoring, SOH).
//
// BLE: advertises as BLE_NAME and serves the app's GATT contract (lib/Ble,
//   mirrored byte for byte in the app's src/device/contract.ts): telemetry,
//   status, raw estimator state, crank records and waveforms, the slow log,
//   commissioning and OTA. Readable with nRF Connect or LightBlue, but the
//   packets are binary and CRC-sealed; the app is the decoder.
//
// ADC: the Sampler owns the ADS131M02-Q1 and consumes every conversion at
//   3906 SPS, both channels sampled simultaneously - the whole engineering
//   argument for dV/dI during a crank. AdcSense is the driver and the bring-up
//   diagnostics; it polls on its own only while the sampler is stopped.
//
// Status LED (RGB): green = nominal, blue = phone connected, red = a module
//   raised a fault. Behaviour and thresholds live in StatusLed / lib/Fault, not
//   here - modules report their own health and the LED follows.
//
//   pio run              build
//   pio run -t upload    flash
//   pio device monitor   serial console

#include <Arduino.h>
#include <Log.h>
#include <esp_task_wdt.h>
#include <esp_system.h>            // LOG(...) variadic serial logger (lib/Log)
#include <Ble.h>            // BLE GATT server (lib/Ble)

#include "TempSense.h"      // NXP P3T1755 board-temp sensor -> TempSense.<command>()
#include "StatusLed.h"      // RGB status-LED policy -> StatusLed.update()
#include "AdcSense.h"       // ADS131M02-Q1 battery V + shunt I -> AdcSense.<command>()
#include "Calib.h"          // NVS-backed calibration -> Calib.<command>()
#include "Sampler.h"        // continuous acquisition + crank capture -> Sampler.<command>()
#include "CarState.h"
#include "Live.h"
#include "Ota.h"
#include "Clock.h"
#include "Estimate.h"
#include "CurrentGuard.h"     // the SOC counter's plausibility guard: the fallback conversion is judged too (B4.7)
#include "Soc.h"
#include "SocStore.h"
#include "RinTrend.h"         // a sharp Rin rise between cranks (audit item 17)
#include "OcvWindows.h"
#include "OcvAnchor.h"        // est::ocvAnchorDecision - which readings may anchor the count (0.34.0)
#include "OcvSnapshot.h"      // the last OCV reading across a reboot - published, never anchored (0.34.0, B5.2)
#include "LogTrigger.h"       // a log row at every parked load transition (0.34.0, B5.2)
#include "Store.h"          // LittleFS persistence for cranks and the slow log
#include "StorePolicy.h"    // store::flashHold - when the slow log may touch the flash
#include "Console.h"        // serial command line for bring-up -> Console.poll()
#include "Monitor.h"        // the ~1 Hz status block on the console -> Monitor.poll()
#include "CrashReport.h"    // why the board last reset, over BLE -> crash::bootReport(), the loop() crumbs
#include "ZeroStore.h"      // auto zero: the current zero and its tempco from rest (0.49.0)
#include "DiagStore.h"      // starter, engine and charging diagnostics (0.50.0)
#include "BootLog.h"        // the boot report's title card and closing summary
#include "WifiLink.h"       // the uplink (0.35.0)
#include "ParkSleep.h"      // park sleep tiers: advertising, LED, opt-in ADC duty (0.47.0)
#include "ParkStore.h"      // park sleep's NVS half and `park` console command
#include <Fault.h>
#include "SleepMode.h"      // one deep sleep with the analog rail off, and its wake (0.48.0)
#include "SleepAuto.h"      // the automatic sleep cycle: when to sleep, what a wake decides (0.48.0)

// ⚠️ Estimate.h COPIES the crank flag bits that disqualify a crank from SOH,
// because it must stay free of Sampler.h to run on a host. This is the one
// place both headers are visible, so this is where the copy is held to the
// original (B07). A new reject bit added to one side and not the other fails
// here rather than admitting a crank the app refuses.
static_assert(est::kSohRejectCflags == (kCflagCurrentClipped | kCflagRestUncertain | kCflagNoStart),
              "SOH gate mask drifted from CrankRecord.h");


// =====================================================================
//  Pin map  -  ESP32-DevKitC-32D (WROOM-32D), 38-pin, per the Battery Buddy
//  schematic. U3 is socketed, so which DevKit is plugged in is not recorded
//  anywhere; DeviceInfo byte 5 reports its flash size.
//  (header photo). "L##" / "R##" below = physical pin number on the left /
//  right header, counting from the 3V3 / GND end (top of the schematic symbol).
//
//  Left header                       Right header
//   L1  3V3                           R1  GND
//   L2  EN                            R2  GPIO23   ADC_MOSI
//   L3  GPIO36  (in only)             R3  GPIO22   TEMP_SCL
//   L4  GPIO39  (in only)             R4  GPIO1    UART0 TX  (console)
//   L5  GPIO34  (in only)             R5  GPIO3    UART0 RX  (console)
//   L6  GPIO35  (in only)             R6  GPIO21   TEMP_SDA
//   L7  GPIO32                        R7  GND
//   L8  GPIO33                        R8  GPIO19   ADC_MISO
//   L9  GPIO25  ADC_CLKIN             R9  GPIO18   ADC_SCLK
//   L10 GPIO26  LED_R                 R10 GPIO5    ADC_CS   (boot-strap: HIGH)
//   L11 GPIO27  ANALOG_LDO_EN         R11 GPIO17
//   L12 GPIO14                        R12 GPIO16   LED_B
//   L13 GPIO12  (boot-strap: LOW)     R13 GPIO4    ADC_READY
//   L14 GND                           R14 GPIO0    (BOOT btn, boot-strap)
//   L15 GPIO13  LED_G                 R15 GPIO2    onboard LED (boot-strap)
//   L16 GPIO9   (SPI flash - unusable)R16 GPIO15   (boot-strap)
//   L17 GPIO10  (SPI flash - unusable)R17 GPIO8    (SPI flash - unusable)
//   L18 GPIO11  (SPI flash - unusable)R18 GPIO7    (SPI flash - unusable)
//   L19 5V / VIN  (+5V_ESP)           R19 GPIO6    (SPI flash - unusable)
// =====================================================================

// -- RGB status LED: common cathode (C1/C3/C2 -> GND), anodes driven HIGH
//    through 270R --
//
// ⚠️ These do NOT match the schematic's net names, and that is deliberate.
// The board wires LED1's anodes like this:
//      net "R" -> R7  -> J1.10 = GPIO26
//      net "G" -> R21 -> J1.15 = GPIO13
//      net "B" -> R22 -> J2.12 = GPIO16
// but driving them that way produces the wrong colours, so the assignment
// below is rotated by one. That means the schematic's A1/A2/A3 -> R/G/B
// mapping does not match the physical die order inside the LRTBGVSR package.
// The firmware is compensating for a schematic error - fix the schematic in
// V2 and rotate these back, rather than carrying the workaround forever.
constexpr uint8_t PIN_LED_R     = 16;   // J2.12, the net the schematic calls B
constexpr uint8_t PIN_LED_G     = 26;   // J1.10, the net the schematic calls R
constexpr uint8_t PIN_LED_B     = 13;   // J1.15, the net the schematic calls G

// -- P3T1755 temperature sensor (I2C, on-board 2.2k pull-ups to 3V3) --
//    NOTE: the P3T1755 ALERT pin is NOT wired to the ESP32 on this board, so
//    threshold/alert config is inert - do temperature limits in firmware.
constexpr uint8_t PIN_TEMP_SDA  = 21;   // R6,  net TEMP_SDA
constexpr uint8_t PIN_TEMP_SCL  = 22;   // R3,  net TEMP_SCL

// -- ADS131M02-Q1 external ADC (SPI + generated clock + data-ready) --
//    CLKIN is an LEDC-generated 8 MHz square wave, not a crystal, and the
//    part is mute without it - AdcSense.configure() starts it first.
constexpr uint8_t PIN_ADC_MOSI  = 23;   // R2,  net ADC_MOSI  (33R series)
constexpr uint8_t PIN_ADC_MISO  = 19;   // R8,  net ADC_MISO  (33R series)
constexpr uint8_t PIN_ADC_SCLK  = 18;   // R9,  net ADC_SCLK  (33R series)
constexpr uint8_t PIN_ADC_CS    =  5;   // R10, net ADC_CS    (10k pull-up to 3V3)
constexpr uint8_t PIN_ADC_READY =  4;   // R13, net "GPIO 4 (ADC Ready)"
constexpr uint8_t PIN_ADC_CLKIN = 25;   // L9,  net ADC_CLKIN (33R series)

// -- U4 (TPS78433B) analog-rail LDO enable, new in V2.8 --
//    EN moved off IN onto this GPIO, with R25 (10k) pulling it to GND, so
//    +5V_ANALOG_IN -> +3.3V (ADS131M02, P3T1755, MAX40056) is OFF at reset
//    until firmware drives this pin high (V2.8 audit A2; TPS784-Q1 SBVS387C
//    Table 5-1: "Do not float this pin"). L11 was unused on earlier boards.
constexpr uint8_t PIN_ANALOG_LDO_EN = 27;   // L11, net ANALOG_LDO_EN / EN_LDO

// =====================================================================
//  configuration
// =====================================================================
constexpr uint32_t SERIAL_BAUD  = 115200;    // must match monitor_speed in platformio.ini
constexpr const char *BLE_NAME  = "BatteryBuddy";
// P3T1755 tolerates I2C up to 3.4 MHz (Hs-mode), but the ESP32 Wire peripheral
// tops out near 1 MHz and a slow temp sensor gains nothing from a fast bus.
// 400 kHz (fast-mode) is the safe, conservative choice with the 2.2k pull-ups.
constexpr uint32_t I2C_FREQ_HZ  = 400000UL;
// P3T1755DP target address. A2/A1/A0 -> GND gives 0x48; straight-binary range is
// 0x48..0x4F (datasheet Table 4, rows 9-16). Was 0x4F when the straps were VDD.
constexpr uint8_t  TEMP_ADDR    = 0x48;

// =====================================================================
//  Arduino entry points
// =====================================================================

// ⚠️ THESE LIVE ABOVE setup(), NOT BESIDE THE LOOP THAT USES THEM. setup()
// restores the persisted tracker state on boot, so the tracker has to be
// declared first - C++ needs the declaration before the use, and the compiler
// says only "'g_soc' was not declared in this scope" pointing at setup(),
// which reads as a missing include rather than an ordering problem.
//
// It compiled on nobody's machine: this Mac has no PlatformIO, so the error
// surfaced in CI after the merge. That is the release pipeline doing its job,
// but it is a round trip that a declaration in the right place avoids.

// ⚠️ ONE CLASSIFIER AND ONE TRACKER, AT FILE SCOPE, FED FROM THE LOOP. Both
// carry state across calls - the classifier's rest reference and the tracker's
// 60-second window - so a fresh instance per iteration would reset them every
// 20 ms and neither would ever reach a conclusion.
static car::Classifier g_car;
static soc::Tracker    g_soc;
static uint32_t        g_last_estimate_ms = 0;
static uint32_t        g_window_started_ms = 0;
static car::State      g_last_state = car::State::Unknown;
static float           g_temp_c = NAN;       // refreshed ~1 Hz by the monitor poll
static uint32_t        g_temp_live_ms = 0;   // when TempSense last gave a live value (tempstuck::estimatorTemp)
static uint32_t        g_duty_mark_ms = 0;
static bool            g_adc_parked = false;
// 0.47.0 park sleep (ParkSleep.h): the tier and watch flag the advertiser, the
// LED and applyDuty() follow, and park's own pass clock (it must advance on
// passes with no reading too - see pollPark()).
static park::Tier      g_park_tier  = park::Tier::Awake;
static bool            g_park_watch = false;   // watch() as last logged
static bool            g_park_adv   = false;   // watch() || beacon(), as last handed to BLE
static uint32_t        g_park_ms    = 0;
// The newest crank seq SOH has been evaluated for - see evaluateCrankForSoh.
static uint32_t        g_last_soh_seq = 0;
/* ---- the flash hold's clocks (fw:FW-04, StorePolicy.h) -------------------- *
 * When the car ENTERED a key state (KeyOn/Cranking) and when it last LEFT one.
 * g_left_key_valid is false until it has left one and is cleared again once
 * the post-key window has passed, so the never-left case is passed to
 * store::flashHold as UINT32_MAX (0 would read as "left it this instant" and
 * hold the first five seconds of every boot) and a millis() wrap 49 days
 * after a key-off cannot re-arm a 5 s hold out of nowhere.
 * -------------------------------------------------------------------------- */
static uint32_t        g_key_since_ms   = 0;
static uint32_t        g_left_key_ms    = 0;
static bool            g_left_key_valid = false;
// Completed loop() passes since boot, for ota::pollHealth's cadence test.
static uint32_t        g_loop_passes    = 0;
// Set on the first pass that saw a finite voltage this boot and published as
// live::kRawEstimatorsRan, so a RAW_STATE frame from a board whose ADC never
// answered is marked as such instead of read as a measurement (W1-031).
static bool            g_estimators_ran = false;

/* --- anchoring and learning, which had no callers at all ------------------ *
 * ⚠️ soc::Tracker WAS FED SAMPLES AND NEVER ANCHORED, so anchored_ stayed
 * false, closeWindow() returned 0 on its first line every minute, learn() was
 * never invoked, and est.socPct was never written. The whole coulomb-counting
 * and error-learning half of the CDR ran and published nothing. Separately,
 * g_battery_cca was declared and never assigned, so the SOH branch's
 * `g_battery_cca > 0.0f` never passed either. Both estimators were dead code
 * that compiled, passed their host vectors and looked healthy on the board.
 *
 * The anchor is a RESTED open-circuit voltage - the only thing on this board
 * that knows the true state of charge independently of the counter. It is
 * taken when the classifier says Resting and has said so for long enough that
 * the surface charge has gone.
 * -------------------------------------------------------------------------- */
static uint32_t        g_resting_since_ms = 0;
static bool            g_trip_open = false;
static float           g_last_rest_temp = NAN;
static ocvw::Windows   g_ocv;
static ocvw::Method    g_last_ocv_method = ocvw::Method::None;
// 0.41.0: the 12-hour projection is ONE method at five horizons (2-10 h), so a
// later horizon is a new reading although the method has not changed.
static uint8_t         g_last_ocv_horizon = 0;
// The last horizon printed while ocvw::kPublishProjection is off.
static uint8_t         g_ocv_logged_horizon = 0;
// 0.34.0 (B2.6): the reading now in RawState lastOcv* did not re-anchor the
// counter (est::ocvAnchorDecision refused it). Published as kRawOcvUnanchored
// until the next reading replaces it. A clear bit means something only beside
// a finite lastOcvVolts.
// 0.34.0 (B5.2, amendment C9): a reading RESTORED after a reboot always sets it
// (pollOcvRestore), whatever the reading did before the reboot - it did not
// anchor THIS boot's counter, and the app must not count it as a re-anchor.
static bool            g_ocv_unanchored = false;
// 0.34.0 (B5.2, OCV-12): the last reading NVS held at boot (SocStore key
// ocvsnap), waiting for the restore rule - deferred until the app syncs the
// clock this boot. Cleared once decided, and by any reading taken this boot
// first (a newer reading always wins). See pollOcvRestore.
static ocvsnap::Snapshot g_ocv_snap;
static bool            g_ocv_snap_pending = false;
// 0.34.0 (B5.2, OCV-11): when this boot last asked Store for a load-transition
// row, what that row logged, and an edge the 10 s rate limit deferred
// (logtrigger::EdgeLogger).
static logtrigger::EdgeLogger g_load_rows;
// 0.34.0 (B4.7, SOH-4/TEM-8, amendment C16): when the engine last ran, for the
// crank records' REST_8H. Fed every estimator pass - Cranking, Charging and
// RunningNotCharging (the ENGINE_RUNNING telemetry states), any |I| of 5 A or
// more (the app's RESTART_AMPS: a smart-alternator car at 12.8-13.0 V never
// classifies as Charging, but it moves current), and every finished crank.
// Restored from NVS eng_ep at boot (crank::engineRestoreValue); published to
// the sampler each pass. The 5 A is crank::kEngineEvidenceAmps (ratchet-pinned).
// ⚠️ FED ONLY A CLOCK SYNCED THIS BOOT (crank::engineEvidenceEpoch with
// clockTrusted() below): evidence on the restored floor clock is undatable and
// makes the reference unknown, never a stale stamp a later start is judged by.
static crank::EngineClock g_engine;

/**
 * Is the wall clock good enough to count an anchor's age from (and, with the
 * extra day limit of clockTrustedToStamp() below, to stamp one with)?
 *
 * ⚠️ SYNCED SINCE POWER-ON, NOT MERELY NON-ZERO. After a reset clk::begin()
 * restores the NVS floor (or carries the RTC through a soft reset) and the
 * clock reads plausibly - but it lacks every second the board was unpowered,
 * so an age counted from it would be SHORT, and an anchor age must never be
 * under-reported. Confidence::Never until the app's first SetTime this boot.
 * (0.50.0) EXCEPT the wake from a deep sleep: nothing was unpowered, the RTC
 * counted through it, and Clock.cpp takes the last sync back (ClockMath.h,
 * SyncCarry). The sync is then as old as it really is - Stale after a day, so
 * clockTrustedToStamp() below still refuses - and every allowance sized on
 * its age grows with it.
 */
static bool clockTrusted() { return clk::confidence() != clk::Confidence::Never; }

/**
 * Is the wall clock good enough to STAMP a new anchor's epoch (anc_ep) with?
 * clockTrusted() AND synced within the last day: Fresh or Good, not Stale.
 *
 * ⚠️ STRICTER THAN clockTrusted() BECAUSE THE STAMP OUTLIVES THE BOOT. The RTC
 * runs off an RC oscillator (Clock.h: up to ~30 min a day before the measured
 * correction), so an epoch stamped more than a day after the last sync can sit
 * minutes AHEAD of the truth, and every later cross-boot age (now - anc_ep)
 * would come out short by that much. Unstamped (0), a restored anchor's age is
 * 63 (unknown) - the honest direction; an anchor taken this boot still ages
 * from millis(). The age side keeps clockTrusted(): within a boot the age is
 * millis() alone until it latches past 155 h (Soc.h anchorAgeS; the epoch age
 * is consulted only after that latch or for a restored anchor), and after a
 * reboot the clock is synced this boot. The clock's own residual is covered at
 * both ends by anchorStampNow() / anchorAgeNow() below.
 */
static bool clockTrustedToStamp() {
  const clk::Confidence c = clk::confidence();
  return c == clk::Confidence::Fresh || c == clk::Confidence::Good;
}

/**
 * The two wall-clock ends of an anchor's age, each widened by the clock's
 * worst-case residual since the last sync (B2.6 review): the stamp by
 * soc::clockAllowanceS (10 % of the interval the board counted), "now" by
 * soc::clockAllowanceReadS (f/(1-f), 11.1 %, because a slow clock under-counts
 * the interval itself). The stamp moves EARLIER and "now" moves LATER, so a clock running
 * fast at the stamp or slow at the read over-reports the age, never shortens
 * it. Within a Good clock (<= 24 h since sync) the stamp moves at most 2.4 h.
 */
static uint32_t anchorStampNow() { return soc::anchorStampEpoch(Store.epochNow(), clk::secondsSinceSync()); }
static uint32_t anchorAgeNow()   { return soc::anchorAgeNowEpoch(Store.epochNow(), clk::secondsSinceSync()); }

// ⚠️ THE RATING THE APP COMMISSIONED, NOT A GUESS. SOH is measured against what
// a healthy battery of THIS rating should show, so with no rating there is no
// scale and no SOH - which is why this starts at zero and gates the whole
// block rather than defaulting to some typical value. Both the CCA and the
// rated Ah are kept, because the counter is scaled by the Ah when the app sent
// one and by CCA/10 only when it did not (cross:X-03).
static float           g_battery_cca = 0.0f;
static float           g_battery_ah  = 0.0f;

/**
 * Scale the tracker to the battery the app commissioned - called from setup()
 * and on every estimator pass.
 *
 * ⚠️ THE RATED Ah WINS; CCA/10 IS ONLY THE FALLBACK (W2-002). The app has sent
 * rated_ah in the commissioning write since the start and this loop handed the
 * tracker the CCA alone, so the board divided by 62.5 Ah for Lukesmobile's
 * 625 CCA / 50 Ah battery (+25 %) while the phone divided by 50: two SOC
 * figures diverging from the same anchor, with nothing on screen saying why.
 * Re-read rather than latched: the app can re-commission at any time, and a
 * tracker still scaled to the old battery's Ah would report a confident wrong
 * percentage. The Ah in use goes out in RawState bytes 73-74 so a
 * disagreement is visible rather than inferred.
 */
static void refreshCapacity() {
  const float cca = (float)BLE.ratedCca();
  const float ah  = (float)BLE.ratedAh();
  if (cca == g_battery_cca && ah == g_battery_ah) return;
  g_battery_cca = cca;
  g_battery_ah  = ah;
  g_soc.setCapacity(cca, ah);
  if (g_soc.capacityAh() > 0.0f) {
    char v[80];
    snprintf(v, sizeof(v), "%.0f CCA, %.1f Ah %s", cca, g_soc.capacityAh(),
             ah > 0.0f ? "(rated)" : "(CCA/10 - no rated Ah commissioned)");
    LOG.field("SOC/SOH scale", v);
  }
}

/**
 * Clear the Rin trend baseline the moment the app commissions a different
 * battery - called beside refreshCapacity(), so from setup() and every pass.
 *
 * ⚠️ AT ONCE, NOT AT THE NEXT GATED CRANK. Until 0.31.0 a swap reached the
 * baseline only through fold()'s CCA rebase, so kRawRinJump - the old
 * battery's "sharp rise" - kept warning about a battery already replaced, and
 * a swap to the same rating never rebased at all. rintrend::recommission takes
 * the install date as the swap signal. See RinTrend.h.
 */
static uint32_t g_rin_inst_seen = 0;    // the date the last pass read
static bool     g_rin_inst_valid = false;

static void refreshRinCommissioning(bool atBoot = false, uint32_t bootCrankSeq = 0) {
  // ⚠️ ONLY A DATE TWO PASSES HAVE READ ALIKE. ConfigCallbacks writes it byte by
  // byte on the BLE host task (core 0) while this runs on loopTask, so one read
  // can catch it half-written - and a torn 0 -> D would adopt a garbage date
  // and clear a good baseline on the next pass. A write is microseconds; two
  // passes are tens of milliseconds apart. At boot no phone can have connected
  // yet, so setup's call acts on its one read.
  const uint32_t installedAt = BLE.installedAt();
  const bool settled = atBoot || (g_rin_inst_valid && installedAt == g_rin_inst_seen);
  g_rin_inst_seen = installedAt;
  g_rin_inst_valid = true;
  if (!settled) return;
  // The newest crank the board has taken: the sampler's counter, the last one
  // the estimator saw, and at boot the newest on flash (the sampler may not
  // have started - no ADC - and the counter is seeded from the rings anyway).
  uint32_t newestSeq = Sampler.lastSeq();
  if (g_last_soh_seq > newestSeq) newestSeq = g_last_soh_seq;
  if (bootCrankSeq > newestSeq) newestSeq = bootCrankSeq;
  rintrend::Baseline b = socstore::rinBaseline();
  if (atBoot && rintrend::renumbered(b, newestSeq)) {
    socstore::noteRinBaseline(b);
    LOG("Rin trend: crank numbering restarted below the cleared baseline's mark - lowered to", newestSeq);
  }
  const bool wasJumped = b.jumped;
  const bool hadBaseline = isfinite(b.r25);
  // g_battery_cca, not BLE.ratedCca(): the rating refreshCapacity() latched for
  // this pass is the one fold() seeds with, so a write landing between the two
  // cannot seed under one rating and clear under the other.
  const rintrend::Recommission c = rintrend::recommission(b, g_battery_cca, installedAt, newestSeq);
  if (c == rintrend::Recommission::Same) return;
  socstore::noteRinBaseline(b);
  if (c == rintrend::Recommission::Cleared) {
    // ⚠️ THE SOH ESTIMATE DESCRIBED THE OLD BATTERY TOO: the published sohPct
    // went on reporting the battery in the bin - a wrong number that looks
    // right. NaN is "not valid" on the wire (TF_SOH_VALID clear) until this
    // battery's first gated crank.
    live::get().sohPct = NAN;
  }
  if (c != rintrend::Recommission::Cleared || !(hadBaseline || wasJumped)) return;
  LOG("Rin trend: battery re-commissioned - baseline", wasJumped ? "and sharp-rise flag cleared" : "cleared");
}

/**
 * The commissioned chemistry byte, for the OCV curve and the SOH gate.
 *
 * ⚠️ est::socFromOcv FALLS BACK TO FLOODED ON A BYTE IT DOES NOT KNOW, AND
 * THE CONTRACT ALLOWS THAT ONLY WITH A LOG LINE. The app refuses an unknown
 * chemistry outright; the board still has to count coulombs between anchors,
 * so it computes the Flooded figure - but silently, that is a wrong curve
 * presented as the right one. The byte is written by the app and is always
 * 0-3, so this line should never print; once per distinct bad value, not once
 * per 50 ms pass.
 */
static uint8_t commissionedChemistry() {
  const uint8_t chem = BLE.chemistry();
  if (!est::isChemistry(chem)) {
    static uint8_t warned = 0xFF;
    if (warned != chem) {
      warned = chem;
      LOG("OCV/SOH: commissioned chemistry byte", chem,
          "is not a known chemistry (0 Flooded, 1 AGM, 2 EFB, 3 Gel) - using the"
          " Flooded curve until the app re-commissions");
    }
  }
  return chem;
}

/**
 * How an OCV result was arrived at, for the console. ⚠️ THREE METHODS, THREE
 * NAMES (cross:X-10). The settled branch - both window steps flat, V2 reported
 * because the limit of a flat sequence is the sequence - was printed as
 * "extrapolation", which it is not: no fit was made and looksLikeRelaxation
 * was never consulted. The app qualifies a settled reading BELOW a fit, so the
 * console must not describe it as one. Anchoring treats it like Extrapolated.
 */
static const char* ocvMethodName(ocvw::Method m) {
  switch (m) {
    case ocvw::Method::TrueRested:      return "12h rest";
    case ocvw::Method::Extrapolated:    return "extrapolation";
    case ocvw::Method::SettledTerminal: return "settled window-2 mean";
    case ocvw::Method::Projected12h:    return "12h projection";
    default:                            return "none";
  }
}

/** The Ah in use as the wire carries it: u16, 0 = not reported. */
static uint16_t capacityAhForWire() {
  const float ah = g_soc.capacityAh();
  if (!(ah > 0.0f)) return 0;
  return ah > 65535.0f ? 65535u : (uint16_t)lroundf(ah);
}

/**
 * Compare a gated crank's R25 with the persisted Rin baseline, fold it in, and
 * say what the step was (audit item 17). The verdict reaches the app as
 * live::kRawRinJump in RawState byte 2; the numbers, and the est::dR0PerDay /
 * est::daysToEol trend, are on the console. See RinTrend.h.
 *
 * Called with the boot-time re-evaluation of the newest crank too: fold()
 * recognises a record it already holds (seq + epoch) and changes nothing.
 *
 * Returns the R_new SOH divides by (rintrend::rNewOf the folded baseline).
 */
static float noteRinTrend(const CrankMeta& m, float r25) {
  rintrend::Baseline b = socstore::rinBaseline();
  const rintrend::Result r = rintrend::fold(b, r25, m.seq, m.epoch_s, g_battery_cca, m.temp_c);
  const float rNew = rintrend::rNewOf(b, g_battery_cca);
  if (r.v == rintrend::Verdict::Duplicate) return rNew;
  socstore::noteRinBaseline(b);
  char v[112];
  if (r.v == rintrend::Verdict::Seeded) {
    snprintf(v, sizeof(v), "crank #%lu: R25 %.2f mOhm - baseline seeded",
             (unsigned long)m.seq, r25 * 1000.0f);
  } else {
    snprintf(v, sizeof(v), "crank #%lu: R25 %.2f mOhm vs baseline %.2f (%+.1f %%) - %s%s",
             (unsigned long)m.seq, r25 * 1000.0f, r.prevR25 * 1000.0f, r.deltaPct,
             rintrend::verdictName(r.v), r.tempApart ? " (temp apart)" : "");
  }
  LOG.field("Rin trend", v);
  if (rintrend::learningNew(b) || r.froze) {
    snprintf(v, sizeof(v), "new battery Rnew: %u/%u cranks averaged", (unsigned)b.meanN,
             (unsigned)rintrend::kNewReadings);
    LOG.field("", v);
  }
  if (isfinite(r.perDay)) {
    const float eol = est::daysToEol(b.r25, rNew, r.perDay);
    if (isfinite(eol))
      snprintf(v, sizeof(v), "dR0 %+.4f mOhm/day; SOH 0 in ~%.0f days at that rate",
               r.perDay * 1000.0f, eol);
    else
      snprintf(v, sizeof(v), "dR0 %+.4f mOhm/day - not degrading", r.perDay * 1000.0f);
    LOG.field("", v);
  }
  return rNew;
}

/**
 * Run one crank record through the SOH gate and, when it passes, publish SOH.
 *
 * ⚠️ FAIL CLOSED, ON THE RECORD'S OWN CONDITIONS (cross:X-02). The gate this
 * replaces substituted 25 C for a missing temperature, took the SOC from a
 * tracker that might not be anchored - and passed when it was NaN - normalised
 * with the LOOP's temperature rather than the crank's, and learned of a new
 * crank from crankCount(), which moves BEFORE the record is written, so the
 * "newest" it then read off flash was the PREVIOUS crank. Each of those admits
 * a resistance that measures the conditions, not the battery, and that is how
 * a sound battery gets condemned in January.
 *
 * est::sohGate is the app's isMeasurementGrade in the same order, so the
 * console names the FIRST thing that disqualified the crank; the record is
 * then normalised with ITS temp_c, the temperature the resistance was measured
 * at, never the loop's and never a substitute. SOH (0.40.0) is
 * clamp(100 * (2 - R25 / R_new), 0, 100) on the PERSISTED Rin baseline's R25
 * (5 % / 95 % EMA, rintrend::fold), against rintrend::rNewOf: a new battery's
 * own learned R_new, else 2.268/CCA. See Estimate.h and RinTrend.h.
 */
static void evaluateCrankForSoh(const CrankMeta& m) {
  // ⚠️ NOT A CRANK THE PREVIOUS BATTERY TOOK. After a re-commission the Rin
  // baseline names the newest crank of the old battery (rintrend::recommission)
  // until this battery's first gated crank seeds it. The boot-time evaluation
  // used to publish SOH from the old battery's last crank against the new
  // rating, on every reboot until the new battery cranked.
  {
    const rintrend::Baseline& rb = socstore::rinBaseline();
    if (!isfinite(rb.r25) && rb.seq && m.seq <= rb.seq) {
      char v[96];
      snprintf(v, sizeof(v), "crank #%lu was the previous battery's - this battery's first start sets SOH",
               (unsigned long)m.seq);
      LOG.field("SOH", v);
      return;
    }
  }
  const float   cca       = g_battery_cca;   // refreshCapacity() keeps it current
  const uint8_t chem      = commissionedChemistry();
  const bool    tempValid = (m.flags & kCflagTempValid) != 0;
  const est::SohGate gate = est::sohGate(m.r_int, m.flags, tempValid, m.temp_c,
                                         m.v_rest, chem, cca);
  if (gate != est::SohGate::Ok) {
    char v[136];
    snprintf(v, sizeof(v), "crank #%lu refused - %s (Rint %.2f mOhm, rest %.2f V, %.1f C, flags 0x%02X, CCA %.0f)",
             (unsigned long)m.seq, est::sohGateName(gate), m.r_int * 1000.0f, m.v_rest,
             tempValid ? m.temp_c : NAN, (unsigned)m.flags, cca);
    LOG.field("SOH", v);
    return;
  }
  const float r25  = est::normaliseR0(m.r_int, m.temp_c);
  const float rNew = noteRinTrend(m, r25);
  const rintrend::Baseline& base = socstore::rinBaseline();
  live::Estimates& est = live::get();
  // ⚠️ NO SOH WHILE A NEW BATTERY LEARNS ITS R_new. Against the rule of thumb
  // a sound new battery reads worn for 19 cranks and then jumps to 100 % when
  // its own R_new is frozen - a number that is wrong until it is reset.
  if (rintrend::learningNew(base)) { est.sohPct = NAN; return; }
  est.sohPct = est::sohRatioPct(base.r25, rNew);
  char v[96];
  snprintf(v, sizeof(v), "%.1f %% = 2 - R25 %.2f / Rnew %.2f mOhm (CCA %.0f)", est.sohPct,
           base.r25 * 1000.0f, rNew * 1000.0f, cca);
  LOG.field("SOH", v);
  snprintf(v, sizeof(v), "from crank #%lu: Rint %.2f mOhm at %.1f C, rest %.2f V",
           (unsigned long)m.seq, m.r_int * 1000.0f, m.temp_c, m.v_rest);
  LOG.field("", v);
}

void setup() {
  // ⚠️ FIRST, BEFORE ANYTHING THAT CAN CRASH. This is the rollback decision:
  // an image that has booted three times without confirming itself is reverted
  // here. Putting it after any other init would mean a crash in that init
  // happens before the code that exists to escape exactly that.
  ota::beginAndCheckRollback();

  LOG.begin(SERIAL_BAUD);
  // The title card - version, build, chip, running slot, reset reason - and
  // then the boot report in sections, closed by bootlog::summary() below.
  bootlog::banner();
  LOG.section("Last reset");
  // The decision above ran before Serial existed; this is its one console
  // line - a revert, an unconfirmed boot, NVS missing, or nothing pending -
  // printed by exactly one boot (Ota.h, bootReport).
  bootlog::update(ota::bootReport());
  /* ---- why the board last reset, while the evidence is still there -------- *
   * ⚠️ HERE, BEFORE BLE.begin() AND BEFORE ANYTHING ELSE OF OURS RUNS. The
   * breadcrumbs in RTC memory describe the last death - which task the
   * watchdog found starved, which step of loop() and of the sampler pass,
   * whether a phone was connected and how long after its bulk request - and
   * the panic handler's core dump sits on its partition. Ble::begin packs
   * DeviceInfo exactly once, so the report must exist by then; and the first
   * crash::loopFed() below would otherwise overwrite the crumbs it is about
   * to read. The board on the car resets ~11 s after every sync and three
   * diagnoses could not be told apart from the link data; this is what makes
   * the next one a reading instead of a guess (CrashReport.h).
   * ----------------------------------------------------------------------- */
  crash::bootReport();
  StatusLed.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B);   // RGB LED starts off

  LOG.section("Calibration");
  Calib.begin();         // load calibration BEFORE anything reads a sensor
  zerostore::begin();    // auto zero's config and tempco fit (0.49.0)
  LOG.section("Clock and storage");
  // The clock must be up before anything timestamps a row.
  clk::begin();
  Store.begin();         // mount LittleFS so a crank survives the brownout after it

  // 0.48.0: is this boot a sleep cycle's timed wake? Before socstore (which would
  // count it as a restart) and BLE (which advertises differently in the window).
  SleepAuto.load();
  if (SleepAuto.inWindow()) {
    socstore::skipBootCount();
    StatusLed.setParked(true);   // no green flash once a minute; a fault still shows
  }

  // ⚠️ AFTER Store.begin(), BECAUSE THE AGE CHECK NEEDS THE CLOCK. Store
  // restores the persisted epoch floor; without it epochNow() is 0, every
  // restored snapshot looks ageless, and applyTo refuses a state of charge
  // that was perfectly good ten minutes ago.
  socstore::begin();
  socstore::applyTo(g_soc, Store.epochNow());
  // 0.50.0 (review): a sleep cycle's wake resumes the count the board went down
  // with (SleepCycle.h, carrySoc). The NVS snapshot above is as old as the
  // sleep, so past 12 h it is refused, and a wake by a door or the key cannot
  // take a new rested reading - the board then had no state of charge for the
  // whole drive. Resumed with restoreSoc: reported as restored, never as an
  // anchor taken this boot.
  {
    sleepcycle::SocNote n = sleepcycle::noSoc();
    if (SleepAuto.takeCarriedSoc(&n)) {
      g_soc.restoreSoc(n.soc, static_cast<soc::AnchorKind>(n.kind), n.epoch);
      g_soc.restoreRefused(n.refusedAs, n.refusedS);
      g_soc.restoreUncounted(n.uncountedS);   // its time asleep since the anchor, with the figure (Soc.h)
      LOG.field("SOC", "resumed at", n.soc, "% - the figure the board went to sleep with");
    } else if (SleepAuto.inWindow() && g_soc.anchored()) {
      // ⚠️ ON A CYCLE'S WAKE THE CARRY IS THE NEWER WORD. It refused its figure - over
      // 12 h asleep since that figure's anchor - or it held none. What applyTo() has
      // just put back from NVS is that same figure or an older one, and its stamp is
      // fresh only because a full wake re-saved it: kept, every door or phone wake
      // under 12 h apart would have brought a stale figure back to life for ever.
      g_soc.dropAnchor();
      LOG.field("SOC", "not resumed: over 12 h asleep since its anchor - waiting for a rested reading");
    }
    // The park's sums too: this boot's first classification would start them from
    // zero, and a phone reading six days into a park would see "parked 5 s".
    sleepcycle::ParkNote pk = sleepcycle::noPark();
    if (SleepAuto.takeCarriedPark(&pk)) g_soc.restorePark(pk.as, pk.restAs, pk.seconds, pk.restSeconds);
  }
  parkstore::begin();    // park sleep's config and no-drive clock (0.47.0)
  // The last OCV reading (B5.2). Only LOADED here: the clock has not been
  // synced this boot, so whether its epoch is in the future cannot be judged
  // yet - pollOcvRestore() decides once the app's SetTime has landed.
  {
    const ocvsnap::Decode dc = socstore::ocvSnapshot(&g_ocv_snap);
    g_ocv_snap_pending = (dc == ocvsnap::Decode::Ok);
    char v[128];
    // A reading stamped on an unsynced clock is refused by restoreDecision
    // (RejectUnsyncedStamp), so do not promise to publish it.
    if (g_ocv_snap_pending)
      snprintf(v, sizeof(v), "%.3f V by %s, epoch %lu - %s",
               g_ocv_snap.volts, ocvMethodName((ocvw::Method)g_ocv_snap.method), (unsigned long)g_ocv_snap.epoch,
               g_ocv_snap.stampSynced ? "published once the app syncs the clock"
                                      : "will be refused: stamped on an unsynced clock");
    else
      snprintf(v, sizeof(v), "none restored (%s)", ocvsnap::decodeName(dc));
    LOG.field("last OCV", v);
  }
  // REST_8H's engine reference across the reboot: NVS eng_ep, moved later by
  // the persistence lag, and ONLY when it is a recorded value at least as new
  // as the newest crank on flash. A crank's epoch is when a run STARTED, so it
  // never stands in: absent eng_ep (the first 0.34.0 boot), an explicit
  // unknown, or an eng_ep older than the newest crank restores UNKNOWN, and
  // REST_8H stays clear until the engine is next seen on a synced clock.
  {
    CrankMeta m{};
    const uint32_t saved = socstore::engineEpoch();
    const uint32_t crankEp = Store.loadCrankMeta(0, &m) ? m.epoch_s : 0u;
    g_engine.restore(crank::engineRestoreValue(saved, crankEp));
    Sampler.setRestReference(g_engine.refForCrankNow(crank::engineEvidenceEpoch(clockTrusted(), Store.epochNow())));
  }
  LOG.section("Bluetooth");
  BLE.begin();   // name and UUIDs come from the app contract, not from us

  /* ---- the RawState fields that exist BEFORE the first conversion -------- *
   * ⚠️ FILLED HERE, SO THE FIRST READ AFTER BOOT IS NEVER THE STRUCT
   * INITIALISER (W1-031). Twelve cloud rows hold live::RawState's compile-time
   * defaults - NaN gains, ratedCca NaN, every accumulator 0, reboots 0 -
   * because pollEstimators returned early while the ADC was silent and the
   * BLE layer served whatever the struct held. The restored gains, the reboot
   * count, the last save and the commissioned rating are known the moment
   * applyTo and BLE.begin() have run, so they go out from here; pollEstimators
   * rewrites the same fields on every pass afterwards. After BLE.begin()
   * rather than before it only because that is what loads the commissioned
   * rating from NVS; a phone cannot connect and read inside that gap.
   * ----------------------------------------------------------------------- */
  refreshCapacity();   // the commissioned rating is in NVS; the tracker needs it before its first window
  // ⚠️ THE LOG'S FIRST ROW OF A BOOT IS WRITTEN BEFORE pollEstimators() HAS RUN ITS
  // FIRST REAL PASS (the first only seeds its clock), so it carried "not computed".
  // A timed wake of a sleep cycle writes only that row: a board asleep for days
  // logged no state of charge at all, where an awake one logged it in every row
  // (third review, 0.50.0). The count restored or resumed above is what that row
  // must carry. The same predicate as pollEstimators: anchored AND a capacity.
  Store.setSoc(g_soc.soc(), g_soc.anchored() && g_soc.capacityAh() > 0.0f);
  {
    live::RawState& rs = live::raw();
    const soc::Gains& g = g_soc.gains();
    live::beginRawWrite(rs);   // seqlock: see Live.h, never a bare seq++
    for (int i = 0; i < 4; i++) { rs.gainsChg[i] = g.chg[i]; rs.gainsDsg[i] = g.dsg[i]; }
    rs.reboots      = socstore::snapshot().reboots;
    rs.stateSavedAt = socstore::lastSaveEpoch();
    rs.ratedCca     = g_battery_cca > 0.0f ? g_battery_cca : NAN;
    rs.capacityAh   = capacityAhForWire();
    rs.anchored     = g_soc.anchored() ? 1 : 0;
    // A restored anchor: kind 0 (C8), and age 63 until the app syncs the clock.
    rs.anchorKind    = g_soc.wireKindBit();
    rs.anchorAgeCode = g_soc.wireAgeCode(millis(), anchorAgeNow(), clockTrusted());
    live::endRawWrite(rs);
  }
  // 0.35.0: the wifi16 build's uplink. After BLE.begin() (its frames are
  // BLE's) and after the RawState fill (the reboot count goes up with every
  // post); no radio activity here - the first attempt is 60 s away, so a phone
  // that connects at boot gets the board first.
  if (wifi::kBuilt) {
    LOG.section("WiFi");
    wifi::begin();
    wifi::bootFields();
  }
  LOG.section("Sensors");
  // ⚠️ ANALOG RAIL FIRST, BEFORE ANYTHING BELOW TALKS TO IT (V2.8 audit A2).
  // R25 pulls U4's EN low by default, so +3.3V to the ADS131M02, P3T1755 and
  // MAX40056 is off at reset; TempSense/AdcSense would otherwise probe a dead
  // rail and look offline. The delay is a conservative settling margin, not a
  // datasheet-cited turn-on time (TI's TPS784-Q1 sheet does not state one).
  // ⚠️ 0.48.0: SleepMode.wake() FIRST. A sleep test's deep sleep holds EN low,
  // and the hold outlives the wake: until wake() releases it, the HIGH below
  // does nothing and the rail stays off. It also says whether this boot is
  // that wake, for TempSense (SleepMode.h).
  const bool sleepWake = SleepMode.wake(PIN_ANALOG_LDO_EN);
  pinMode(PIN_ANALOG_LDO_EN, OUTPUT);
  digitalWrite(PIN_ANALOG_LDO_EN, HIGH);
  delay(10);
  TempSense.configure(PIN_TEMP_SDA, PIN_TEMP_SCL, TEMP_ADDR, I2C_FREQ_HZ, sleepWake);

  AdcSense.configure(PIN_ADC_MOSI, PIN_ADC_MISO, PIN_ADC_SCLK,
                     PIN_ADC_CS, PIN_ADC_READY, PIN_ADC_CLKIN);
  if (AdcSense.isOnline()) {
    AdcSense.printRegisters();
    // ⚠️ DELIBERATELY NOT zeroCurrent() HERE. It used to run at every boot,
    // with a comment admitting that is wrong on a live vehicle - and a car is
    // where this product lives. Booting with the alternator pushing 30 A would
    // record 30 A as "no current" and every reading afterwards would be that
    // much out, silently, with the board perfectly confident. The zero now
    // comes from NVS, and is re-measured only when somebody types `zero`.
    if (!Calib.hasZero())
      LOG.field("current zero", "NEVER zeroed - run 'zero' with no current flowing"
                " before trusting an amp reading");

  }
  // 0.48.0: the pins a sleep releases (SleepMode.h). On its wake, times
  // the boot and takes the probe straight from the ADC - so BEFORE
  // Sampler.begin(), while nothing else owns the bus. Order is the struct's:
  // LDO, LED r/g/b, temp sda/scl/addr/hz, ADC mosi/miso/sclk/cs/drdy/clkin.
  SleepMode.begin(SleepPins{PIN_ANALOG_LDO_EN, PIN_LED_R, PIN_LED_G, PIN_LED_B,
                            PIN_TEMP_SDA, PIN_TEMP_SCL, TEMP_ADDR, I2C_FREQ_HZ,
                            PIN_ADC_MOSI, PIN_ADC_MISO, PIN_ADC_SCLK, PIN_ADC_CS,
                            PIN_ADC_READY, PIN_ADC_CLKIN});
  SleepAuto.probed();   // a cycle's wake: does the reading say to stay up?
  // Take over the ADC and start consuming EVERY conversion. Until this
  // existed, poll() read one frame a second and binned the other 3905 - and
  // a crank dip bottoms out in 15-20 ms, so the event this product is for
  // would simply never appear in the data.
  // ⚠️ OUTSIDE THE isOnline() BLOCK. Sampler.begin() seeds the crank counter
  // from flash BEFORE its own ADC gate, so a board booted without the analog
  // PCB still reports the cranks it holds (crankCount is the app's only "is
  // there anything to fetch" signal) - but only if it is called. Inside this
  // block it was not, and that board reported 0. It refuses to start the
  // task itself when the ADC is offline.
  Sampler.begin();

  Console.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B);

  LOG.section("Battery health");
  /* ---- SOH from the crank already on flash, ONCE ------------------------- *
   * ⚠️ ONE EVALUATION AT BOOT, THEN ONLY THE MAILBOX. The record carries its
   * own temperature and rest voltage, so running it through the same gate
   * here is deterministic and gives the phone an SOH without waiting for the
   * next start; it is NOT the old replay, which re-judged the stored crank
   * against the LIVE temperature and an unanchored SOC on every boot.
   * g_last_soh_seq is seeded AFTER it, from the ring, so pollEstimators never
   * evaluates this crank a second time and only a crank that finishes from now
   * on - delivered by Sampler.takeFinishedCrank() - is considered.
   * ----------------------------------------------------------------------- */
  {
    CrankMeta m{};
    const bool haveCrank = Store.loadCrankMeta(0, &m);
    // The Rin commissioning check BEFORE this crank is judged: a re-commission
    // still pending at boot (saved by BLE, not yet by SocStore) clears the old
    // baseline first and names this crank, the old battery's, as already taken.
    refreshRinCommissioning(true, haveCrank ? m.seq : 0);
    if (haveCrank) evaluateCrankForSoh(m);
    else LOG.field("SOH", "no crank on flash yet - measured at the next engine start");
    g_last_soh_seq = Store.highestCrankSeq();
  }
  diagstore::begin();    // the newest start's diagnostics, and the last drive if a reset kept it (0.50.0)
  // ⚠️ NO ota::markHealthy() HERE ANY MORE (W1-097, W2-018). It sat at this
  // line, "last, and only here", and that was the same mistake it was written
  // to avoid, one function later: loop() had not run once and the task
  // watchdog below was not yet armed, so an image that panicked in loop()
  // thirty seconds after every boot was blessed on boot 1 and the fallback
  // slot - the whole point of the dual-OTA layout - was never used. The image
  // now confirms itself from loop(), through ota::pollHealth(), only after
  // 90 s of uptime with loop() keeping its cadence and the sampler producing
  // conversions (OtaPolicy.h, confirmCriteria).

  /* ---- the task watchdog, which was armed and watching nothing ----------- *
   * ⚠️ IT WAS ALREADY INITIALISED AND ALREADY USELESS. arduino-esp32's sdkconfig
   * sets CONFIG_ESP_TASK_WDT=y with a 5 s timeout, but subscribes only the
   * CORE-0 IDLE task - and every task this project creates lives on core 1
   * (CONFIG_ARDUINO_RUNNING_CORE=1 for loopTask, and the sampler is pinned to 1
   * explicitly). Core 0 runs Bluedroid alone. So the watchdog fired on nothing
   * this firmware could hang, which is exactly the class of fault Luke hit: the
   * board kept advertising while answering nothing and needed a power cycle.
   *
   * ⚠️ 10 SECONDS, NOT THE DEFAULT 5. finishCrank writes 32.9 KB to LittleFS on
   * the sampler task and a legitimate erase-heavy write can exceed 5 s. A
   * watchdog that reboots during normal operation is worse than none - it turns
   * a working board into a boot loop and destroys the very crank it was
   * recording.
   *
   * ⚠️ AND ONLY SAFE BECAUSE THE THREE UNBOUNDED Store PADDING LOOPS ARE NOW
   * BOUNDED (see padTo in Store.cpp). Arming a panic watchdog over a genuine
   * infinite loop converts a hang into a reboot loop, which is not a recovery.
   * ----------------------------------------------------------------------- */
  esp_task_wdt_init(10, true);   // 10 s, panic on expiry
  enableLoopWDT();               // subscribes loopTask and resets it each pass

  // ⚠️ WHY THE BOARD LAST RESET IS ON THE TITLE CARD, by name and in words. It
  // used to be this line ("Boot: reset reason N"): Luke's outage could not be
  // told apart from a brownout, a panic, a watchdog or his own power cycle -
  // and the difference decides whether the next fix is electrical or software.
  // Also on the wire as STATUS byte 28 since 0.26.0 (lib/Ble packStatus), so
  // the app records it with every connection; the card answers the same
  // question on a console with no phone present.
  //
  // LAST: every subsystem's state on one row, so a board that came up wrong
  // says so on the lines still on screen when the boot finishes.
  bootlog::summary(g_soc.soc(), g_soc.anchored());
}

/**
 * Put the ADC in STANDBY for the idle part of the duty cycle.
 *
 * ⚠️ NEVER WHILE THE SAMPLER COULD BE MID-CRANK. Only the two parked states
 * duty-cycle at all (dutyFor returns period 0 elsewhere), so the ADC is
 * continuous from the first accessory load onward - a starter is never sampled
 * through a standby gap that this code opened.
 */
static void applyDuty(car::State st) {
  // 0.47.0: park::duty IS car::dutyFor (continuous everywhere) unless the
  // console-only, hardware-unproven `park adcduty on` is set - and even then
  // only in the Light tier, never in Silent (whose wake path is the classifier).
  const car::Duty d = park::duty(st, g_park_tier, parkstore::config().adcDutyOptIn);
  if (d.periodMs == 0) {
    if (g_adc_parked) { AdcSense.wake(); g_adc_parked = false; }
    return;
  }
  const uint32_t now = millis();
  const uint32_t phase = (now - g_duty_mark_ms) % d.periodMs;
  const bool shouldConvert = phase < d.awakeMs;
  // !! HONOUR wake()'s RETURN. This discarded it and cleared g_adc_parked
  // regardless, so a refused WAKEUP left awake_ false while this code believed
  // the part was converting - and poll() early-returns on !awake_, so nothing
  // upstream could notice. Staying parked on failure at least keeps the retry
  // on the next burst instead of silently giving up.
  if (shouldConvert && g_adc_parked)        { g_adc_parked = !AdcSense.wake(); }
  else if (!shouldConvert && !g_adc_parked) { AdcSense.standby(); g_adc_parked = true;  }
}

// Feed the estimators from the sampler's aggregates. Called at loop rate; the
// dt is measured rather than assumed, because loop() is not a fixed period and
// a coulomb count built on a nominal interval accumulates a systematic error
// in whichever direction the loop actually runs.
/**
 * The states that log at the drive cadence.
 *
 * WARNING: ONE PREDICATE, ASKED TWICE. These two sites used to state the
 * condition separately - one ended the rest capture for everything non-Resting,
 * the other began it for these three - and since all three ARE non-Resting,
 * every pass through pollEstimators ended the capture and immediately began it.
 * Both functions guard against re-entry, but the pair left the flag exactly
 * where the other found it, so neither guard ever short-circuited. The cadence
 * was fine; the cost was two LOG lines per pass at a ~25 ms loop, about eighty
 * lines a second of serial, for the whole time the engine is running.
 */
static inline bool isDriveCapture(car::State st) {
  return st == car::State::Charging
      || st == car::State::RunningNotCharging
      || st == car::State::KeyOn;
}

/** The states in which a starter may engage at any moment - the flash is held. */
static inline bool isKeyState(car::State st) {
  return st == car::State::KeyOn || st == car::State::Cranking;
}

/**
 * Decide, THIS pass and BEFORE Store.poll(), whether the slow log may touch
 * the flash. Called from loop() every pass, finite reading or not.
 *
 * ⚠️ A LOG ROW IS A MULTI-SECOND FLASH REWRITE AND IT WAS SCHEDULED AT THE
 * MOMENT THE KEY TURNED (W2-011). KeyOn switched the drive capture on, the
 * 10 s interval made a row due in the same pass, Store::poll wrote it - 46
 * sector erases on a full ring - and the starter engaged while the erases
 * ran; the sampler saw about one conversion per 46 ms erase through the
 * inrush. Three of nine live cranks lost conversions that way with no flag on
 * the record. store::flashHold holds the flash through KeyOn and Cranking and
 * for kPostKeyHoldMs after leaving either (a failed start is retried within
 * seconds), with a kMaxHoldMs ceiling so a stuck KeyOn classification cannot
 * hold the log for ever. The rows are not dropped: Store keeps them in RAM and
 * flushes one per pass once the hold lifts. The crank RECORD is never held.
 */
static void applyFlashHold() {
  const uint32_t now = millis();
  if (g_left_key_valid && (now - g_left_key_ms) >= store::kPostKeyHoldMs) g_left_key_valid = false;
  const uint32_t sinceLeft = g_left_key_valid ? (now - g_left_key_ms) : UINT32_MAX;
  const uint32_t inKey     = isKeyState(g_last_state) ? (now - g_key_since_ms) : 0u;
  Store.setFlashHold(store::flashHold(g_last_state, sinceLeft, inKey));
}

/**
 * Publish the reading NVS held at boot, once the restore rule allows it
 * (0.34.0, B5.2, OCV-12; src/OcvSnapshot.h). Called every pass, after the
 * anchor block (so a reading taken this pass has already superseded it) and
 * before the per-pass publish (which then ORs bit 5 from g_ocv_unanchored).
 *
 * ⚠️ A PUBLISH, NEVER AN ANCHOR (amendment C9). No est::ocvAnchorDecision, no
 * setSoc, no restoreSoc: the counter's own state came back through
 * socstore::applyTo alone, and an hours-old reading taken before the reboot
 * must not move it. g_ocv_unanchored is set, so RawState byte 2 bit 5 says so.
 *
 * ⚠️ AND NOT THE REST. g_resting_since_ms, g_ocv (the windows) and
 * g_last_ocv_method are this boot's rest and are not touched: a reboot ends
 * the rest, and the next reading is a new rest's. C9 also asked for
 * g_last_ocv_method to be set to the restored method; that is deliberately
 * NOT done. The anchor block compares the LIVE windows' result with it, the
 * restored reading never enters those windows, and the classifier returns
 * Resting on its first quiet update - so a restored Extrapolated would have
 * silenced this boot's own first 65-minute reading (published nor anchored)
 * and a restored TrueRested its 12-hour one. Left at None, the first reading
 * after a reboot is judged exactly as it was before 0.34.0 (B5.2 build notes).
 *
 * Deferred while the clock is not synced this boot; refused for an epoch
 * before 2020 or after now, or one stamped on a boot whose clock was never
 * synced; dropped if `soc clear` removed the snapshot since boot. Decided
 * once, then never again this boot.
 */
static void pollOcvRestore() {
  if (!g_ocv_snap_pending) return;
  // A `soc clear` since boot removed the snapshot from NVS and from SocStore's
  // copy: the copy taken at boot must not be published after it (B5.2 review).
  if (socstore::ocvSnapshot(nullptr) != ocvsnap::Decode::Ok) {
    g_ocv_snap_pending = false;
    LOG("OCV: last reading from before the reboot - dropped: the snapshot was cleared");
    return;
  }
  // A reading older than the commissioned install date belongs to the battery
  // that was swapped out (a swap power-cycles the board): never republished
  // under the new one (B5.2 review round 2; ocvsnap::predatesInstall).
  if (ocvsnap::predatesInstall(g_ocv_snap.epoch, BLE.installedAt())) {
    g_ocv_snap_pending = false;
    LOG("OCV: last reading from before the reboot - dropped: it predates the commissioned install date",
        BLE.installedAt());
    return;
  }
  const ocvsnap::Restore r =
      ocvsnap::restoreDecision(g_ocv_snap.epoch, g_ocv_snap.stampSynced, Store.epochNow(), clockTrusted());
  if (r == ocvsnap::Restore::Defer) return;
  g_ocv_snap_pending = false;
  if (r == ocvsnap::Restore::Apply) {
    g_ocv_unanchored = true;
    live::RawState& rs = live::raw();
    live::beginRawWrite(rs);   // one frame describes one reading, bit 5 included
    ocvsnap::applyTo(g_ocv_snap, rs);
    live::endRawWrite(rs);
  }
  LOG("OCV: last reading from before the reboot", g_ocv_snap.volts, "V epoch", g_ocv_snap.epoch, "-",
      ocvsnap::restoreName(r), r == ocvsnap::Restore::Apply ? "(published, not anchored)" : "");
}

/**
 * Park sleep, once per pass (0.47.0; src/ParkSleep.h, docs/PLAN_PARK_SLEEP.md).
 *
 * ⚠️ EVERY PASS, INCLUDING PASSES WITH NO READING. It runs above
 * pollEstimators' `if (!haveReading) return;` on purpose: an ADC that stops
 * delivering is `measuring == false`, which takes the board out of Silent and
 * restarts advertising. Placed below that return, a board that went silent and
 * then lost its ADC would never be told, and would stay unreachable.
 *
 * ⚠️ THE WAKE IS THIS PASS, NOT A POLL. `st` is this pass's classification; a
 * KeyOn/Cranking/Charging/RunningNotCharging (or ParkedActive: a door) makes
 * the tracker return Awake/Light now, BLE gets the policy now, and
 * applyAdvertisingRate() restarts the advertiser before loop() returns. The
 * state-edge call further down then finds nothing left to change.
 */
static void pollPark(car::State st, const Aggregates& a, bool haveReading) {
  const uint32_t now = millis();
  const float dt = g_park_ms ? park::elapsedS(now, g_park_ms) : 0.0f;   // wrap-safe
  g_park_ms = now;

  park::Inputs in;
  in.st         = st;
  in.dtS        = dt;
  in.connected  = BLE.isConnected();
  in.sinceLinkS = BLE.secondsSinceLink();
  // A conversion this pass, above 1 V (the all-zero STANDBY failure reads 0 V), ADC online, sampler running.
  in.measuring  = park::measuringOf(haveReading, a.volts, AdcSense.isOnline(), Sampler.running());
  // Any raised fault, or the latched Rin jump (RawState kRawRinJump): never silent over an alarm.
  in.alert      = park::alertOf(Fault.any(), socstore::rinBaseline().jumped);
  // A failed or timed-out advertising start since the last drive: no Silent until the next one.
  if (park::isDrive(st)) BLE.clearAdvertiserFault();
  in.advFault   = BLE.advertiserFaulted();
  // The decline signal: the classifier's settled rest voltage as SOC - the current channel plays no part.
  const float rv = g_car.restVolts();
  in.voltSoc    = isfinite(rv) ? est::socFromOcv(rv, commissionedChemistry(), g_temp_c) : NAN;
  in.countSoc   = live::get().socPct;   // NaN unless anchored with a capacity

  park::Tracker& t = parkstore::tracker();
  const park::Tier tier = t.update(parkstore::config(), in);
  const bool watch = t.watch();
  // The beacon (Silent's failsafe window) advertises at the watch rate; it is
  // not logged, it opens every 30 minutes.
  const bool advUp = watch || t.beacon();
  BLE.setParkPolicy((uint8_t)tier, advUp);
  StatusLed.setParked(tier != park::Tier::Awake || SleepAuto.inWindow());
  if (tier != g_park_tier || watch != g_park_watch) {
    LOG("Park:", park::tierName(g_park_tier), "->", park::tierName(tier), watch ? "(watch)" : "",
        "after", t.quietSeconds() / 3600u, "h parked; not silent because:", park::holdName(t.hold()));
    g_park_watch = watch;
  }
  if (tier != g_park_tier || advUp != g_park_adv) {
    g_park_tier = tier;
    g_park_adv  = advUp;
    BLE.applyAdvertisingRate();
  }
  parkstore::poll(Store.flashHeld());
}

static void pollEstimators() {
  const uint32_t now = millis();
  if (!g_last_estimate_ms) {
    g_last_estimate_ms = g_window_started_ms = now;
    Sampler.chargeInterval(nullptr, nullptr, nullptr, nullptr);   // boot-time charge belongs to no pass
    return;
  }
  const float dt = (now - g_last_estimate_ms) / 1000.0f;
  if (dt < 0.05f) return;

  const Aggregates a = Sampler.snapshot();
  // WARNING: THE dt IS CONSUMED BELOW THIS GUARD, NOT ABOVE IT. The assignment
  // used to sit three lines up, so on any pass where the sampler had no finite
  // reading the elapsed time was marked spent and the sample it was meant to
  // integrate was dropped. g_volts is NAN from boot until the first successful
  // conversion and after any window reset, so the coulomb counter under-counted
  // in the SAME DIRECTION every time - which is the shape that does not average
  // out. The comment two lines above promises the opposite.
  //
  // ⚠️ AND THE GUARD IS NO LONGER A return (W1-031). It used to leave the
  // function, so with the ADC silent at boot NOTHING below ran: the RawState
  // went out as its struct initialiser and twelve rows of exactly that -
  // null gains, null rating, zero everything - sit in the cloud as
  // estimator_state. Only what needs a finite reading now waits for one:
  // integration, classification, the OCV windows and SOH. The publish block
  // and socstore::poll run on EVERY pass, so the wire carries the tracker's
  // real state - restored gains, reboot count, commissioned rating, last save -
  // and a flag saying whether the estimators have run. Publishing without
  // finite volts does not publish stale accumulators; they simply did not
  // advance.
  const bool haveReading = isfinite(a.volts);
  car::State st = g_car.state();   // the last classification; Unknown until there is one
  float diagAmps = NAN;            // this pass's mean current, for the diagnostics below
  if (haveReading) {
    g_last_estimate_ms = now;
    g_estimators_ran = true;

    // The log stamps whatever the estimator last knew. Anchored-or-not travels
    // with it, because an unanchored number must still be written as the
    // "not computed" sentinel rather than as a percentage - see Store::setSoc.
    // ⚠️ THE SAME PREDICATE AS est.socPct BELOW (0.34.0, O5): anchored AND a
    // capacity. Anchored at capacity 0 the counter cannot move, and the log
    // wrote that frozen number as a measurement while the wire said NaN.
    Store.setSoc(g_soc.soc(), g_soc.anchored() && g_soc.capacityAh() > 0.0f);

    const car::State prevSt = st;   // g_car.state() before this pass's reading
    st = g_car.update(a.volts, a.amps, dt);
    // ⚠️ A LOG ROW AT EVERY PARKED LOAD TRANSITION (0.34.0, B5.2, OCV-11). With
    // the engine off, Resting <-> ParkedActive/KeyOn asks Store for a row on
    // this pass's Store.poll(), whatever the cadence - a 53 s wake no longer
    // falls between two 60 s rows. One request per 10 s at most; an edge inside
    // the 10 s is deferred to the end of it, not dropped. src/LogTrigger.h.
    if (g_load_rows.step(prevSt, st, !g_car.engineOn(), now)) {
      Store.requestRow();
    }
    // ⚠️ THE CACHED TEMPERATURE, NOT readCelsius(). That call is a blocking I2C
    // transaction; at loop rate it would put ~50 bus transactions a second
    // alongside the sampler's SPI traffic to feed a value that moves over
    // minutes. TempSense.poll() already refreshes it about once a second.
    /* ---- the park window, BEFORE the sample it governs ----------------- *
     * ⚠️ ORDER IS LOAD-BEARING HERE, AND IT WAS WRONG IN 0.21.0. These calls
     * lived in the `st != g_last_state` block further down, which runs AFTER
     * g_soc.sample() in the same pass. Two consequences, both silent:
     *
     *   - The pass that first classifies Cranking folded the STARTER's current
     *     into the park accumulator before endPark() closed it. One pass at
     *     20 Hz is ~25 As of a -500 A crank, and because endPark() does not
     *     clear the totals, that pollution stayed in the last park's figures
     *     for the app to read. Against a healthy 180 As quiescent total it is
     *     a 14 % error on the number the whole feature reports.
     *   - Every sample used the PREVIOUS pass's quiescent flag.
     *
     * Called unconditionally rather than on a transition because both are
     * idempotent by construction - which is what startPark() was written to
     * be. */
    if (st == car::State::Cranking || st == car::State::Charging) {
      g_soc.endPark();
    } else if (st == car::State::Resting || st == car::State::ParkedActive) {
      g_soc.startPark();
    }
    // ⚠️ QUIESCENT IS Resting ALONE, NOT "engine off". ParkedActive means
    // something is drawing more than 0.5 A and KeyOn means the key is in - a
    // mean taken across those is somebody using the car, not a fault. A 200 mA
    // parasitic drain sits below that 0.5 A threshold and therefore classifies
    // as Resting, which is exactly where it needs to be counted.
    g_soc.setQuiescent(st == car::State::Resting);

    // ⚠️ THE FULL-RATE MEAN OVER THIS PASS, NOT a.amps (audit item 18). a.amps
    // is one 256 us conversion; the sampler integrated every conversion since
    // the last pass into its own accumulator. See soc::intervalAmps.
    //
    // ⚠️ AND ONLY WHAT THE CURRENT GUARD ACCEPTED (0.34.0, B4.7, SOC-2). The
    // refused amp-seconds are never counted, and their time is not filled:
    // soc::passCharge scales the pass's dt to the accepted fraction, and a pass
    // with only refused current calls no sample() at all. The refusal is noted
    // instead (minus the blanking after a start or re-init), and RawState byte 2
    // bit 6 says so while more than 1 s has been refused since the anchor. The
    // park accumulators and the trip sums are inside sample(), so they get the
    // same filtered amps. The 10-18 ground test (+1,200 A for 21-24 s) added
    // +11.9 points of charge that never flowed; it adds nothing now.
    double passAs = 0.0, passSeconds = 0.0, refusedAs = 0.0, refusedS = 0.0;
    Sampler.chargeInterval(&passAs, &passSeconds, &refusedAs, &refusedS);
    double blankedAs = 0.0, blankedS = 0.0;
    Sampler.lastBlanked(&blankedAs, &blankedS);
    if (refusedS > 0.0) g_soc.noteRefused(refusedAs - blankedAs, refusedS - blankedS);
    // SOC-5: the board's own draw is subtracted only once it is measured AND the
    // P7 path test recorded that it bypasses the shunt (Calib selfCurrentSet,
    // amendment C15). Otherwise 0, and the band carries it (app bands.ts).
    g_soc.setSelfCurrent(Calib.selfCurrentSet() ? Calib.selfCurrentA() : 0.0f);
    {
      const float fs = iguard::fullScaleAmps(Calib.shuntOhms());
      const bool fallbackOk = iguard::currentVerdict(a.volts, a.amps, fs) == iguard::IVerdict::Accept;
      const soc::PassCharge pc = soc::passCharge(passAs, passSeconds, refusedS, a.amps, fallbackOk, dt);
      if (pc.integrate) g_soc.sample(pc.amps, g_temp_c, pc.dt);
      // 0.49.0: the zero and its tempco from the car's own rest (AutoZero.h). AFTER
      // sample(): at known rest it takes back what this pass just counted.
      zerostore::PollInputs z;
      z.volts = a.volts; z.amps = pc.amps; z.dtS = pc.dt; z.tempC = g_temp_c;
      z.integrated = pc.integrate; z.refused = refusedS > 0.0;
      z.active = a.cranking || (car::telemetryFlags(st) & car::kTfEngineRunning) != 0;
      zerostore::poll(z, g_soc);
      diagAmps = pc.integrate ? pc.amps : a.amps;
    }

    // REST_8H's engine clock (C16): ENGINE_RUNNING states or 5 A either way this
    // pass (refused current included - more evidence can only make REST_8H
    // rarer). Stamps move later by the clock residual; activity on an unsynced
    // clock makes the reference unknown. Queued for NVS at each episode's end
    // and every 10 min during one; the sampler latches the reference at a trigger.
    {
      const float allA = soc::intervalAmps(passAs + refusedAs, passSeconds + refusedS, a.amps);
      const bool engine = (car::telemetryFlags(st) & car::kTfEngineRunning) != 0
                          || fabsf(allA) >= crank::kEngineEvidenceAmps;
      const uint32_t ep = crank::engineEvidenceEpoch(clockTrusted(), Store.epochNow());
      g_engine.note(engine, ep, soc::clockAllowanceReadS(clk::secondsSinceSync()));
      if (g_engine.dirty) { socstore::noteEngineEpoch(g_engine.persistValue()); g_engine.markQueued(ep); }
      Sampler.setRestReference(g_engine.refForCrankNow(ep));
    }

    // The CDR reports SOC every minute; the window close is what applies it.
    if (now - g_window_started_ms >= 60000u) {
      g_window_started_ms = now;
      g_soc.closeWindow();
    }
  }

  // The capacity the tracker divides by, from the battery the app commissioned
  // - re-read every pass, finite reading or not, because a re-commission is a
  // configuration event rather than a measurement. See refreshCapacity().
  refreshCapacity();
  refreshRinCommissioning();

  // 0.50.0: the charging-system diagnostics see EVERY pass, reading or not: a
  // drive closes on time passing, not on a reading arriving (DiagStore.h).
  {
    diagstore::PollInputs d;
    d.have = haveReading; d.volts = a.volts; d.amps = diagAmps; d.tempC = g_temp_c; d.st = st;
    diagstore::poll(d);
  }

  /* ---- anchor and learn, on a true rest --------------------------------- *
   * Resting is the only state where terminal voltage is open-circuit voltage,
   * and OCV is the only independent measure of charge this board has. So it is
   * both the anchor for the counter and the truth the learning step compares
   * against. Behind the finite-volts guard: a NaN reading is neither a rest
   * sample nor evidence that the rest has ended.
   * ----------------------------------------------------------------------- */
  if (!haveReading) {
    // nothing to add to the windows and no state to act on this pass
  } else if (st == car::State::Resting) {
    if (g_resting_since_ms == 0) {
      // A sleep cycle's wake: the car rested through the sleep too. Never 0,
      // which means "not resting"; the subtraction may wrap, and so does its use.
      g_resting_since_ms = now - SleepAuto.takeRestCarryMs();
      if (g_resting_since_ms == 0) g_resting_since_ms = 1;
      g_ocv.reset();
      g_ocv_logged_horizon = 0;
      // Capture the recovery curve at a resolution worth plotting - see the
      // note on Store::beginRestCapture.
      Store.beginRestCapture();
    }
    const uint32_t restedMs = now - g_resting_since_ms;

    // ⚠️ STOP AFTER THE WINDOWS CLOSE, NOT WHEN THE REST DOES. A parked car
    // rests for days; logging every 10 s for all of it would fill the 10,000
    // row ring in 28 hours and throw away the week of history the log is for.
    // Everything interesting happens in the first 65 minutes.
    if (Store.restCapturing() && restedMs > ocvw::kW2EndMs + 5u * 60u * 1000u) {
      Store.endRestCapture();
    }

    // ⚠️ FED EVERY PASS, WHICH IS WHAT MAKES THE WINDOW AVERAGES MEAN
    // ANYTHING. Each of the CDR's windows is twenty minutes; at this loop rate
    // that is tens of thousands of samples. Duty cycling is disabled
    // (CarState.h dutyFor); a window can still be thin after a reboot or a
    // busy loop, which is what kMinSamplesPerWindow refuses.
    g_ocv.add(restedMs, a.volts);

    // 0.41.0: the 2-10 h projection is computed and printed, not published, until
    // the app can tell it from a measurement (ocvw::kPublishProjection).
    if (!ocvw::kPublishProjection) {
      const ocvw::Result pr = g_ocv.evaluate(NAN, true);
      if (pr.method == ocvw::Method::Projected12h && pr.horizon > g_ocv_logged_horizon) {
        g_ocv_logged_horizon = pr.horizon;
        LOG("OCV: 12h projection (not published)", pr.volts, "V +/-", pr.uncertainty * 1000.0f,
            "mV from", ocvw::kHorizonEndMs[pr.horizon] / 60000u, "min; dips removed", g_ocv.despikedBins());
      }
    }
    // ⚠️ AFTER A CYCLE'S WAKE THE REST IS ALREADY 12 h OLD ON THE FIRST PASS, before
    // the first temperature. A reading judged then is refused for its missing
    // temperature and never retried (once per method), so wait up to a minute for one.
    const bool early = SleepAuto.restCarried() && !isfinite(g_temp_c) && now < 60000u;
    const ocvw::Result ocv = g_ocv.evaluate(early ? NAN : Sampler.restVolts(), ocvw::kPublishProjection);
    if (ocv.method != ocvw::Method::None && isfinite(ocv.volts)) {
      // ⚠️ THE COMMISSIONED CHEMISTRY AND THE TEMPERATURE OF THIS READING
      // (cross:X-01, B08). The one-argument form was the Flooded BCI table
      // uncorrected, and before 0.28 the CDR's straight line: an AGM battery's
      // 12.70 V rested is 85.7 % on its own curve and 100 % on Flooded's, so
      // the board and the phone disagreed by 10-20 points from the SAME anchor
      // and nobody could tell method drift from coulomb drift. g_temp_c is the
      // temperature the voltage was read at - the same value rs.lastOcvTempC
      // records. ⚠️ socFromOcv treats NaN as 25 C, so on a NaN temperature this
      // figure is for the console line only: the decision below refuses to
      // anchor on it (0.34.0, decision D6 - never assume 25 C).
      const float socTrue = est::socFromOcv(ocv.volts, commissionedChemistry(), g_temp_c);

      // ⚠️ CLOSE THE TRIP BEFORE RE-ANCHORING, and only once per rest.
      // g_trip_open is the latch; without it every pass after 65 minutes
      // would close (or learn from) the same trip again.
      // ⚠️ LEARNING IS OFF (soc::Tracker::kLearnEnabled, decision D8): one
      // trip's evidence moves a gain by more than the seed's own uncertainty
      // (Soc.h learn()). The window is closed without learning so the trip
      // totals keep their meaning. Were learning re-enabled, it still never
      // runs on an unmeasured temperature (no 25 C default).
      if (g_trip_open && g_soc.anchored()) {
        if (soc::Tracker::kLearnEnabled && isfinite(g_temp_c)) {
          const float tAvg = isfinite(g_last_rest_temp) ? g_last_rest_temp : g_temp_c;
          LOG("SOC: trip ended - counter", g_soc.soc(), "% vs OCV", socTrue,
              "% (", ocv.volts, "V by",
              ocvMethodName(ocv.method), "); learning");
          g_soc.learn(socTrue, tAvg);
          // An NVS write on loopTask: named in the crumbs so a watchdog death
          // here reads SocStore, not Estimators (CrashReport.h).
          crash::loopPhase(crash::LP_SocStore);
          socstore::saveNow(g_soc, Store.epochNow());
          crash::loopPhase(crash::LP_Estimators);
        } else {
          LOG("SOC: trip ended - counter", g_soc.soc(), "% vs OCV", socTrue,
              "% (", ocv.volts, "V by", ocvMethodName(ocv.method), "); learning is off");
          g_soc.closeTrip();
        }
        g_trip_open = false;
      }

      // ⚠️ ONCE PER METHOD CHANGE, NOT ONCE PER PASS. The extrapolation lands
      // at 65 minutes and the direct reading supersedes it at 12 hours; each
      // is considered once, and g_last_ocv_method is set whatever the
      // decision, so a refused reading is not retried every pass on the same
      // number.
      if (ocv.method != g_last_ocv_method || ocv.horizon != g_last_ocv_horizon) {
        // ⚠️ WHICH READINGS MAY MOVE THE COUNT (0.34.0, B2.6; src/OcvAnchor.h).
        // Every reading is published below. It anchors only with a measured
        // temperature, and a 65-minute result anchors only a counter that has no
        // anchor yet: on 733a those read 17-186 mV high, and 5 of 9 ended at
        // exactly 100 % (recounted from the log rows, app DATA_REVIEW).
        const est::OcvAnchorDecision d = est::ocvAnchorDecision(ocv.method, ocv.volts, g_temp_c, g_soc.anchored());
        if (d.anchor) {
          // The epoch only when the clock is trustworthy: it is what the age is
          // counted from after a reboot, and a guessed one makes a stale anchor
          // look fresh. Moved earlier by the clock's residual (anchorStampNow).
          // millis() gives the exact age within this boot.
          g_soc.setSoc(socTrue, d.kind, millis(), clockTrustedToStamp() ? anchorStampNow() : 0u);
        }
        g_ocv_unanchored = !d.anchor;
        g_last_ocv_method = ocv.method;
        g_last_ocv_horizon = ocv.horizon;
        g_last_rest_temp = g_temp_c;

        live::RawState& rs = live::raw();
        // ⚠️ BRACKETED, NOT BARE (W2-073). The BLE task copies this struct from
        // another core; V0/V1/V2 and the method describe ONE reading and a copy
        // landing between two of these stores pairs this rest's V0 with the
        // last one's V2. Live.h explains why the helpers, and never `seq++`.
        // ⚠️ PUBLISHED WHETHER OR NOT IT ANCHORED. The reading is a measurement;
        // only the anchor is refused. lastOcvTempC may be NaN, and is then the
        // reason (kRawOcvUnanchored in byte 2 says it did not anchor).
        live::beginRawWrite(rs);
        rs.lastOcvVolts   = ocv.volts;
        rs.lastOcvTempC   = g_temp_c;
        rs.lastOcvEpoch   = Store.epochNow();
        rs.lastOcvRestedS = restedMs / 1000u;
        rs.ocvMethod      = (uint8_t)ocv.method;
        rs.ocvV0          = ocv.v0;
        rs.ocvV1          = ocv.v1;
        rs.ocvV2          = ocv.v2;
        // ⚠️ KEPT EVEN ONCE THE TRUE READING SUPERSEDES IT. Having the
        // prediction and the 12-hour truth for the SAME rest is what turns the
        // CDR's 0.3% into something measurable on this battery rather than
        // cited from a slide.
        rs.ocvExtrapolated = ocv.extrapolated;
        // ⚠️ THE ANCHOR FIELDS GO IN THE SAME SECTION AS THE READING (B2.6
        // review). The per-pass block below writes them too, but the LOG below
        // can block on serial; a BLE copy taken in that gap would pair THIS
        // reading with the LAST one's bit 5, kind and age. Written here, one
        // frame always describes one reading. The per-pass writes stay.
        rs.flags = (uint8_t)((rs.flags & ~live::kRawOcvUnanchored) | (d.anchor ? 0 : live::kRawOcvUnanchored));
        rs.anchored      = g_soc.anchored() ? 1 : 0;
        rs.anchorKind    = g_soc.wireKindBit();
        rs.anchorAgeCode = g_soc.wireAgeCode(millis(), anchorAgeNow(), clockTrusted());
        live::endRawWrite(rs);
        // B5.2 (OCV-12): this reading is the one a reboot must not lose - queued
        // for NVS exactly as published (SocStore writes it when the flash hold
        // lifts) - and it supersedes any reading still waiting to be restored.
        g_ocv_snap_pending = false;
        socstore::noteOcvReading(ocvsnap::fromRaw(rs, !d.anchor, clockTrusted()));

        LOG("OCV:", ocv.volts, "V ->", socTrue, "% after", restedMs / 60000u, "min by",
            ocvMethodName(ocv.method), "( V0", ocv.v0, "V1", ocv.v1, "V2", ocv.v2, ") -",
            est::anchorReasonName(d.reason));
        // 0.41.0: which horizon, how sure, and how many 10 s bins the dip filter
        // replaced this rest (RestDespike.h).
        if (ocv.method == ocvw::Method::Projected12h)
          LOG("OCV: projected from", ocvw::kHorizonEndMs[ocv.horizon] / 60000u, "min, +/-",
              ocv.uncertainty * 1000.0f, "mV; dips removed", g_ocv.despikedBins());
      }
    }
  } else {
    // Reset on the edge out of a rest, not every pass: the windows are ~1 KB now
    // (six horizons and the dip filter), and the next rest resets them anyway.
    if (g_resting_since_ms != 0) g_ocv.reset();
    g_resting_since_ms = 0;
    g_last_ocv_method = ocvw::Method::None;
    g_last_ocv_horizon = 0;
    // WARNING: DO NOT END THE REST CAPTURE HERE. Sixty-five lines below,
    // Charging / RunningNotCharging / KeyOn all call Store.setDriveCapture(true),
    // which IS beginRestCapture() - and all three of those take this same
    // non-Resting branch. So every pass ended the capture and then began it
    // again: both functions guard against re-entry, but the pair left the flag
    // exactly where the other found it, so neither guard ever short-circuited.
    // The cadence was fine; the cost was two LOG lines per pass at a ~25 ms
    // loop - roughly eighty lines a second, 5.4 kB/s against 11.5 kB/s of
    // serial - for the whole time the engine is running. Log::operator() writes
    // straight to Serial and BLOCKS once the 2048-byte TX buffer fills, so this
    // perturbed loop timing on exactly the surface we are chasing reboots on.
    //
    // So: end it for every state EXCEPT the three that are about to begin it
    // again. That is the original intent with the thrash removed, and it is
    // deliberately the same three-state test as the setDriveCapture call below
    // rather than a narrower one - ParkedActive, Cranking and Unknown all still
    // stop the capture, exactly as before.
    if (!isDriveCapture(st)) Store.endRestCapture();
  }

  // The reading from before the reboot, once the clock allows (B5.2, C9: never an anchor).
  pollOcvRestore();

  // Publish what BLE reports. Written as whole words; see Live.h.
  live::Estimates& est = live::get();
  est.carState = (uint8_t)st;
  // ⚠️ A PERCENTAGE NEEDS BOTH AN ANCHOR AND A CAPACITY (W2-008). Anchored
  // with capacityAh 0 - a rest before any commissioning - the counter holds
  // the OCV's figure but cannot advance it, and publishing it would present a
  // frozen number as a live one. NaN here is TF_SOC_VALID clear on the wire.
  // The anchor itself is kept: it is the night in the driveway that cannot be
  // recreated, and the moment a rating arrives the counter runs from it.
  est.socPct = (g_soc.anchored() && g_soc.capacityAh() > 0.0f) ? g_soc.soc() : NAN;

  // ⚠️ PUBLISHED EVERY PASS, NOT ONLY WHEN SOMETHING HAPPENS - AND NOT ONLY
  // WHEN THE ADC ANSWERS. These are the accumulators a later algorithm will be
  // re-run over, and a phone that syncs at an arbitrary moment must find them
  // current rather than as of the last interesting event. On a pass with no
  // finite reading they are the same values as the pass before, which is the
  // truth; what changes is that the frame now SAYS whether the estimators have
  // run, so a board that never got a conversion is not mistaken for one that
  // measured zero.
  {
    live::RawState& rs = live::raw();
    const soc::Gains& g = g_soc.gains();
    // ⚠️ THE SEQLOCK, WRITER SIDE (W2-073). parkRestAs and parkRestSeconds are
    // divided one by the other on the phone, and startPark() zeroes both in
    // consecutive stores; a BLE-task copy taken between them paired one park's
    // amp-seconds with the next park's seconds and the app stored the result.
    // Odd while this block runs, even when done; snapshotRaw() retries on odd
    // or changed. Nothing may return between these two calls.
    live::beginRawWrite(rs);
    // Both bits stated explicitly: bit 1 is the parkRestAs semantics this
    // firmware uses (Live.h), bit 0 is whether a finite reading has been seen.
    rs.flags = live::kRawParkRestIsNet | (g_estimators_ran ? live::kRawEstimatorsRan : 0);
    if (socstore::rinBaseline().jumped) rs.flags |= live::kRawRinJump;   // audit item 17
    if (TempSense.stuck()) rs.flags |= live::kRawTempStuck;   // 0.33.0: why the temperature is null
    if (g_ocv_unanchored) rs.flags |= live::kRawOcvUnanchored; // 0.34.0: lastOcv* did not anchor
    if (g_soc.currentRefused()) rs.flags |= live::kRawCurrentRefused; // 0.34.0 (B4.7): > 1 s refused since the anchor
    rs.guardRefusedAs = (float)g_soc.refusedAs();        // console only, not on the wire
    rs.guardRefusedS  = (float)g_soc.refusedSeconds();
    rs.selfCurrentA   = g_soc.selfCurrent();
    rs.tripChgAs = (float)g_soc.tripChargeAs();
    rs.tripDsgAs = (float)g_soc.tripDischargeAs();
    rs.parkAs           = (float)g_soc.parkAs();
    rs.parkSeconds      = (uint32_t)g_soc.parkSeconds();
    rs.parkRestAs       = (float)g_soc.parkRestAs();
    rs.parkRestSeconds  = (uint32_t)g_soc.parkRestSeconds();
    rs.parkOpen         = g_soc.parkOpen() ? 1 : 0;
    for (int i = 0; i < 4; i++) { rs.gainsChg[i] = g.chg[i]; rs.gainsDsg[i] = g.dsg[i]; }
    // The LAST save, not the boot-time snapshot's stamp - see socstore::lastSaveEpoch.
    rs.stateSavedAt = socstore::lastSaveEpoch();
    rs.reboots      = socstore::snapshot().reboots;
    // NaN, not 0, when uncommissioned: the app reads NaN as "no rating" and 0
    // as a battery rated at zero amps.
    rs.ratedCca     = g_battery_cca > 0.0f ? g_battery_cca : NAN;
    rs.capacityAh   = capacityAhForWire();   // bytes 73-74: the Ah the counter divides by
    rs.anchored     = g_soc.anchored() ? 1 : 0;
    // Byte 1 bits 1-7 (0.34.0, B2.6): the anchor's kind - 1 only for a 12-hour
    // reading taken this boot, never a restored one (C8) - and its age code.
    // Not short: rounded up, the millis() age latched past 155 h (Soc.h), and
    // both clock ends widened by the residual (anchorAgeNow). packRawState
    // sends 0x00 when unanchored whatever these hold.
    rs.anchorKind    = g_soc.wireKindBit();
    rs.anchorAgeCode = g_soc.wireAgeCode(millis(), anchorAgeNow(), clockTrusted());
    // Bytes 100-103: the heap's low-water mark since boot. The free heap in
    // DeviceInfo is the figure at the instant of the read, which a 32.9 KB
    // scratch allocation or a Bluedroid burst can move by tens of KB between
    // two reads; the minimum is the number that says how close the board came
    // to a failed malloc (W1-016..020). 0 = not reported, as older boards send.
    rs.minFreeHeap  = esp_get_minimum_free_heap_size();
    // Bytes 75, 93-95, 121: the storage health Store caches. It is measured
    // at boot, before every write that can need a new block (each waveform,
    // each log/summary segment start - about every 5.7 h at one row a minute),
    // after each crank save and after a clear; never here, because usedBytes()
    // walks the filesystem. The flag says the five bytes mean something.
    {
      const StoreHealth sh = Store.health();
      if (sh.valid) {
        rs.flags |= live::kRawStoreHealth;
        rs.fsFreeBlocks    = sh.freeBlocks;
        rs.fsFreeMinBlocks = sh.freeMinBlocks;
        rs.wavesStored     = sh.wavesStored;
        rs.lastSaveResult  = sh.lastSaveResult;
        rs.savesRefused    = sh.savesRefused;
      }
    }
    // Byte 3 on the wire: the classifier's state, so the app sees the SAME
    // state the telemetry flags were derived from (cross:X-05) - before this
    // the phone inferred "running" and "at rest" from a voltage threshold and
    // could never say "running, not charging". Unknown (0) until the first
    // classification, which the app reads as null.
    rs.carState     = (uint8_t)st;
    // The board's own rest clock, so the app can show the 65-minute progress
    // instead of guessing from a timer that only runs while it is connected.
    rs.resting      = (st == car::State::Resting) ? 1 : 0;
    rs.restedS      = g_resting_since_ms ? (millis() - g_resting_since_ms) / 1000u : 0u;
    live::endRawWrite(rs);
  }

  crash::loopPhase(crash::LP_SocStore);      // the ten-minute NVS save lives in here
  // Not in a sleep cycle's window: every wake is a boot, so this would write
  // ~14 NVS entries a minute and stamp the old state of charge as fresh. The
  // count goes down with the board in RTC memory instead (SleepCycle.h, carrySoc).
  if (!SleepAuto.inWindow()) socstore::poll(g_soc, Store.epochNow());
  crash::loopPhase(crash::LP_Estimators);
  pollPark(st, a, haveReading);   // BEFORE the haveReading return - see pollPark()

  // Everything from here on acts on THIS pass's reading: a crank evaluated
  // against it, a capture mode chosen by it, a transition seen in it.
  if (!haveReading) return;

  // ⚠️ SOH ONLY FROM A CRANK THAT PASSES THE GATE, AND ONLY FROM THE MAILBOX.
  // The sampler's two crank lines, printed here so a print can never cost a conversion (Sampler.cpp, DeferredLog).
  Sampler.printDeferredLog();

  // Sampler.takeFinishedCrank() hands over each finished, crank-gated record
  // exactly once, AFTER finishCrank has written it - the crankCount() diff it
  // replaces fired before the write and read the previous crank (W2-091).
  // The seq test is belt and braces over the boot-time evaluation in setup().
  {
    CrankMeta m{};
    if (Sampler.takeFinishedCrank(&m) && m.seq > g_last_soh_seq) {
      g_last_soh_seq = m.seq;
      evaluateCrankForSoh(m);
      diagstore::crankFinished(m);   // 0.50.0: what its waveform says, and a drive begins
      // C16: a crank's end is engine evidence (the sampler also keeps it for a
      // re-crank before this pass sees it). Unsynced: 0, so the reference goes unknown.
      const uint32_t ep = crank::engineEvidenceEpoch(clockTrusted(), Store.epochNow());
      g_engine.note(true, ep, soc::clockAllowanceReadS(clk::secondsSinceSync()));
      if (g_engine.dirty) { socstore::noteEngineEpoch(g_engine.persistValue()); g_engine.markQueued(ep); }
    }
  }

  // ⚠️ FAST LOGGING WHILE THE ENGINE IS UP, not only while resting. A drive is
  // the other window where the log is the only record of what happened, and it
  // is the one a route will eventually be coloured by. Bounded by the drive's
  // own length, which is minutes.
  //
  // ⚠️ AT KeyOn THIS MAKES A ROW DUE IN THE SAME PASS, AND THAT ROW USED TO BE
  // THE FLASH WRITE THE STARTER ENGAGED OVER (W2-011). It still becomes due -
  // the KeyOn window belongs in the chart - but applyFlashHold() has already
  // told Store to keep it in RAM, so it reaches the flash about five seconds
  // after the key state ends, never while a crank is plausible.
  if (isDriveCapture(st)) {
    Store.setDriveCapture(true);
  }

  if (st != g_last_state) {
    // ⚠️ THE SAMPLE RATE FOLLOWS THE STATE, AND THIS IS THE POWER SAVING. A
    // parked car does not need 3906 conversions a second; 13 mA sustained is
    // 9.4 Ah over a 30-day park. Key-on goes straight back to full rate so the
    // starter is never sampled slowly - a human takes at least half a second
    // between ACC and the starter, which is the margin this relies on.
    LOG("Car:", car::name(g_last_state), "->", car::name(st),
        "at", a.volts, "V", a.amps, "A; ADC duty", car::dutyPercent(st), "%");
    if (st == car::State::Cranking || st == car::State::Charging) {
      g_soc.startTrip();
      g_trip_open = true;      // so the next settled rest can learn from it
    }
    // The flash hold's clocks - see applyFlashHold(). KeyOn -> Cranking is one
    // continuous key period, so only the edges into and out of the pair count.
    const bool wasKey = isKeyState(g_last_state), nowKey = isKeyState(st);
    if (nowKey && !wasKey) g_key_since_ms = now;
    if (wasKey && !nowKey) { g_left_key_ms = now; g_left_key_valid = true; }
    // The park window and the quiescent flag are handled above, before
    // g_soc.sample(), because a crank must not be counted into a park.
    // ⚠️ RE-APPLIED ON EVERY TRANSITION, INCLUDING INTO Resting. The saving
    // only exists if the rate actually comes back DOWN after a drive - a board
    // that speeds up for a crank and never slows again advertises at 7 mA for
    // the rest of the week, which is worse than never having optimised it.
    BLE.applyAdvertisingRate();
    g_last_state = st;
    g_duty_mark_ms = now;
  }
  applyDuty(st);
}

void loop() {
  /* ---- the breadcrumbs the watchdog reads at death (CrashReport.h) -------- *
   * ⚠️ THE FEED STAMP FIRST, THEN A PHASE BEFORE EVERY STEP, Idle AFTER THE
   * LAST. enableLoopWDT() feeds the real watchdog between passes; this stamp
   * is the same fact in RTC memory, so the ISR can tell "loopTask stopped
   * feeding" from "IDLE0 was starved while loopTask kept its cadence" - the
   * two hypotheses the live data could not separate. The phase names the
   * step a 10 s stall was in. A step added here without a phase before it is
   * reported under the previous step's name; test/mainwiring_vectors.cpp
   * pins the order. These are single stores; they cost nothing measurable.
   * ----------------------------------------------------------------------- */
  crash::loopFed();
  crash::loopPhase(crash::LP_BlePoll);
  BLE.poll();            // BLE housekeeping (advertising restart, STATUS notify); names its own sub-steps
  crash::loopPhase(crash::LP_Estimators);
  pollEstimators();      // car state, coulomb counting, sample-rate policy
  crash::loopPhase(crash::LP_Console);
  Console.poll();        // serial command line; non-blocking
  // 0.48.0: a queued `sleep` runs here, after the reply has had its flush delay,
  // and a wake's report prints here on the first pass. Does nothing otherwise
  // (SleepMode.h).
  SleepMode.poll();
  {
    // What the count is now, for the sleep cycle to take down with it (SleepCycle.h).
    sleepcycle::SocNote n = sleepcycle::noSoc();
    n.anchored = g_soc.anchored(); n.restored = g_soc.anchorRestored(); n.soc = g_soc.soc();
    n.kind = static_cast<uint8_t>(g_soc.anchorKind()); n.epoch = g_soc.anchorEpoch();
    n.refusedAs = static_cast<float>(g_soc.refusedAs()); n.refusedS = static_cast<float>(g_soc.refusedSeconds());
    n.uncountedS = g_soc.uncountedS();   // a resumed figure's time asleep: the tracker keeps it, SocStore saves it
    SleepAuto.noteSoc(n);
    sleepcycle::ParkNote pk = sleepcycle::noPark();
    pk.open = g_soc.parkOpen();
    pk.as = static_cast<float>(g_soc.parkAs()); pk.restAs = static_cast<float>(g_soc.parkRestAs());
    pk.seconds = static_cast<float>(g_soc.parkSeconds()); pk.restSeconds = static_cast<float>(g_soc.parkRestSeconds());
    SleepAuto.notePark(pk);
  }
  SleepAuto.poll();      // the sleep cycle; may not return (the wake is a boot)
  crash::loopPhase(crash::LP_TempSense);

  /* ---- the temperature every estimator uses, read WHATEVER `mon` SAYS ----- *
   * ⚠️ IT WAS INSIDE THE monitorEnabled BLOCK BELOW (W1-054). `mon off` is
   * the documented way to read command output cleanly on the bench, and it
   * silently froze g_temp_c at the bench value for the whole drive that
   * followed: at a 60 C board the SOH normalisation then divided by
   * tempFactor(24 C) instead of (60 C), about 6 % on R25, and the gain band
   * and capacity factor were the bench's too - every figure published with
   * nothing saying the temperature was hours old. poll() is self-rate-limited
   * to one I2C transaction a second, so reading it every pass costs the same
   * as `mon on` always did. Only the PRINTING follows the monitor flag now,
   * through setVerbose(); the fault is raised either way.
   * ----------------------------------------------------------------------- */
  TempSense.setVerbose(Console.monitorEnabled());
  // The stuck-reading detector's 30-minute rule counts engine-running time
  // only (TempStuck.h). live::get().carState is what pollEstimators() wrote
  // above, this pass.
  TempSense.setEngineRunning(tempstuck::engineRunning(static_cast<car::State>(live::get().carState)));
  TempSense.poll();      // ~1 Hz sensor read + fault reporting; prints only when verbose
  {
    // The value poll() just fetched, not a second bus round trip. See
    // TempSense::cachedCelsius. Kept at its last live value through a short
    // run of failed reads: one dropped I2C read should not move the
    // estimators' temperature.
    //
    // WARNING: BUT NOT FOR EVER, AND NOT THROUGH A STUCK SENSOR (0.33.0). This
    // used to hold the last finite value with no limit, which kept a FROZEN
    // value - board 441d644f733a's 19.625 C would have stayed the estimators'
    // temperature through a 55 h drive-and-park cycle, whether the freeze
    // showed as a stuck reading or (after the I2cRegs.h fix) as reads that
    // fail every time. Stuck: NaN at once. Failing: NaN after 60 s.
    // tempstuck::estimatorTemp (host-tested). What each estimator does with
    // NaN (corrected 0.34.0 - this comment used to say all three "use 25 C"):
    //   - the OCV anchor: REFUSED (est::ocvAnchorDecision); the reading is
    //     still published and kRawOcvUnanchored says why it did not anchor;
    //   - the Soc.h window: a NaN sample is left out of the temperature mean
    //     AND its divisor (Window::tempN); only a minute with no finite
    //     temperature at all closes at the 25 C capacity factor and gain band;
    //   - learn(): off (kLearnEnabled), and gated on a finite temperature.
    const float    t     = TempSense.cachedCelsius();
    const uint32_t nowMs = millis();
    if (isfinite(t)) g_temp_live_ms = nowMs;
    g_temp_c = tempstuck::estimatorTemp(g_temp_c, t, TempSense.stuck(), nowMs - g_temp_live_ms);
  }
  // ⚠️ THE CURRENT ZERO'S TEMPERATURE CORRECTION, EVERY PASS, FROM THE CACHED
  // VALUE (W1-054, FW-06). This too lived under `mon`, and it is as
  // temperature-dependent as the estimators: the MAX40056's offset through a
  // 100 uOhm shunt is the parasitic draw this board exists to measure. The
  // overload taking the cached temperature is pure arithmetic - the
  // parameterless one reads the sensor over I2C per call. cachedCelsius()
  // rather than g_temp_c, deliberately: it is NaN when the sensor is offline,
  // and AdcSense then falls back to the uncorrected zero instead of a stale
  // correction (fw-sense-console's recommendation).
  AdcSense.refreshZeroForTemperature(TempSense.cachedCelsius());

  // `mon off` pauses the background PRINTING so command output stays readable,
  // and `led r|g|b` takes the pins so StatusLed must stand down while it does.
  crash::loopPhase(crash::LP_Monitor);
  if (Console.monitorEnabled()) {
    // ⚠️ AdcSense.poll() is skipped while the Sampler owns the ADC. Two callers
    // driving the same SPI bus corrupts frames, and the Sampler already has
    // every conversion - a second reader would add nothing but collisions.
    // With the sampler stopped (the bring-up diagnostics) it is the only
    // reader, and its status block is what `mon` is for.
    if (!Sampler.running()) AdcSense.poll();
    Monitor.poll();      // the status block AdcSense.poll() used to print, from the Sampler
  }
  crash::loopPhase(crash::LP_FlashHold);
  applyFlashHold();      // may the log touch the flash this pass? Decided BEFORE poll()
  crash::loopPhase(crash::LP_StorePoll);
  Store.setSleepWindow(SleepAuto.inWindow());   // a timed wake does not save the clock floor per boot
  Store.poll();          // one slow-log row every log interval (RAM while held)

  // 0.35.0: the wifi16 uplink's decisions and hand-off (WifiLink.h). The radio
  // work runs on the uplink's own task; this only samples, decides and
  // starts it.
  crash::loopPhase(crash::LP_Wifi);
  if (wifi::kBuilt) {
    const Aggregates a = Sampler.snapshot();
    const car::State cs = static_cast<car::State>(live::get().carState);
    const float rest = g_car.restVolts();
    wifi::LoopInputs w;
    w.bleConnected = BLE.isConnected();
    w.otaActive    = ota::busy();
    w.bulkActive   = BLE.bulkActive();
    w.crankOrKeyOn = cs == car::State::KeyOn || cs == car::State::Cranking || a.cranking;
    w.engineOn     = g_car.engineOn();
    // The settled no-load level is the battery's state; a single conversion
    // under a door-open load is not. NaN until the classifier has seen a rest.
    w.volts        = isfinite(rest) ? rest : a.volts;
    w.crankCount   = Sampler.crankCount();
    wifi::poll(w);
  }

  crash::loopPhase(crash::LP_StatusLed);
  if (!Console.ledOverride())
    StatusLed.update();  // system state -> RGB LED (also drives LEDInterface)

  // ⚠️ THE IMAGE CONFIRMS ITSELF HERE, AT THE END OF A COMPLETED PASS, NOT IN
  // setup(). Argument order is pollHealth's (uptime, passes, samples, adc),
  // which differs from confirmCriteria's - see Ota.h. Sampler.snapshot().samples
  // counts since the last resetWindow(), so an operator `window reset` only
  // delays confirmation by ~70 s; it cannot confirm early. Cheap once confirmed.
  crash::loopPhase(crash::LP_OtaHealth);
  ota::pollHealth(millis(), ++g_loop_passes, Sampler.snapshot().samples, AdcSense.isOnline());

  crash::loopPhase(crash::LP_Yield);
  delay(20);             // yield to the BLE stack
  crash::loopPhase(crash::LP_Idle);
}
