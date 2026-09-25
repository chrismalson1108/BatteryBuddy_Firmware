// Battery Buddy - firmware entry point.
//
// One module per IC: each device's comms + helpers live in its own translation
// unit (TempSense, Ble, StatusLed, ...). This file owns the pin map and the
// config constants, wires the modules together in setup(), and in loop() does
// nothing but pump each module.
//
// BLE: advertises as BLE_NAME. Connect with nRF Connect or LightBlue.
//   * Battery Service (0x180F) — Battery Level (placeholder ramp until the ADC)
//
// ADC: AdcSense reads battery voltage and shunt current from the ADS131M02-Q1,
//   both channels sampled simultaneously. Readings are logged at ~1 Hz; they
//   are not on BLE yet.
//   * write the custom RX characteristic; the ESP echoes it on TX and Serial
//
// Status LED (RGB): green = nominal, blue = phone connected, red = a module
//   raised a fault. Behaviour and thresholds live in StatusLed / lib/Fault, not
//   here - modules report their own health and the LED follows.
//
//   pio run              build
//   pio run -t upload    flash
//   pio device monitor   serial console

#include <Arduino.h>
#include <Log.h>            // LOG(...) variadic serial logger (lib/Log)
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
#include "Soc.h"
#include "Store.h"          // LittleFS persistence for cranks and the slow log
#include "Console.h"        // serial command line for bring-up -> Console.poll()


// =====================================================================
//  Pin map  -  ESP32-WROOM-32E DevKit, 38-pin, per the Battery Buddy schematic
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
//   L11 GPIO27                        R11 GPIO17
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

void setup() {
  // ⚠️ FIRST, BEFORE ANYTHING THAT CAN CRASH. This is the rollback decision:
  // an image that has booted three times without confirming itself is reverted
  // here. Putting it after any other init would mean a crash in that init
  // happens before the code that exists to escape exactly that.
  ota::beginAndCheckRollback();

  LOG.begin(SERIAL_BAUD);
  StatusLed.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B);   // RGB LED starts off

  LOG();
  LOG("Battery Buddy - boot");

  Calib.begin();         // load calibration BEFORE anything reads a sensor
  // The clock must be up before anything timestamps a row.
  clk::begin();
  Store.begin();         // mount LittleFS so a crank survives the brownout after it
  BLE.begin();   // name and UUIDs come from the app contract, not from us
  TempSense.configure(PIN_TEMP_SDA, PIN_TEMP_SCL, TEMP_ADDR, I2C_FREQ_HZ);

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
      LOG("AdcSense: current channel has NEVER been zeroed - run 'zero' with no "
          "current flowing before trusting an amp reading");

    // Take over the ADC and start consuming EVERY conversion. Until this
    // existed, poll() read one frame a second and binned the other 3905 - and
    // a crank dip bottoms out in 15-20 ms, so the event this product is for
    // would simply never appear in the data.
    Sampler.begin();
  }

  Console.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B);
  // ⚠️ LAST, AND ONLY HERE. Confirming at the top of setup() would bless an
  // image that is about to crash two functions later, which turns the rollback
  // net into a three-boot delay. Reaching this line means the ADC, the store,
  // BLE and the console all came up.
  ota::markHealthy();

}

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
static uint32_t        g_duty_mark_ms = 0;
static bool            g_adc_parked = false;
static uint16_t        g_last_crank_count = 0;
static float           g_r0_smoothed = NAN;
// ⚠️ THE RATING THE APP COMMISSIONED, NOT A GUESS. SOH is measured against what
// a healthy battery of THIS rating should show, so with no rating there is no
// scale and no SOH - which is why this starts at zero and gates the whole
// block rather than defaulting to some typical value.
static float           g_battery_cca = 0.0f;

/**
 * Put the ADC in STANDBY for the idle part of the duty cycle.
 *
 * ⚠️ NEVER WHILE THE SAMPLER COULD BE MID-CRANK. Only the two parked states
 * duty-cycle at all (dutyFor returns period 0 elsewhere), so the ADC is
 * continuous from the first accessory load onward - a starter is never sampled
 * through a standby gap that this code opened.
 */
static void applyDuty(car::State st) {
  const car::Duty d = car::dutyFor(st);
  if (d.periodMs == 0) {
    if (g_adc_parked) { AdcSense.wake(); g_adc_parked = false; }
    return;
  }
  const uint32_t now = millis();
  const uint32_t phase = (now - g_duty_mark_ms) % d.periodMs;
  const bool shouldConvert = phase < d.awakeMs;
  if (shouldConvert && g_adc_parked)        { AdcSense.wake();    g_adc_parked = false; }
  else if (!shouldConvert && !g_adc_parked) { AdcSense.standby(); g_adc_parked = true;  }
}

// Feed the estimators from the sampler's aggregates. Called at loop rate; the
// dt is measured rather than assumed, because loop() is not a fixed period and
// a coulomb count built on a nominal interval accumulates a systematic error
// in whichever direction the loop actually runs.
static void pollEstimators() {
  const uint32_t now = millis();
  if (!g_last_estimate_ms) { g_last_estimate_ms = g_window_started_ms = now; return; }
  const float dt = (now - g_last_estimate_ms) / 1000.0f;
  if (dt < 0.05f) return;
  g_last_estimate_ms = now;

  const Aggregates a = Sampler.snapshot();
  if (!isfinite(a.volts)) return;

  const car::State st = g_car.update(a.volts, a.amps, dt);
  // ⚠️ THE CACHED TEMPERATURE, NOT readCelsius(). That call is a blocking I2C
  // transaction; at loop rate it would put ~50 bus transactions a second
  // alongside the sampler's SPI traffic to feed a value that moves over
  // minutes. TempSense.poll() already refreshes it about once a second.
  g_soc.sample(a.amps, g_temp_c, dt);

  // The CDR reports SOC every minute; the window close is what applies it.
  if (now - g_window_started_ms >= 60000u) {
    g_window_started_ms = now;
    g_soc.closeWindow();
  }

  // Publish what BLE reports. Written as whole words; see Live.h.
  live::Estimates& est = live::get();
  est.carState = (uint8_t)st;
  if (g_soc.anchored()) est.socPct = g_soc.soc();

  // ⚠️ SOH ONLY FROM A CRANK THAT PASSES THE CDR's GATES: SOC > 70%, T > 0 C,
  // and the car rested beforehand. An R0 measured on a half-flat battery, or a
  // cold one, or one still warm from the last start, is not a health
  // measurement - it is a measurement of those conditions. Publishing it anyway
  // is how a sound battery gets condemned in January.
  const uint16_t nCranks = Sampler.crankCount();
  if (nCranks != g_last_crank_count) {
    g_last_crank_count = nCranks;
    CrankMeta m{};
    if (Store.loadCrankMeta(0, &m) && isfinite(m.r_int) && m.r_int > 0.0f) {
      const bool socOk  = !isfinite(est.socPct) || est.socPct > 70.0f;
      const bool tempOk = !isfinite(g_temp_c)   || g_temp_c   > 0.0f;
      if (socOk && tempOk && g_battery_cca > 0.0f) {
        const float r25 = est::normaliseR0(m.r_int, isfinite(g_temp_c) ? g_temp_c : 25.0f);
        g_r0_smoothed  = est::smoothR0(r25, g_r0_smoothed);
        est.r0Ohm      = g_r0_smoothed;
        est.sohPct     = est::sohFromR0(g_r0_smoothed, est::rNewFromCca(g_battery_cca));
        LOG("SOH:", est.sohPct, "% from R0", g_r0_smoothed * 1000.0f, "mOhm at", g_temp_c, "C");
      } else {
        LOG("SOH: crank ignored - SOC", est.socPct, "% temp", g_temp_c, "C (CDR gates)");
      }
    }
  }

  if (st != g_last_state) {
    // ⚠️ THE SAMPLE RATE FOLLOWS THE STATE, AND THIS IS THE POWER SAVING. A
    // parked car does not need 3906 conversions a second; 13 mA sustained is
    // 9.4 Ah over a 30-day park. Key-on goes straight back to full rate so the
    // starter is never sampled slowly - a human takes at least half a second
    // between ACC and the starter, which is the margin this relies on.
    LOG("Car:", car::name(g_last_state), "->", car::name(st),
        "at", a.volts, "V", a.amps, "A; ADC duty", car::dutyPercent(st), "%");
    if (st == car::State::Cranking || st == car::State::Charging) g_soc.startTrip();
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
  BLE.poll();            // BLE housekeeping (advertising restart, placeholder SoC)
  pollEstimators();      // car state, coulomb counting, sample-rate policy
  Console.poll();        // serial command line; non-blocking

  // `mon off` pauses the background pollers so command output stays readable,
  // and `led r|g|b` takes the pins so StatusLed must stand down while it does.
  if (Console.monitorEnabled()) {
    TempSense.poll();    // ~1 Hz sensor read + fault reporting
    {
      const float t = TempSense.readCelsius();
      if (isfinite(t)) g_temp_c = t;   // cached for the estimators, see pollEstimators
    }
    // ⚠️ AdcSense.poll() is skipped while the Sampler owns the ADC. Two callers
    // driving the same SPI bus corrupts frames, and the Sampler already has
    // every conversion - a second reader would add nothing but collisions.
    //
    // But poll() was also the only caller of updateZeroForTemp(), so skipping
    // it froze the current channel's temperature correction at whatever the
    // board was when it booted - which on a car warming up is exactly when the
    // correction is needed. Refresh it here instead: this is the loop thread,
    // where TempSense's I2C traffic already lives, so the sampler task on core
    // 1 never touches the bus.
    if (!Sampler.running()) AdcSense.poll();
    else                    AdcSense.refreshZeroForTemperature();
  }
  Store.poll();          // one slow-log row every log interval

  if (!Console.ledOverride())
    StatusLed.update();  // system state -> RGB LED (also drives LEDInterface)

  delay(20);             // yield to the BLE stack
}
