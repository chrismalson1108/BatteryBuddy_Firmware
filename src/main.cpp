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
#include "Clock.h"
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
}

void loop() {
  BLE.poll();            // BLE housekeeping (advertising restart, placeholder SoC)
  Console.poll();        // serial command line; non-blocking

  // `mon off` pauses the background pollers so command output stays readable,
  // and `led r|g|b` takes the pins so StatusLed must stand down while it does.
  if (Console.monitorEnabled()) {
    TempSense.poll();    // ~1 Hz sensor read + fault reporting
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
