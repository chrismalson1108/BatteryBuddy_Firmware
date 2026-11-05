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
#include <Ads131m02.h>      // ADS131M02 ADC driver (lib/Ads131m02): battery current + voltage

#include "TempSense.h"      // NXP P3T1755 board-temp sensor -> TempSense.<command>()
#include "StatusLed.h"      // RGB status-LED policy -> StatusLed.update()
#include "AdcSense.h"       // ADS131M02-Q1 battery V + shunt I -> AdcSense.<command>()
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

// ---- ADS131M02 (U2) pins ----
// SCLK/MISO/MOSI/CS confirmed by Harish against the board. DRDY matches the
// schematic's "GPIO 4 (ADC Ready)" label. SYNC_RESET is still an unconfirmed
// placeholder — verify before relying on reset()/begin().
constexpr uint8_t ADC_PIN_SCLK       = 18;
constexpr uint8_t ADC_PIN_MISO       = 19;  // ESP32 MISO <- ADS131M02 DOUT
constexpr uint8_t ADC_PIN_MOSI       = 23;  // ESP32 MOSI -> ADS131M02 DIN
constexpr uint8_t ADC_PIN_CS         = 5;
constexpr uint8_t ADC_PIN_DRDY       = 4;   // matches the schematic's "GPIO 4 (ADC Ready)" label
constexpr uint8_t ADC_PIN_SYNC_RESET = 27;  // ⚠️ still unconfirmed placeholder

// ---- battery voltage divider (confirmed from BatteryBuddyV1.kicad_sch) ----
// VBAT -> R4 (14.3k) -> node (= AIN1P, also test point TP_VDivOut1) -> R5 (1k) -> GND
// AIN1N sits on R6 (931Ω) to GND — not a second divider tap, just an impedance-
// balancing resistor for the ADC's differential input (931Ω ≈ R4||R5's 933Ω).
constexpr float BATT_DIVIDER_R4_OHMS = 14300.0f;
constexpr float BATT_DIVIDER_R5_OHMS = 1000.0f;
constexpr float BATT_DIVIDER_RATIO   = BATT_DIVIDER_R5_OHMS / (BATT_DIVIDER_R4_OHMS + BATT_DIVIDER_R5_OHMS);

// ---- current sense (MAX40056, IC1) ----
constexpr float CURRENT_SHUNT_OHMS   = 0.0001f;  // 100 µΩ shunt
constexpr float CURRENT_SENSE_GAIN   = 10.0f;    // MAX40056 gain = 10 V/V

// =====================================================================
//  Arduino entry points
// =====================================================================

void setup() {
  LOG.begin(SERIAL_BAUD);
  StatusLed.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B);   // RGB LED starts off

  LOG();
  LOG("Battery Buddy - boot");

  BLE.begin(BLE_NAME);
<<<<<<< HEAD

  Ads131m02::Pins adc_pins = {
      .cs = ADC_PIN_CS,
      .drdy = ADC_PIN_DRDY,
      .sync_reset = ADC_PIN_SYNC_RESET,
      .sclk = ADC_PIN_SCLK,
      .miso = ADC_PIN_MISO,
      .mosi = ADC_PIN_MOSI,
  };
  ADS131M02.begin(adc_pins);
  LOG("ADS131M02 init done (CLKIN must already be running - not driven by this firmware yet)");
=======
  TempSense.configure(PIN_TEMP_SDA, PIN_TEMP_SCL, TEMP_ADDR, I2C_FREQ_HZ);

  AdcSense.configure(PIN_ADC_MOSI, PIN_ADC_MISO, PIN_ADC_SCLK,
                     PIN_ADC_CS, PIN_ADC_READY, PIN_ADC_CLKIN);
  if (AdcSense.isOnline()) {
    AdcSense.printRegisters();
    // Capture the current zero while nothing is drawing from the shunt.
    // If the vehicle is live at boot this is wrong - re-run it from a
    // command once you have one.
    AdcSense.zeroCurrent();
  }

  Console.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B);
>>>>>>> 99986bdc79cd6cc514f9e1c11255b0f681822d6a
}

void loop() {
  BLE.poll();            // BLE housekeeping (advertising restart, placeholder SoC)
  Console.poll();        // serial command line; non-blocking

  // `mon off` pauses the background pollers so command output stays readable,
  // and `led r|g|b` takes the pins so StatusLed must stand down while it does.
  if (Console.monitorEnabled()) {
    TempSense.poll();    // ~1 Hz sensor read + fault reporting
    AdcSense.poll();     // ~1 Hz battery V / shunt I read + fault reporting
  }
  if (!Console.ledOverride())
    StatusLed.update();  // system state -> RGB LED (also drives LEDInterface)

<<<<<<< HEAD
  // Pull a sample whenever the ADC has one ready; log the derived battery
  // voltage and shunt current so they can be sanity-checked over Serial
  // before any SOC/SOH math gets built on top of them.
  if (ADS131M02.dataReady()) {
    int32_t ch0_code, ch1_code;
    ADS131M02.read(ch0_code, ch1_code);

    const float v_shunt_amp_out = ADS131M02.codeToVolts(ch0_code);
    const float current_amps    = v_shunt_amp_out / (CURRENT_SENSE_GAIN * CURRENT_SHUNT_OHMS);

    const float v_divider_tap   = ADS131M02.codeToVolts(ch1_code);
    const float battery_volts   = v_divider_tap / BATT_DIVIDER_RATIO;

    static uint32_t last_log_ms = 0;
    const uint32_t now = millis();
    if (now - last_log_ms >= 500) {
      last_log_ms = now;
      LOG("batt", battery_volts, "V  current", current_amps, "A  (raw ch0", ch0_code, "ch1", ch1_code, ")");
    }
  }

  // Placeholder SoC so nRF Connect shows a changing Battery Level until the
  // real SOC/SOH estimation is built on top of the voltage/current above.
  static uint8_t fake_soc = 100;
  static uint32_t last_notify_ms = 0;
  const uint32_t now = millis();
  if (now - last_notify_ms >= 2000) {
    last_notify_ms = now;
    BLE.setBatteryLevel(fake_soc);
    if (fake_soc == 0) fake_soc = 100;
    else --fake_soc;
  }

  delay(20);  // let the BLE stack run
=======
  delay(20);             // yield to the BLE stack
>>>>>>> 99986bdc79cd6cc514f9e1c11255b0f681822d6a
}
