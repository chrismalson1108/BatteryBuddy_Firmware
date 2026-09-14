// Battery Buddy - firmware entry point.
//
// Pins and config constants live as constexpr at the top of this file - edit those first.
//
// BLE: advertises as BLE_NAME. Connect with nRF Connect or LightBlue.
//   * Battery Service (0x180F) — Battery Level (placeholder, counts 100→0)
//   * write to the custom RX characteristic; the ESP echoes it on TX and Serial
//
//   pio run              build
//   pio run -t upload    flash
//   pio device monitor   serial console

#include <Arduino.h>
#include <Log.h>            // LOG(...) variadic serial logger (lib/Log)
#include <Ble.h>            // BLE GATT server (lib/Ble)
#include <Ads131m02.h>      // ADS131M02 ADC driver (lib/Ads131m02): battery current + voltage

// ---- configuration ----
constexpr uint8_t  LED_PIN     = 2;        // onboard LED on most esp32dev boards
constexpr uint32_t SERIAL_BAUD = 115200;   // must match monitor_speed in platformio.ini
constexpr const char *BLE_NAME = "BatteryBuddy";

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
  pinMode(LED_PIN, OUTPUT);
  LOG();
  LOG("Battery Buddy - boot");
  BLE.begin(BLE_NAME);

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
}

void loop() {
  BLE.poll();

  // LED: solid while a phone is connected, blink while advertising.
  if (BLE.isConnected()) {
    digitalWrite(LED_PIN, HIGH);
  } else {
    digitalWrite(LED_PIN, HIGH);
    delay(80);
    digitalWrite(LED_PIN, LOW);
    delay(420);
  }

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
}
