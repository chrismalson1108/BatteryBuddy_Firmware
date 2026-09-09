// Battery Buddy - firmware entry point.
//
// One module per IC: each device's comms + helpers live in its own translation
// unit (TempSense, Ble, LEDInterface, ...). This file owns the pin map and the
// config constants, wires the modules together in setup(), and in loop() does
// nothing but pump each module and set the status-LED colour from their state.
//
// BLE: advertises as BLE_NAME. Connect with nRF Connect or LightBlue.
//   * Battery Service (0x180F) — Battery Level (placeholder ramp until the ADC)
//   * write the custom RX characteristic; the ESP echoes it on TX and Serial
//
// Status LED (RGB): green = nominal, blink blue = phone connected,
//   blink red = a subsystem reports a fault (e.g. temp sensor not responding).
//   Each change flashes the new colour a few times as a cue, then settles.
//   The colour policy (colour, rate, cue count) is updateStatusLed() below.
//
//   pio run              build
//   pio run -t upload    flash
//   pio device monitor   serial console

#include <Arduino.h>
#include <Log.h>            // LOG(...) variadic serial logger (lib/Log)
#include <Ble.h>            // BLE GATT server (lib/Ble)
#include <Fault.h>          // shared fault registry -> Fault.any() (lib/Fault)

#include "TempSense.h"      // NXP P3T1755 board-temp sensor -> TempSense.<command>()
#include "LEDInterface.h"   // RGB status LED -> LED.solid()/blink()/blinkTimes()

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
//   L14 GPIO13  LED_G                 R14 GPIO0    (BOOT btn, boot-strap)
//   L15 GND                           R15 GPIO2    onboard LED (boot-strap)
//   L16 GPIO9   (SPI flash - unusable)R16 GPIO15   (boot-strap)
//   L17 GPIO10  (SPI flash - unusable)R17 GPIO8    (SPI flash - unusable)
//   L18 GPIO11  (SPI flash - unusable)R18 GPIO7    (SPI flash - unusable)
//   L19 5V / VIN  (+5V_ESP)           R19 GPIO6    (SPI flash - unusable)
// =====================================================================

// -- RGB status LED: common cathode (C1/C3/C2 -> GND), anodes driven HIGH
//    through 270R by nets R / G / B --
constexpr uint8_t PIN_LED_R     = 26;   // L10, net R
constexpr uint8_t PIN_LED_G     = 13;   // L14, net G
constexpr uint8_t PIN_LED_B     = 16;   // R12, net B

// -- P3T1755 temperature sensor (I2C, on-board 2.2k pull-ups to 3V3) --
//    NOTE: the P3T1755 ALERT pin is NOT wired to the ESP32 on this board, so
//    threshold/alert config is inert - do temperature limits in firmware.
constexpr uint8_t PIN_TEMP_SDA  = 21;   // R6,  net TEMP_SDA
constexpr uint8_t PIN_TEMP_SCL  = 22;   // R3,  net TEMP_SCL

// -- external ADC (SPI + generated clock + data-ready), driver TODO --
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

// status LED: steady indication per state, plus a short cue-flash on each change
constexpr uint16_t LED_FAULT_MS  = 120;   // fast red blink = fault
constexpr uint16_t LED_BLE_MS    = 500;   // slow blue blink = phone connected
constexpr uint16_t LED_CUE_MS    = 100;   // cue-flash half-period
constexpr uint8_t  LED_FAULT_CUE = 3;     // cue flashes: fault
constexpr uint8_t  LED_BLE_CUE   = 2;     //              connected
constexpr uint8_t  LED_OK_CUE    = 1;     //              nominal

// =====================================================================
//  status LED policy - the one place that maps system state to the LED.
//  Priority: a fault beats "connected" beats "nominal". On a change the new
//  colour is flashed a few times (cue), then it drops into the steady pattern.
//  Any module that raises a Fault bit (see lib/Fault) turns the LED red.
// =====================================================================
enum class Status : uint8_t { Nominal, Connected, Fault };

static Status currentStatus() {
  if (Fault.any())       return Status::Fault;   // any module reported an error
  if (BLE.isConnected()) return Status::Connected;
  return Status::Nominal;
}

static LedColor statusColor(Status s) {
  switch (s) {
    case Status::Fault:     return LedColor::Red;
    case Status::Connected: return LedColor::Blue;
    default:                return LedColor::Green;
  }
}

static void updateStatusLed() {
  static Status shown = Status::Nominal;
  static bool   have_shown = false;
  static bool   settled = false;

  const Status s = currentStatus();

  if (!have_shown || s != shown) {          // transition -> play the cue
    have_shown = true;
    shown = s;
    settled = false;
    const uint8_t cue = (s == Status::Fault) ? LED_FAULT_CUE
                      : (s == Status::Connected) ? LED_BLE_CUE
                                                 : LED_OK_CUE;
    LED.blinkTimes(statusColor(s), cue, LED_CUE_MS);
    return;
  }

  if (!settled && !LED.busy()) {            // cue done -> steady indication
    settled = true;
    switch (s) {
      case Status::Fault:     LED.blink(LedColor::Red, LED_FAULT_MS); break;
      case Status::Connected: LED.blink(LedColor::Blue, LED_BLE_MS);  break;
      case Status::Nominal:   LED.solid(LedColor::Green);             break;
    }
  }
}

// =====================================================================
//  Arduino entry points
// =====================================================================

void setup() {
  LOG.begin(SERIAL_BAUD);
  LED.begin(PIN_LED_R, PIN_LED_G, PIN_LED_B);

  LOG();
  LOG("Battery Buddy - boot");

  BLE.begin(BLE_NAME);
  TempSense.configure(PIN_TEMP_SDA, PIN_TEMP_SCL, TEMP_ADDR, I2C_FREQ_HZ);

  // TODO: init external ADC / battery monitor here
}

void loop() {
  BLE.poll();          // BLE housekeeping (advertising restart, placeholder SoC)
  TempSense.poll();    // ~1 Hz sensor read + online/offline tracking
  updateStatusLed();   // map module state -> LED colour (policy above)
  LED.update();        // drive the LED, non-blocking
  delay(20);           // yield to the BLE stack
}
