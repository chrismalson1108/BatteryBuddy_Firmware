// Ads131m02.h - driver for the TI ADS131M02, the 24-bit 2-channel simultaneous-
// sampling delta-sigma ADC on Battery Buddy (U2): channel 0 reads the MAX40056
// current-sense amplifier output, channel 1 reads the battery voltage divider.
//
//   Ads131m02::Pins pins = { .cs = 5, .drdy = 4, .sync_reset = 27,
//                             .sclk = 18, .miso = 19, .mosi = 23 };
//   ADS131M02.begin(pins);
//   ...
//   if (ADS131M02.dataReady()) {
//     int32_t ch0, ch1;
//     ADS131M02.read(ch0, ch1);
//     float v_curr_sense = ADS131M02.codeToVolts(ch0);
//     float v_batt_div   = ADS131M02.codeToVolts(ch1);
//   }
//
// IMPORTANT - things this driver can't know for you, verify against the
// schematic / datasheet before trusting readings:
//   * Pins above are PLACEHOLDERS. The schematic labels the SPI/DRDY nets
//     (ADC_SCLK, ADC_MOSI, ADC_MISO, ADC_CS, "GPIO 4 (ADC Ready)") but the
//     wiring from those nets to specific ESP32 GPIOs isn't finished/labeled
//     in the .kicad_sch as of this writing - confirm the real pin numbers
//     before flashing.
//   * ADS131M02 needs an external clock on CLKIN (2.048-8.192 MHz per the
//     datasheet). No crystal/oscillator part is on this schematic, so CLKIN
//     is presumably meant to come from an ESP32 GPIO (LEDC PWM output) -
//     that isn't set up by this driver; add it in main.cpp before begin().
//   * SPI mode (CPOL=0, CPHA=1) and the RREG/WREG command encoding below
//     are per the ADS131M0x datasheet from memory - if reads come back as
//     garbage/all-zero, double check those first.
//   * codeToVolts() assumes the default power-on state: PGA gain = 1,
//     internal 1.2V reference. If you write GAIN1 to change the PGA gain,
//     pass the matching gain to codeToVolts().

#pragma once
#include <Arduino.h>
#include <SPI.h>

class Ads131m02 {
 public:
  struct Pins {
    uint8_t cs;          // chip select, active low
    uint8_t drdy;         // data-ready, active low, pulses when a new sample is available
    uint8_t sync_reset;   // SYNC/RESET pin - hold low to reset, then release
    int8_t  sclk = -1;    // -1 = leave SPI bus pins as already configured elsewhere
    int8_t  miso = -1;
    int8_t  mosi = -1;
  };

  // Starts SPI, configures CS/DRDY/SYNC pins, and pulses SYNC/RESET to put the
  // ADC in a known state. Does NOT configure CLKIN - the ADC won't produce
  // valid conversions until an external clock is running on its CLKIN pin.
  void begin(const Pins &pins, uint32_t sclk_hz = 4000000);

  // True when the ADC has a new sample waiting (DRDY is active-low).
  bool dataReady() const { return digitalRead(pins_.drdy) == LOW; }

  // Reads one frame: channel 0 and channel 1 raw 24-bit signed codes.
  // Call this after dataReady() is true (or from a DRDY interrupt).
  void read(int32_t &ch0_code, int32_t &ch1_code);

  // Converts a raw 24-bit signed code to volts at the ADC input pins,
  // assuming the internal 1.2V reference. `gain` is the PGA setting for
  // that channel (1/2/4/8/16/32/64/128) - default matches power-on state.
  float codeToVolts(int32_t code, uint8_t gain = 1) const {
    constexpr float kVref = 1.2f;
    constexpr float kFullScaleCodes = 8388608.0f;  // 2^23
    return (static_cast<float>(code) / kFullScaleCodes) * (kVref / gain);
  }

  // Toggles SYNC/RESET low then high. Call before begin() re-syncs, or if
  // the ADC ever needs a hard reset.
  void reset();

  // --- register access (optional; default power-on config works without these) ---
  uint16_t readRegister(uint8_t address);
  void writeRegister(uint8_t address, uint16_t value);

 private:
  Pins pins_;
  SPISettings spi_settings_{4000000, MSBFIRST, SPI_MODE1};

  // Clocks out `words` 24-bit words (sending 0x000000 each) while CS is held
  // low for the whole frame, as ADS131M0x requires. Returns the words read.
  void transferFrame(uint32_t out_words[], uint32_t in_words[], uint8_t count);
  void sendCommand(uint16_t command);
};

extern Ads131m02 ADS131M02;  // single shared instance (defined in Ads131m02.cpp)
