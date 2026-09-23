// AdcSense - TI ADS131M02-Q1 external ADC (see AdcSense.h).
//
// SPI protocol, from the datasheet (SBASAE7):
//
//   * Word size defaults to 24 bits (MODE.WLENGTH = 01). A frame for this
//     2-channel part is 4 words = 12 bytes: [STATUS/response][CH0][CH1][CRC].
//   * Commands and responses are 16 bits, left-justified in the 24-bit word.
//   * A command's RESPONSE arrives in the FOLLOWING frame, not the one that
//     carried it. transact() below sends the command and then a NULL frame to
//     collect the answer - getting this wrong reads the previous answer and
//     looks like an intermittent device.
//   * SPI mode 1 (CPOL = 0, CPHA = 1).
//
//   Commands   NULL 0x0000   RESET 0x0011 (-> 0xFF22)   STANDBY 0x0022
//              WAKEUP 0x0033  LOCK 0x0555  UNLOCK 0x0655
//              RREG 101a aaaa annn nnnn     WREG 011a aaaa annn nnnn
//
//   Registers  00 ID (reset 0x22xx, low nibble of the high byte = channel
//                     count, so a 2-channel part reads 0x22xx)
//              01 STATUS  02 MODE (0x0510)  03 CLOCK (0x030E)  04 GAIN1 (0x0000)
//
// Reset defaults are exactly what this board wants - both channels enabled,
// gain 1 (full scale +/-1.2 V), OSR 1024, high-resolution mode - so configure()
// deliberately writes NO configuration registers. Fewer writes, fewer ways to
// be subtly wrong; if you need to change OSR or gain later, writeRegister()
// verifies by reading back.

#include "AdcSense.h"

#include <math.h>
#include <SPI.h>
#include <Log.h>
#include <Fault.h>

AdcSenseClass AdcSense;   // the shared instance declared in AdcSense.h

namespace {

// ---- SPI / clock -----------------------------------------------------------
constexpr uint32_t kSpiHz    = 2000000UL;   // well inside the part's limit
constexpr uint8_t  kWords    = 4;           // STATUS + CH0 + CH1 + CRC
constexpr size_t   kFrameLen = kWords * 3;  // 24-bit words

// CLKIN. The datasheet's nominal is 8.192 MHz; LEDC cannot synthesise that
// cleanly from the 80 MHz APB, so we run 8.000 MHz - inside the 0.3-8.4 MHz
// high-resolution range. Everything derived from the clock scales with it:
// the output data rate is fCLKIN / 2 / OSR = 8.0e6 / 2 / 1024 = 3906 SPS, not
// the datasheet's 4 kSPS. That 2.3% matters if you ever integrate current into
// amp-hours; fit a real 8.192 MHz oscillator before trusting a coulomb count.
constexpr uint32_t kClkinHz      = 8000000UL;
constexpr uint8_t  kClkinBits    = 2;   // 80 MHz / 8 MHz leaves ~3 bits; 2 is safe
constexpr uint8_t  kClkinChannel = 0;   // LEDC channel

// ---- commands / registers --------------------------------------------------
constexpr uint16_t kCmdNull    = 0x0000;
constexpr uint16_t kCmdReset   = 0x0011;
constexpr uint16_t kCmdStandby = 0x0022;   // echoes itself on success
constexpr uint16_t kCmdWakeup  = 0x0033;   // likewise
constexpr uint16_t kRstAck     = 0xFF22;   // the device's "I reset" acknowledgement
constexpr uint16_t kCmdRreg  = 0xA000;
constexpr uint16_t kCmdWreg  = 0x6000;

constexpr uint8_t kRegId     = 0x00;
constexpr uint8_t kRegStatus = 0x01;
constexpr uint8_t kRegMode   = 0x02;
constexpr uint8_t kRegClock  = 0x03;
constexpr uint8_t kRegGain1  = 0x04;

constexpr uint8_t kIdHighByte = 0x22;    // ID resets to 0x22xx on this part

// =============================================================================
//  SCALE FACTORS - the two numbers that turn counts into engineering units.
//  Both are checked against the V1 schematic; both are worth confirming on the
//  bench before anyone believes a reading.
// =============================================================================

// The ADC itself: +/-1.2 V full scale at gain 1, 24-bit signed.
constexpr float kAdcFullScaleV = 1.2f;
constexpr float kVoltsPerCount = kAdcFullScaleV / 8388608.0f;   // 2^23

// --- CH1, battery voltage ---------------------------------------------------
// Divider on the V1 schematic: R4 = 14k from VBAT_IN to AIN1P, R5 = 1k from
// AIN1P to GND. AIN1N sits at AGND through R6 = 931R, which is there to match
// the divider's 14k||1k = 933R source impedance, NOT to divide anything.
//
// ⚠️ So the ratio is R5 / (R4 + R5) = 1/15, and the multiplier is 15.0. Do not
// compute it from R4 and R6 (0.0611) - that pairs the top of the divider with
// the other channel's balancing resistor and reads 9% low, which on a 12.6 V
// battery is 1.1 V, i.e. the difference between "full" and "replace it".
constexpr float kDividerTopOhms    = 14000.0f;   // R4
constexpr float kDividerBottomOhms = 1000.0f;    // R5
constexpr float kVoltageScale =
    (kDividerTopOhms + kDividerBottomOhms) / kDividerBottomOhms;   // 15.0
// Headroom check: 1.2 V x 15 = 18 V, comfortably over a 14.4 V charging rail.

// --- CH0, shunt current -----------------------------------------------------
// ⚠️ ONE NUMBER HERE IS NOT KNOWN FROM THE DESIGN FILES - the shunt. Until it
// is set to whatever is actually bolted on, every amp reading is provisional.
//
// 1. Amplifier gain: 10 V/V. CONFIRMED from the MAX40056 datasheet's Electrical
//    Characteristics table, which lists nominal gain by part suffix -
//    GU (MAX40056U) = 10, GT = 20, GF = 50 - and the board fits a
//    MAX40056UAUA+. Note the older ESP-IDF firmware in the app repo uses 20
//    with a comment claiming that is the U gain; 20 is the T. That firmware
//    reads every current exactly 2x high.
constexpr float kCsaGainVperV = 10.0f;

// 2. Shunt resistance. THE SHUNT IS NOT ON THIS PCB - H1/H2 ("Shunt+/Shunt-")
//    are terminals for an external one, so its value cannot be read off the
//    schematic. Set it to whatever is actually bolted in.
constexpr float kShuntOhms = 0.000100f;   // 100 uOhm - CHANGE TO MATCH YOUR SHUNT

// To check: pass a known, steady current (a headlamp bulb and a clamp meter is
// plenty) and compare amps() with the meter. Any constant ratio means kShuntOhms
// is wrong. Fix the constant, do not add a fudge factor.
constexpr float kAmpsPerVolt = 1.0f / (kCsaGainVperV * kShuntOhms);

// ---- logging ---------------------------------------------------------------
constexpr float    kLogDeadbandV   = 0.05f;   // reprint when volts move this far
constexpr uint32_t kPollIntervalMs = 1000;
constexpr uint32_t kDrdyTimeoutUs  = 5000;    // ~19 sample periods at 3906 SPS

const char* const kRule = "----------------------------------------";

const char* hex16(uint16_t v) {
  static char buf[8];
  snprintf(buf, sizeof(buf), "0x%04X", v);
  return buf;
}

// Lay the NULL command into the first word of a frame. NULL is 0x0000, so the
// bytes are zero either way - writing it out keeps "this is a NULL frame, which
// is how you clock data out of this part" visible at every call site.
void writeNull(uint8_t *tx) {
  memset(tx, 0, kFrameLen);
  tx[0] = static_cast<uint8_t>(kCmdNull >> 8);
  tx[1] = static_cast<uint8_t>(kCmdNull & 0xFF);
}

// Sign-extend a 24-bit two's-complement word.
int32_t word24(const uint8_t *p) {
  int32_t v = (static_cast<int32_t>(p[0]) << 16) |
              (static_cast<int32_t>(p[1]) << 8)  |
               static_cast<int32_t>(p[2]);
  if (v & 0x800000) v -= 0x1000000;
  return v;
}

}  // namespace

// ---------------------------------------------------------------------------
//  low-level SPI
// ---------------------------------------------------------------------------

bool AdcSenseClass::frame(const uint8_t *tx, uint8_t *rx) {
  SPI.beginTransaction(SPISettings(kSpiHz, MSBFIRST, SPI_MODE1));
  digitalWrite(cs_, LOW);
  for (size_t i = 0; i < kFrameLen; ++i)
    rx[i] = SPI.transfer(tx ? tx[i] : 0x00);
  digitalWrite(cs_, HIGH);
  SPI.endTransaction();
  return true;
}

// Send a command, then a NULL frame to collect the response it generates.
uint16_t AdcSenseClass::transact(uint16_t cmd) {
  uint8_t tx[kFrameLen] = {0};
  uint8_t rx[kFrameLen] = {0};
  tx[0] = static_cast<uint8_t>(cmd >> 8);
  tx[1] = static_cast<uint8_t>(cmd & 0xFF);
  frame(tx, rx);                       // carries the command
  writeNull(tx);
  frame(tx, rx);                       // NULL - carries the answer
  return (static_cast<uint16_t>(rx[0]) << 8) | rx[1];
}

uint16_t AdcSenseClass::readRegister(uint8_t addr) {
  return transact(kCmdRreg | (static_cast<uint16_t>(addr & 0x3F) << 7));
}

bool AdcSenseClass::writeRegister(uint8_t addr, uint16_t value) {
  uint8_t tx[kFrameLen] = {0};
  uint8_t rx[kFrameLen] = {0};
  const uint16_t cmd = kCmdWreg | (static_cast<uint16_t>(addr & 0x3F) << 7);
  tx[0] = static_cast<uint8_t>(cmd >> 8);
  tx[1] = static_cast<uint8_t>(cmd & 0xFF);
  tx[3] = static_cast<uint8_t>(value >> 8);      // word 1 = the data
  tx[4] = static_cast<uint8_t>(value & 0xFF);
  frame(tx, rx);
  writeNull(tx);
  frame(tx, rx);                                  // let the write land

  const uint16_t got = readRegister(addr);
  if (got != value)
    LOG("AdcSense: write reg", hex16(addr), "=", hex16(value), "read back", hex16(got));
  return got == value;
}

bool AdcSenseClass::waitDrdy(uint32_t timeout_us) {
  const uint32_t start = micros();
  while (digitalRead(drdy_) == HIGH) {            // DRDY is active low
    if (micros() - start > timeout_us) return false;
  }
  return true;
}

// ---------------------------------------------------------------------------
//  one-time setup
// ---------------------------------------------------------------------------

bool AdcSenseClass::configure(uint8_t mosi_pin, uint8_t miso_pin, uint8_t sclk_pin,
                              uint8_t cs_pin, uint8_t drdy_pin, uint8_t clkin_pin) {
  cs_    = cs_pin;
  drdy_  = drdy_pin;
  clkin_ = clkin_pin;

  // CS idles high. GPIO5 is a boot-strap pin that must be high at reset and
  // carries a 10k pull-up on the board, so this agrees with the strap.
  pinMode(cs_, OUTPUT);
  digitalWrite(cs_, HIGH);
  pinMode(drdy_, INPUT_PULLUP);

  // --- CLKIN FIRST. See the warning in AdcSense.h: no clock, no SPI. ---
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcAttachChannel(clkin_, kClkinHz, kClkinBits, kClkinChannel);
  ledcWrite(clkin_, 1u << (kClkinBits - 1));            // 50% duty
#else
  const uint32_t actual = ledcSetup(kClkinChannel, kClkinHz, kClkinBits);
  ledcAttachPin(clkin_, kClkinChannel);
  ledcWrite(kClkinChannel, 1u << (kClkinBits - 1));     // 50% duty
  if (actual == 0)
    LOG("AdcSense: WARNING - LEDC could not make", kClkinHz, "Hz on GPIO", clkin_);
#endif
  delay(5);   // let the clock settle before the part sees a chip select

  SPI.begin(sclk_pin, miso_pin, mosi_pin, -1);   // CS driven by hand, above

  // Reset and check the acknowledgement. This is a far better liveness test
  // than reading ID: 0xFF22 is a specific value the part can only produce by
  // having received a complete, correctly framed command.
  const uint16_t ack = transact(kCmdReset);
  delay(1);                                       // tREGACQ = 5 us, be generous
  const uint16_t id = readRegister(kRegId);

  const bool ack_ok = (ack == kRstAck);
  const bool id_ok  = ((id >> 8) == kIdHighByte);
  online_ = ack_ok && id_ok;

  printStatus();
  if (!online_) {
    LOG("AdcSense: reset ack", hex16(ack), "(want", hex16(kRstAck), ") id", hex16(id),
        "(want 0x22xx)");
    LOG("AdcSense: 0x0000/0xFFFF on both usually means CLKIN is not running,");
    LOG("          or MISO/CS is not reaching the part - scope GPIO", clkin_, "first.");
  }
  Fault.set(FaultId::Adc, !online_);
  return online_;
}

// ---------------------------------------------------------------------------
//  power
// ---------------------------------------------------------------------------

// STANDBY and WAKEUP each echo their own command word back as the response,
// which is how we know the part heard it rather than assuming it did.
bool AdcSenseClass::standby() {
  if (!online_ || !awake_) return !awake_;
  const uint16_t r = transact(kCmdStandby);
  awake_ = (r != kCmdStandby);
  if (awake_) LOG("AdcSense: STANDBY refused, got", hex16(r));
  return !awake_;
}

bool AdcSenseClass::wake() {
  if (!online_) return false;
  if (awake_) return true;
  const uint16_t r = transact(kCmdWakeup);
  awake_ = (r == kCmdWakeup);
  if (!awake_) { LOG("AdcSense: WAKEUP refused, got", hex16(r)); return false; }
  // The digital filter needs to refill before the first conversion is valid;
  // at OSR 1024 and 3906 SPS that is a few milliseconds. Throw the first
  // frames away rather than publishing a settling reading as a measurement.
  delay(5);
  for (int i = 0; i < 4; ++i) sample();
  return true;
}

// ---------------------------------------------------------------------------
//  measurements
// ---------------------------------------------------------------------------

bool AdcSenseClass::sample() {
  if (!online_ || !awake_) return false;
  if (!waitDrdy(kDrdyTimeoutUs)) return false;

  uint8_t tx[kFrameLen] = {0};
  uint8_t rx[kFrameLen] = {0};
  writeNull(tx);
  frame(tx, rx);                      // a NULL frame clocks out the conversion
  raw_i_ = word24(&rx[3]);            // word 1 = CH0 = current
  raw_v_ = word24(&rx[6]);            // word 2 = CH1 = voltage
  haveData_ = true;
  return true;
}

float AdcSenseClass::volts() const {
  if (!haveData_) return NAN;
  return raw_v_ * kVoltsPerCount * kVoltageScale;
}

float AdcSenseClass::shuntMillivolts() const {
  if (!haveData_) return NAN;
  return ((raw_i_ - i_zero_) * kVoltsPerCount / kCsaGainVperV) * 1000.0f;
}

float AdcSenseClass::amps() const {
  if (!haveData_) return NAN;
  return (raw_i_ - i_zero_) * kVoltsPerCount * kAmpsPerVolt;
}

bool AdcSenseClass::zeroCurrent(uint16_t n) {
  if (!online_ || n == 0) return false;
  int64_t sum = 0;
  uint16_t got = 0;
  for (uint16_t i = 0; i < n; ++i) {
    if (!sample()) continue;
    sum += raw_i_;
    ++got;
  }
  if (got < n / 2) {
    LOG("AdcSense: zeroCurrent got only", got, "of", n, "frames - not trusting it");
    return false;
  }
  i_zero_ = static_cast<int32_t>(sum / got);
  LOG("AdcSense: current zero =", i_zero_, "counts  (",
      i_zero_ * kVoltsPerCount * 1000.0f, "mV at the ADC,",
      i_zero_ * kVoltsPerCount * kAmpsPerVolt, "A apparent )");
  return true;
}

// ---------------------------------------------------------------------------
//  logging
// ---------------------------------------------------------------------------

void AdcSenseClass::printStatus() {
  LOG(kRule);

  if (cs_ == 0 && drdy_ == 0) {
    LOG("ADC: not configured - call AdcSense.configure() in setup()");
    LOG(kRule);
    return;
  }
  if (!online_) {
    LOG("ADC: OFFLINE - ADS131M02 did not answer");
    LOG(kRule);
    lastLogV_ = NAN;
    return;
  }

  const bool fresh = sample();
  LOG("ADC: online   Volts:", volts(), "  Amps:", amps());
  LOG("  counts  V:", raw_v_, "  I:", raw_i_, "  I-zero:", i_zero_,
      "  shunt:", shuntMillivolts(), "mV");
  if (!fresh)
    LOG("  (DRDY did not assert - reading is the previous frame)");
  LOG(kRule);

  lastLogV_ = volts();
}

void AdcSenseClass::printRegisters() {
  if (!online_) { LOG("ADC: offline, no registers to read"); return; }
  const uint16_t id    = readRegister(kRegId);
  const uint16_t st    = readRegister(kRegStatus);
  const uint16_t mode  = readRegister(kRegMode);
  const uint16_t clk   = readRegister(kRegClock);
  const uint16_t gain  = readRegister(kRegGain1);
  LOG(kRule);
  LOG("ADC registers");
  LOG("  ID    ", hex16(id),   " channels:", (uint8_t)((id >> 8) & 0x0F));
  LOG("  STATUS", hex16(st));
  LOG("  MODE  ", hex16(mode), " (reset default 0x0510)");
  LOG("  CLOCK ", hex16(clk),  " CH0_EN:", (bool)(clk & 0x0100),
      " CH1_EN:", (bool)(clk & 0x0200), " OSR code:", (uint8_t)((clk >> 2) & 0x07));
  LOG("  GAIN1 ", hex16(gain), " (0x0000 = gain 1 on both channels)");
  LOG(kRule);
}

void AdcSenseClass::poll() {
  const uint32_t now = millis();
  if (now - lastPollMs_ < kPollIntervalMs)
    return;
  lastPollMs_ = now;

  if (!awake_) { Fault.set(FaultId::Adc, !online_); return; }

  const bool up = online_ && sample();

  if (up != online_) {              // report either transition once
    online_ = up;
    Fault.set(FaultId::Adc, !online_);
    printStatus();
    return;
  }
  Fault.set(FaultId::Adc, !online_);

  if (!online_) return;
  const float v = volts();
  if (isnan(lastLogV_) || fabsf(v - lastLogV_) >= kLogDeadbandV)
    printStatus();
}
