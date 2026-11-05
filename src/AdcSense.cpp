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
// Reset defaults are what this board wants - both channels enabled, gain 1
// (full scale +/-1.2 V), high-resolution mode - EXCEPT THE OSR: configure()
// writes CLOCK to kAdcClockReg (OSR 512, CrankRecord.h) and nothing else, and
// refuses to come online if it does not read back. Every other register stays
// at its default: fewer writes, fewer ways to be subtly wrong.

#include "AdcSense.h"

#include <math.h>
#include <string.h>
#include <SPI.h>
#include <Log.h>
#include <Fault.h>

#include "Calib.h"
#include "CrankRecord.h"   // kAdcOsr, kAdcClockReg, kAdcPeriodUs: the rate the waveform time axis assumes
#include "TempSense.h"
#include "ZeroTemp.h"   // the drift correction and its hold (0.34.0, host-tested)

AdcSenseClass AdcSense;   // the shared instance declared in AdcSense.h

namespace {

// ---- SPI / clock -----------------------------------------------------------
constexpr uint32_t kSpiHz    = 2000000UL;   // well inside the part's limit
constexpr uint8_t  kWords    = 4;           // STATUS + CH0 + CH1 + CRC
constexpr size_t   kFrameLen = kWords * 3;  // 24-bit words

// CLKIN. The datasheet's nominal is 8.192 MHz; LEDC cannot synthesise that
// cleanly from the 80 MHz APB, so we run 8.000 MHz - inside the 0.3-8.4 MHz
// high-resolution range. Everything derived from the clock scales with it:
// the output data rate is fCLKIN / 2 / OSR = 8.0e6 / 2 / 512 = 7812.5 SPS,
// not the datasheet's 8 kSPS, and CrankRecord.h's kAdcPeriodUs = 128 us is that
// period exactly (the static_assert below holds them together).
//
// !! THE 2.3% DOES NOT ENTER THE COULOMB COUNT. This comment used to say it
// did and to want an 8.192 MHz oscillator before trusting one. Neither
// integral counts conversions: the Sampler integrates amps over micros()
// between conversions, and main.cpp's estimators integrate over millis() - the
// ESP32's own clock in both cases, whatever the ADC's rate. Where the rate
// DOES matter is the waveform time axis (a bucket is a sample count times
// kAdcPeriodUs), which is right only while CLKIN stays at 8.000 MHz: change
// one and change the other.
constexpr uint32_t kClkinHz      = 8000000UL;
constexpr uint8_t  kClkinBits    = 2;   // 80 MHz / 8 MHz leaves ~3 bits; 2 is safe
constexpr uint8_t  kClkinChannel = 0;   // LEDC channel
static_assert(2u * kAdcOsr * 1000000u / kClkinHz == kAdcPeriodUs,
              "kAdcPeriodUs assumes this CLKIN");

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

/* ------------------------------ frame CRC -------------------------------
 * The device appends a CRC to EVERY output frame and it cannot be disabled
 * (datasheet 8.3.12: "The output CRC cannot be disabled and always appears at
 * the end of the output frame"). Until now sample() threw it away, so on a
 * board where SPI is mis-wired or CLKIN is wrong a garbled frame read as a
 * plausible measurement. That is the worst failure this driver can have.
 *
 * CRC-16/CCITT-FALSE: poly 0x1021, seed 0xFFFF, not reflected, no final XOR.
 * MODE.CRC_TYPE (bit 11) selects CCITT (0, the reset default) or ANSI (1).
 * RX_CRC_EN and REG_CRC_EN are the host-input and register-map CRCs, both
 * default off, and we leave them off.
 *
 * Coverage is bytes 0..8 - the STATUS word and both channels, including the
 * zero-pad bits of the 24-bit words. The CRC itself is the top 16 bits of
 * word 3, so rx[9..10]; rx[11] is pad and is NOT part of the value. */
constexpr uint16_t kCrcCcitt = 0x1021;
constexpr uint16_t kCrcAnsi  = 0x8005;

// Table-free: 9 bytes x 8 bits is ~2 us at 240 MHz against a 48 us frame, and
// costs ~100 bytes of flash instead of a 512-byte table.
uint16_t crc16(const uint8_t *data, size_t len, uint16_t poly) {
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc = static_cast<uint16_t>(crc ^ (static_cast<uint16_t>(data[i]) << 8));
    for (uint8_t b = 0; b < 8; ++b)
      crc = (crc & 0x8000u) ? static_cast<uint16_t>((crc << 1) ^ poly)
                            : static_cast<uint16_t>(crc << 1);
  }
  return crc;
}

// The CRC the device sent: top 16 bits of word 3.
uint16_t frameCrc(const uint8_t *rx) {
  return static_cast<uint16_t>((static_cast<uint16_t>(rx[kFrameLen - 3]) << 8) |
                                static_cast<uint16_t>(rx[kFrameLen - 2]));
}

// cover = 9 is the datasheet reading (every bit of words 0..2). cover = 8 is
// the hedge with word 0's pad byte dropped. Both are byte-aligned, which is the
// only reason a byte-wise CRC can test either.
uint16_t frameCalc(const uint8_t *rx, uint8_t cover, uint16_t poly) {
  if (cover == 9) return crc16(rx, 9, poly);
  const uint8_t alt[8] = { rx[0], rx[1], rx[3], rx[4], rx[5], rx[6], rx[7], rx[8] };
  return crc16(alt, 8, poly);
}

static_assert(kWords == 4, "frameCrc/frameCalc assume a 4-word frame; a "
                           "multi-register RREG lengthens it and moves the CRC");

// =============================================================================
//  SCALE FACTORS - the two numbers that turn counts into engineering units.
//  Both are checked against the V1 schematic; both are worth confirming on the
//  bench before anyone believes a reading.
// =============================================================================

// kAdcFullScaleV and kVoltsPerCount are in VoltScale.h, with the divider.

// --- CH1, battery voltage ---------------------------------------------------
// The divider ratio and the ADC's input loading both live in VoltScale.h, as
// kDividerRatio, kPgaLoadingTrim and kVoltageScale. They moved there on
// 2026-09-25 for two reasons:
//
//   1. Calib::load() needs kPgaLoadingTrim to migrate a board calibrated
//      before the loading correction was compiled in. A second literal would
//      be the "one physical value, two copies" mistake this file already
//      records having made with the shunt, and the stale half would scale
//      every voltage on the board.
//   2. VoltScale.h has no Arduino dependency, so test/voltscale_vectors.cpp
//      checks the arithmetic on the host.
//
// Headroom: 1.2 V x 15.384 = 18.46 V, comfortably over a 14.4 V charging rail.
//
// !! WHAT CHANGED, AND WHY `cal volts` NOW READS ~1.0000 INSTEAD OF ~1.0055.
// The PGA's switched-capacitor loading makes the divider read 0.549% low. That
// is DESIGN, identical on every board built from this schematic - and it was
// being rediscovered per board by `cal volts` and stored in NVS as though it
// were a property of that unit. It is now in kVoltageScale.
//
// An uncalibrated board therefore reads to within its parts tolerance rather
// than 0.55% low, which is the whole point: voltage calibration stops being a
// correction the board cannot work without and becomes a CHECK against a
// meter. A fitted trim far from 1.0000 now means something is actually wrong
// with that board, which is why calibrateVolts() still refuses past 1%.
//
// !! MIGRATION HAZARD, HANDLED IN Calib::load(). A board calibrated before
// this change carries v_gain_ ~= 1.0055 measured against the OLD scale. Left
// alone it would be applied on top of kPgaLoadingTrim and read 1.1% HIGH -
// about 140 mV, or fourteen points of SOC, in the direction that calls a tired
// battery healthy. The NVS magic is bumped to 0x42420002 and the stored trim
// is divided by kPgaLoadingTrim on first boot, which preserves the total
// correction exactly and needs no re-calibration.
//
// The CURRENT channel has the same loading mechanism - R3 + R11 = 2000 Ohm
// gives 0.588% - and it is absorbed into the shunt value when the current
// channel is calibrated against a known load. Do not correct for it twice.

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

// 2. Shunt resistance. The shunt is NOT on this PCB - H1/H2 ("Shunt+/Shunt-")
//    are terminals for an external one, so the value cannot be read off the
//    schematic. CHOSEN 2026-09-24: 100 uOhm. This was a placeholder carrying
//    the same number; it is now the real decision, and these are what it buys:
//
//      full scale   +/-1.2 V / 10 V/V / 100 uOhm = +/-1200 A
//      per count    143.05 nV / 10 / 100 uOhm    = 143.05 uA
//      noise        7.56 uVrms at OSR 512 gain 1 (datasheet Table 7-1)
//                   -> 7.56 mA rms, about 50 mA peak-to-peak
//      averaged     7812 samples (1 s) -> 7.56 mA / sqrt(7812) = 0.09 mA rms
//
//    So RESOLUTION is not the limit anywhere: cranking at 400 A uses a third
//    of range, and a 50 mA parasitic draw is still ~350 counts and over six
//    times the single-conversion rms noise.
//
//    The limit is the amplifier's OFFSET, which divides by the shunt exactly
//    as signal does. The MAX40056 is chopper-stabilised, so it is far better
//    than a plain CSA: VOS +/-5 uV typ, under +/-20 uV max, drifting at
//    500 nV/degC. At 100 uOhm that is
//
//      offset before zeroing   +/-50 mA typ, +/-200 mA worst case
//      drift after zeroing     5 mA per degC (datasheet typical; MEASURED
//                              9.4-11.0 mA/degC on the two boards, about
//                              twice that - BleWire.h, plan B1.5/B3.6)
//      gain error              0.05% typ, under 0.5% over -40..+125 degC
//
//    Cranking and charging are therefore easy - 0.05% of 400 A is 0.2 A. What
//    is hard is parasitic draw, because a 10 degC change since the last zero
//    is about 50 mA by the datasheet's typical figure but MEASURED about
//    94-110 mA on the two boards (9.4-11.0 mA/degC) - more than the whole
//    signal. ⚠️ THE FIX IS ON THIS BOARD ALREADY: record
//    TempSense.cachedCelsius() when zeroCurrent() runs and correct by the
//    per-board tempco ('cal itc', counts/degC, measured - its sign and size
//    are per-part, so no fixed figure is applied) as the board drifts away
//    from it. Without that, a parasitic reading is only trustworthy within a
//    degree or so of the zero.
//
//    Power in the shunt is I^2 R: 16 W at 400 A, 36 W at 600 A. Brief, but the
//    shunt must be rated for it and its tempco shows up as a gain error while
//    it is hot.
//
//    The VALUE is not here. It is kDefaultShuntOhms in Calib.h, defined once,
//    and Calib.shuntOhms() at run time. A kShuntOhms constant stayed in this
//    file after Calib took the job, read by nothing, while `crc` went on
//    quoting it as the placeholder that mattered.

// To check: pass a known, steady current (a headlamp bulb and a clamp meter is
// plenty) and compare amps() with the meter. Any constant ratio means the
// shunt value is wrong: set the measured one with `cal shunt`, do not add a
// fudge factor.
// ⚠️ CURRENT POLARITY. The contract is explicit - "amps, signed: + = current
// INTO the battery (charging)" - and this board reads the opposite way round.
// Confirmed on a vehicle 2026-09-24: with the alternator running the app
// reported -16.5 A "discharging", and the crank - the largest DISCHARGE a
// battery ever sees - produced an upward spike on the current trace. Both
// backwards.
//
// The cause is physical: which way round the two Kelvin sense leads land on the
// shunt decides the sign, and H1/H2 are unlabelled bare pads. Flipping it here
// rather than swapping the leads was the owner's call, made with the board
// already installed on a car.
//
// ⚠️ V2 SHOULD FIX THIS IN COPPER, NOT IN CODE, and then this constant goes
// back to +1. A board whose sense leads are the right way round reads correctly
// with no firmware convention to remember, and a silkscreen that says which pad
// is which is what stops the next person getting it wrong.
constexpr float kCurrentSign = -1.0f;

// Runtime, not constexpr: the shunt lives in Calib so it can be set in the
// field with `cal shunt` without a rebuild. kDefaultShuntOhms (Calib.h) is
// only the default Calib falls back to.
inline float ampsPerVolt() {
  return kCurrentSign / (kCsaGainVperV * Calib.shuntOhms());
}

// ---- logging ---------------------------------------------------------------
constexpr float    kLogDeadbandV   = 0.05f;   // reprint when volts move this far
constexpr uint32_t kPollIntervalMs = 1000;
// Ten seconds at the 1 Hz poll. Long enough that no transient trips it, short
// enough that a park does not spend the night reporting zero.
constexpr uint16_t kZeroFramesBeforeReinit = 10;
// The same fault seen from the sampler, which runs at 7812 SPS rather than the
// ~50 Hz poll() sees. About half a second of continuous zeros on both channels.
constexpr uint16_t kZeroFramesFast = (uint16_t)(512000u / kAdcPeriodUs);
constexpr uint32_t kDrdyTimeoutUs  = 5000;    // ~39 sample periods at 7812 SPS

const char* const kRule = "----------------------------------------";

// Four rotating buffers, NOT one. LOG() evaluates every argument before it
// prints anything, so two hex16() calls in one line both returned the same
// pointer and printed the same value. Both live call sites pass three - and one
// of them is the reset diagnostic, the single most important line on a board
// whose ADC does not answer. It reported the ack, the wanted ack and the ID as
// identical, which makes a mismatch look like a match. Anything past four
// hex16() calls in one LOG line still collides.
const char* hex16(uint16_t v) {
  static char bufs[4][8];
  static uint8_t next = 0;
  char *b = bufs[next++ & 3u];
  snprintf(b, sizeof(bufs[0]), "0x%04X", v);
  return b;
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

// ⚠️ THREE TRIES, BECAUSE A REFUSAL LATCHES THE PART OFFLINE: on the sampler's
// self-heal path nothing would ever reinit it again, so one corrupted read-back
// (the hazard probeCrc retries for) must not be what stops a parked car measuring.
bool AdcSenseClass::writeClock() {
  for (uint8_t i = 0; i < 3; ++i)
    if (writeRegister(kRegClock, kAdcClockReg)) { clockRefused_ = false; return true; }
  clockRefused_ = true;
  return false;
}

bool AdcSenseClass::recheckClock() {
  if (readRegister(kRegClock) == kAdcClockReg) return false;
  if (reinits_ < 0xFFFF) ++reinits_;
  LOG("AdcSense: CLOCK lost its OSR - re-initialising (reinit #", reinits_, ")");
  reinit();
  return true;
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

bool AdcSenseClass::reinit() {
  // Not `begin()` - that name resolves to std::begin here through ADL and the
  // error ("no matching function") points at range_access.h rather than at
  // anything in this file.
  return configure(mosi_, miso_, sclk_, cs_, drdy_, clkin_);
}

bool AdcSenseClass::configure(uint8_t mosi_pin, uint8_t miso_pin, uint8_t sclk_pin,
                              uint8_t cs_pin, uint8_t drdy_pin, uint8_t clkin_pin) {
  cs_    = cs_pin;
  drdy_  = drdy_pin;
  clkin_ = clkin_pin;
  miso_  = miso_pin;      // kept so selfTest()/bitBangId() can take the bus back
  mosi_  = mosi_pin;
  sclk_  = sclk_pin;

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
  // Always report it. Without a clock the part is mute, so "is CLKIN running?"
  // is the first question when it does not answer - and silence on success
  // leaves that unanswerable from the log alone.
  if (actual == 0)
    LOG.field("ADC clock", "WARNING - LEDC could not make", kClkinHz, "Hz on GPIO", clkin_);
  else {
    char v[80];
    snprintf(v, sizeof(v), "CLKIN %lu Hz on GPIO %u (asked %lu) - a DMM there reads about half of 3V3",
             (unsigned long)actual, (unsigned)clkin_, (unsigned long)kClkinHz);
    LOG.field("ADC clock", v);
  }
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
  // ⚠️ A RESET PUT THE PART BACK AT OSR 1024, so every configure() - the sampler
  // path's reinit too - writes this. A part that will not take it is not online:
  // it would convert at half the rate the waveform's time axis is computed from.
  // Conversions after the write are unsettled; the guard's start blanking and
  // probeCrc's CRC-only look do not care.
  online_ = ack_ok && id_ok && writeClock();

  if (online_) probeCrc();
  zeroNow_ = Calib.currentZeroCounts();   // from NVS; NOT measured at boot
  updateZeroForTemp();                    // and correct it straight away

  printStatus();
  if (!online_) {
    char v[64];
    snprintf(v, sizeof(v), "reset ack 0x%04X (want 0x%04X), id 0x%04X (want 0x22xx)",
             (unsigned)ack, (unsigned)kRstAck, (unsigned)id);
    LOG.field("", v);
    // NOT "0x0000 means held low". There is no pull-up anywhere on ADC_MISO -
    // the net is R15.2 and U2.15 and nothing else, R15 being a 33R SERIES
    // resistor - and SPI.begin() routes MISO through pinMode(miso, INPUT),
    // which DISABLES both internal pulls. So an undriven MISO cannot read
    // 0xFFFF on this board, and 0x0000 is what an open joint, an unasserted
    // CS, an unpowered core, a dead die and a genuine short to ground ALL
    // produce. It does not discriminate, and reading it as "held low" sent
    // this bring-up looking for a bridge when it had no evidence of one.
    LOG.field("", "0x0000 does NOT mean held low (no pull-up on MISO): run 'selftest'");
  }
  Fault.set(FaultId::Adc, !online_);
  return online_;
}

// ---------------------------------------------------------------------------
//  frame CRC
// ---------------------------------------------------------------------------

// Learn which CRC the part is actually producing, from frames it actually
// sent, rather than asserting the datasheet reading and enforcing it blind.
// Four candidates: CCITT or ANSI, pad bits in or out. Enforcement is armed only
// if exactly one candidate matches every probe frame - if the answer is
// ambiguous or nothing matches, we count mismatches but never reject a reading.
//
// ⚠️ A FULL PROBE THAT NOTHING FITS IS RETRIED, UP TO TWICE. One corrupted
// frame among the eight - a marginal DOUT joint, SPI noise coincident with a
// BLE transmit - used to leave enforcement off until the next reinit, so every
// garbled frame after it was published as a plausible measurement. Each retry
// is a fresh set of eight frames that must ALL fit exactly ONE candidate, the
// same bar as the first attempt, so a retry can arm enforcement only on
// evidence that would have armed it the first time. Not retried: an ambiguous
// result (more frames will not separate variants that agree on these data),
// and a short probe (DRDY stopped - a different fault that `crc` reports).
void AdcSenseClass::probeCrc() {
  struct Cand { uint16_t poly; uint8_t cover; const char *name; };
  static const Cand kC[4] = {
    { kCrcCcitt, 9, "CCITT, pad bits included" },
    { kCrcCcitt, 8, "CCITT, pad bits excluded" },
    { kCrcAnsi,  9, "ANSI, pad bits included"  },
    { kCrcAnsi,  8, "ANSI, pad bits excluded"  },
  };
  const uint8_t kProbeFrames = 8;
  const uint8_t kProbeAttempts = 3;   // the first probe plus up to 2 retries
  uint8_t got = 0, winners = 0, which = 0;

  for (uint8_t attempt = 1; attempt <= kProbeAttempts; ++attempt) {
    uint8_t hits[4] = {0, 0, 0, 0};
    got = 0;
    for (uint8_t n = 0; n < kProbeFrames; ++n) {
      if (!waitDrdy(kDrdyTimeoutUs)) break;
      uint8_t tx[kFrameLen] = {0};
      uint8_t rx[kFrameLen] = {0};
      writeNull(tx);
      frame(tx, rx);
      ++got;
      const uint16_t sent = frameCrc(rx);
      for (uint8_t c = 0; c < 4; ++c)
        if (frameCalc(rx, kC[c].cover, kC[c].poly) == sent) ++hits[c];
    }

    winners = 0; which = 0;
    for (uint8_t c = 0; c < 4; ++c)
      if (got && hits[c] == got) { ++winners; which = c; }

    if (winners != 0 || got != kProbeFrames) break;
    if (attempt < kProbeAttempts)
      LOG.field("ADC frame CRC", "probe", attempt, "of", kProbeAttempts,
                "- no variant fit all", got, "frames; probing again");
    else
      LOG.field("ADC frame CRC", "probe", attempt, "of", kProbeAttempts,
                "- no variant fit all", got, "frames; giving up");
  }

  if (winners == 1) {
    crcPoly_ = kC[which].poly;
    crcCover_ = kC[which].cover;
    crcProven_ = true;
    crcEnforce_ = true;
    LOG.field("ADC frame CRC", "verified -", kC[which].name, "- enforcing");
  } else if (winners > 1) {
    // Several agree, so we cannot tell them apart from this data. Keep the
    // datasheet default and count, but do not reject anything.
    LOG.field("ADC frame CRC", "ambiguous -", winners, "variants fit", got,
              "frames; counting only, not enforcing");
  } else {
    LOG.field("ADC frame CRC", "did NOT verify over", got,
              "frames - counting only, not enforcing");
    LOG.field("", "readings are still delivered; check `crc` if they look wrong");
  }
}

// A 50% square wave reads as roughly half the rail on a DC multimeter, so
// toggling the clock and watching that pin move between ~1.65 V and 0 V proves
// the clock exists without a scope. This is the first thing to check when the
// part does not answer.
void AdcSenseClass::setClkin(bool on) {
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(clkin_, on ? (1u << (kClkinBits - 1)) : 0u);
#else
  ledcWrite(kClkinChannel, on ? (1u << (kClkinBits - 1)) : 0u);
#endif
  LOG("CLKIN on GPIO", clkin_, on ? "RUNNING - DMM should read about 1.6 V"
                                  : "STOPPED - DMM should read about 0 V");
}

// Dump one frame exactly as it arrived. If every byte is 00 the ADC is not
// driving MISO at all; if every byte is FF the line is floating high.
void AdcSenseClass::printRawFrame() {
  uint8_t tx[kFrameLen] = {0};
  uint8_t rx[kFrameLen] = {0};
  writeNull(tx);
  const bool drdy = waitDrdy(kDrdyTimeoutUs);
  frame(tx, rx);
  LOG(kRule);
  LOG("Raw frame (DRDY", drdy ? "asserted" : "NEVER asserted", ")");
  char line[64]; int n = 0;
  for (size_t i = 0; i < kFrameLen; ++i)
    n += snprintf(line + n, sizeof(line) - n, "%02X ", rx[i]);
  LOG(" ", line);
  LOG("  word0 STATUS", hex16((uint16_t)((rx[0]<<8)|rx[1])),
      " word3 CRC", hex16((uint16_t)((rx[9]<<8)|rx[10])));
  bool allz = true, allf = true;
  for (size_t i = 0; i < kFrameLen; ++i) { if (rx[i]) allz = false; if (rx[i] != 0xFF) allf = false; }
  // All-zero is PROOF that nothing drove DOUT, and the proof is arithmetic
  // rather than intuition: the output CRC cannot be disabled (datasheet
  // 8.3.12), so every frame a live part sends carries one. Over nine zero
  // bytes that CRC is 0x1872 for CCITT and 0x500F for ANSI, and 0x313E /
  // 0x02D0 for the two pad-excluded variants this driver also considers. All
  // four are nonzero, so a part that is driving CANNOT emit twelve zeros. A
  // live part's NULL response is the STATUS register, which resets to 0x0500.
  if (allz) {
    LOG("  ALL ZERO - nothing drove MISO. A live part cannot send this: its");
    LOG("  CRC over nine zero bytes would be 0x1872, and STATUS resets to 0x0500.");
    LOG("  It does NOT tell you whether the net is open or held low - 'selftest'");
    LOG("  does, by applying its own pull-up and pull-down.");
  }
  if (allf) {
    LOG("  ALL ONES - something is driving MISO high. Note this is NOT a float:");
    LOG("  nothing pulls ADC_MISO up, so a floating net cannot read all ones.");
  }
  LOG(kRule);
}

void AdcSenseClass::printCrc() {
  LOG(kRule);
  LOG("Frame CRC:", crcProven_ ? "verified" : "NOT verified",
      crcEnforce_ ? "- enforcing (bad frames rejected)"
                  : "- counting only (bad frames still delivered)");
  LOG("  poly", hex16(crcPoly_), " coverage", crcCover_, "bytes");
  LOG("  ok", crcOk_, " bad", crcBad_, " worst consecutive bad", crcWorst_);
  LOG("  zero-frame reinits since boot", reinits_, "(the app's Config shows the same, capped at 255)");
  LOG("  last frame: device sent", hex16(crcLastRx_), " we computed", hex16(crcLastCalc_));
  LOG("  NOTE a passing CRC proves only that the bytes arrived intact:");
  // Kept, not deleted, when the stale constant went: the caveat is the honest
  // part. The shunt is a CHOSEN value, not a measured one, until somebody
  // checks it against a meter, and an unzeroed current channel carries up to
  // +/-200 mA of amplifier offset - more than the parasitic draw it measures.
  if (Calib.shuntOhms() == kDefaultShuntOhms)
    LOG("       shunt from Calib (default", kDefaultShuntOhms * 1e6f,
        "uOhm, chosen not measured - unverified until `cal shunt`)");
  else
    LOG("       shunt from Calib,", Calib.shuntOhms() * 1e6f,
        "uOhm set by `cal shunt` - as good as the meter it was set against");
  if (!Calib.hasZero())
    LOG("       current channel NEVER ZEROED - every amp figure carries up to",
        "+/-200 mA of offset until `zero` (no current through the shunt)");
  LOG(kRule);
}

// ---------------------------------------------------------------------------
//  power
// ---------------------------------------------------------------------------

// STANDBY and WAKEUP each echo their own command word back as the response,
// which is how we know the part heard it rather than assuming it did.
bool AdcSenseClass::standby() {
  if (!online_ || !awake_) return !awake_;
  uint16_t r = transact(kCmdStandby);
  // ⚠️ AN UNEXPECTED ECHO DOES NOT MEAN THE PART STAYED AWAKE. The echo rides
  // the NULL frame AFTER the command, and anything else that clocks a frame in
  // between - historically the sampler, before the console refused `standby`
  // while it runs - takes it. The part is then asleep while the driver believes
  // it awake. So ask once more after a settle: STANDBY to a part already in
  // standby is still answered with its echo, which turns "refused or lost?"
  // into a definite answer instead of a guess either way.
  if (r != kCmdStandby) {
    delay(1);
    r = transact(kCmdStandby);
  }
  // awake_ flips ONLY on the exact echo. On anything else it stays true and the
  // caller hears "refused": claiming a sleep that was never confirmed would
  // make sample() refuse every conversion from a part that is converting.
  awake_ = (r != kCmdStandby);
  if (awake_) LOG("AdcSense: STANDBY refused twice, last echo", hex16(r));
  return !awake_;
}

bool AdcSenseClass::wake() {
  if (!online_) return false;
  if (awake_) return true;
  const uint16_t r = transact(kCmdWakeup);
  awake_ = (r == kCmdWakeup);
  if (!awake_) { LOG("AdcSense: WAKEUP refused, got", hex16(r)); return false; }
  // The digital filter needs to refill before the first conversion is valid;
  // at OSR 512 and 7812 SPS that is a few milliseconds. Throw the first
  // frames away rather than publishing a settling reading as a measurement.
  delay(5);
  for (int i = 0; i < 4; ++i) sample();
  return true;
}

// ---------------------------------------------------------------------------
//  measurements
// ---------------------------------------------------------------------------

bool AdcSenseClass::sample() {
  // Clearing the flag here matters: without it, `standby` then `read` reports
  // "CRC mismatch" from a stale flag when the truth is "the ADC is asleep".
  if (!online_ || !awake_) { lastFailCrc_ = false; return false; }

  // Two attempts. A one-off corrupted frame at 1 Hz should not red-LED the
  // board; a real wiring fault fails both and is reported. Every mismatch is
  // counted either way, so `crc` still shows the truth.
  for (uint8_t attempt = 0; attempt < 2; ++attempt) {
    if (!waitDrdy(kDrdyTimeoutUs)) { lastFailCrc_ = false; return false; }

    uint8_t tx[kFrameLen] = {0};
    uint8_t rx[kFrameLen] = {0};
    writeNull(tx);
    frame(tx, rx);                      // a NULL frame clocks out the conversion

    crcLastRx_   = frameCrc(rx);
    crcLastCalc_ = frameCalc(rx, crcCover_, crcPoly_);
    const bool ok = (crcLastRx_ == crcLastCalc_);

    if (ok) { ++crcOk_; crcRun_ = 0; }
    else {
      ++crcBad_; ++crcRun_;
      if (crcRun_ > crcWorst_) crcWorst_ = crcRun_;
    }

    // An unproven CRC must never block bring-up - if probeCrc() could not work
    // out the variant, we still hand the reading over and just count.
    if (ok || !crcEnforce_) {
      raw_i_ = word24(&rx[3]);          // word 1 = CH0 = current
      raw_v_ = word24(&rx[6]);          // word 2 = CH1 = voltage
      haveData_    = true;
      lastFailCrc_ = false;
      return true;
    }
  }
  lastFailCrc_ = true;
  return false;   // raw_i_/raw_v_ deliberately UNTOUCHED - no stale republish
}

// sample() without the DRDY wait. Kept deliberately close to sample() so the
// two cannot drift: if the CRC handling changes in one it must change in both.
bool AdcSenseClass::sampleNoWait() {
  if (!online_ || !awake_) { lastFailCrc_ = false; return false; }

  uint8_t tx[kFrameLen] = {0};
  uint8_t rx[kFrameLen] = {0};
  writeNull(tx);
  frame(tx, rx);

  crcLastRx_   = frameCrc(rx);
  crcLastCalc_ = frameCalc(rx, crcCover_, crcPoly_);
  const bool ok = (crcLastRx_ == crcLastCalc_);
  if (ok) { ++crcOk_; crcRun_ = 0; }
  else {
    ++crcBad_; ++crcRun_;
    if (crcRun_ > crcWorst_) crcWorst_ = crcRun_;
  }
  if (!ok && crcEnforce_) { lastFailCrc_ = true; return false; }

  raw_i_ = word24(&rx[3]);
  raw_v_ = word24(&rx[6]);
  haveData_    = true;
  lastFailCrc_ = false;

  // WARNING: THE ZERO-FRAME SELF-HEAL HAS TO LIVE HERE, NOT ONLY IN poll().
  // poll() is called from loop() ONLY when the sampler is stopped AND the
  // console monitor is enabled - and the sampler is running in every normal
  // operating state, so the detector for the one fault this part is known to
  // have was unreachable twice over in production. The evidence is in the
  // cloud: board 441d644f7402 has 98 rows reading exactly 0.000 V out of 5,279.
  //
  // The CRC check above does not catch it. A part that has duty-cycled into
  // STANDBY answers perfectly valid frames full of zeros, so every caller of
  // sampleNoWait sees ok == true and publishes 0 V to the estimators, the car
  // state machine and the permanent log ring.
  //
  // WARNING: A DIFFERENT THRESHOLD FROM poll()'s, BECAUSE THE RATES DIFFER BY
  // TWO ORDERS OF MAGNITUDE. Ten polls at ~50 Hz is 200 ms; ten frames at 7812
  // SPS is 1.3 ms, which a transient could produce. kZeroFramesFast is about
  // half a second of continuous zeros on both channels - the board is POWERED
  // from the node its divider taps, so raw_v_ cannot legitimately be 0 at all.
  //
  // No printStatus() here: this runs on the sampler task and that dump is long.
  if (raw_v_ == 0 && raw_i_ == 0) {
    if (++zeroRunFast_ >= kZeroFramesFast) {
      zeroRunFast_ = 0;
      if (reinits_ < 0xFFFF) ++reinits_;   // saturate: a wrap would read as "never"
      LOG("AdcSense: both channels exactly zero on a powered board -"
          " re-initialising from the sampler (reinit #", reinits_, ")");
      reinit();
      return false;                    // this frame was never real data
    }
  } else {
    zeroRunFast_ = 0;
  }
  return true;
}

float AdcSenseClass::volts() const {
  if (!haveData_) return NAN;
  return raw_v_ * kVoltsPerCount * kVoltageScale * Calib.voltGain() + Calib.voltOffset();
}

float AdcSenseClass::shuntMillivolts() const {
  if (!haveData_) return NAN;
  // Same polarity as amps(), or the two would disagree about which way current
  // is flowing and the raw number would stop being a check on the scaled one.
  return ((raw_i_ - zeroNow_) * kVoltsPerCount / kCsaGainVperV)
         * 1000.0f * kCurrentSign;
}

float AdcSenseClass::amps() const {
  if (!haveData_) return NAN;
  return (raw_i_ - zeroNow_) * kVoltsPerCount * ampsPerVolt();
}

int32_t AdcSenseClass::currentZeroCounts() const { return Calib.currentZeroCounts(); }

// The amplifier's offset drifts at 500 nV/degC referred to its input by the
// datasheet's typical figure, which is 35 ADC counts per degree C whatever
// shunt is fitted (about 50 mA per ten degrees at 100 uOhm). The two boards
// MEASURED 9.4-11.0 mA/degC - about 66-77 counts/degC, 94-110 mA per ten
// degrees. So a zero taken at one temperature is wrong at another by more
// than the entire signal when hunting a parasitic drain.
//
// Called from poll() and refreshZeroForTemperature(), NOT from amps(): amps()
// is a const accessor that callers use freely. Since 0.34.0 the temperature
// is TempSense.cachedCelsius() - the median TempSense::poll() last published,
// with no bus traffic - so this costs no I2C transaction; it stays out of
// amps() and out of zeroCurrent()'s 256-frame loop because one correction per
// pass is enough, not because the read is expensive.
bool AdcSenseClass::zeroTempCorrectionOn() const {
  return zerotemp::correctionOn(Calib.currentTcCountsPerC(), Calib.currentZeroTempC());
}

void AdcSenseClass::updateZeroForTemp() {
  // With tempco 0 (the default) or no stamp, the answer is the stored zero
  // whatever the sensor says. (No bus traffic either way since 0.34.0.)
  if (!zeroTempCorrectionOn()) { zeroNow_ = Calib.currentZeroCounts(); zeroHolding_ = false; return; }
  // The one published value (0.34.0), as loop()'s refreshZeroForTemperature()
  // already used: NaN holds the last corrected zero (ZeroTemp.h).
  updateZeroForTempAt(TempSense.cachedCelsius());
}

void AdcSenseClass::updateZeroForTempAt(float now) {
  // isnan() alone is not enough. Since 0.33.0 TempSense returns NAN for a
  // failed read at either phase and for a reading held stuck (TempStuck.h),
  // but a sensor that completes the transfer with rubbish in it still yields
  // a finite, wrong number, and would extrapolate the zero somewhere absurd.
  // zerotemp::usable bounds it to a range a car can actually be in.
  //
  // ⚠️ OUTSIDE IT THE LAST CORRECTED ZERO IS HELD, NOT THE STAMP'S (0.34.0,
  // B3.6). Snapping to the uncorrected zero was a step of (T - T0) * itc -
  // 220 mA at 77 counts/degC and 20 degC from the stamp - on every NaN, and
  // back on the next good read. zeroNow_ starts as the stored zero at boot,
  // so a sensor dead from power-on holds exactly that.
  const zerotemp::Next n = zerotemp::next(Calib.currentZeroCounts(), Calib.currentTcCountsPerC(),
                                          Calib.currentZeroTempC(), now, zeroNow_);
  const uint32_t ms = millis();
  zeroHeldMs_  = zerotemp::accumulate(zeroHeldMs_, zeroHolding_, n.held, ms - zeroLastMs_);
  zeroLastMs_  = ms;
  zeroHolding_ = n.held;
  zeroNow_     = n.zeroNow;
}

bool AdcSenseClass::measureZero(uint16_t n) {
  if (!online_ || n == 0) return false;
  int64_t sum = 0;
  uint16_t got = 0;
  for (uint16_t i = 0; i < n; ++i) {
    if (!sample()) continue;
    sum += raw_i_;
    ++got;
  }
  if (got == 0 || got < n / 2) {
    LOG("zero measure: only", got, "of", n, "frames - not trusting it");
    return false;
  }
  // The same stampable temperature a zero would be stored with.
  const float tc = TempSense.cachedCelsius();
  const float t  = tempstuck::stampable(tc, TempSense.stuck(), TempSense.cachedAgeMs()) ? tc : NAN;
  const calpol::ZeroMeasure m = calpol::measureReport(sum, got, Calib.currentZeroCounts(), t,
                                                      Calib.currentZeroTempC());
  // mA as amps() would report it, at the shunt Calib holds now.
  const float maPerCount = kVoltsPerCount * ampsPerVolt() * 1000.0f;
  char v[128];
  snprintf(v, sizeof(v), "%.1f counts / %u frames = %.2f mA; %+.1f vs zero %ld (%.1f C) = %.2f mA; board %.2f C",
           m.counts, (unsigned)got, m.counts * maPerCount, m.relCounts, (long)Calib.currentZeroCounts(),
           Calib.currentZeroTempC(), m.relCounts * maPerCount, t);
  LOG("zero measure:", v);
  // |T - T0| >= 10 degC on a stamped zero (calpol::kMinItcSpanC); plan P6 wants a third point within 10 %.
  if (isfinite(m.impliedItc)) LOG("  implied itc", m.impliedItc, "counts/degC");
  LOG("  NOTHING STORED");
  return true;
}

bool AdcSenseClass::zeroCurrent(uint16_t n, calpol::ZeroMode mode) {
  if (!online_ || n == 0) return false;
  int64_t sum = 0;
  uint16_t got = 0;
  for (uint16_t i = 0; i < n; ++i) {
    if (!sample()) continue;
    sum += raw_i_;
    ++got;
  }
  // ⚠️ `got == 0` SEPARATELY: for n == 1, n / 2 is 0 and `got < 0` is never
  // true of an unsigned count, so one failed sample reached `sum / got` - an
  // integer divide by zero, which on this core is a PANIC, not a NaN.
  if (got == 0 || got < n / 2) {
    LOG("AdcSense: zeroCurrent got only", got, "of", n, "frames - not trusting it");
    return false;
  }
  const int32_t zero = static_cast<int32_t>(sum / got);
  // Stamp it: the zero drifts. The one published value (0.34.0), and only a
  // stampable one - finite, in range, not held stuck, at most 5 s old - else
  // the zero is stored UNSTAMPED and no drift correction is ever made from it.
  const float   tc   = TempSense.cachedCelsius();
  const float   t    = tempstuck::stampable(tc, TempSense.stuck(), TempSense.cachedAgeMs()) ? tc : NAN;
  const bool    stampOk = isfinite(t);   // stampable() admits only a finite value

  // Report what was measured BEFORE deciding whether to keep it, so a refusal
  // still tells the operator the number that caused it.
  LOG("AdcSense: measured", zero, "counts  (",
      zero * kVoltsPerCount * 1000.0f, "mV at the ADC,",
      zero * kVoltsPerCount * ampsPerVolt(), "A apparent )");

  // ⚠️ NO USABLE TEMPERATURE, NO ZERO - UNLESS WAIVED (0.34.0, B5.2; calpol::decideZero).
  // The stamp is what every later drift correction runs from (9.4-11.0 mA/degC
  // measured on the two boards), so an unstamped zero is an offset nobody can
  // correct. Console `zero` and BLE ZeroCurrent alike; the app already refuses
  // to send it then. `zero force` (console) and, from 0.37.0, BLE
  // ZeroCurrentNoTemp store it unstamped with ZERO_FORCED set.
  const calpol::ZeroDecision zd = calpol::decideZero(zero, stampOk, mode);
  if (zd.temp == calpol::ZeroTemp::Refuse) {
    LOG("  zero REFUSED - no usable board temperature (",
        TempSense.stuck() ? "the reading is held STUCK" : "NaN or stale",
        "): drift could never be corrected from it. Re-zero once `temp` reads live;"
        " on a bench, `zero force` or the app's no-temperature zero stores it unstamped"
        " and flagged ZERO_FORCED.");
    return false;
  }
  // ⚠️ THE BAND OVERRIDE IS waivesBand(mode) AND NOTHING ELSE: true for Force
  // (console `zero force`) and BenchOverride (BLE 0x1B, 0.38.0) alone, so
  // AllowNoTemp meets Calib's band exactly as Strict does - an out-of-band
  // offset is refused, not stored blind. The CEILING override is
  // waivesCeiling(mode): BenchOverride alone, for a board with no shunt.
  if (!Calib.setCurrentZero(zero, t, calpol::waivesBand(mode), zd.temp == calpol::ZeroTemp::ForcedNoTemp,
                            calpol::waivesCeiling(mode))) {
    LOG("  zero NOT stored - the previous one stays.");
    return false;
  }
  zeroNow_ = Calib.currentZeroCounts();

  if (isnan(Calib.currentZeroTempC()) && TempSense.stuck())
    LOG("  saved, but with no board temperature: the sensor ANSWERS but its reading",
        "is held STUCK (`temp`, `temp conf`), so drift cannot be corrected later.",
        "Re-zero once `temp` says stuck: no.");
  else if (isnan(Calib.currentZeroTempC()))
    LOG("  saved, but with no usable board temperature - drift cannot be",
        "corrected later. Re-zero once the temp sensor is answering.");
  else
    LOG("  saved at", Calib.currentZeroTempC(),
        "degC. Re-zero if the board moves far from that.");
  return true;
}

// One-point gain trim. Deliberately computes against the RAW reading with
// Calib's gain excluded, so running it twice in a row converges instead of
// compounding - a trim that multiplies the previous trim is the classic way a
// calibration command makes a board progressively wronger.
bool AdcSenseClass::calibrateVolts(float applied, uint16_t n) {
  if (!online_) { LOG("cal: ADC offline"); return false; }
  if (!(applied > 0.5f)) { LOG("cal: apply a real voltage first"); return false; }

  int64_t sum = 0; uint16_t got = 0;
  for (uint16_t i = 0; i < n; ++i) { if (!sample()) continue; sum += raw_v_; ++got; }
  if (got < n / 2) { LOG("cal: only", got, "of", n, "frames - not trusting it"); return false; }

  const float untrimmed = (static_cast<float>(sum) / got) * kVoltsPerCount * kVoltageScale;
  if (!(untrimmed > 0.1f)) { LOG("cal: measured", untrimmed, "V - is the input connected?"); return false; }

  const float gain = applied / untrimmed;
  const float err  = (untrimmed - applied) / applied * 100.0f;
  LOG("cal: applied", applied, "V, measured", untrimmed, "V ->", err, "% error");

  // The divider is 0.05% + 0.01% thin film, so anything past a few tenths of a
  // percent is not the divider being imperfect - it is a wrong constant, a
  // wrong resistor, or a reference worse than the thing it is calibrating.
  // ⚠️ REFUSE, do not narrate. This block used to print the warning and then
  // fall straight through to setVoltGain() - so the commit message claimed the
  // function "refuses a correction over 1%" while the code only explained
  // itself and applied it anyway. A warning nobody can act on before the write
  // has already happened is not a guard.
  if (fabsf(err) > 1.0f) {
    LOG("cal: that is more than 1% and the divider's own tolerance is 0.06%.");
    LOG("     NOT APPLIED. Something is wrong that a gain trim should not paper");
    LOG("     over - check kDividerTopOhms against the fitted R4, and check that");
    LOG("     your reference is better than a handheld DMM, which at");
    LOG("     +/-(0.5% + 2 digits) is ten times worse than these resistors.");
    return false;
  }
  return Calib.setVoltGain(gain);
}

// ---------------------------------------------------------------------------
//  logging
// ---------------------------------------------------------------------------

void AdcSenseClass::printStatus() {
  if (cs_ == 0 && drdy_ == 0) {
    LOG.field("ADC", "not configured - call AdcSense.configure() in setup()");
    return;
  }
  if (!online_) {
    LOG.field("ADC", "OFFLINE - the ADS131M02 did not answer");
    lastLogV_ = NAN;
    return;
  }

  const bool fresh = sample();
  char v[48];
  snprintf(v, sizeof(v), "%.3f V   %.3f A", volts(), amps());
  LOG.field("ADC", v);
  // Print BOTH zeros when they differ: the stored one and the one actually in
  // use after temperature correction. A single number hides whether the
  // correction is doing anything, which is exactly what you want to see.
  LOG.field("", "counts V", raw_v_, " I", raw_i_, " I-zero", zeroNow_,
            " shunt", shuntMillivolts(), "mV");
  if (zeroNow_ != Calib.currentZeroCounts())
    LOG.field("", "(zero", Calib.currentZeroCounts(), "stored at", Calib.currentZeroTempC(),
              "degC, corrected to", zeroNow_, "for the board's temperature now)");
  if (!fresh)
    LOG.field("", "(DRDY did not assert - reading is the previous frame)");

  lastLogV_ = volts();
}

void AdcSenseClass::printRegisters() {
  if (!online_) { LOG("ADC: offline, no registers to read"); return; }
  const uint16_t id    = readRegister(kRegId);
  const uint16_t st    = readRegister(kRegStatus);
  const uint16_t mode  = readRegister(kRegMode);
  const uint16_t clk   = readRegister(kRegClock);
  const uint16_t gain  = readRegister(kRegGain1);
  LOG.field("ADC registers", "ID    ", hex16(id),   " channels:", (uint8_t)((id >> 8) & 0x0F));
  LOG.field("", "STATUS", hex16(st));
  LOG.field("", "MODE  ", hex16(mode), " (reset default 0x0510)");
  LOG.field("", "CLOCK ", hex16(clk),  " CH0_EN:", (bool)(clk & 0x0100),
            " CH1_EN:", (bool)(clk & 0x0200), " OSR code:", (uint8_t)((clk >> 2) & 0x07));
  LOG.field("", "GAIN1 ", hex16(gain), " (0x0000 = gain 1 on both channels)");
}

void AdcSenseClass::poll() {
  const uint32_t now = millis();
  if (now - lastPollMs_ < kPollIntervalMs)
    return;
  lastPollMs_ = now;

  if (!awake_) { Fault.set(FaultId::Adc, !online_); return; }

  updateZeroForTemp();   // 1 Hz is plenty for a ~10 mA/degC drift
  const bool fresh = online_ && sample();

  // A CRC-rejected frame is NOT an absent device: twelve bytes and a DRDY edge
  // arrived. online_ must stay true for two reasons. "OFFLINE - did not answer"
  // would be a false statement about a part that did answer; and this branch is
  // a ONE-WAY LATCH - `online_ && sample()` short-circuits, so once online_ goes
  // false poll() never calls sample() again and the board stays dead until
  // reboot. Only a DRDY timeout may take it off the air.
  const bool answered = fresh || lastFailCrc_;

  if (answered != online_) {        // report either transition once
    online_ = answered;
    Fault.set(FaultId::Adc, !online_);
    printStatus();
    return;
  }
  // Rejected frames still raise the fault - the reading cannot be trusted - but
  // it clears by itself the moment good frames return.
  Fault.set(FaultId::Adc, !online_ || !fresh);

  if (!online_ || !fresh) return;   // never republish a stale reading as new

  // !! A RUN OF EXACT ZEROS ON BOTH CHANNELS IS A FAULT, NOT A MEASUREMENT, AND
  // NOTHING USED TO NOTICE. Observed 2026-09-25: after a STANDBY/WAKEUP cycle
  // the part kept answering - frames arrived, CRC passed, online_ stayed true -
  // and converted zero counts on both channels indefinitely. Every layer above
  // faithfully reported 0.0000 V from a board bolted to a live 12 V battery,
  // and the only cure was a human pressing reboot.
  //
  // The board is POWERED from the node its divider taps, so if this code is
  // running, B+ is present and raw_v_ cannot legitimately be 0. Current alone
  // can be - a resting car draws microvolts across the shunt - which is why
  // BOTH channels must be zero to count, and why a real conversion's LSB noise
  // makes a sustained run of exact zeros vanishingly unlikely.
  //
  // Re-running begin() is what a reboot does, minus the reboot.
  if (raw_v_ == 0 && raw_i_ == 0) {
    if (++zeroRun_ >= kZeroFramesBeforeReinit) {
      zeroRun_ = 0;
      if (reinits_ < 0xFFFF) ++reinits_;   // saturate: a wrap would read as "never"
      LOG("AdcSense: both channels exactly zero for", kZeroFramesBeforeReinit,
          "polls on a powered board - re-initialising (reinit #", reinits_, ")");
      reinit();
      printStatus();
      return;
    }
  } else {
    zeroRun_ = 0;
  }

  const float v = volts();
  if (isnan(lastLogV_) || fabsf(v - lastLogV_) >= kLogDeadbandV)
    printStatus();
}

// =============================================================================
//  BRING-UP DIAGNOSTICS
//
//  Every way this link can fail reads the same in the log: 0x0000. The part
//  with no supply at its own pins, the part held in reset, the dead die, the
//  lifted DOUT joint and the solder bridge to ground are five different repairs
//  and one symptom. These three tools separate them, and they do it with
//  nothing but the ESP32 and a multimeter - there is no scope on this bench.
// =============================================================================

namespace {

// Let the ESP32's own internal pull-up and pull-down fight whatever else is on
// the wire. About 45k either way, against a 33R series resistor, so the pulls
// lose to any real driver and win against nothing at all.
//
//   pull-up 1, pull-down 0   nothing is driving the net
//   both 0                   something is holding it LOW
//   both 1                   something is holding it HIGH
//
// This is the whole trick: it distinguishes "no answer" from "answer of zero",
// which is exactly the distinction the failing log cannot make.
char netCharacter(uint8_t pin) {
  pinMode(pin, INPUT_PULLUP);
  delayMicroseconds(500);
  const int up = digitalRead(pin);
  pinMode(pin, INPUT_PULLDOWN);
  delayMicroseconds(500);
  const int dn = digitalRead(pin);
  pinMode(pin, INPUT);
  if (up == HIGH && dn == LOW)  return 'Z';
  if (up == LOW  && dn == LOW)  return '0';
  if (up == HIGH && dn == HIGH) return '1';
  return '?';        // pull-up reads low and pull-down reads high: not physical
}

const char *netWord(char c) {
  switch (c) {
    case 'Z': return "FLOATING - nothing is driving it";
    case '0': return "HELD LOW by something";
    case '1': return "DRIVEN HIGH";
    default:  return "inconsistent - retry";
  }
}

}  // namespace

void AdcSenseClass::selfTest() {
  LOG(kRule);
  LOG("ADC self-test. Nothing to plug in - this reads the board as it sits.");

  SPI.end();                     // the peripheral owns MISO; take the pin back

  // --- 1. MISO, deselected and then selected -------------------------------
  // A live ADS131M02 puts DOUT in high-Z while CS is high and DRIVES it while
  // CS is low (datasheet 8.5.1). So the second reading is the one that counts:
  // a part that leaves MISO floating with CS low is not answering because it
  // cannot, not because we asked wrongly.
  digitalWrite(cs_, HIGH);
  delayMicroseconds(500);
  const char miso_idle = netCharacter(miso_);

  digitalWrite(cs_, LOW);
  delayMicroseconds(500);
  const char miso_sel = netCharacter(miso_);
  digitalWrite(cs_, HIGH);

  LOG("  MISO GPIO", miso_, "(U2 pin 15 through R15)");
  LOG("     CS high:", netWord(miso_idle));
  LOG("     CS low :", netWord(miso_sel), "   <- this is the telling one");

  // --- 2. DRDY -------------------------------------------------------------
  // The better witness of the two: a different pin on a different net, and a
  // converting part pulses it at fCLKIN/2/OSR = 7812 Hz whether or not anybody
  // reads SPI. So DRDY says whether the DIE is running; MISO says whether its
  // answer can get back to us. Two independent facts, two different repairs.
  // DRDY is NOT chip-select gated - the datasheet's high-impedance rule is
  // about DOUT alone (8.5.1.1, and 9.3.2 on sharing a bus) - so a powered part
  // drives DRDY high at idle whether or not it is selected. Measure it in both
  // states anyway: the first cut of this test looked only with CS high, which
  // left it unable to say whether a floating result meant anything at all.
  const char drdy_hi = netCharacter(drdy_);
  digitalWrite(cs_, LOW);
  delayMicroseconds(500);
  const char drdy_lo = netCharacter(drdy_);
  pinMode(drdy_, INPUT);
  uint32_t edges = 0;
  int last = digitalRead(drdy_);
  const uint32_t t0 = millis();
  while (millis() - t0 < 100) {
    const int now = digitalRead(drdy_);
    if (now != last) { ++edges; last = now; }
  }
  digitalWrite(cs_, HIGH);
  pinMode(drdy_, INPUT_PULLUP);
  LOG("  DRDY GPIO", drdy_, "(U2 pin 13)");
  LOG("     CS high:", netWord(drdy_hi));
  LOG("     CS low :", netWord(drdy_lo));
  LOG("     ", edges, "edges in 100 ms - a converting part gives about 1560");

  SPI.begin(sclk_, miso_, mosi_, -1);

  // --- verdict -------------------------------------------------------------
  // The decisive fact is whether MISO CHANGES with CS. Datasheet 8.5.1.1: "The
  // device ignores any communication and DOUT is high impedance when CS is held
  // high." So high-Z when deselected and driven when selected is not merely
  // consistent with a working part, it IS the part's documented behaviour - and
  // no solder bridge can imitate it, because a bridge does not know where CS is.
  //
  // The first version of this verdict read a low on the CS-LOW line as "held low
  // by something, which a working part never does" and sent the repair hunting a
  // bridge that the bridge test had already ruled out. It had the two CS states
  // the wrong way round. That mistake is the reason this comment is here.
  const bool converting = edges > 100;
  const bool driven_sel = (miso_sel == '0' || miso_sel == '1');
  const bool responds   = (miso_idle == 'Z' && driven_sel);

  LOG("");
  if (responds && converting) {
    LOG("  VERDICT: the part is ALIVE, converting, and answering chip select.");
    LOG("           The fault is in the SPI transfer itself. Run 'bitbang'.");
  } else if (responds) {
    LOG("  VERDICT: THE PART IS ALIVE. DOUT is high-Z with CS high and driven");
    LOG("           with CS low (datasheet 8.5.1.1), which no bridge can imitate.");
    LOG("           U2 has its digital supply, a working driver, and sees CS.");
    LOG("           It is not dead, and it is not bridged.");
    LOG("");
    if (drdy_hi == 'Z' && drdy_lo == 'Z') {
      // DRDY carries NO information when its own pin is disconnected, and
      // saying "DRDY is not pulsing, so the part is not converting" from a
      // floating pin is circular. The part may be converting perfectly.
      LOG("           DRDY floats in BOTH CS states, so pin 13 is almost certainly");
      LOG("           open: a quiet DRDY says NOTHING about whether it converts.");
      LOG("");
      LOG("           So the live question is why a part that drives DOUT sends");
      LOG("           only zeros. The answer that fits every reading is that it");
      LOG("           is never SHIFTED. DOUT is driven from the first bit of the");
      LOG("           frame the moment CS falls, and that bit is the MSB of");
      LOG("           STATUS, which resets to 0x0500 - so bit 23 is 0. With no");
      LOG("           SCLK reaching pin 14 the part holds that 0 for the whole");
      LOG("           frame, and 'CS low: HELD LOW' above IS that zero.");
      LOG("");
      LOG("           Pin 14 SCLK idles low, so a meter cannot tell an open pin");
      LOG("           from a healthy idle one. Test it UNPOWERED, on continuity:");
      LOG("");
      LOG("             R14 chip-side pad <-> U2 pin 14   expect about 0 ohm");
      LOG("             R16 chip-side pad <-> U2 pin 16   expect about 0 ohm");
      LOG("             J2 pin 13         <-> U2 pin 13   expect about 0 ohm");
      LOG("");
      LOG("           Each pair is one net with nothing in between, so anything");
      LOG("           but a short IS the fault. Pins 13 and 14 are neighbours;");
      LOG("           one lifted corner takes both.");
    } else {
      LOG("           But it drives ZEROS while DRDY is connected and quiet, so");
      LOG("           it is alive without RUNNING. Two inputs stop a live part,");
      LOG("           and each is one meter reading:");
      LOG("");
      LOG("             U2 pin 11 SYNC/RESET must sit at 3.3 V. Held low is a");
      LOG("             permanent reset - 8.4.1.2: 'The device maintains a reset");
      LOG("             state until SYNC/RESET is returned high.' Probe R12's");
      LOG("             chip-side pad instead of the pin: same net, bigger target.");
      LOG("");
      LOG("             U2 pin 17 CLKIN must read about 1.65 V DC, the mean of the");
      LOG("             8 MHz square wave. We have proved the clock LEAVES GPIO", clkin_);
      LOG("             - this proves it ARRIVES. Probe R13's chip-side pad.");
      LOG("             With no clock the part is mute by design - 8.3.5.");
    }
  } else if (miso_idle == '0') {
    LOG("  VERDICT: MISO is held low even with CS HIGH, where 8.5.1.1 says DOUT");
    LOG("           must be high-impedance. Something other than the part is");
    LOG("           pulling that net down. 'bridge' covers pins 12-17, so if it");
    LOG("           found nothing, look for a bridge to the ground pour at pin 15.");
  } else if (miso_idle == 'Z' && miso_sel == 'Z') {
    LOG("  VERDICT: DOUT stays high-impedance even with CS asserted, which a");
    LOG("           powered part never does. Either U2 has no supply at its own");
    LOG("           pins, CS never reaches pin 12, or the die is gone. Measure,");
    LOG("           in this order:");
    LOG("             C22 outer pad to GND = U2 pin 18 CAP, expect about 1.8 V");
    LOG("                 (the internal core LDO; 0 V means no digital core)");
    LOG("             U2 pin 1 AVDD and pin 20 DVDD, expect 3.3 V AT THE PIN");
    LOG("             U2 pin 12 while 'probe' holds CS low, expect 0 V");
  } else {
    LOG("  VERDICT: inconsistent. Re-run; if it repeats, report both MISO lines.");
  }

  LOG(kRule);
}

// One frame clocked by hand, about 60 kHz, mode 1 (CPOL 0 / CPHA 1: the clock
// idles low, data changes on the rising edge and is sampled on the falling
// one). This exists to rule out the SPI peripheral and the 2 MHz rate. If the
// hardware frame is silent and this one is not, nothing is wrong with the
// board.
uint16_t AdcSenseClass::bitBangFrame(uint16_t cmd, uint8_t *rx_out) {
  SPI.end();
  pinMode(sclk_, OUTPUT); digitalWrite(sclk_, LOW);
  pinMode(mosi_, OUTPUT); digitalWrite(mosi_, LOW);
  pinMode(miso_, INPUT);

  uint8_t tx[kFrameLen] = {0};
  uint8_t rx[kFrameLen] = {0};
  tx[0] = static_cast<uint8_t>(cmd >> 8);
  tx[1] = static_cast<uint8_t>(cmd & 0xFF);

  // Two frames, as everywhere else in this driver: the command rides the first
  // and its answer comes back in the second.
  for (uint8_t pass = 0; pass < 2; ++pass) {
    digitalWrite(cs_, LOW);
    delayMicroseconds(10);
    for (size_t i = 0; i < kFrameLen; ++i) {
      const uint8_t out = (pass == 0) ? tx[i] : 0x00;
      uint8_t in = 0;
      for (int8_t b = 7; b >= 0; --b) {
        digitalWrite(sclk_, HIGH);
        digitalWrite(mosi_, (out >> b) & 1u);
        delayMicroseconds(8);
        digitalWrite(sclk_, LOW);
        in = static_cast<uint8_t>((in << 1) | (digitalRead(miso_) & 1));
        delayMicroseconds(8);
      }
      rx[i] = in;
    }
    digitalWrite(cs_, HIGH);
    delayMicroseconds(50);
  }

  if (rx_out) memcpy(rx_out, rx, kFrameLen);
  SPI.begin(sclk_, miso_, mosi_, -1);
  return static_cast<uint16_t>((static_cast<uint16_t>(rx[0]) << 8) | rx[1]);
}

uint16_t AdcSenseClass::bitBangId() {
  uint8_t rx[kFrameLen] = {0};
  LOG(kRule);
  LOG("Bit-banged frame at ~60 kHz - the SPI peripheral is not involved.");

  const uint16_t ack = bitBangFrame(kCmdReset, rx);
  delay(2);
  const uint16_t id  = bitBangFrame(static_cast<uint16_t>(kCmdRreg |
                         (static_cast<uint16_t>(kRegId & 0x3F) << 7)), rx);

  char line[64]; int n = 0;
  for (size_t i = 0; i < kFrameLen; ++i)
    n += snprintf(line + n, sizeof(line) - n, "%02X ", rx[i]);
  LOG("  reset ack", hex16(ack), "(want", hex16(kRstAck), ")  id", hex16(id),
      "(want 0x22xx)");
  LOG("  last frame:", line);
  if (id != 0 && (id >> 8) == kIdHighByte) {
    LOG("  The part answers when clocked slowly. The board is fine - the fault");
    LOG("  is in the hardware SPI setup or its rate. Drop kSpiHz and retest.");
  } else if (ack == 0 && id == 0) {
    LOG("  Silent here too. Not a peripheral problem - run 'selftest'.");
  }
  LOG(kRule);
  // ⚠️ THAT RESET PUT THE PART BACK AT OSR 1024, and Console restarts the sampler
  // straight after this: without the write every later trace is 2x short.
  if (online_) online_ = writeClock();
  return id;
}

// Hold each net the ESP32 drives at a known level, long enough to get a meter
// on the far end. This is how a joint is proven without a scope: the firmware
// states what it is driving, you measure at the chip, and a disagreement names
// the broken connection exactly.
void AdcSenseClass::probeNets() {
  struct Net { uint8_t pin; const char *name; const char *where; };
  const Net nets[] = {
    { cs_,    "CS",   "U2 pin 12 (no series resistor)" },
    { mosi_,  "DIN",  "U2 pin 16, far side of R16" },
    { sclk_,  "SCLK", "U2 pin 14, far side of R14" },
    { clkin_, "CLKIN","U2 pin 17, far side of R13" },
  };

  LOG(kRule);
  LOG("Net probe. Put the DMM on DC volts, black lead on a ground test point.");
  LOG("Each net is held LOW for 6 s, then HIGH for 6 s. Measure at the CHIP:");
  LOG("if the ESP32 says HIGH and the chip pin reads 0 V, that joint is open.");

  SPI.end();
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(clkin_);
#else
  ledcDetachPin(clkin_);
#endif

  for (const Net &n : nets) {
    pinMode(n.pin, OUTPUT);
    for (uint8_t level = 0; level < 2; ++level) {
      digitalWrite(n.pin, level ? HIGH : LOW);
      LOG("  ", n.name, "GPIO", n.pin, "->", level ? "HIGH (expect 3.3 V at" :
          "LOW  (expect 0 V at", n.where);
      delay(6000);
    }
  }

  LOG("Restoring CLKIN and SPI.");
  digitalWrite(cs_, HIGH);
  configure(mosi_, miso_, sclk_, cs_, drdy_, clkin_);
  LOG(kRule);
}

// ---------------------------------------------------------------------------
//  bridgeTest - find solder bridges without a meter
// ---------------------------------------------------------------------------
//
// Two independent checks, because they fail in different ways.
//
// A. PIN-INTERACTION MATRIX. Drive one net hard and leave every other net as an
//    input with the OPPOSITE internal pull, then read them. A net that follows
//    the driven one is tied to it. Doing it in both directions is what makes
//    this trustworthy: R17 is a 10k pull-up on CS, which beats the ESP32's ~45k
//    internal pull-down and makes CS read high no matter what, so a one-
//    direction test would report CS as bridged to everything. Requiring
//    agreement high AND low throws that away, along with leakage and coupling.
//
//    DRDY and DOUT are the PART's outputs and are never driven here. A live
//    chip would be fighting the ESP32 through no series resistance at all on
//    pin 13, and this test exists to find a fault, not to make one.
//
// B. SPI LOOPBACK. Send twelve bytes of a pattern nothing could produce by
//    accident and see whether they come straight back. This is aimed at one
//    specific bridge, pin 15 DOUT to pin 16 DIN, because that bridge explains
//    the observed symptom EXACTLY: transact() sends all zeros in the frame that
//    carries the answer, so a DOUT-DIN short returns our own zeros and reads as
//    0x0000 for the reset acknowledgement and for the ID alike - which is
//    precisely what the board prints.
void AdcSenseClass::bridgeTest() {
  struct BusPin { uint8_t gpio; const char *name; uint8_t chip; bool drive; };
  const BusPin bus[] = {
    { cs_,    "CS",    12, true  },
    { drdy_,  "DRDY",  13, false },   // chip output - sense only
    { sclk_,  "SCLK",  14, true  },
    { miso_,  "DOUT",  15, false },   // chip output - sense only
    { mosi_,  "DIN",   16, true  },
    { clkin_, "CLKIN", 17, true  },
  };
  const uint8_t kN = sizeof(bus) / sizeof(bus[0]);

  LOG(kRule);
  LOG("Bridge test on U2 (TSSOP-20). Nothing to plug in, nothing to measure.");
  LOG("Pins 12-17 are six consecutive pins and the six the ESP32 can reach,");
  LOG("so every adjacent pair in that run is covered.");

  // ---- B first, while SPI is still up --------------------------------------
  static const uint8_t kPat[12] = { 0xA5, 0x5A, 0x3C, 0xC3, 0x0F, 0xF0,
                                    0x81, 0x18, 0x7E, 0xE7, 0x24, 0x42 };
  uint8_t tx[kFrameLen], rx[kFrameLen];
  memcpy(tx, kPat, kFrameLen);
  frame(tx, rx);
  uint8_t echoed = 0;
  for (size_t i = 0; i < kFrameLen; ++i) if (rx[i] == tx[i]) ++echoed;
  char line[64]; int n = 0;
  for (size_t i = 0; i < kFrameLen; ++i)
    n += snprintf(line + n, sizeof(line) - n, "%02X ", rx[i]);
  LOG("");
  LOG("  Loopback: sent A5 5A 3C C3 0F F0 81 18 7E E7 24 42");
  LOG("            got ", line);
  const bool loopback = (echoed == kFrameLen);
  if (loopback) {
    LOG("  *** DOUT IS SHORTED TO DIN - U2 pin 15 to pin 16. ***");
    LOG("      Every byte came back exactly as sent. The ADC is not talking to");
    LOG("      us at all; we are reading our own transmit line. This alone");
    LOG("      explains reset ack 0x0000 and id 0x0000: the frame that carries");
    LOG("      the answer transmits zeros, so zeros are what comes back.");
  } else {
    LOG("  ", echoed, "of 12 bytes matched - not a DOUT-DIN short.");
  }

  // ---- A: the matrix -------------------------------------------------------
  SPI.end();
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcDetach(clkin_);
#else
  ledcDetachPin(clkin_);
#endif

  LOG("");
  LOG("  Pin-interaction matrix (a net that follows a driven net is tied to it):");
  bool found = false;
  for (uint8_t d = 0; d < kN; ++d) {
    if (!bus[d].drive) continue;
    uint8_t agree[8] = {0};
    for (uint8_t pass = 0; pass < 2; ++pass) {
      const int level = pass ? LOW : HIGH;
      for (uint8_t o = 0; o < kN; ++o)
        if (o != d) pinMode(bus[o].gpio, level == HIGH ? INPUT_PULLDOWN : INPUT_PULLUP);
      pinMode(bus[d].gpio, OUTPUT);
      digitalWrite(bus[d].gpio, level);
      delay(3);
      for (uint8_t o = 0; o < kN; ++o)
        if (o != d && digitalRead(bus[o].gpio) == level) ++agree[o];
      pinMode(bus[d].gpio, INPUT);
      delay(1);
    }
    for (uint8_t o = 0; o < kN; ++o) {
      if (o == d || agree[o] != 2) continue;
      found = true;
      LOG("    BRIDGE: U2 pin", bus[d].chip, bus[d].name, "<-> pin", bus[o].chip,
          bus[o].name, " (GPIO", bus[d].gpio, "and GPIO", bus[o].gpio, ")");
    }
  }
  if (!found)
    LOG("    none - no two of pins 12,13,14,15,16,17 are tied together.");

  // ---- the pairs firmware cannot see --------------------------------------
  LOG("");
  LOG("  Two adjacent pairs this cannot reach. Check them with the meter:");
  LOG("    pin 11 SYNC/RESET <-> pin 12 CS : 'probe', hold CS LOW, and measure");
  LOG("        pin 11. It must stay at 3.3 V. If it follows CS down, the part");
  LOG("        is being reset by every transaction and can never answer.");
  LOG("    pin 17 CLKIN <-> pin 18 CAP : type 'clkin off', then measure pin 18.");
  LOG("        CAP is the internal 1.8 V core LDO and must hold about 1.8 V");
  LOG("        whatever CLKIN does. If pin 18 moves with CLKIN, they are tied.");
  LOG("  And the one measurement worth more than any of this: pin 18 (CAP) to");
  LOG("  pin 19 (DGND) should read about 1.8 V on a healthy part. 0 V there");
  LOG("  means the digital core has no supply and nothing else will work.");

  LOG("");
  LOG("Restoring CLKIN and SPI.");
  digitalWrite(cs_, HIGH);
  configure(mosi_, miso_, sclk_, cs_, drdy_, clkin_);
  LOG(kRule);
}
