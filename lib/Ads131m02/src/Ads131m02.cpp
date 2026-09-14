#include "Ads131m02.h"

Ads131m02 ADS131M02;

// ---- ADS131M0x command words (16-bit), per the datasheet's command table ----
namespace {
constexpr uint16_t kCmdNull    = 0x0000;
// Reserved for future use (standby/low-power mode, register lock) - keep
// these documented here even though nothing calls them yet.
[[maybe_unused]] constexpr uint16_t kCmdReset   = 0x0011;
[[maybe_unused]] constexpr uint16_t kCmdStandby = 0x0022;
[[maybe_unused]] constexpr uint16_t kCmdWakeup  = 0x0033;
[[maybe_unused]] constexpr uint16_t kCmdLock    = 0x0555;
[[maybe_unused]] constexpr uint16_t kCmdUnlock  = 0x0655;

// RREG/WREG: 3-bit opcode, 7-bit register address, 6-bit (count-1).
uint16_t cmdRreg(uint8_t address, uint8_t count = 1) {
  return 0xA000 | (static_cast<uint16_t>(address) << 7) | (count - 1);
}
uint16_t cmdWreg(uint8_t address, uint8_t count = 1) {
  return 0x6000 | (static_cast<uint16_t>(address) << 7) | (count - 1);
}
}  // namespace

void Ads131m02::begin(const Pins &pins, uint32_t sclk_hz) {
  pins_ = pins;
  spi_settings_ = SPISettings(sclk_hz, MSBFIRST, SPI_MODE1);

  pinMode(pins_.cs, OUTPUT);
  digitalWrite(pins_.cs, HIGH);
  pinMode(pins_.drdy, INPUT);
  pinMode(pins_.sync_reset, OUTPUT);
  digitalWrite(pins_.sync_reset, HIGH);

  if (pins_.sclk >= 0) {
    SPI.begin(pins_.sclk, pins_.miso, pins_.mosi, pins_.cs);
  } else {
    SPI.begin();
  }

  reset();
}

void Ads131m02::reset() {
  digitalWrite(pins_.sync_reset, LOW);
  delayMicroseconds(5);   // datasheet minimum reset pulse is ~2us; 5us for margin
  digitalWrite(pins_.sync_reset, HIGH);
  delay(15);              // allow the reset/startup sequence (~10-15ms) to finish
}

void Ads131m02::transferFrame(uint32_t out_words[], uint32_t in_words[], uint8_t count) {
  SPI.beginTransaction(spi_settings_);
  digitalWrite(pins_.cs, LOW);
  for (uint8_t i = 0; i < count; ++i) {
    uint8_t tx[3] = {
        static_cast<uint8_t>((out_words[i] >> 16) & 0xFF),
        static_cast<uint8_t>((out_words[i] >> 8) & 0xFF),
        static_cast<uint8_t>(out_words[i] & 0xFF),
    };
    SPI.transfer(tx, 3);   // in-place: tx[] now holds the received bytes
    in_words[i] = (static_cast<uint32_t>(tx[0]) << 16) |
                  (static_cast<uint32_t>(tx[1]) << 8) |
                  static_cast<uint32_t>(tx[2]);
  }
  digitalWrite(pins_.cs, HIGH);
  SPI.endTransaction();
}

void Ads131m02::sendCommand(uint16_t command) {
  uint32_t out[1] = {static_cast<uint32_t>(command) << 8};  // 16-bit command, 8 don't-care bits
  uint32_t in[1];
  transferFrame(out, in, 1);
}

void Ads131m02::read(int32_t &ch0_code, int32_t &ch1_code) {
  // Default frame (no CRC, 24-bit words): word0 = STATUS (response to the
  // command we send, here NULL), word1 = channel 0 data, word2 = channel 1 data.
  uint32_t out[3] = {static_cast<uint32_t>(kCmdNull) << 8, 0, 0};
  uint32_t in[3];
  transferFrame(out, in, 3);

  auto signExtend24 = [](uint32_t raw) -> int32_t {
    if (raw & 0x800000) raw |= 0xFF000000;  // sign-extend bit 23 into a 32-bit int
    return static_cast<int32_t>(raw);
  };
  ch0_code = signExtend24(in[1]);
  ch1_code = signExtend24(in[2]);
}

uint16_t Ads131m02::readRegister(uint8_t address) {
  // RREG's response arrives one frame after the command is sent.
  uint32_t out[1] = {static_cast<uint32_t>(cmdRreg(address)) << 8};
  uint32_t in[1];
  transferFrame(out, in, 1);       // send RREG command
  uint32_t null_out[1] = {static_cast<uint32_t>(kCmdNull) << 8};
  transferFrame(null_out, in, 1);  // clock out the reply
  return static_cast<uint16_t>((in[0] >> 8) & 0xFFFF);
}

void Ads131m02::writeRegister(uint8_t address, uint16_t value) {
  uint32_t out[1] = {static_cast<uint32_t>(cmdWreg(address)) << 8};
  uint32_t in[1];
  transferFrame(out, in, 1);
  uint32_t data_out[1] = {static_cast<uint32_t>(value) << 8};
  transferFrame(data_out, in, 1);
}
