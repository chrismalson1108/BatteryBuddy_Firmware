// The OTA checksum. A wrong polynomial or init silently rejects every good
// image, which looks exactly like a flaky Bluetooth link.
//   c++ -std=c++17 -O1 -Wall -o /tmp/crcv test/crc_vectors.cpp && /tmp/crcv
#include <cstdio>
#include <cstdint>
#include <cstring>

static uint32_t crc32Update(uint32_t crc, const uint8_t *d, size_t n) {
  crc = ~crc;
  while (n--) {
    crc ^= *d++;
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (-(int32_t)(crc & 1)));
  }
  return ~crc;
}

int main() {
  int fails = 0;
  auto check = [&](const char *what, uint32_t got, uint32_t want) {
    if (got != want) fails++;
    std::printf("%-46s got %08X want %08X  %s\n", what, got, want, got == want ? "ok" : "FAIL");
  };

  // The canonical CRC-32/IEEE vector.
  const char *s = "123456789";
  check("\"123456789\"", crc32Update(0, (const uint8_t *)s, 9), 0xCBF43926u);
  check("empty", crc32Update(0, (const uint8_t *)"", 0), 0x00000000u);

  // ⚠️ THE STREAMING PROPERTY IS THE ONE THAT MATTERS HERE, because the image
  // arrives in ~240-byte BLE chunks and is never held whole. Feeding it in
  // pieces must equal feeding it at once, or every real transfer fails
  // verification while a single-shot unit test passes.
  uint8_t buf[1000];
  for (size_t i = 0; i < sizeof(buf); i++) buf[i] = (uint8_t)(i * 31 + 7);
  const uint32_t whole = crc32Update(0, buf, sizeof(buf));
  uint32_t piecewise = 0;
  for (size_t off = 0; off < sizeof(buf); off += 237) {         // odd chunk size on purpose
    const size_t n = (off + 237 <= sizeof(buf)) ? 237 : sizeof(buf) - off;
    piecewise = crc32Update(piecewise, buf + off, n);
  }
  check("streamed in 237-byte chunks == whole", piecewise, whole);

  // A single flipped bit must change it, or corruption passes verification.
  buf[500] ^= 0x01;
  const uint32_t flipped = crc32Update(0, buf, sizeof(buf));
  if (flipped == whole) { fails++; std::puts("one flipped bit did not change the CRC   FAIL"); }
  else std::printf("%-46s %08X != %08X  ok\n", "one flipped bit changes it", flipped, whole);

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
