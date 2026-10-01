// The OTA checksum. A wrong polynomial or init silently rejects every good
// image, which looks exactly like a flaky Bluetooth link.
//   c++ -std=c++17 -O1 -Wall -o /tmp/crcv test/crc_vectors.cpp && /tmp/crcv
//
// ⚠️ THIS TESTS THE CODE THAT SHIPS. It used to test its own static COPY of
// crc32Update, pasted from Ota.cpp - so a typo in the polynomial in Ota.cpp
// would have rejected every real update while this suite stayed green. Both
// now include src/Crc32.h, and a one-digit mutation of the polynomial there
// (0xEDB88320 -> 0xEDB88321) fails the canonical vector below.
#include "../src/Crc32.h"
#include <cstdio>
#include <cstdint>
#include <cstring>

using ota::crc32Update;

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
