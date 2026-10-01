// CRC-32 (IEEE 802.3, reflected, polynomial 0xEDB88320, init and xorout
// 0xFFFFFFFF) - the checksum an OTA image is verified against.
//
// ⚠️ IT MUST MATCH binascii.crc32, BIT FOR BIT. scripts/release_publish.py
// stores binascii.crc32(image) in the release row, the app sends that value
// in the OtaBegin frame, and ota::finish() compares it with this function's
// result over the bytes that arrived. A wrong polynomial, init or final XOR
// does not fail loudly: it rejects every good image as "checksum mismatch",
// which looks exactly like a flaky Bluetooth link.
//
// ⚠️ ONE COPY. It lives in a header with no Arduino in it so that
// test/crc_vectors.cpp tests THIS function rather than a pasted duplicate -
// which is what it used to do, and why a typo in Ota.cpp could have shipped
// green.
//
// Streaming: crc32Update(crc32Update(0, a, n), b, m) == crc32Update(0, ab, n+m),
// so the image is checksummed chunk by chunk as it arrives and never held whole.

#pragma once
#include <stddef.h>
#include <stdint.h>

namespace ota {

inline uint32_t crc32Update(uint32_t crc, const uint8_t *d, size_t n) {
  crc = ~crc;
  while (n--) {
    crc ^= *d++;
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (-(int32_t)(crc & 1)));
  }
  return ~crc;
}

}  // namespace ota
