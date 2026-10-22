// UplinkPayload - the body the wifi16 build POSTs to the device-ingest function.
//
// Pure, so test/uplinkpayload_vectors.cpp pins the exact bytes on a host and the
// app repo's supabase/functions/_shared/uplink_golden.ts holds the same string
// (uplink.test.ts parses it).
//
// ⚠️ THE FRAMES ARE THE BLE FRAMES, BYTE FOR BYTE. Telemetry (28 B), RawState
// (124 B) and Status (40 B) go up base64-encoded exactly as packTelemetry /
// packRawState / packStatus sealed them, CRC included. So there is no second
// encoding of the same numbers to drift from the first: the edge function
// checks each CRC, and the app decodes the cloud copy with the codec.ts it
// already uses for BLE. A field added to a BLE frame reaches the cloud with no
// change here.
//
// ⚠️ THE TOKEN IS NOT IN THE BODY. It goes in the Authorization header as 64
// lowercase hex characters (tokenHex), and the server derives the owner and the
// device from its hash. `dev` is sent only so a token copied onto the wrong
// board is refused (409) instead of filing one car's data under another.

#pragma once
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace uplink {

constexpr uint8_t kPayloadVersion = 1;
constexpr size_t  kTelBytes = 28;    // wire::SIZE_TELEMETRY
constexpr size_t  kRawBytes = 124;   // wire::SIZE_RAW_STATE
constexpr size_t  kStBytes  = 40;    // wire::SIZE_STATUS
constexpr size_t  kTokenBytes = 32;
// The longest body buildJson can produce is about 560 bytes (every number at
// its widest); 768 leaves room without reaching for the heap.
constexpr size_t  kJsonMax = 768;

inline size_t base64Len(size_t n) { return 4u * ((n + 2u) / 3u); }

/** RFC 4648 base64 with padding. Returns the length written (NUL added), 0 if `cap` is short. */
inline size_t base64(const uint8_t *in, size_t n, char *out, size_t cap) {
  static const char kA[] = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  const size_t len = base64Len(n);
  if (!out || cap < len + 1u) return 0;
  size_t o = 0;
  size_t i = 0;
  for (; i + 3u <= n; i += 3u) {
    const uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8) | in[i + 2];
    out[o++] = kA[(v >> 18) & 63]; out[o++] = kA[(v >> 12) & 63];
    out[o++] = kA[(v >> 6) & 63];  out[o++] = kA[v & 63];
  }
  if (n - i == 1u) {
    const uint32_t v = (uint32_t)in[i] << 16;
    out[o++] = kA[(v >> 18) & 63]; out[o++] = kA[(v >> 12) & 63];
    out[o++] = '='; out[o++] = '=';
  } else if (n - i == 2u) {
    const uint32_t v = ((uint32_t)in[i] << 16) | ((uint32_t)in[i + 1] << 8);
    out[o++] = kA[(v >> 18) & 63]; out[o++] = kA[(v >> 12) & 63];
    out[o++] = kA[(v >> 6) & 63];  out[o++] = '=';
  }
  out[o] = '\0';
  return o;
}

/** Lowercase hex; `out` must hold 2n+1. */
inline void hexLower(const uint8_t *in, size_t n, char *out) {
  static const char kH[] = "0123456789abcdef";
  for (size_t i = 0; i < n; ++i) { out[2 * i] = kH[in[i] >> 4]; out[2 * i + 1] = kH[in[i] & 15]; }
  out[2 * n] = '\0';
}

/** "Bearer " + 64 hex: the Authorization header value. `out` must hold 72. */
inline void bearer(const uint8_t tok[kTokenBytes], char out[72]) {
  memcpy(out, "Bearer ", 7);
  hexLower(tok, kTokenBytes, out + 7);
}

struct Payload {
  const char *dev = "";          // 12 lowercase hex, the BT MAC - DeviceInfo's deviceId
  uint8_t  fwMajor = 0, fwMinor = 0, fwPatch = 0;
  uint8_t  variant = 0;          // 1 = wifi16
  uint32_t seq = 0;              // attempts that reached the server this boot, plus this one
  uint32_t boots = 0;            // RawState reboots: (boots, seq) orders posts across resets
  uint32_t uptimeMs = 0;
  uint32_t epoch = 0;            // Store.epochNow(); trusted only when synced
  bool     synced = false;       // a phone set the clock THIS boot (TF_TIME_SYNCED's meaning)
  int8_t   rssi = 0;             // dBm of this association; 0 = unknown
  uint32_t heap = 0;             // free heap when the attempt started
  uint16_t fails = 0;            // consecutive failed attempts before this one
  const uint8_t *tel = nullptr;  // kTelBytes, sealed
  const uint8_t *raw = nullptr;  // kRawBytes, sealed
  const uint8_t *st  = nullptr;  // kStBytes, sealed
};

/**
 * The JSON body. Keys are short on purpose (a car park's WiFi is slow and every
 * byte is radio time) and are the contract with device-ingest:
 *   v dev fw var seq boots up ep sync rssi heap fails tel raw st
 * Returns the length, or 0 if `cap` is too small or a frame is missing.
 */
inline size_t buildJson(const Payload &p, char *out, size_t cap) {
  if (!out || !p.tel || !p.raw || !p.st || !p.dev) return 0;
  char tel[48], raw[176], st[64];
  if (!base64(p.tel, kTelBytes, tel, sizeof tel)) return 0;
  if (!base64(p.raw, kRawBytes, raw, sizeof raw)) return 0;
  if (!base64(p.st,  kStBytes,  st,  sizeof st))  return 0;
  const int n = snprintf(out, cap,
      "{\"v\":%u,\"dev\":\"%s\",\"fw\":\"%u.%u.%u\",\"var\":%u,\"seq\":%lu,\"boots\":%lu,"
      "\"up\":%lu,\"ep\":%lu,\"sync\":%s,\"rssi\":%d,\"heap\":%lu,\"fails\":%u,"
      "\"tel\":\"%s\",\"raw\":\"%s\",\"st\":\"%s\"}",
      (unsigned)kPayloadVersion, p.dev, (unsigned)p.fwMajor, (unsigned)p.fwMinor,
      (unsigned)p.fwPatch, (unsigned)p.variant, (unsigned long)p.seq, (unsigned long)p.boots,
      (unsigned long)p.uptimeMs, (unsigned long)p.epoch, p.synced ? "true" : "false",
      (int)p.rssi, (unsigned long)p.heap, (unsigned)p.fails, tel, raw, st);
  if (n <= 0 || (size_t)n >= cap) return 0;
  return (size_t)n;
}

/**
 * `"server_epoch":<digits>` from the response, if present. Logged only: the
 * board's clock is set by the phone (Clock.cpp's trust model), and a second
 * source of time is a separate decision, not a side effect of an upload.
 */
inline bool parseServerEpoch(const char *body, uint32_t *out) {
  if (!body || !out) return false;
  const char *k = strstr(body, "\"server_epoch\":");
  if (!k) return false;
  k += 15;
  while (*k == ' ') ++k;
  if (*k < '0' || *k > '9') return false;
  uint64_t v = 0;
  while (*k >= '0' && *k <= '9') {
    v = v * 10u + (uint64_t)(*k - '0');
    if (v > 0xFFFFFFFFull) return false;
    ++k;
  }
  *out = (uint32_t)v;
  return true;
}

}  // namespace uplink
