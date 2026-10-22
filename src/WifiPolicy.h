// WifiPolicy - when the wifi16 build may use the radio, and what it says about it.
//
// Pure, so test/wifipolicy_vectors.cpp runs every rule on a host. WifiLink.cpp
// (Arduino-bound, wifi16 builds only) gathers the inputs, asks this header, and
// does what it is told. Nothing here touches a radio, NVS or a clock.
//
// ⚠️ THE RADIO IS DUTY-CYCLED, NEVER LEFT ASSOCIATED WHILE PARKED. The board
// lives on the battery it measures. OPEN_WORK.md section G estimated (datasheet
// model, NOT measured) ~120 mA for WiFi held associated against ~13 mA for BLE
// alone - 5.8 % of a 50 Ah battery per day. Connect, post one snapshot,
// disconnect, radio off: one attempt is a few seconds of radio. At the parked
// interval below that is roughly 1 mA averaged - an estimate until Chris
// measures it (docs/PLAN_WIFI_UPLINK.md, bench step B6).
//
// ⚠️ THE PHONE ALWAYS WINS THE RADIO. While a phone is connected over BLE the
// phone is the transport and does the syncing; an uplink would only compete
// with a bulk transfer for airtime and heap, on a board whose connect-time
// resets are still unexplained (docs/RESET_INVESTIGATION_2026-10-01.md). The
// one exception is a test the app itself asked for from the setup screen.
//
// ⚠️ A CRANK IS NEVER SHARED WITH THE RADIO. KeyOn (an accessory load: a crank
// may be seconds away) and a crank in progress hold every attempt, and
// WifiLink aborts one already running at the next step. The crank waveform is
// what this product exists to capture; a WiFi TX burst of a few hundred mA on
// the same supply is the last thing it should be recorded against.

#pragma once
#include <math.h>
#include <stdint.h>
#include <string.h>

namespace wifipol {

// ---- what the board reports (CHR_WIFI, lib/Ble/src/BleWire.h packWifiLink) ----

/** CHR_WIFI byte 2. */
enum class State : uint8_t {
  Unconfigured = 0,   // no SSID, or no uplink token - the app's setup screen has not run
  Idle         = 1,   // configured; radio off; next attempt scheduled (bytes 26-27)
  Scanning     = 2,   // a scan the app asked for (StartWifiProv)
  Connecting   = 3,   // associating / DHCP
  Uploading    = 4,   // DNS, TLS, HTTP
  Held         = 5,   // an attempt is due but something holds it - byte 46 says what
  AuthRejected = 6,   // the server refused the token: run setup in the app again
};

/** CHR_WIFI byte 3: how the most recent attempt ended. */
enum class Result : uint8_t {
  None           = 0,    // no attempt this boot
  Ok             = 1,
  NoSsid         = 2,    // the network was not found from the engine bay
  AuthFail       = 3,    // wrong password (or the AP refused us)
  ConnectTimeout = 4,    // no association / no DHCP lease in time
  DnsFail        = 5,
  TlsFail        = 6,    // could not open the TLS connection (handshake, certificate, memory)
  HttpError      = 7,    // a non-2xx answer other than 401/403 - bytes 6-7 carry it
  Timeout        = 8,    // connected, then no answer in time
  LowMemory      = 9,    // refused before switching the radio on: not enough free heap
  TokenRejected  = 10,   // 401/403 - the token is unknown or revoked
  Aborted        = 11,   // a phone connected, a crank started, or an OTA began mid-attempt
};

/** CHR_WIFI byte 46: why a due attempt is not running. */
enum class Hold : uint8_t {
  None       = 0,
  Ble        = 1,   // a phone is connected - it is the transport
  Ota        = 2,   // a firmware transfer is in progress
  Crank      = 3,   // key-on or a crank in progress
  LowBattery = 4,   // parked below kStopVolts - the radio waits for the engine
  LowMemory  = 5,   // free heap or the largest block under the thresholds
  Bulk       = 6,   // a BLE bulk transfer is streaming
};

inline const char* stateName(State s) {
  switch (s) {
    case State::Unconfigured: return "not configured";
    case State::Idle:         return "idle";
    case State::Scanning:     return "scanning";
    case State::Connecting:   return "connecting";
    case State::Uploading:    return "uploading";
    case State::Held:         return "held";
    case State::AuthRejected: return "token rejected";
  }
  return "?";
}

inline const char* resultName(Result r) {
  switch (r) {
    case Result::None:           return "none yet";
    case Result::Ok:             return "ok";
    case Result::NoSsid:         return "network not found";
    case Result::AuthFail:       return "wrong password / refused by the access point";
    case Result::ConnectTimeout: return "no association or DHCP lease in time";
    case Result::DnsFail:        return "DNS lookup failed";
    case Result::TlsFail:        return "TLS connection failed";
    case Result::HttpError:      return "server answered with an error";
    case Result::Timeout:        return "no answer from the server in time";
    case Result::LowMemory:      return "not enough free heap to start";
    case Result::TokenRejected:  return "server rejected the token";
    case Result::Aborted:        return "aborted (phone, crank or OTA)";
  }
  return "?";
}

inline const char* holdName(Hold h) {
  switch (h) {
    case Hold::None:       return "none";
    case Hold::Ble:        return "a phone is connected";
    case Hold::Ota:        return "firmware update in progress";
    case Hold::Crank:      return "key-on / crank";
    case Hold::LowBattery: return "battery low while parked";
    case Hold::LowMemory:  return "free heap too low";
    case Hold::Bulk:       return "BLE transfer in progress";
  }
  return "?";
}

// ---- the schedule ------------------------------------------------------------

constexpr uint32_t kParkedIntervalS    = 15u * 60u;  // one snapshot every 15 min while parked
constexpr uint32_t kRunningIntervalS   = 60u;        // engine running: the alternator pays
constexpr float    kSlowVolts          = 12.2f;      // parked below this: the interval x4
constexpr uint32_t kSlowParkedFactor   = 4u;
// Parked below this, the radio waits for the engine. 11.8 V rested is roughly
// 20-30 % on a flooded battery; a monitor must not be what flattens it.
constexpr float    kStopVolts          = 11.8f;
constexpr uint32_t kBootDelayS         = 60u;        // let a phone connect first after a reset
constexpr uint32_t kEventDelayS        = 30u;        // engine stop, crank, phone gone: post soon
constexpr uint32_t kMinGapS            = 20u;        // never two attempts closer than this
constexpr uint32_t kRetryAfterAbortS   = 60u;
constexpr uint32_t kParkedBackoffCapS  = 60u * 60u;  // failing while parked: 15 -> 30 -> 60 min
constexpr uint32_t kRunningBackoffCapS = 10u * 60u;  // failing while driving: 1, 2, 4, 8, 10 min

// ⚠️ PROVISIONAL. The board reported 61,720 B free while a phone was connected
// (devices.free_heap, 733a, 0.34.1). WiFi plus one TLS session (mbedTLS 2.28,
// 16 KB in and out record buffers, prebuilt - not tunable from Arduino) is
// commonly 70-90 KB. These thresholds stop an attempt that would starve
// LittleFS or the BLE stack; they have NOT been measured on this board.
// `wifi heap <free> <block>` overrides them for a bench session, and every
// attempt reports the heap before it and the lowest heap seen during it
// (CHR_WIFI bytes 36-43), so the first bench run produces the real numbers.
constexpr uint32_t kMinFreeHeap        = 72u * 1024u;
constexpr uint32_t kMinLargestBlock    = 20u * 1024u;
constexpr uint32_t kMinFreeHeapScan    = 48u * 1024u;  // a scan needs the driver, not TLS

constexpr uint32_t kConnectTimeoutMs   = 15000u;
constexpr uint32_t kHttpTimeoutMs      = 10000u;

/** Seconds between attempts with no failure behind them. */
inline uint32_t baseIntervalS(bool engineRunning, float volts) {
  if (engineRunning) return kRunningIntervalS;
  if (isfinite(volts) && volts < kSlowVolts) return kParkedIntervalS * kSlowParkedFactor;
  return kParkedIntervalS;
}

/**
 * Seconds until the next attempt after `fails` consecutive failures: the base
 * interval, doubled per further failure, capped. A car parked away from its
 * network fails every time, and every failure is a scan and a timeout's worth
 * of radio, so the spacing grows.
 */
inline uint32_t retryDelayS(uint32_t fails, bool engineRunning, float volts) {
  const uint32_t base = baseIntervalS(engineRunning, volts);
  if (fails <= 1) return base;
  const uint32_t cap = engineRunning ? kRunningBackoffCapS
                                     : (base > kParkedBackoffCapS ? base : kParkedBackoffCapS);
  uint32_t d = base;
  for (uint32_t i = 1; i < fails && d < cap; ++i) d *= 2u;
  return d < cap ? d : cap;
}

/** Everything that may stop an attempt, sampled by WifiLink on loopTask. */
struct Gates {
  bool     configured    = false;   // an SSID is stored
  bool     hasToken      = false;   // an uplink token is stored
  bool     authRejected  = false;   // the server refused the stored token
  bool     bleConnected  = false;
  bool     otaActive     = false;
  bool     bulkActive    = false;
  bool     crankOrKeyOn  = false;
  bool     engineRunning = false;
  float    volts         = NAN;     // battery terminal volts; NaN = unknown (no hold)
  uint32_t freeHeap      = 0;
  uint32_t largestBlock  = 0;
  uint32_t minFreeHeap   = kMinFreeHeap;
  uint32_t minLargestBlock = kMinLargestBlock;
};

struct Decision {
  bool  start      = false;
  State state      = State::Unconfigured;
  Hold  hold       = Hold::None;
  // A test the app asked for cannot run on this heap. WifiLink completes it
  // with Result::LowMemory rather than leaving the setup screen waiting.
  bool  refuseTest = false;
};

/** Signed comparison, so millis() wrapping at 49.7 days does not stall the schedule. */
inline bool reached(uint32_t now, uint32_t when) { return (int32_t)(now - when) >= 0; }

/**
 * When the next attempt is due, and whether it may start now. Fed on loopTask;
 * WifiLink calls noteAttempt() with every result.
 */
class Scheduler {
 public:
  void begin(uint32_t nowMs) {
    *this = Scheduler{};
    due_ms_ = nowMs + kBootDelayS * 1000u;
  }

  /** Something worth posting soon happened (engine stop, crank, phone gone, new settings). */
  void noteEvent(uint32_t nowMs) {
    uint32_t want = nowMs + kEventDelayS * 1000u;
    if (have_last_) {
      const uint32_t gap = last_ms_ + kMinGapS * 1000u;
      if ((int32_t)(gap - want) > 0) want = gap;
    }
    if ((int32_t)(due_ms_ - want) > 0) due_ms_ = want;   // only ever earlier
  }

  /** The app's setup screen asked for an attempt now (SetWifi, token, WifiTestNow). */
  void requestTest() { test_ = true; }
  bool testPending() const { return test_; }

  void noteAttempt(uint32_t nowMs, Result r, bool engineRunning, float volts) {
    have_last_ = true;
    last_ms_ = nowMs;
    test_ = false;
    if (r == Result::Ok) {
      fails_ = 0;
      due_ms_ = nowMs + baseIntervalS(engineRunning, volts) * 1000u;
      return;
    }
    if (r == Result::Aborted) {          // not the network's fault - no backoff
      due_ms_ = nowMs + kRetryAfterAbortS * 1000u;
      return;
    }
    if (fails_ < 0xFFFFu) ++fails_;
    due_ms_ = nowMs + retryDelayS(fails_, engineRunning, volts) * 1000u;
  }

  /** New credentials or a new token: the old failures say nothing about them. */
  void resetFailures() { fails_ = 0; }

  Decision decide(const Gates &g, uint32_t nowMs) const {
    Decision d;
    if (!g.configured || !g.hasToken) { d.state = State::Unconfigured; return d; }
    if (g.authRejected && !test_)     { d.state = State::AuthRejected; return d; }
    if (!test_ && !reached(nowMs, due_ms_)) { d.state = State::Idle; return d; }

    d.state = State::Held;
    if (g.otaActive)    { d.hold = Hold::Ota;   return d; }
    if (g.bulkActive)   { d.hold = Hold::Bulk;  return d; }
    if (g.crankOrKeyOn) { d.hold = Hold::Crank; return d; }
    if (g.bleConnected && !test_) { d.hold = Hold::Ble; return d; }
    if (!test_ && !g.engineRunning && isfinite(g.volts) && g.volts < kStopVolts) {
      d.hold = Hold::LowBattery;
      return d;
    }
    if (g.freeHeap < g.minFreeHeap || g.largestBlock < g.minLargestBlock) {
      d.hold = Hold::LowMemory;
      d.refuseTest = test_;
      return d;
    }
    d.start = true;
    d.state = State::Connecting;
    d.hold  = Hold::None;
    return d;
  }

  /** Seconds to the next scheduled attempt for CHR_WIFI bytes 26-27; 0 = due now. */
  uint16_t nextInS(uint32_t nowMs) const {
    if (test_ || reached(nowMs, due_ms_)) return 0;
    const uint32_t s = (due_ms_ - nowMs + 999u) / 1000u;
    return s > 0xFFFEu ? (uint16_t)0xFFFEu : (uint16_t)s;
  }

  uint16_t consecutiveFails() const { return fails_; }
  uint32_t dueMs() const { return due_ms_; }

 private:
  uint32_t due_ms_    = 0;
  uint32_t last_ms_   = 0;
  bool     have_last_ = false;
  bool     test_      = false;
  uint16_t fails_     = 0;
};

/** A scan may run while a phone is connected (that is the setup screen); nothing else. */
inline bool scanAllowed(const Gates &g) {
  return !g.otaActive && !g.bulkActive && !g.crankOrKeyOn && g.freeHeap >= kMinFreeHeapScan;
}

// ---- credentials (SetWifi 0x07, SetUplinkToken 0x11) -------------------------

constexpr uint8_t kSsidMax   = 32;
constexpr uint8_t kPskMax    = 64;
constexpr uint8_t kTokenBytes = 32;

struct Creds {
  uint8_t ssidLen = 0;
  char    ssid[kSsidMax + 1] = {0};
  uint8_t pskLen = 0;
  char    psk[kPskMax + 1] = {0};
};

inline bool isHexDigit(uint8_t c) {
  return (c >= '0' && c <= '9') || (c >= 'a' && c <= 'f') || (c >= 'A' && c <= 'F');
}

/**
 * The SetWifi argument, as contract.ts has always declared it:
 * [ssidLen u8][ssid][pskLen u8][psk]. Refuses rather than truncates:
 *   - ssidLen 1..32, no NUL byte (it is stored as an NVS string);
 *   - pskLen 0 (an open network) or 8..63 printable ASCII (a WPA passphrase),
 *     or exactly 64 hex digits (a raw PSK);
 *   - argLen exactly 2 + ssidLen + pskLen - a frame with trailing bytes was not
 *     built by the encoder this was written against.
 */
inline bool parseSetWifi(const uint8_t *arg, uint8_t argLen, Creds *out) {
  if (!arg || !out || argLen < 2) return false;
  const uint8_t sl = arg[0];
  if (sl < 1 || sl > kSsidMax) return false;
  if ((uint16_t)sl + 2u > argLen) return false;
  const uint8_t pl = arg[1 + sl];
  if ((uint16_t)2u + sl + pl != argLen) return false;
  if (pl != 0 && (pl < 8 || pl > kPskMax)) return false;
  const uint8_t *s = arg + 1;
  const uint8_t *p = arg + 2 + sl;
  for (uint8_t i = 0; i < sl; ++i) if (s[i] == 0) return false;
  if (pl == kPskMax) {
    for (uint8_t i = 0; i < pl; ++i) if (!isHexDigit(p[i])) return false;
  } else {
    for (uint8_t i = 0; i < pl; ++i) if (p[i] < 0x20 || p[i] > 0x7E) return false;
  }
  Creds c;
  c.ssidLen = sl; memcpy(c.ssid, s, sl); c.ssid[sl] = '\0';
  c.pskLen  = pl; memcpy(c.psk, p, pl);  c.psk[pl] = '\0';
  *out = c;
  return true;
}

/** SetUplinkToken: exactly 32 bytes, not all zero (an erased or default buffer). */
inline bool tokenValid(const uint8_t *arg, uint8_t argLen) {
  if (!arg || argLen != kTokenBytes) return false;
  uint8_t any = 0;
  for (uint8_t i = 0; i < kTokenBytes; ++i) any |= arg[i];
  return any != 0;
}

// ---- scan results (CHR_WIFI_SCAN) -------------------------------------------

struct ScanEntry {
  int8_t  rssi    = 0;
  uint8_t auth    = 0;          // wifi_auth_mode_t, verbatim (0 open, 3 WPA2-PSK, 6 WPA3-PSK ...)
  uint8_t ssidLen = 0;
  uint8_t ssid[kSsidMax] = {0};
};

/**
 * In place: hidden networks (no SSID) dropped, each SSID kept once at its
 * strongest, strongest first (ties by SSID bytes, so the order is stable).
 * Returns the new count. The phone lists what the BOARD hears from the engine
 * bay - which is the viability answer the setup screen exists to give.
 */
inline uint8_t sortDedup(ScanEntry *e, uint8_t n) {
  uint8_t m = 0;
  for (uint8_t i = 0; i < n; ++i) {
    if (e[i].ssidLen == 0 || e[i].ssidLen > kSsidMax) continue;
    bool merged = false;
    for (uint8_t j = 0; j < m; ++j) {
      if (e[j].ssidLen == e[i].ssidLen && memcmp(e[j].ssid, e[i].ssid, e[i].ssidLen) == 0) {
        if (e[i].rssi > e[j].rssi) e[j] = e[i];
        merged = true;
        break;
      }
    }
    if (!merged) e[m++] = e[i];
  }
  for (uint8_t i = 1; i < m; ++i) {           // insertion sort: rssi desc, then ssid
    ScanEntry k = e[i];
    int j = (int)i - 1;
    while (j >= 0) {
      const ScanEntry &p = e[j];
      bool after = p.rssi < k.rssi;
      if (p.rssi == k.rssi) {
        const uint8_t l = p.ssidLen < k.ssidLen ? p.ssidLen : k.ssidLen;
        const int c = memcmp(p.ssid, k.ssid, l);
        after = c > 0 || (c == 0 && p.ssidLen > k.ssidLen);
      }
      if (!after) break;
      e[j + 1] = e[j];
      --j;
    }
    e[j + 1] = k;
  }
  return m;
}

/** Signal quality words for the console and the boot report (the app has its own). */
inline const char* rssiWord(int8_t rssi) {
  if (rssi == 0)   return "unknown";
  if (rssi >= -60) return "good";
  if (rssi >= -70) return "fair";
  if (rssi >= -80) return "weak";
  return "unusable";
}

}  // namespace wifipol
