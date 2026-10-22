// WifiLink - the wifi16 build's uplink: provisioning, the duty-cycled radio,
// and one live snapshot to Supabase per attempt. docs/PLAN_WIFI_UPLINK.md.
//
//   wifi::begin();            // setup(), after BLE.begin()
//   wifi::poll(in);           // loop(), every pass, under crash::LP_Wifi
//
// ⚠️ ON A 4 MB BUILD (BB_WIFI 0) EVERY FUNCTION HERE IS A STUB. WiFi plus TLS
// is 1,887,965 B against a 1,572,864 B app slot (CLAUDE.md, flash budget), so
// the 4 MB image must not link a byte of it. WifiLink.cpp compiles its radio
// half only under BB_WIFI, Ble.cpp creates the two characteristics only under
// BB_WIFI, and the stubs keep main.cpp, Console and BootLog free of #ifs.
//
// ⚠️ THE RULES ARE IN WifiPolicy.h, NOT HERE. This file samples the inputs,
// asks the policy, and performs what it says; a rule that lives only here
// cannot be tested on a host.

#pragma once
#include <stddef.h>
#include <stdint.h>

#ifndef BB_WIFI
#define BB_WIFI 0
#endif

namespace wifi {

/** True on the wifi16 build. Lets callers print an honest "no WiFi" instead of #if. */
constexpr bool kBuilt = BB_WIFI != 0;

/** Sampled on loopTask every pass (main.cpp). */
struct LoopInputs {
  bool     bleConnected  = false;
  bool     otaActive     = false;
  bool     bulkActive    = false;
  bool     crankOrKeyOn  = false;   // KeyOn, Cranking, or the sampler mid-crank
  bool     engineOn      = false;   // the classifier's engine latch (clears 120 s after the engine stops)
  float    volts         = 0.0f;    // battery terminal volts, NaN if unknown
  uint16_t crankCount    = 0;       // a change is a new crank: post soon
};

void begin();
void poll(const LoopInputs &in);

// ---- from the BLE command callback (the Bluedroid task) ---------------------
// Each copies its argument and returns at once; loopTask applies it on its next
// poll() - NVS is never written from the Bluedroid task (Ble.cpp's rule). A
// malformed argument is refused here (false) and logged, never truncated.
void queueScan();
bool queueCredentials(const uint8_t *arg, uint8_t argLen);
bool queueToken(const uint8_t *arg, uint8_t argLen);
void queueForget();
void queueTest();

// ---- for Ble.cpp ---------------------------------------------------------------
/** CHR_WIFI, 84 bytes (wire::packWifiLink). Safe from any task. */
void packLink(uint8_t *out);
/** CHR_WIFI_SCAN, 184 bytes (wire::packWifiScan). Safe from any task. */
void packScan(uint8_t *out);
/** Something on CHR_WIFI changed since the last call; Ble::poll notifies. */
bool takeLinkChanged();

// ---- console and boot report -----------------------------------------------------
void console(const char *arg);
void bootFields();
/** The boot-summary row: text, and whether it is OK (true) or WARN (false). */
const char *summaryText(bool *ok);

}  // namespace wifi
