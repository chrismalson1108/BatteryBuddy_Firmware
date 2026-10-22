// Ble - the BatteryBuddy GATT server, implementing the app's device contract.
//
// ⚠️ THE UUIDS AND BYTE LAYOUTS HERE ARE NOT OURS TO CHOOSE. They are fixed by
// BatteryBuddy/src/device/contract.ts, which calls itself "the single normative
// spec shared by the ESP32 firmware and this app". Change anything here and the
// app stops decoding. Every offset below is quoted from codec.ts.
//
// ⚠️ WHY THE OLD VERSION COULD NEVER HAVE WORKED. It advertised as
// "BatteryBuddy" over the Nordic UART service (6e400001-...). The app scans with
// startDeviceScan([GATT.SERVICE]) and falls back to a name prefix of "BBUD-",
// so it filtered out this board on both counts - wrong service UUID, wrong
// name. The device was discoverable by nRF Connect and invisible to the one
// application it exists to talk to.
//
//   BLE.begin();                 // name is derived from the MAC: BBUD-XXXX
//   BLE.poll();                  // from loop(): re-advertise, push telemetry
//
// Byte order is LITTLE-ENDIAN throughout, which is the ESP32's native order, so
// nothing is swapped on either side.

#pragma once
#include <Arduino.h>

class Ble {
 public:
  // Derives the advertised name from the MAC and brings the GATT server up.
  void begin();

  bool isConnected() const;

  // Call from loop(). Restarts advertising after a disconnect (never from the
  // BLE callback itself) and notifies TELEMETRY at the configured rate.
  void poll();

  // 0 stops streaming. The app sets this with Command::SetStreamRate.
  void setStreamRateMs(uint16_t ms);
  uint16_t streamRateMs() const { return stream_ms_; }

  const char *deviceName() const { return name_; }
  // "BBUD-XXXX" from the BT MAC - the name begin() advertises. Static so the
  // boot banner can print it before begin() has run; one formula, not two.
  static void formatName(char *out, size_t n);

  /* --- the commissioned battery, for the estimators ----------------------- *
   * ⚠️ IT LIVED ONLY IN THIS FILE AND THAT MADE TWO ESTIMATORS DEAD CODE.
   * The app commissions a battery, ConfigCallbacks stores the rating in NVS,
   * and nothing outside Ble.cpp could read it - so main.cpp's g_battery_cca
   * stayed at its initialiser of 0 for the life of the program, the SOH branch
   * `g_battery_cca > 0.0f` never once passed, and soc::Tracker was never given
   * a capacity. Both estimators ran, published nothing, and looked fine.
   * ------------------------------------------------------------------------ */
  uint16_t ratedCca() const;
  uint16_t ratedAh() const;
  uint32_t installedAt() const;   // epoch s; 0 = uncommissioned. The swap signal for rintrend::recommission
  uint8_t  chemistry() const;
  bool     commissioned() const;
  void printStatus() const;

  /**
   * Re-apply the advertising interval for the current car state. Public
   * because the loop calls it on every transition - the power saving only
   * exists if the rate comes back DOWN after a drive.
   */
  void applyAdvertisingRate();

 private:
  void startAdvertising();
  void notifyTelemetry();

  char     name_[16]    = {0};
  uint16_t stream_ms_   = 500;   // 2 Hz default; the app can change it
  uint32_t last_push_ms_ = 0;
};

extern Ble BLE;
