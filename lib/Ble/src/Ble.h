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
#include "../../../src/ParkSleep.h"

class Ble {
 public:
  // Derives the advertised name from the MAC and brings the GATT server up.
  void begin();

  bool isConnected() const;

  // SleepMode (deep sleep): ends any link cleanly - the phone sees a disconnect
  // rather than a supervision timeout - and stops advertising. The wake is a
  // boot, which advertises as any boot does. Nothing else changes.
  void dropLinkForSleep();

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

  /* --- park sleep (0.47.0, src/ParkSleep.h, docs/PLAN_PARK_SLEEP.md) ------- *
   * main.cpp hands over park::Tracker's tier and watch flag every pass, BEFORE
   * the state-edge applyAdvertisingRate() call, so the edge out of a park uses
   * the new tier. advertisingOff(): Silent, and no phone on the link.
   * ------------------------------------------------------------------------ */
  void setParkPolicy(uint8_t tier, bool watch);
  bool advertisingOff() const;
  /** park::AdvGate::everFailed - a start failed or timed out since the last clear (a drive). */
  bool advertiserFaulted() const;
  void clearAdvertiserFault();
  /** Seconds since the last connect or disconnect, or since boot if none. */
  uint32_t secondsSinceLink() const;

  /* --- the sleep cycle (0.48.0, src/SleepAuto.cpp) ------------------------- *
   * setSleepAdvert(): window = advertise at the fast rate whatever the car
   * state, because the board is up for only seconds; mfr/n = the manufacturer
   * data for the scan response, nullptr for none. Call it before begin() too.
   * advertisingForMs(): time since the controller confirmed a start, which on a
   * boot is before setup() has finished; 0 while it is not advertising.
   * linkedThisBoot(): a phone connected at least once since the boot.
   * lastCall(): stop advertising just before a sleep and wait 60 ms, because a
   * connection may already be on its way in; true if one landed. Advertising
   * starts again by itself if the sleep does not happen.
   * ------------------------------------------------------------------------ */
  void setSleepAdvert(bool window, const uint8_t *mfr, size_t n);
  uint32_t advertisingForMs() const;
  bool linkedThisBoot() const;
  bool lastCall();

  /** A bulk transfer (crank list, waveform, samples) is streaming. */
  bool bulkActive() const;

  /* --- the wifi16 uplink (src/WifiLink.cpp; 0.35.0) ----------------------- *
   * The three frames the uplink posts, sealed exactly as BLE sends them, so
   * the cloud copy decodes with the app's own codec. loopTask only.
   * ------------------------------------------------------------------------ */
  struct UplinkFrames {
    uint8_t  tel[28];      // wire::SIZE_TELEMETRY
    uint8_t  raw[124];     // wire::SIZE_RAW_STATE
    uint8_t  st[40];       // wire::SIZE_STATUS
    uint32_t reboots;      // RawState's reboot counter: (boots, seq) orders posts across resets
  };
  /**
   * With a phone connected: the telemetry frame it was last notified. Without:
   * one packed now from `idleVolts`/`idleAmps` (WifiLink's one-second mean -
   * see drainIdleMean there). False when the RawState seqlock stayed busy.
   * Defined on the wifi16 build only.
   */
  bool uplinkFrames(UplinkFrames *out, float idleVolts, float idleAmps) const;

 private:
  void startAdvertising();
  park::Adv currentAdv() const;
  void notifyTelemetry();

  char     name_[16]    = {0};
  uint16_t stream_ms_   = 500;   // 2 Hz default; the app can change it
  uint32_t last_push_ms_ = 0;
};

extern Ble BLE;
