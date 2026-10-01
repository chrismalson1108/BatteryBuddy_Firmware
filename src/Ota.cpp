#include "Ota.h"

#include <Arduino.h>
#include <Preferences.h>
#include <Update.h>
#include <esp_ota_ops.h>
#include <esp_partition.h>

#include "../lib/Log/src/Log.h"

namespace ota {
namespace {

Preferences nvs;
Status st;
uint32_t expected_crc = 0;
uint32_t running_crc = 0;

constexpr const char *kNs         = "bbota";
constexpr const char *kBootsKey   = "boots";      // unconfirmed boots of this image
constexpr const char *kReportKey  = "report";     // a revert, for the image it reverted TO
// kMaxBoots lives in OtaPolicy.h with the rest of the decision.

bool confirm_done = false;   // pollHealth() has called markHealthy() this boot

// ⚠️ WHETHER THE ROLLBACK COUNTER EXISTS AT ALL. Set by beginAndCheckRollback().
// Every NVS call below is a silent no-op on a handle that never opened, so
// without this flag finish() would "arm" a counter that is not there.
bool nvs_open = false;

// finish() armed the counter (boots = 1, read back) and nothing has undone it.
bool armed = false;
// What the counter said before arming, so a failed or abandoned update puts
// the RUNNING image's count back rather than blessing it with a 0.
uint32_t boots_before_arm = 0;

// What beginAndCheckRollback() decided, for bootReport() to print once Serial
// is up. prev_report is a revert persisted by the PREVIOUS boot.
BootReport this_report = {BootEvent::None, 0, 0};
BootReport prev_report = {BootEvent::None, 0, 0};
bool       report_printed = false;
char       report_text[224] = {0};

uint8_t slotOf(const esp_partition_t *p) {
  if (!p || p->subtype < ESP_PARTITION_SUBTYPE_APP_OTA_MIN || p->subtype > ESP_PARTITION_SUBTYPE_APP_OTA_MAX)
    return 0xFF;
  return (uint8_t)(p->subtype - ESP_PARTITION_SUBTYPE_APP_OTA_MIN);
}

BootReport report(BootEvent e, uint8_t slot, uint32_t boots) {
  BootReport r;
  r.event = e;
  r.slot  = slot;
  r.boots = (uint8_t)(boots > 255 ? 255 : boots);
  return r;
}

/** CRC-32 (IEEE), computed as the image streams so a bad transfer is caught. */
uint32_t crc32Update(uint32_t crc, const uint8_t *d, size_t n) {
  crc = ~crc;
  while (n--) {
    crc ^= *d++;
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (-(int32_t)(crc & 1)));
  }
  return ~crc;
}

/** Put the counter back to what it was before finish() armed it. */
void disarm() {
  if (!armed) return;
  armed = false;
  if (nvs.putUInt(kBootsKey, boots_before_arm) == 0)
    LOG("OTA: could not disarm the rollback counter - the running image counts this boot as unconfirmed");
}

void fail(const char *why) {
  st.state = State::Failed;
  snprintf(st.error, sizeof(st.error), "%s", why);
  LOG("OTA failed:", why);
  if (Update.isRunning()) Update.abort();
}

}  // namespace

bool beginAndCheckRollback() {
  // ⚠️ NO LOG() IN HERE. This runs before LOG.begin() - it has to, see
  // main.cpp - so a line logged here goes nowhere. Every outcome is recorded
  // in this_report instead and printed by bootReport() once Serial exists.
  if (!nvs.begin(kNs, false)) {
    // WARNING: NO NVS MEANS NO ROLLBACK COUNTER, SO DO NOT PRETEND THERE IS ONE.
    // Carrying on is right - refusing to boot because bookkeeping is broken
    // would be a worse outcome than an unprotected update - but it is reported
    // loudly because the safety net is genuinely absent until it is fixed.
    nvs_open = false;   // and finish() will refuse to arm an update it cannot undo
    this_report = report(BootEvent::NvsUnavailable, 0xFF, 0);
    return false;
  }
  nvs_open = true;

  // A revert recorded by the previous boot, which rebooted before it could say
  // so. Left in NVS until bootReport() has printed it, so a crash between
  // here and LOG.begin() does not lose it.
  BootReport persisted;
  if (decodeBootReport(nvs.getUInt(kReportKey, 0), &persisted)) prev_report = persisted;

  const esp_partition_t *running = esp_ota_get_running_partition();
  const uint32_t boots = nvs.getUInt(kBootsKey, 0);

  // 0 means the running image already confirmed itself on an earlier boot -
  // or was flashed over USB, which never arms the counter.
  if (boots == 0) return false;

  if (shouldRevert(boots, kMaxBoots)) {
    const esp_partition_t *other = esp_ota_get_next_update_partition(nullptr);
    if (other && other != running) {
      // Persisted BEFORE the boot pointer moves: after esp_restart() the only
      // code that can explain this boot is the image being reverted to.
      nvs.putUInt(kReportKey, encodeBootReport(report(BootEvent::Reverted, slotOf(running), boots)));
      nvs.putUInt(kBootsKey, 0);
      if (esp_ota_set_boot_partition(other) == ESP_OK) {
        delay(100);
        esp_restart();
        return true;            // not reached
      }
      nvs.remove(kReportKey);   // it did not happen; do not let the next boot say it did
      this_report = report(BootEvent::RevertFailed, slotOf(running), boots);
    } else {
      // Nothing to fall back to. Clear the counter rather than reboot-looping
      // forever on a board that has only ever had one image.
      nvs.putUInt(kBootsKey, 0);
      this_report = report(BootEvent::NoAlternate, slotOf(running), boots);
    }
    return false;
  }

  // WARNING: INCREMENTED ON THE WAY UP. Counting after a successful run would never
  // execute for the one image that needs counting: the one that crashes first.
  // The number reported is THIS boot's (the value read): finish() armed 1, so
  // the first boot of a new image is boot 1, and boot kMaxBoots reverts.
  if (nvs.putUInt(kBootsKey, boots + 1) == 0)
    this_report = report(BootEvent::CounterWriteFailed, slotOf(running), boots);
  else
    this_report = report(BootEvent::Unconfirmed, slotOf(running), boots);
  return false;
}

const char *bootReport() {
  if (!report_printed) {
    report_printed = true;
    formatBootReports(prev_report, this_report, report_text, sizeof(report_text));
    // ⚠️ CLEARED ONCE IT HAS BEEN RENDERED, so the explanation of a revert is
    // printed by exactly one boot - the one it explains - and not forever.
    if (nvs_open && prev_report.event != BootEvent::None) nvs.remove(kReportKey);
  }
  return report_text;
}

void pollHealth(uint32_t uptimeMs, uint32_t loopPasses, uint32_t samplesSinceBoot, bool adcOnline) {
  if (confirm_done) return;
  if (!confirmCriteria(uptimeMs, samplesSinceBoot, adcOnline, loopPasses)) return;
  confirm_done = true;   // once per boot, whatever markHealthy() finds
  markHealthy();
}

void markHealthy() {
  if (!nvs_open) return;                            // no counter to clear
  if (nvs.getUInt(kBootsKey, 0) == 0) return;      // already confirmed
  if (nvs.putUInt(kBootsKey, 0) == 0) {
    // Not confirmed, and saying so: the next boot will count against an
    // image that is in fact healthy, and the log is the only place that shows.
    LOG("OTA: could not write the confirmation - this image is still counted as unconfirmed");
    return;
  }
  // Best-effort: only meaningful when the bootloader was built with rollback
  // support, and harmless otherwise.
  esp_ota_mark_app_valid_cancel_rollback();
  LOG("OTA: image confirmed healthy");
}

bool busy() {
  const bool inFlight = st.state == State::Receiving || st.state == State::Verifying;
  if (!inFlight) return false;
  // See the note in Ota.h. millis() wraps at 49.7 days; unsigned subtraction
  // makes that harmless, so no special case is needed.
  if ((uint32_t)(millis() - st.last_activity_ms) > kStallMs) {
    abort("transfer went silent");
    return false;
  }
  return true;
}
const Status &status() { return st; }

bool begin(uint32_t totalBytes, uint32_t crc32) {
  if (busy()) { fail("already receiving"); return false; }
  // A verified image is armed and the boot pointer has moved; its reboot is
  // moments away. Starting another transfer would write into the slot the
  // bootloader now points at. Refused without touching the state.
  if (st.state == State::Ready) { LOG("OTA: begin refused - a verified image is waiting for its reboot"); return false; }

  const esp_partition_t *target = esp_ota_get_next_update_partition(nullptr);
  if (!target) { fail("no OTA partition - flash partitions_ota.csv over USB"); return false; }
  if (!beginAllowed(totalBytes, target->size, crc32)) {
    // Refused BEFORE Update.begin() and before a byte is transferred, so the
    // phone learns in one round trip rather than after a multi-minute upload.
    fail(crc32 == 0 ? "no checksum published (crc32 0)" : "image does not fit the partition");
    return false;
  }

  st = Status{};
  st.total = totalBytes;
  expected_crc = crc32;
  running_crc = 0;

  if (!Update.begin(totalBytes, U_FLASH)) {
    fail(Update.errorString());
    return false;
  }
  st.state = State::Receiving;
  st.last_activity_ms = millis();
  LOG("OTA: receiving", totalBytes, "bytes into", target->label);
  return true;
}

bool write(uint32_t offset, const uint8_t *data, size_t len) {
  if (st.state != State::Receiving) { fail("not receiving"); return false; }

  // WARNING: A REPEAT OF THE LAST CHUNK IS NOT AN ERROR. BLE write-with-response can
  // be retried by the stack after the peripheral has already applied it, so a
  // strict "offset must advance" test would abort a perfectly good transfer on
  // a dropped acknowledgement. Only a GAP is fatal.
  if (offset + len <= st.received) {                           // already have it
    st.last_activity_ms = millis();   // a retry still proves the phone is there
    return true;
  }
  if (offset != st.received) { fail("out-of-order chunk"); return false; }
  if (st.received + len > st.total) { fail("image longer than declared"); return false; }

  if (Update.write(const_cast<uint8_t *>(data), len) != len) {
    fail(Update.errorString());
    return false;
  }
  running_crc = crc32Update(running_crc, data, len);
  st.received += len;
  st.last_activity_ms = millis();
  return true;
}

bool finish() {
  if (st.state != State::Receiving) { fail("not receiving"); return false; }
  st.state = State::Verifying;
  st.last_activity_ms = millis();   // busy()'s stall timer must not fire mid-verify

  if (st.received != st.total) { fail("short image"); return false; }
  if (running_crc != expected_crc) {
    // WARNING: CHECKED BEFORE Update.end(), WHICH IS WHAT MAKES THIS SAFE. end(true)
    // is the call that moves the boot pointer; refusing here means a corrupt
    // transfer never becomes bootable and the running image is untouched.
    // ⚠️ UNCONDITIONAL. It was `expected_crc && ...`, so a begin frame with
    // crc32 0 switched verification off; begin() now refuses 0, and this no
    // longer trusts that it did.
    fail("checksum mismatch");
    return false;
  }
  // ⚠️ CHECKED HERE, NOT AFTER end(). It used to follow Update.end(true), where
  // it could never fail: a successful end() resets the Updater, leaving
  // _progress == _size == 0. Before end() it means what it says - every byte
  // was accepted and flushed.
  if (!Update.isFinished()) { fail("update did not finish"); return false; }

  // ⚠️ ARM THE COUNTER BEFORE THE BOOT POINTER MOVES, AND PROVE IT ARMED.
  // It used to be written after Update.end(true) with the result ignored, so
  // a closed handle or a full NVS moved the boot pointer to an image with
  // boots == 0 - "already confirmed" - and no rollback. Now: write, read back,
  // and refuse the update outright if the counter is not there. A board that
  // cannot be protected is updated over USB, where a person is watching.
  boots_before_arm = nvs_open ? nvs.getUInt(kBootsKey, 0) : 0;
  const size_t wrote = nvs_open ? nvs.putUInt(kBootsKey, 1) : 0;
  armed = wrote > 0;   // something may have been written; disarm() puts it back
  if (!armVerified(nvs_open, wrote, nvs_open ? nvs.getUInt(kBootsKey, 0) : 0)) {
    disarm();
    fail("no rollback counter - update over USB");
    return false;
  }
  armed = true;

  // ⚠️ EVERY FAILURE FROM HERE ON DISARMS FIRST. Update.end(true) does not move
  // the boot pointer unless it succeeds (esp_ota_set_boot_partition is its
  // last step), so on failure the running image stays the boot image - and a
  // counter left at 1 would make IT look unconfirmed on the next boot.
  if (!Update.end(true)) { disarm(); fail(Update.errorString()); return false; }

  st.state = State::Ready;
  LOG("OTA: verified and armed - the caller reboots");
  // ⚠️ NO RESTART HERE. It used to restart the chip from inside finish(), which
  // made the BLE handler's notify-then-restart unreachable: the app never got
  // the Ready status, only a dropped link - indistinguishable from a failure
  // at the last chunk. The caller (Ble.cpp CMD_OTA_FINISH) notifies, gives
  // the radio ~200 ms, and restarts. Pinned as text in test/ota_vectors.cpp.
  return true;
}

void abort(const char *why) {
  // ⚠️ ORDER: pointer back, THEN counter back. See OtaPolicy.h bootPointerMoved:
  // in Ready the new image is already the boot image, and clearing its
  // counter without restoring the pointer would boot it unprotected.
  if (armed && abortMustDisarm(st.state)) {
    if (!bootPointerMoved(st.state)) {
      disarm();
    } else {
      const esp_partition_t *running = esp_ota_get_running_partition();
      if (running && esp_ota_set_boot_partition(running) == ESP_OK) disarm();
      else LOG("OTA: abort could not restore the boot pointer - the new image stays armed and protected");
    }
  }
  if (Update.isRunning()) Update.abort();
  st = Status{};
  snprintf(st.error, sizeof(st.error), "%s", why ? why : "aborted");
  LOG("OTA: aborted -", st.error);
}

}  // namespace ota
