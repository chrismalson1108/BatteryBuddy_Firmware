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
// kMaxBoots lives in OtaPolicy.h with the rest of the decision.

bool confirm_done = false;   // pollHealth() has called markHealthy() this boot

/** CRC-32 (IEEE), computed as the image streams so a bad transfer is caught. */
uint32_t crc32Update(uint32_t crc, const uint8_t *d, size_t n) {
  crc = ~crc;
  while (n--) {
    crc ^= *d++;
    for (int k = 0; k < 8; k++) crc = (crc >> 1) ^ (0xEDB88320u & (-(int32_t)(crc & 1)));
  }
  return ~crc;
}

void fail(const char *why) {
  st.state = State::Failed;
  snprintf(st.error, sizeof(st.error), "%s", why);
  LOG("OTA failed:", why);
  if (Update.isRunning()) Update.abort();
}

}  // namespace

bool beginAndCheckRollback() {
  if (!nvs.begin(kNs, false)) {
    // WARNING: NO NVS MEANS NO ROLLBACK COUNTER, SO DO NOT PRETEND THERE IS ONE.
    // Carrying on is right - refusing to boot because bookkeeping is broken
    // would be a worse outcome than an unprotected update - but it is logged
    // loudly because the safety net is genuinely absent until it is fixed.
    LOG("OTA: NVS unavailable - rollback protection is NOT active");
    return false;
  }

  const esp_partition_t *running = esp_ota_get_running_partition();
  const uint32_t boots = nvs.getUInt(kBootsKey, 0);

  // 0 means the running image already confirmed itself on an earlier boot.
  if (boots == 0) return false;

  if (shouldRevert(boots, kMaxBoots)) {
    const esp_partition_t *other = esp_ota_get_next_update_partition(nullptr);
    if (other && other != running) {
      LOG("OTA: image booted", boots, "times without confirming - reverting to", other->label);
      nvs.putUInt(kBootsKey, 0);
      if (esp_ota_set_boot_partition(other) == ESP_OK) {
        delay(100);
        esp_restart();
        return true;            // not reached
      }
      LOG("OTA: revert FAILED - staying on the current image");
    } else {
      // Nothing to fall back to. Clear the counter rather than reboot-looping
      // forever on a board that has only ever had one image.
      LOG("OTA: no alternate partition to revert to - clearing the counter");
      nvs.putUInt(kBootsKey, 0);
    }
    return false;
  }

  // WARNING: INCREMENTED ON THE WAY UP. Counting after a successful run would never
  // execute for the one image that needs counting: the one that crashes first.
  nvs.putUInt(kBootsKey, boots + 1);
  LOG("OTA: unconfirmed image, boot", boots + 1, "of", kMaxBoots);
  return false;
}

void pollHealth(uint32_t uptimeMs, uint32_t loopPasses, uint32_t samplesSinceBoot, bool adcOnline) {
  if (confirm_done) return;
  if (!confirmCriteria(uptimeMs, samplesSinceBoot, adcOnline, loopPasses)) return;
  confirm_done = true;   // once per boot, whatever markHealthy() finds
  markHealthy();
}

void markHealthy() {
  if (nvs.getUInt(kBootsKey, 0) == 0) return;      // already confirmed
  nvs.putUInt(kBootsKey, 0);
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

  if (!Update.end(true)) { fail(Update.errorString()); return false; }
  if (!Update.isFinished()) { fail("update did not finish"); return false; }

  // Arm the rollback counter for the image we are about to boot into.
  nvs.putUInt(kBootsKey, 1);
  st.state = State::Ready;
  LOG("OTA: verified and armed - rebooting");
  delay(250);
  esp_restart();
  return true;                 // not reached
}

void abort(const char *why) {
  if (Update.isRunning()) Update.abort();
  st = Status{};
  snprintf(st.error, sizeof(st.error), "%s", why ? why : "aborted");
  LOG("OTA: aborted -", st.error);
}

}  // namespace ota
