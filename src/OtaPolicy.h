// The OTA rollback decisions, as pure functions with no Arduino in them, so
// test/ota_vectors.cpp can pin them on a host. Ota.cpp is the only caller that
// acts on them; it owns NVS, Update and the partition table.
//
// C++11 on purpose: the ESP32 build is -std=gnu++11 and only that build would
// notice a C++14 construct here, because the host suites compile with gnu++17.

#pragma once
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>

namespace ota {

/** Where a transfer is. Lives here, not in Ota.h, so the transitions below can be pinned. */
enum class State : uint8_t {
  Idle      = 0,
  Receiving = 1,
  Verifying = 2,   // finish() is running; the counter may be armed
  Ready     = 3,   // verified, armed, boot pointer moved; the caller reboots
  Failed    = 4,
};

/**
 * How long an OTA'd image must RUN, not merely boot, before it confirms itself.
 *
 * ⚠️ 90 SECONDS, NOT MINUTES. Every boot that dies before this counts against
 * the image, and three of them revert it. The board this ships onto (0.25.0)
 * has been rebooting every 1-4 minutes for reasons the new image did not
 * cause; a confirm-after-N-minutes rule would roll back a good image for an
 * old fault. 90 s is long enough to have run loop() ~1800 times and the
 * sampler ~700 000 conversions, which is what "works" has to mean.
 */
constexpr uint32_t kConfirmUptimeMs = 90000;

/**
 * loop() passes required by kConfirmUptimeMs. loop() ends in delay(20), so a
 * healthy one makes 1800-4500 passes in 90 s; 1000 leaves room for slow
 * passes (a LittleFS write, a console dump) and still refuses a loop that
 * stalled for most of the window - what a task-WDT reset loop looks like from
 * the inside.
 */
constexpr uint32_t kConfirmLoopPasses = 1000;

/**
 * Conversions per second the sampler must have averaged since boot. The
 * ADS131M02 runs at 7812 SPS; 6000 tolerates dropped frames and the sampler
 * starting a second or two after millis() did. ⚠️ IT MOVED WITH THE RATE (0.43.0,
 * it was 3000 of 3906): OSR 512's CPU budget has never been measured on a board,
 * and a sampler that cannot keep up must fail this and roll the OTA back.
 * ⚠️ AND IT IS A RATE NOW, OVER THE WHOLE UPTIME, NOT A COUNT REACHED AT 90 s: this
 * is tested on every loop pass, so a fixed count only made a slow sampler confirm
 * later (3906 SPS would have passed 540 000 at ~138 s). Must be EXCEEDED, not met.
 */
constexpr uint32_t kConfirmMinSps = 6000;

/**
 * The counter value at which the previous partition is restored.
 *
 * ⚠️ COUNT IT FROM finish(), NOT FROM ZERO. finish() arms the counter at 1,
 * so the new image's first boot reads 1 (and writes 2), its second reads 2
 * (writes 3), and its THIRD reads 3 and reverts. The image gets two full runs
 * to meet confirmCriteria; its third boot goes back to the old slot. (Before
 * 0.28 the log called the first of those "boot 2 of 3".)
 */
constexpr uint32_t kMaxBoots = 3;

/** Uptime alone - the first half of confirmCriteria, kept for its vector. */
inline bool confirmDue(uint32_t uptimeMs) { return uptimeMs >= kConfirmUptimeMs; }

/**
 * Has this boot proved the image works?
 *
 * All three, not any:
 *  - uptimeMs >= 90 000;
 *  - loopPasses >= 1000 (loop() kept its cadence - no stall, no WDT);
 *  - the sampler has averaged > kConfirmMinSps since boot, OR there is no ADC
 *    on this board at all. `adcOnline` is false only for that: a part that
 *    answers but refuses its CLOCK write is passed in as present, with no
 *    samples, and fails.
 *
 * ⚠️ THE SAMPLER TERM FAILS CLOSED ON THE STANDBY-ZERO FAULT. An ADC that
 * answered at boot and then stopped converting is the exact fault three wrong
 * diagnoses were shipped on, and an image that produces it is not healthy.
 * ⚠️ BUT A BOARD WITH NO ADC MUST STILL CONFIRM. A bench board, or one whose
 * converter failed to answer, would otherwise revert every OTA on its third
 * boot - the image is not what is wrong with it.
 * ⚠️ NOT GATED ON A BLE CONNECTION. A board whose phone is out of range is
 * not a broken board, and an image that only confirms while connected would
 * be reverted in a car whose owner is at work.
 */
inline bool confirmCriteria(uint32_t uptimeMs, uint32_t samplesSinceBoot, bool adcOnline,
                            uint32_t loopPasses) {
  if (!confirmDue(uptimeMs)) return false;
  if (loopPasses < kConfirmLoopPasses) return false;
  if (adcOnline && (uint64_t)samplesSinceBoot * 1000u <= (uint64_t)uptimeMs * kConfirmMinSps) return false;
  return true;
}

/** The new image's third boot (counter at kMaxBoots) reverts. */
inline bool shouldRevert(uint32_t boots, uint32_t maxBoots) { return boots >= maxBoots; }

/**
 * May a transfer start?
 *
 * ⚠️ crc32 == 0 IS REFUSED. It used to mean "do not verify", so a begin frame
 * carrying 0 - a release row with no checksum, or a malformed frame - made the
 * board accept any image of the right length and then arm the rollback
 * counter for it. Every row scripts/release_publish.py writes carries
 * binascii.crc32 and the app refuses a null crc32 before sending, so 0 now
 * means only a frame nobody should have sent. The 1-in-2^32 image whose real
 * CRC-32 is 0 cannot be delivered over the air; it is rebuilt or USB-flashed.
 */
inline bool beginAllowed(uint32_t total, uint32_t partitionSize, uint32_t crc) {
  return total != 0 && total <= partitionSize && crc != 0;
}

/**
 * Did arming the rollback counter actually happen?
 *
 * finish() writes boots = 1 and reads it back BEFORE Update.end(true), the
 * call that moves the boot pointer. Only if this holds does it go on.
 *
 * ⚠️ AN OPEN HANDLE IS NOT ENOUGH. A full or failing NVS returns 0 from
 * putUInt with the handle open, and the counter is then exactly as absent as
 * if nvs.begin() had failed: the new image boots with boots == 0, reads as
 * "already confirmed", and the rollback net is gone for the one image that
 * has never run. Refusing the update ("update over USB") is the honest
 * outcome; moving the boot pointer without a net is not.
 */
inline bool armVerified(bool nvsOpen, size_t bytesWritten, uint32_t readBack) {
  return nvsOpen && bytesWritten > 0 && readBack == 1;
}

/**
 * Must an abort in this state put the counter back?
 *
 * Verifying and Ready are the states in which finish() may have armed it.
 * Leaving it armed after the update was abandoned makes the RUNNING image
 * look unconfirmed on its next boot, and three quick resets would then
 * "revert" it to the half-written or abandoned slot.
 */
inline bool abortMustDisarm(State s) { return s == State::Verifying || s == State::Ready; }

/**
 * Has Update.end(true) already pointed the bootloader at the new image?
 *
 * ⚠️ IN Ready, DISARMING ALONE IS WORSE THAN DOING NOTHING. The boot pointer
 * has moved, so the next boot is the new image either way; with the counter
 * cleared it would boot UNPROTECTED. An abort in Ready therefore restores the
 * pointer to the running partition first and disarms only if that worked.
 */
inline bool bootPointerMoved(State s) { return s == State::Ready; }

/**
 * May the RUNNING image confirm itself now?
 *
 * ⚠️ NOT WHILE AN UPDATE IS IN FLIGHT OR ARMED. There is one counter, and
 * from the moment finish() arms it (boots = 1, on the BLE task) it belongs to
 * the NEW image. pollHealth() runs on loop()'s task and its criteria can
 * first come true at any uptime - a console window reset zeroes the sample
 * count, the ADC watchdog revives a STANDBY-zero sampler, an OTA lands near
 * 90 s - so a confirmation there would write 0 over the arm, and the new image
 * would boot "already confirmed" with no rollback: the exact failure arming
 * before Update.end(true) exists to remove. So: no confirmation in Receiving,
 * Verifying or Ready, nor while `armed` survives an abort that could not put
 * the boot pointer back. Receiving is refused as well because it spans the
 * whole multi-minute transfer: a confirmation that checked Idle has finished
 * long before any finish() can arm. Refused is not given up - pollHealth()
 * tries again on the next pass, so an abandoned update still confirms later.
 */
inline bool confirmAllowedIn(State s, bool armed) {
  if (armed) return false;
  return s != State::Receiving && s != State::Verifying && s != State::Ready;
}

/* ---- the boot report ----------------------------------------------------- *
 * ⚠️ THE ROLLBACK DECISION IS MADE BEFORE SERIAL EXISTS. It has to be: it is
 * the first line of setup() so that nothing before it can crash. But that
 * means everything it LOGged went nowhere, and a reverted board showed a clean
 * boot of the OLD firmware with no explanation - which reads as "the OTA never
 * took", and the same bad release gets retried. So the decision records what
 * it did here, setup() prints it after LOG.begin(), and a revert - which
 * reboots before anything can print - is persisted in NVS and printed by the
 * image it reverted TO. (Only if that image is 0.28 or later: an older one
 * does not know the key and simply ignores it.)
 * ⚠️ AND IGNORING IT MEANS IT OUTLIVES THAT IMAGE. A record left by 0.28
 * reverting to 0.25 is still in NVS when 0.25 later OTAs 0.28.1, so every
 * 0.28+ boot judges the record with revertReportApplies() and discards it,
 * silently, unless it provably explains THIS boot.
 * ------------------------------------------------------------------------ */

enum class BootEvent : uint8_t {
  None               = 0,   // counter 0: confirmed earlier, or flashed over USB (no net)
  Unconfirmed        = 1,   // an OTA'd image that has not confirmed; boots = this boot's number
  Reverted           = 2,   // the PREVIOUS boot rolled back from app<slot> after <boots> boots
  RevertFailed       = 3,   // should have reverted, esp_ota_set_boot_partition refused
  NoAlternate        = 4,   // should have reverted, nothing to revert to
  NvsUnavailable     = 5,   // nvs.begin() failed: no counter, no net
  CounterWriteFailed = 6,   // unconfirmed, but this boot could not be counted
};
constexpr uint8_t kBootEventLast = 6;

struct BootReport {
  BootEvent event;
  uint8_t   slot;    // OTA slot index: 0 = app0 (ota_0), 1 = app1 (ota_1), per partitions_wifi16.csv
  uint8_t   boots;   // the counter value the decision read (saturated at 255)
};

/** High byte of a stored report. An erased key reads 0 and is not a report. */
constexpr uint8_t kBootReportTag = 0xB0;

/** One NVS u32: tag | boots | slot | event, most significant first. */
inline uint32_t encodeBootReport(const BootReport& r) {
  return ((uint32_t)kBootReportTag << 24) | ((uint32_t)r.boots << 16) |
         ((uint32_t)r.slot << 8) | (uint32_t)r.event;
}

/** False for anything that is not a report this code wrote - never invent one. */
inline bool decodeBootReport(uint32_t w, BootReport* out) {
  if ((uint8_t)(w >> 24) != kBootReportTag) return false;
  const uint8_t ev = (uint8_t)(w & 0xFFu);
  if (ev > kBootEventLast) return false;
  out->event = (BootEvent)ev;
  out->slot  = (uint8_t)(w >> 8);
  out->boots = (uint8_t)(w >> 16);
  return true;
}

/**
 * Does a persisted revert record explain THIS boot?
 *
 *   rec           the decoded record
 *   bootsThisBoot the counter beginAndCheckRollback() read, before counting
 *   runningSlot   slotOf(the running partition); 0xFF = not an OTA slot
 *   idRecorded    the revert managed to record which image it pointed at
 *   recordedId    first 4 bytes of that image's app_elf_sha256
 *   runningId     the same 4 bytes of the running image's
 *
 * A genuine revert lands with the counter at 0 (the revert wrote 0), in the
 * OTHER slot from the one it reverted away from, running the image it pointed
 * at. An image that arrived by OTA reads >= 1 (finish() armed it), so a stale
 * record is discarded on its first boot; a USB reflash is a different image,
 * so the id discards that. RESIDUAL, stated rather than hidden: when the
 * revert could not read the target's description (idRecorded false) a USB
 * flash into that slot is not caught, and a USB flash of the byte-identical
 * build the revert pointed at is indistinguishable from it by design.
 */
inline bool revertReportApplies(const BootReport& rec, uint32_t bootsThisBoot, uint8_t runningSlot,
                                bool idRecorded, uint32_t recordedId, uint32_t runningId) {
  if (rec.event != BootEvent::Reverted) return false;
  if (bootsThisBoot != 0) return false;          // arrived armed: an OTA, not the revert
  if (runningSlot == 0xFF || runningSlot == rec.slot) return false;
  if (idRecorded && recordedId != runningId) return false;   // not the image reverted to
  return true;
}

/** One report as a console line. Returns snprintf's length (may exceed n). */
inline int formatBootReport(const BootReport& r, char* buf, size_t n) {
  const unsigned b = r.boots, slot = r.slot;
  switch (r.event) {
    case BootEvent::Unconfirmed:
      return snprintf(buf, n, "OTA: unconfirmed image, boot %u - confirms after %u s of healthy running, "
                      "reverts on boot %u", b, (unsigned)(kConfirmUptimeMs / 1000u), (unsigned)kMaxBoots);
    case BootEvent::Reverted:
      return snprintf(buf, n, "OTA: this boot follows a revert from app%u - that image booted %u times "
                      "without confirming and was rolled back", slot, b);
    case BootEvent::RevertFailed:
      return snprintf(buf, n, "OTA: image booted %u times unconfirmed but the revert FAILED - "
                      "staying on app%u, counter cleared", b, slot);
    case BootEvent::NoAlternate:
      return snprintf(buf, n, "OTA: image booted %u times unconfirmed and there is no other partition "
                      "to revert to - counter cleared", b);
    case BootEvent::NvsUnavailable:
      return snprintf(buf, n, "OTA: NVS unavailable - rollback protection NOT active, and OTA will be refused");
    case BootEvent::CounterWriteFailed:
      return snprintf(buf, n, "OTA: unconfirmed image, boot %u, but the counter could not be written - "
                      "rollback protection NOT active this boot", b);
    case BootEvent::None:
    default:
      return snprintf(buf, n, "OTA: no update pending - image confirmed, or flashed over USB "
                      "(which has no rollback)");
  }
}

/**
 * What setup() prints: the persisted report from the previous boot (a revert)
 * if there is one, then this boot's - unless this boot's is None, which after
 * a revert would only repeat that the counter is clear. Always terminated.
 */
inline void formatBootReports(const BootReport& prev, const BootReport& now, char* buf, size_t n) {
  if (n == 0) return;
  buf[0] = '\0';
  if (prev.event == BootEvent::None) { formatBootReport(now, buf, n); return; }
  int used = formatBootReport(prev, buf, n);
  if (now.event == BootEvent::None || used < 0 || (size_t)used + 3 >= n) return;
  snprintf(buf + used, n - (size_t)used, " | ");
  used += 3;
  formatBootReport(now, buf + used, n - (size_t)used);
}

}  // namespace ota
