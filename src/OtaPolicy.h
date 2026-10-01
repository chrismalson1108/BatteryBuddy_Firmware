// The OTA rollback decisions, as pure functions with no Arduino in them, so
// test/ota_vectors.cpp can pin them on a host. Ota.cpp is the only caller that
// acts on them; it owns NVS, Update and the partition table.
//
// C++11 on purpose: the ESP32 build is -std=gnu++11 and only that build would
// notice a C++14 construct here, because the host suites compile with gnu++17.

#pragma once
#include <stddef.h>
#include <stdint.h>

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
 * sampler ~350 000 conversions, which is what "works" has to mean.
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
 * ADS131M02 runs at 3906 SPS; 3000 tolerates dropped frames and the sampler
 * starting a second or two after millis() did.
 */
constexpr uint32_t kConfirmMinSps = 3000;

/** 90 * 3000 = 270 000. Must be EXCEEDED, not met. */
constexpr uint32_t kConfirmMinSamples = (kConfirmUptimeMs / 1000u) * kConfirmMinSps;

/**
 * Unconfirmed boots tolerated before the previous partition is restored.
 * The counter reads N on the (N+1)th boot, so the revert happens on the
 * FOURTH unconfirmed boot: three tries, then back.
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
 *  - the sampler produced > 270 000 conversions since boot, OR there is no
 *    ADC on this board at all.
 *
 * ⚠️ THE SAMPLER TERM FAILS CLOSED ON THE STANDBY-ZERO FAULT. An ADC that
 * answered at boot and then stopped converting is the exact fault three wrong
 * diagnoses were shipped on, and an image that produces it is not healthy.
 * ⚠️ BUT A BOARD WITH NO ADC MUST STILL CONFIRM. A bench board, or one whose
 * converter failed to answer, would otherwise revert every OTA on its fourth
 * boot - the image is not what is wrong with it.
 * ⚠️ NOT GATED ON A BLE CONNECTION. A board whose phone is out of range is
 * not a broken board, and an image that only confirms while connected would
 * be reverted in a car whose owner is at work.
 */
inline bool confirmCriteria(uint32_t uptimeMs, uint32_t samplesSinceBoot, bool adcOnline,
                            uint32_t loopPasses) {
  if (!confirmDue(uptimeMs)) return false;
  if (loopPasses < kConfirmLoopPasses) return false;
  if (adcOnline && samplesSinceBoot <= kConfirmMinSamples) return false;
  return true;
}

/** The fourth unconfirmed boot (counter at kMaxBoots) reverts. */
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

}  // namespace ota
