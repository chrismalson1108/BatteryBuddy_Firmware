// Over-the-air firmware update, received over BLE.
//
// WARNING: THE FAILURE MODE HERE IS A BRICKED BOARD BOLTED TO A CAR BATTERY, so the
// design goal is not "usually works" but "cannot leave the device unbootable".
// Three layers, each covering what the one above cannot:
//
//  1. A PARTIAL TRANSFER CHANGES NOTHING. The image is streamed into the
//     INACTIVE partition and the boot pointer is only moved by Update.end(),
//     after the length and the image's own checksum both verify. Lose
//     Bluetooth halfway, pull the fuse, close the app - the running firmware is
//     untouched and the next boot is the same image as before.
//
//  2. A VALID IMAGE THAT DOES NOT WORK IS REVERTED. Layer 1 cannot catch an
//     image that flashes perfectly and then crashes, so the new build must
//     CONFIRM itself, and it does that from loop() - pollHealth() - only after
//     90 s of uptime with loop() keeping its cadence and the sampler producing
//     conversions (OtaPolicy.h, confirmCriteria). Until then a boot counter in
//     NVS increments on every start; finish() arms it at 1, so the new image
//     gets two runs, and on its third boot (the counter reads kMaxBoots = 3)
//     the previous partition is restored and the board reboots into it. So
//     the net now covers a reset loop inside the first 90 s of loop(), not
//     only a crash inside setup().
//
//  3. THE COUNTER IS WRITTEN BEFORE THE BOOT, NOT AFTER. Incrementing on the
//     way up means a crash during early init still counts; incrementing on the
//     way down would never run for exactly the image that needs counting.
//     And it is ARMED before the boot pointer moves: finish() writes boots = 1
//     and reads it back before Update.end(true), and refuses the update
//     ("update over USB") if it cannot. Until 0.28 it was written after
//     end(true) with the result ignored, so a full or unopened NVS produced
//     a new boot image with boots == 0 and no net under it.
//
// WARNING: WHAT THIS CANNOT PROTECT AGAINST is a partition table change, which is why
// partitions_wifi16.csv must be flashed over USB once. The running image cannot
// rewrite the map it is executing from.
//
// ⚠️ NOR A USB-FLASHED IMAGE. The counter is armed only by finish(), i.e. only
// by an update that arrived over BLE. An image written with `pio run -t upload`
// boots with boots == 0, reads as "already confirmed", and has no rollback at
// all - there is also nothing known-good in the other slot to roll back to.
// That is by design (USB is the recovery path, not a thing to recover from),
// but it means a bad image flashed at the bench reset-loops until re-flashed.
//
// ⚠️ NOR A FAULT THAT APPEARS AFTER CONFIRMATION. An image that runs 90 s
// cleanly and then panics every ten minutes is confirmed, permanently. The
// net catches images that cannot run, not images that run badly.

#pragma once
#include <stdint.h>
#include <stddef.h>

#include "OtaPolicy.h"

namespace ota {

// enum class State is in OtaPolicy.h, with the transitions that read it.

struct Status {
  State    state = State::Idle;
  uint32_t received = 0;
  uint32_t total = 0;
  char     error[48] = {0};
  /** millis() of the last begin()/write(). Only meaningful while Receiving. */
  uint32_t last_activity_ms = 0;
};

/**
 * How long a transfer may go silent before it is abandoned.
 *
 * A firmware image is ~1.3 MB over BLE and takes minutes, and iOS can suspend
 * the app mid-transfer, so this has to be generous. It only has to be FINITE -
 * see the note above busy().
 */
constexpr uint32_t kStallMs = 120000;

/**
 * Call once at boot, BEFORE anything else can crash.
 *
 * Handles the rollback decision: if this image has not confirmed itself and has
 * now booted too many times, the previous partition is restored and the board
 * reboots. Returns true when a rollback was triggered (the caller will not see
 * the next line execute).
 *
 * It logs nothing: it runs before LOG.begin(). See bootReport().
 */
bool beginAndCheckRollback();

/**
 * The rollback decision, as one console line. Call right after LOG.begin()
 * and LOG it. Never null; the first call renders it and clears the persisted
 * revert record, so a revert is explained by exactly one boot.
 *
 *   OTA: this boot follows a revert from app1 - that image booted 3 times ...
 *   OTA: unconfirmed image, boot 1 - confirms after 90 s of healthy running, reverts on boot 3
 *   OTA: NVS unavailable - rollback protection NOT active, and OTA will be refused
 *   OTA: no update pending - image confirmed, or flashed over USB (which has no rollback)
 *
 * The revert line is printed by the image reverted TO, so only when that
 * image is 0.28 or later; an older one ignores the NVS key. ⚠️ And only when
 * the record provably explains THIS boot (OtaPolicy.h revertReportApplies:
 * counter 0, the other slot, the image the revert named). A record an older
 * image left behind is discarded silently by the next 0.28+ boot - otherwise
 * a later successful OTA would print "rolled back" about itself. Residual:
 * a USB flash of the byte-identical build the revert pointed at.
 */
const char *bootReport();

/**
 * Declare this image good. After this the rollback counter is cleared and the
 * image is permanent.
 *
 * WARNING: CALL IT LATE, FROM A STATE THAT PROVES SOMETHING. Calling it at the top of
 * setup() would confirm an image that is about to crash in the next function,
 * which converts the whole safety net into a delay - and calling it at the END
 * of setup(), where it lived until 0.28, was the same mistake one function
 * later: loop() had not run once and the task watchdog was not yet armed, so
 * an image that panicked in loop() was blessed on its first boot. Call
 * pollHealth() from loop() instead; this stays public only for the transition
 * (main.cpp still calls it from setup() until the 0.28 wiring lands) and for
 * pollHealth() itself.
 */
void markHealthy();

/**
 * Call on EVERY pass of loop(), after the watchdog is fed. Confirms the image
 * (markHealthy(), once) the first time ota::confirmCriteria() holds: 90 s of
 * uptime, at least 1000 loop passes, and the sampler past 270 000 conversions
 * since boot unless there is no ADC. Cheap when there is nothing to do.
 *
 * ⚠️ NEVER WHILE AN UPDATE IS IN FLIGHT OR ARMED (OtaPolicy.h
 * confirmAllowedIn): once finish() arms the counter it belongs to the new
 * image, and clearing it would boot that image with no rollback. Deferred,
 * not dropped - it tries again on later passes. markHealthy() refuses the
 * same way for a direct caller.
 *
 * `samplesSinceBoot` is Sampler.snapshot().samples. ⚠️ That counter is reset
 * by resetWindow() (Sampler::begin and the console's window reset), so an
 * operator reset during the first minute only delays confirmation by the
 * ~70 s it takes to pass 270 000 again; it cannot confirm early.
 */
void pollHealth(uint32_t uptimeMs, uint32_t loopPasses, uint32_t samplesSinceBoot, bool adcOnline);

/**
 * True while an update is in flight - callers should stay off the flash.
 *
 * WARNING: IT ABANDONS A TRANSFER THAT HAS GONE SILENT, AND IT MUST KEEP DOING THAT.
 * There was no timeout here until 2026-09-29 and nothing ticked this module
 * from loop(), so a transfer the phone walked away from - a dropped link, the
 * app killed, a user who wandered out of range - left st.state at Receiving
 * FOR EVER. Two things read this flag and both fail hard and silently on it:
 * Store::poll() returns early, so the board stops logging entirely and never
 * resumes; and begin() refuses, so the board can never be updated again. Both
 * recover only on a reboot, which is why a wedged board looks like a dead one.
 *
 * The check lives HERE rather than in a poll() called from loop() on purpose.
 * A tick is a line a refactor can drop, and the failure it reintroduces is
 * invisible - the board keeps answering BLE while its log quietly stops. This
 * way the two callers that can be harmed are the two that clear the wedge.
 */
bool busy();

/**
 * True when the next boot would count against an unconfirmed image: the
 * running one came by OTA and has not yet confirmed itself (the boot counter
 * is not 0), or an update is armed and the next boot is the new image's.
 * SleepMode's deep sleep (0.48.0) is a reboot, so it refuses while this holds:
 * two quick sleeps after an OTA would otherwise roll the board back. False on
 * a USB-flashed image, which never arms the counter.
 * Answered from RAM - the counter is read at boot and tracked where it is
 * written - so it may be asked on every loop pass, and SleepAuto does. It must
 * never read NVS: that is a flash read beside the sampler.
 */
bool confirmPending();

const Status& status();

/**
 * Start receiving. Rejects a size that cannot fit the inactive partition, and
 * a crc32 of 0 (OtaPolicy.h, beginAllowed) - every published release carries
 * a real CRC-32, and 0 used to switch verification off. Also refuses up front
 * when NVS never opened, since finish() could not arm a counter and would
 * refuse only after the whole upload.
 */
bool begin(uint32_t totalBytes, uint32_t crc32);

/**
 * Append a chunk. `offset` must equal what has already been received - BLE
 * writes can be reordered or replayed, and a silently mis-assembled image is a
 * valid-looking binary that does not run.
 */
bool write(uint32_t offset, const uint8_t *data, size_t len);

/**
 * Verify and arm. On success it returns true in State::Ready and does NOT
 * reboot: the caller must tell the phone first (a status notify) and then
 * call esp_restart() itself, or the phone sees only the link drop. Until the
 * caller does, the boot pointer already names the new image, armed.
 *
 * ORDER, and why each step is where it is:
 *   1. length, CRC-32 and Update.isFinished() - refusals that touch nothing;
 *   2. arm: boots = 1 written AND read back (OtaPolicy.h armVerified), else
 *      refuse with "no rollback counter - update over USB";
 *   3. Update.end(true), which moves the boot pointer only if it succeeds.
 * Every failure after step 2 DISARMS before returning - the counter goes back
 * to what it held before step 2, not to 0, so an update that fails on a
 * still-unconfirmed running image does not confirm that image by accident.
 */
bool finish();

/**
 * Abandon the transfer. In Verifying or Ready the counter may be armed, and
 * it is put back (OtaPolicy.h abortMustDisarm). In Ready the boot pointer has
 * already moved, so it is restored to the running partition FIRST and the
 * counter disarmed only if that worked - otherwise the new image stays the
 * boot image AND stays protected, which beats booting it unprotected, and
 * the state STAYS Ready (only the error is set), so a later begin() cannot
 * erase the slot the bootloader now points at.
 *
 * busy() calls this from loop()'s task when a transfer stalls; finish() runs
 * on the BLE task. finish() refreshes the stall timer on entry so the two
 * cannot meet in Verifying unless finish() itself ran for kStallMs.
 */
void abort(const char *why);

}  // namespace ota
