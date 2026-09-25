// Over-the-air firmware update, received over BLE.
//
// ⚠️ THE FAILURE MODE HERE IS A BRICKED BOARD BOLTED TO A CAR BATTERY, so the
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
//     image that flashes perfectly and then crashes on boot, so the new build
//     must CONFIRM itself: markHealthy() is called only once the board has
//     reached a working state. Until then a boot counter in NVS increments on
//     every start, and at the third unconfirmed boot the previous partition is
//     restored and the board reboots into it.
//
//  3. THE COUNTER IS WRITTEN BEFORE THE BOOT, NOT AFTER. Incrementing on the
//     way up means a crash during early init still counts; incrementing on the
//     way down would never run for exactly the image that needs counting.
//
// ⚠️ WHAT THIS CANNOT PROTECT AGAINST is a partition table change, which is why
// partitions_ota.csv must be flashed over USB once. The running image cannot
// rewrite the map it is executing from.

#pragma once
#include <stdint.h>
#include <stddef.h>

namespace ota {

enum class State : uint8_t {
  Idle      = 0,
  Receiving = 1,
  Verifying = 2,
  Ready     = 3,   // verified, reboot pending
  Failed    = 4,
};

struct Status {
  State    state = State::Idle;
  uint32_t received = 0;
  uint32_t total = 0;
  char     error[48] = {0};
};

/**
 * Call once at boot, BEFORE anything else can crash.
 *
 * Handles the rollback decision: if this image has not confirmed itself and has
 * now booted too many times, the previous partition is restored and the board
 * reboots. Returns true when a rollback was triggered (the caller will not see
 * the next line execute).
 */
bool beginAndCheckRollback();

/**
 * Declare this image good. After this the rollback counter is cleared and the
 * image is permanent.
 *
 * ⚠️ CALL IT LATE, FROM A STATE THAT PROVES SOMETHING. Calling it at the top of
 * setup() would confirm an image that is about to crash in the next function,
 * which converts the whole safety net into a delay.
 */
void markHealthy();

/** True while an update is in flight - callers should stay off the flash. */
bool busy();

const Status& status();

/** Start receiving. Rejects a size that cannot fit the inactive partition. */
bool begin(uint32_t totalBytes, uint32_t crc32);

/**
 * Append a chunk. `offset` must equal what has already been received - BLE
 * writes can be reordered or replayed, and a silently mis-assembled image is a
 * valid-looking binary that does not run.
 */
bool write(uint32_t offset, const uint8_t *data, size_t len);

/** Verify and arm. On success the board reboots into the new image. */
bool finish();

void abort(const char *why);

}  // namespace ota
