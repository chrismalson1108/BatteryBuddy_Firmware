# The crash after every crank (2026-10-01): the filesystem is full

Status: ROOT CAUSE CONFIRMED from the 0.29.1 release ELF and Luke's core dump. Fix not yet written.

## Symptom

Every engine start on Lukesmobile (0.28.0 through 0.29.1): ~7-11 s after the crank the board panics,
the crank summary is on flash but the waveform is not, and the next save picks the same slot and fails
the same way. Core dump: task `sampler`, EXCCAUSE 6 (integer divide by zero), PC 0x4010550A.
Backtrace: samplerTask -> StoreClass::saveCrank (Store.cpp:522, `f.close()`) -> fclose ->
vfs_littlefs_close -> lfs_file_close -> lfs_file_sync -> lfs_file_flushedwrite -> lfs_ctz_extend ->
lfs_alloc (lfs.c:689).

## Why a divide by zero means "disk full"

Disassembly of lfs_alloc in the release ELF (CI run 36939912426):

    401054e8  l32i  a8, a2, 96        ; lfs->free.ack
    401054eb  bnez  a8, 40105594      ; still blocks to scan -> normal path
    ...                               ; ack == 0: scanned every block, none free
    40105508  l32i  a3, a2, 104       ; lfs->cfg
    4010550b  l32i.n a3, a3, 32       ; cfg->block_count  (== 0)
    4010550d  remu  a8, a8, a3        ; <-- EXCCAUSE 6
    40105510  movi  a3, 0x2b3         ; line 691
    40105525  call8 __wrap_esp_log_write   ; "No more free space 0x%x%s"
    40105528  movi.n a10, -28         ; would have returned LFS_ERR_NOSPC

The faulting division exists only to PRINT the out-of-space message. esp_littlefs 1.14.1 leaves
`cfg.block_count = 0` on purpose (littlefs then reads the real count from the superblock into
`lfs->block_count`); the normal allocator path uses `lfs->block_count` correctly, only this
LFS_ERROR still reads `lfs->cfg->block_count`. Upstream littlefs fixed the message later.
So in this SDK, running out of space does not return an error - it panics.
(The struct is not corrupted, and concurrency is not the cause: esp_littlefs locks every VFS call.)

## Why the filesystem runs out

Partition `spiffs` 0xE0000 = 224 blocks of 4 KB.

| File | Size | Blocks |
|---|---|---|
| /cranks.bin (12 x 32,864 B + header) | ~394 KB | ~97 |
| /log.bin (full ring) | ~120 KB | ~30 |
| /crankmeta.bin (full) | up to ~49 KB | ~13 |
| superblock / dirs | | ~2 |

littlefs stores a file as a linked list of blocks, so writing at offset X rewrites every block from X
to the end of the file, and the old blocks stay allocated until the file is synced. saveCrank:

1. writes the record into the oldest slot (Store.cpp:519-522) -> rewrites (12 - slot) x 8 blocks;
2. then `writeHeader(kCrankFs, h)` at offset 0 (Store.cpp:531 -> :81-83) -> rewrites ALL ~97 blocks.

Peak need ~ 2 x 97 + 30 + 13 + 2 = ~239 blocks > 224. The Store.h sizing comment ("leaves comfortable
headroom") counted the crank file once, not twice. It only bites once the ring holds 12 waveforms and
the log and meta files are full - which is why cranks stored fine until late September and fail on
every crank now, on any firmware version. The flash hold lifting 5 s after Cranking (StorePolicy.h
kPostKeyHoldMs) lets Store.poll flush log rows (each rewrites log.bin from 0) during saveCrank, which
raises peak demand in exactly the 7-11 s window - an aggravator, not the cause.

Chris's bench board (10 waveforms, "432 KB used" at boot) is under the threshold; Luke's is over it.

## Fix (smallest correct)

A. **One file per waveform slot** (`/cr/00.bin` ... `/cr/11.bin`), each written whole (write `.tmp`,
   then rename). Drop the ring header; seq and order already come from the records (orderSlotsByAge).
   Peak extra space ~97 -> ~9 blocks; erases per save 60-190 -> ~9 (shorter saves also help the
   separate SAMPLES_LOST problem). This is the "D4" redesign saveCrank's comment already names.
   Migration in place: copy the last slot into its own file, truncate cranks.bin by one slot
   (truncation frees the tail, copies nothing), repeat downwards.

B. **A free-space guard, whatever else changes.** Before any Store write, require
   `LittleFS.totalBytes() - LittleFS.usedBytes() >= bytes the write rewrites + 8 blocks`, and refuse
   with a logged reason instead of writing. With this SDK an out-of-space write must never reach
   lfs_alloc. Apply it in saveCrank, writeRow and appendMeta.

Stopgap if A must wait: `kMaxCranksOnDisk = 9` (~73 blocks: 146 + 45 < 224 with margin) and truncate
the existing file at begin(), plus B.

Also worth doing, but they do NOT fix this crash: a Store mutex (F2), and cancelling a bulk transfer
on disconnect (F3, also seen in the field the same night).

Separate, not explained by this: every crank also carries CFlag SAMPLES_LOST (register FD2 / F6).

## Proving it

- Luke's board, USB console: `store`. Expected: 12 waveforms on flash, log near 10,000 rows, used
  space high enough that free < ~394 KB.
- Bench reproduction needs two small debug commands (none exist today): `store fill` (pad log.bin to
  the full ring, write 12 synthetic records) and `crank fake` (build a CrankRecord and call
  Store.saveCrank). On 0.29.1 `crank fake` should panic with EXCCAUSE 6 at PC 0x4010550A (read back
  with `crash`); with the fix it must save, or log a refusal, and never panic. Repeat ~20 times.
