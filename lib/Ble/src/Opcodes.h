// The opcodes of the BLE contract, in one Arduino-free header.
//
// ⚠️ THESE WERE THREE ANONYMOUS ENUMS INSIDE Ble.cpp, A FILE THE HOST CANNOT
// COMPILE, so the only thing pinning a value was the app's own copy of the
// table - and the app pinned seven of sixteen. test/opcodes_vectors.cpp now
// asserts every value here; the app's commandOpcodes.test.ts asserts every
// value there; the two literals are compared at integration. The values are
// quoted from BatteryBuddy/src/device/contract.ts (Command, BulkOp,
// BulkFrameType), which calls itself the normative spec.
//
// ⚠️ ForgetWifi WAS ONCE 0x0a, WHICH IS OtaBegin. Nothing sent it, but an app
// that had would have started a firmware transfer with whatever followed read
// as its size and CRC. That is the failure a renumber produces, and why every
// value is pinned rather than counted.
//
//   g++ -std=gnu++11 -fsyntax-only -I lib/Ble/src -x c++ - <<< '#include "Opcodes.h"'

#pragma once
#include <stdint.h>

// ---- CHR_COMMAND opcodes (contract.ts Command) -----------------------------
// A command frame is [opcode u8][argLen u8][arg...][crc16 u16].
enum : uint8_t {
  CMD_SET_TIME        = 0x01,   // u32 epoch: the phone's time NOW
  CMD_ZERO_COULOMB    = 0x02,   // u16 soc_permille: anchor the counter AT this SOC
  CMD_FORCE_OCV       = 0x03,
  CMD_REBOOT          = 0x04,
  // Declared, logged, NOT implemented (lead amendment A09). The case exists so
  // a declared opcode is distinguishable from an unknown byte in the log;
  // socstore::clear() stays uncalled. Wiring it is a product decision recorded
  // in the app repo's OPEN_WORK.md, not a firmware edit.
  CMD_FACTORY_RESET   = 0x05,
  // 0x06 StartWifiProv and 0x07 SetWifi exist on the app side only. This
  // firmware has no WiFi (it does not fit the 1.5 MB app slot - CLAUDE.md) and
  // deliberately defines no name for either byte: they fall to "unhandled
  // command" in the dispatch, which is the honest answer.
  CMD_CLEAR_CRANKS    = 0x08,
  CMD_SET_STREAM_RATE = 0x09,   // u16 ms; 0 stops the telemetry stream
  // OTA control. The IMAGE travels on CHR_OTA_DATA; only begin/finish/abort
  // come through here, so they inherit the command frame's CRC seal - which
  // matters most for BEGIN, whose length and checksum decide how the whole
  // transfer is validated.
  CMD_OTA_BEGIN       = 0x0A,   // u32 total, u32 crc32
  CMD_OTA_FINISH      = 0x0B,
  CMD_OTA_ABORT       = 0x0C,
  // The phone telling the device how far its data has actually got. See
  // Store::setDurableSeq - the device cannot see the cloud, so it is told.
  CMD_SET_ACKED_SEQ   = 0x0D,   // u32 seq: the phone has received up to here
  CMD_SET_DURABLE_SEQ = 0x0E,   // u32 seq: the cloud has it; waveforms may be reused
  // 0x0F is ForgetWifi on the app side and is deliberately not handled here.
  CMD_ZERO_CURRENT    = 0x10,
};

// ---- CHR_BULK_CTRL request ops (contract.ts BulkOp) -------------------------
// A bulk request is [op u8][u32 args...][crc16 u16] with NO length byte -
// unlike a command frame. Samples carries TWO args: sinceEpoch, untilEpoch.
enum : uint8_t {
  BULK_LIST_CRANKS    = 0x01,   // u32 sinceSeq: records with seq > sinceSeq, oldest first
  BULK_CRANK_WAVEFORM = 0x02,   // u32 seq
  BULK_SAMPLES        = 0x03,   // u32 sinceEpoch, u32 untilEpoch (0 = open)
  // Reserved. The firmware DISCARDS it - the sender paces itself with
  // delay(12) per frame and the app's End-frame gap check is the integrity
  // net. The app stopped sending it in build 38; the value stays so no future
  // op can be given it by accident.
  BULK_ACK            = 0x10,
  BULK_ABORT          = 0x1f,
};

// ---- CHR_BULK_DATA frame types (contract.ts BulkFrameType) ------------------
// A frame is [type u8][xferId u16][chunk u16][total u16][len u8][payload][crc16].
enum : uint8_t {
  FRAME_HEADER = 0x01,
  FRAME_CHUNK  = 0x02,
  FRAME_END    = 0x03,
  FRAME_ERROR  = 0xff,   // one payload byte: a BULK_ERR_* code below
};

// ---- FRAME_ERROR payload codes ----------------------------------------------
// Each is a refusal the app renders by name (bleTransport.ts), not a failure
// of the link; the app does not retry 1-3 and retries 4 exactly once.
enum : uint8_t {
  BULK_ERR_NO_CRANK       = 1,   // no record with that seq is on the device
  BULK_ERR_NO_SCRATCH     = 2,   // the 32.9 KB waveform scratch is held or unavailable
  BULK_ERR_RECORD_INVALID = 3,   // the record failed crankMetaSane(): torn or erased
  BULK_ERR_LOG_MOVED      = 4,   // the log ring overwrote a row under the transfer
};
