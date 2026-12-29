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
  // ⚠️ THE WIFI OPCODES ARE HANDLED BY THE wifi16 BUILD ONLY (0.35.0), the only
  // build since 0.42.0. Older 4 MB firmware still on a board answers "unhandled
  // command". The app sends them only when CHR_WIFI exists.
  CMD_START_WIFI_PROV = 0x06,   // no arg: scan; results on CHR_WIFI_SCAN
  CMD_SET_WIFI        = 0x07,   // u8 ssidLen, ssid, u8 pskLen, psk (wifipol::parseSetWifi)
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
  CMD_FORGET_WIFI     = 0x0F,   // no arg: erase SSID, password and token; radio off (wifi16)
  CMD_ZERO_CURRENT    = 0x10,
  // 0.35.0, wifi16 builds. The token is minted by the app's device-uplink-token
  // edge function for (owner, device) and only its SHA-256 is kept server side.
  CMD_SET_UPLINK_TOKEN = 0x11,  // 32 raw bytes
  CMD_WIFI_TEST_NOW    = 0x12,  // no arg: one attempt now, even with a phone connected
  // 0.36.0, both builds: the console's `cal` commands over BLE, for the
  // app's Developer Mode (bench bring-up with no serial cable). Each is QUEUED
  // by the callback and run by loopTask in servicePending(), like ZeroCurrent;
  // fire-and-forget, the app re-reads Config to learn whether it took. Floats
  // are IEEE-754 binary32 little-endian, as BleWire.h's put_f32 sends them;
  // flags are one byte, 0 or 1 - anything else, a wrong argLen, or a NaN/inf
  // refuses the frame (calcmd::parse, CalCmd.h).
  CMD_CAL_VOLTS        = 0x13,  // f32 applied volts               (`cal volts <V>`)
  CMD_CAL_SHUNT        = 0x14,  // f32 ohms, u8 ref                (`cal shunt <ohm> [--ref]`)
  CMD_CAL_SELF         = 0x15,  // f32 milliamps, u8 bypass        (`cal self <mA> [--bypass]`)
  CMD_CAL_ITC          = 0x16,  // f32 counts/degC                 (`cal itc <n>`)
  CMD_CAL_RESET        = 0x17,  // no arg                          (`cal reset`)
  // ⚠️ RESERVED AND REFUSED - `zero force` IS NOT REACHABLE OVER BLE. A draft
  // of 0.36.0 gave it this opcode for Developer Mode; Chris removed it before
  // merge (2026-10-25): an app UI gate does not stop any other central in
  // range, and the console-only rule (Console.cpp) stands. Ble.cpp answers
  // 0x18 with a logged refusal and does nothing, like FactoryReset. The value
  // stays declared so no future command is ever given it - an app built
  // against the draft would otherwise send something new.
  CMD_RETIRED_ZERO_FORCE = 0x18,  // never handled                ('zero force' is console-only)
  // 0.36.0, both builds: one console line, as typed at the serial prompt -
  // 1-127 printable ASCII bytes, no length byte beyond argLen, no CR/LF. Run
  // by loopTask through Console's own dispatch; the reply comes back on
  // CHR_CONSOLE_OUT (b0a7000e). `crash erase`, `zero force` and the bulk
  // exports are refused, never run (RemoteConsole.h).
  CMD_CONSOLE_LINE       = 0x19,  // ASCII line                   (any console command)
  // 0.37.0, both builds: ZeroCurrent (0x10) with ONE refusal waived - the
  // missing board temperature - for a board whose sensor is absent or not
  // answering. Stored unstamped with ZERO_FORCED set (Config byte 28 bit 4,
  // T0 byte 29 = 0x80), as `zero force` does for that case. THE OFFSET BAND
  // IS NOT WAIVED: a zero outside it is refused exactly as by 0x10, so this
  // cannot do what the retired 0x18 did (calpol::ZeroMode::AllowNoTemp).
  CMD_ZERO_CURRENT_NO_TEMP = 0x1A,  // no arg
  // ⚠️ 0.38.0, both builds, BLE ONLY, for the app's Developer Mode: the
  // current zero with EVERY plausibility check waived - the offset band
  // (ZeroGuard kMaxPlausibleZeroCounts), the forced ceiling
  // (kForceCeilingCounts) and the temperature. Literally any reading is
  // stored, flagged ZERO_FORCED (calpol::ZeroMode::BenchOverride). It is for a
  // board with NO SHUNT INSTALLED, where AIN0 floats near the ADC rail and no
  // check means anything; the zero it stores is bogus until a shunt is fitted
  // and the board zeroed again. Chris's decision, 2026-10-26, made knowing why
  // 0x18 was retired. THIS IS NOT 0x18: that stays retired and refused, and
  // `zero force` stays console-only. This is a new, wider opcode for a
  // narrower case.
  CMD_ZERO_CURRENT_BENCH_OVERRIDE = 0x1B,  // no arg
  // 0.39.0, both builds: `cal temp <degC>` - fit the board-temperature offset
  // (Calib.tempOffsetC()) against a reference thermometer. f32 applied degC,
  // no flag, refused by CalCmd.h like 0x13-0x17. ⚠️ NOT PART OF THE 0x13-0x17
  // BLOCK: Ble.cpp indexes those by `op - CMD_CAL_VOLTS` (kCalSlots), and the
  // next value after them, 0x18, is retired for ever (the BLE `zero force`,
  // removed before 0.36.0 merged; PR #39 records why it stays so; 0x1B is
  // #39's ZeroCurrentBenchOverride). This one
  // has its own queued slot in Ble.cpp.
  CMD_CAL_TEMP             = 0x1C,  // f32 applied degC               (`cal temp <degC>`)
  // 0.48.0: the automatic sleep cycle (src/SleepCycle.h, docs/
  // APP_SLEEP_INTEGRATION.md). Send them only to a board that has CHR_SLEEP
  // (b0a7000f). Queued, run by loopTask; the app re-reads CHR_SLEEP to learn
  // whether the settings took.
  CMD_SET_SLEEP_CONFIG     = 0x1D,  // u8 enable, u16 afterH, u16 periodS, u8 windowS, u8 deltaMv
  CMD_SLEEP_NOW            = 0x1E,  // no arg: start sleeping now, if the car is parked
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
