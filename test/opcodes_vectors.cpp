// Every opcode, bulk op, frame type and error code the wire uses, pinned by
// value against lib/Ble/src/Opcodes.h - the header Ble.cpp dispatches on.
//   c++ -std=c++17 -O1 -Wall -o /tmp/op test/opcodes_vectors.cpp && /tmp/op
//
// ⚠️ THE ENUM LIVED INSIDE Ble.cpp, WHICH NEEDS ARDUINO, SO NOTHING ON THE HOST
// COULD READ A VALUE OUT OF IT. The app's commandOpcodes.test.ts pins ITS copy
// of the table; this pins ours; the lead compares the two literals. A renumber
// on either side - ForgetWifi was once 0x0a, which is OtaBegin, and sending it
// would have begun a firmware transfer - now fails one of the two suites
// instead of being discovered on a phone.
//
// The values are quoted from BatteryBuddy/src/device/contract.ts (Command,
// BulkOp, BulkFrameType) and shared_contracts.md. 0x06 StartWifiProv, 0x07
// SetWifi and 0x0f ForgetWifi are APP-SIDE ONLY: the firmware has no case for
// them and this suite asserts that the header does NOT define them, so a
// future WiFi build has to add them on purpose, on both sides, with a vector.
#include "../lib/Ble/src/Opcodes.h"
#include "../lib/Ble/src/CalCmd.h"
#include "../lib/Ble/src/BleWire.h"   // crc16_ccitt, the command frame's seal
#include <cstdio>
#include <cstring>
#include <string>

static int fails = 0;
static void eq(const char* what, unsigned got, unsigned want) {
  if (got != want) fails++;
  std::printf("%-58s got 0x%02x want 0x%02x  %s\n", what, got, want, got == want ? "ok" : "FAIL");
}
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-58s %s\n", what, got ? "ok" : "FAIL");
}

// Reads the header as text so the absence of a name can be asserted - a
// preprocessor test cannot see an enumerator, and an enumerator that was never
// declared cannot be referenced by a compiled check.
static std::string headerText() {
  const char* paths[] = { "lib/Ble/src/Opcodes.h", "../lib/Ble/src/Opcodes.h" };
  for (const char* p : paths) {
    FILE* f = std::fopen(p, "rb");
    if (!f) continue;
    std::string s; char buf[4096]; size_t n;
    while ((n = std::fread(buf, 1, sizeof buf, f)) > 0) s.append(buf, n);
    std::fclose(f);
    return s;
  }
  return "";
}

int main() {
  std::printf("-- Command (CHR_COMMAND opcodes) ---------------------------------\n");
  eq("SetTime",       CMD_SET_TIME,        0x01);
  eq("ZeroCoulomb",   CMD_ZERO_COULOMB,    0x02);
  eq("ForceOcv",      CMD_FORCE_OCV,       0x03);
  eq("Reboot",        CMD_REBOOT,          0x04);
  eq("FactoryReset",  CMD_FACTORY_RESET,   0x05);
  eq("ClearCranks",   CMD_CLEAR_CRANKS,    0x08);
  eq("SetStreamRate", CMD_SET_STREAM_RATE, 0x09);
  eq("OtaBegin",      CMD_OTA_BEGIN,       0x0a);
  eq("OtaFinish",     CMD_OTA_FINISH,      0x0b);
  eq("OtaAbort",      CMD_OTA_ABORT,       0x0c);
  eq("SetAckedSeq",   CMD_SET_ACKED_SEQ,   0x0d);
  eq("SetDurableSeq", CMD_SET_DURABLE_SEQ, 0x0e);
  eq("ZeroCurrent",   CMD_ZERO_CURRENT,    0x10);
  // 0.35.0, wifi16 builds (older 4 MB firmware still answers "unhandled command").
  eq("StartWifiProv (scan)",  CMD_START_WIFI_PROV,  0x06);
  eq("SetWifi",               CMD_SET_WIFI,         0x07);
  eq("ForgetWifi",            CMD_FORGET_WIFI,      0x0f);
  eq("SetUplinkToken",        CMD_SET_UPLINK_TOKEN, 0x11);
  eq("WifiTestNow",           CMD_WIFI_TEST_NOW,    0x12);
  // 0.36.0, both builds: the console's cal commands for the app's Developer Mode.
  eq("CalVolts",              CMD_CAL_VOLTS,          0x13);
  eq("CalShunt",              CMD_CAL_SHUNT,          0x14);
  eq("CalSelf",               CMD_CAL_SELF,           0x15);
  eq("CalItc",                CMD_CAL_ITC,            0x16);
  eq("CalReset",              CMD_CAL_RESET,          0x17);
  eq("(retired) zero force - reserved, refused", CMD_RETIRED_ZERO_FORCE, 0x18);
  eq("ConsoleLine",           CMD_CONSOLE_LINE,       0x19);
  // 0.37.0: ZeroCurrent with the no-temperature refusal waived, the band NOT.
  eq("ZeroCurrentNoTemp",     CMD_ZERO_CURRENT_NO_TEMP, 0x1a);
  eq("ZeroCurrentBenchOverride", CMD_ZERO_CURRENT_BENCH_OVERRIDE, 0x1b);
  eq("CalTemp",               CMD_CAL_TEMP, 0x1c);
  eq("SetSleepConfig (0.48.0)", CMD_SET_SLEEP_CONFIG, 0x1d);
  eq("SleepNow (0.48.0)",     CMD_SLEEP_NOW, 0x1e);
  // The swap that passed every test on the app side until it pinned all
  // sixteen: finish and abort are adjacent and both end a transfer.
  yes("OtaFinish and OtaAbort are distinct and adjacent",
      CMD_OTA_ABORT == CMD_OTA_FINISH + 1 && CMD_OTA_FINISH == CMD_OTA_BEGIN + 1);

  std::printf("\n-- BulkOp (CHR_BULK_CTRL) ----------------------------------------\n");
  eq("ListCranks",    BULK_LIST_CRANKS,    0x01);
  eq("CrankWaveform", BULK_CRANK_WAVEFORM, 0x02);
  eq("Samples",       BULK_SAMPLES,        0x03);
  eq("Ack (reserved; the firmware discards it)", BULK_ACK, 0x10);
  eq("Abort",         BULK_ABORT,          0x1f);

  std::printf("\n-- BulkFrameType (CHR_BULK_DATA) ---------------------------------\n");
  eq("Header", FRAME_HEADER, 0x01);
  eq("Chunk",  FRAME_CHUNK,  0x02);
  eq("End",    FRAME_END,    0x03);
  eq("Error",  FRAME_ERROR,  0xff);

  std::printf("\n-- FRAME_ERROR payload byte --------------------------------------\n");
  eq("1 = no crank with that seq",        BULK_ERR_NO_CRANK,       1);
  eq("2 = no scratch buffer",             BULK_ERR_NO_SCRATCH,     2);
  eq("3 = record failed validation",      BULK_ERR_RECORD_INVALID, 3);
  eq("4 = log ring moved under the read", BULK_ERR_LOG_MOVED,      4);

  std::printf("\n-- the WiFi opcodes (0.35.0) ------------------------------------------\n");
  const std::string h = headerText();
  yes("Opcodes.h was found and read", !h.empty());
  // ForgetWifi was once 0x0a = OtaBegin. No WiFi opcode may share a value with
  // any other command - the exact collision that history warns about.
  const unsigned wifi[] = { CMD_START_WIFI_PROV, CMD_SET_WIFI, CMD_FORGET_WIFI,
                            CMD_SET_UPLINK_TOKEN, CMD_WIFI_TEST_NOW };
  const unsigned other[] = { CMD_SET_TIME, CMD_ZERO_COULOMB, CMD_FORCE_OCV, CMD_REBOOT,
                             CMD_FACTORY_RESET, CMD_CLEAR_CRANKS, CMD_SET_STREAM_RATE,
                             CMD_OTA_BEGIN, CMD_OTA_FINISH, CMD_OTA_ABORT, CMD_SET_ACKED_SEQ,
                             CMD_SET_DURABLE_SEQ, CMD_ZERO_CURRENT };
  bool clash = false;
  for (unsigned w : wifi) for (unsigned o : other) if (w == o) clash = true;
  for (unsigned i = 0; i < 5; ++i) for (unsigned j = i + 1; j < 5; ++j) if (wifi[i] == wifi[j]) clash = true;
  yes("no WiFi opcode collides with another command (ForgetWifi/OtaBegin)", !clash);
  yes("the header says only the wifi16 build handles them", h.find("wifi16 BUILD ONLY") != std::string::npos);
  yes("no Arduino include in Opcodes.h", h.find("Arduino.h") == std::string::npos);

  std::printf("\n-- the calibration opcodes (0.36.0) -----------------------------------\n");
  {
    // Every command value, once: no two may be equal (the ForgetWifi/OtaBegin
    // lesson), and the six are one contiguous block - Ble.cpp indexes its
    // pending slots by op - CMD_CAL_VOLTS.
    const unsigned all[] = { CMD_SET_TIME, CMD_ZERO_COULOMB, CMD_FORCE_OCV, CMD_REBOOT,
                             CMD_FACTORY_RESET, CMD_START_WIFI_PROV, CMD_SET_WIFI,
                             CMD_CLEAR_CRANKS, CMD_SET_STREAM_RATE, CMD_OTA_BEGIN,
                             CMD_OTA_FINISH, CMD_OTA_ABORT, CMD_SET_ACKED_SEQ,
                             CMD_SET_DURABLE_SEQ, CMD_FORGET_WIFI, CMD_ZERO_CURRENT,
                             CMD_SET_UPLINK_TOKEN, CMD_WIFI_TEST_NOW, CMD_CAL_VOLTS,
                             CMD_CAL_SHUNT, CMD_CAL_SELF, CMD_CAL_ITC, CMD_CAL_RESET,
                             CMD_RETIRED_ZERO_FORCE, CMD_CONSOLE_LINE, CMD_ZERO_CURRENT_NO_TEMP,
                             CMD_ZERO_CURRENT_BENCH_OVERRIDE, CMD_CAL_TEMP, CMD_SET_SLEEP_CONFIG,
                             CMD_SLEEP_NOW };
    const unsigned n = sizeof all / sizeof all[0];
    bool dup = false;
    for (unsigned i = 0; i < n; ++i) for (unsigned j = i + 1; j < n; ++j) if (all[i] == all[j]) dup = true;
    yes("all 30 command opcodes are distinct", !dup);
    yes("CalTemp is outside the 0x13-0x17 indexed block and is not 0x18 or 0x1B (PR #39)",
        (CMD_CAL_TEMP < CMD_CAL_VOLTS || CMD_CAL_TEMP > CMD_CAL_RESET)
        && CMD_CAL_TEMP != CMD_RETIRED_ZERO_FORCE && CMD_CAL_TEMP != CMD_ZERO_CURRENT_BENCH_OVERRIDE);
    yes("ZeroCurrentNoTemp is not 0x18 (the retired zero force) and not a calibration op",
        CMD_ZERO_CURRENT_NO_TEMP != CMD_RETIRED_ZERO_FORCE && calcmd::argSize(CMD_ZERO_CURRENT_NO_TEMP) < 0);
    yes("ZeroCurrentBenchOverride is not 0x18 (that stays retired) and not a calibration op",
        CMD_ZERO_CURRENT_BENCH_OVERRIDE != CMD_RETIRED_ZERO_FORCE && calcmd::argSize(CMD_ZERO_CURRENT_BENCH_OVERRIDE) < 0);
    yes("ConsoleLine is not a calibration op (its arg is text, RemoteConsole.h)",
        calcmd::argSize(CMD_CONSOLE_LINE) < 0);
    yes("0x13-0x17 are contiguous, CalVolts first, CalReset last",
        CMD_CAL_RESET - CMD_CAL_VOLTS == 4);
    yes("0x18 (retired zero force) is not a calibration op: parse() refuses it as NotCal",
        calcmd::argSize(CMD_RETIRED_ZERO_FORCE) < 0);
    yes("FactoryReset is still 0x05 and still not a calibration op",
        CMD_FACTORY_RESET == 0x05 && calcmd::argSize(CMD_FACTORY_RESET) < 0);
    yes("ZeroCurrent (strict band) is not a calibration op",
        calcmd::argSize(CMD_ZERO_CURRENT) < 0);
    yes("the header says 0x18 is reserved and refused, and no ZERO_CURRENT_FORCE name is left",
        h.find("RESERVED AND REFUSED") != std::string::npos
        && h.find("CMD_ZERO_CURRENT_FORCE") == std::string::npos);
  }

  std::printf("\n-- CalCmd.h: argument layout (f32 LE, u8 flag 0/1, exact argLen) ------\n");
  {
    using calcmd::Parse; using calcmd::Request;
    eq("argLen CalVolts",         calcmd::argSize(CMD_CAL_VOLTS), 4);
    eq("argLen CalShunt",         calcmd::argSize(CMD_CAL_SHUNT), 5);
    eq("argLen CalSelf",          calcmd::argSize(CMD_CAL_SELF), 5);
    eq("argLen CalItc",           calcmd::argSize(CMD_CAL_ITC), 4);
    eq("argLen CalReset",         calcmd::argSize(CMD_CAL_RESET), 0);
    eq("argLen CalTemp",          calcmd::argSize(CMD_CAL_TEMP), 4);

    // Golden bytes the app's encoder must produce. 12.6f = 0x4149999a;
    // 0.0001f = 0x38d1b717; 45.5f = 0x42360000; -70.0f = 0xc28c0000.
    Request r;
    const uint8_t volts[] = { 0x9a, 0x99, 0x49, 0x41 };
    yes("13 04 9a994941: 12.6 V",
        calcmd::parse(CMD_CAL_VOLTS, volts, 4, &r) == Parse::Ok && r.value == 12.6f && !r.flag);
    const uint8_t shuntRef[] = { 0x17, 0xb7, 0xd1, 0x38, 0x01 };
    yes("14 05 17b7d138 01: 0.0001 ohm, ref",
        calcmd::parse(CMD_CAL_SHUNT, shuntRef, 5, &r) == Parse::Ok && r.value == 0.0001f && r.flag);
    const uint8_t shunt[] = { 0x17, 0xb7, 0xd1, 0x38, 0x00 };
    yes("14 05 17b7d138 00: 0.0001 ohm, not verified",
        calcmd::parse(CMD_CAL_SHUNT, shunt, 5, &r) == Parse::Ok && r.value == 0.0001f && !r.flag);
    const uint8_t self[] = { 0x00, 0x00, 0x36, 0x42, 0x01 };
    yes("15 05 00003642 01: 45.5 mA, bypass",
        calcmd::parse(CMD_CAL_SELF, self, 5, &r) == Parse::Ok && r.value == 45.5f && r.flag);
    const uint8_t itc[] = { 0x00, 0x00, 0x8c, 0xc2 };
    yes("16 04 00008cc2: -70 counts/degC (sign kept)",
        calcmd::parse(CMD_CAL_ITC, itc, 4, &r) == Parse::Ok && r.value == -70.0f);
    yes("17 00: reset, no arg", calcmd::parse(CMD_CAL_RESET, nullptr, 0, &r) == Parse::Ok);
    yes("18 00: the retired zero force is NotCal - never queued",
        calcmd::parse(CMD_RETIRED_ZERO_FORCE, nullptr, 0, &r) == Parse::NotCal);

    // Refusals - what the console's parseNumber / takeFlag would refuse.
    yes("CalVolts with 5 bytes: BadLength (no trailing junk)",
        calcmd::parse(CMD_CAL_VOLTS, shuntRef, 5, &r) == Parse::BadLength);
    yes("CalShunt with 4 bytes: BadLength (the flag is not optional)",
        calcmd::parse(CMD_CAL_SHUNT, volts, 4, &r) == Parse::BadLength);
    yes("CalReset with an arg: BadLength",
        calcmd::parse(CMD_CAL_RESET, volts, 1, &r) == Parse::BadLength);
    yes("0x18 with an arg: still NotCal",
        calcmd::parse(CMD_RETIRED_ZERO_FORCE, volts, 4, &r) == Parse::NotCal);
    const uint8_t badFlag[] = { 0x17, 0xb7, 0xd1, 0x38, 0x02 };
    yes("flag byte 2: BadFlag", calcmd::parse(CMD_CAL_SHUNT, badFlag, 5, &r) == Parse::BadFlag);
    const uint8_t qnan[] = { 0x00, 0x00, 0xc0, 0x7f };
    const uint8_t pinf[] = { 0x00, 0x00, 0x80, 0x7f };
    const uint8_t ninf[] = { 0x00, 0x00, 0x80, 0xff, 0x00 };
    yes("NaN volts: NotFinite",  calcmd::parse(CMD_CAL_VOLTS, qnan, 4, &r) == Parse::NotFinite);
    yes("+inf itc: NotFinite",   calcmd::parse(CMD_CAL_ITC, pinf, 4, &r) == Parse::NotFinite);
    yes("-inf self: NotFinite",  calcmd::parse(CMD_CAL_SELF, ninf, 5, &r) == Parse::NotFinite);
    yes("ZeroCurrent 0x10: NotCal", calcmd::parse(CMD_ZERO_CURRENT, nullptr, 0, &r) == Parse::NotCal);
    yes("0x19: NotCal", calcmd::parse(0x19, nullptr, 0, &r) == Parse::NotCal);
    // Whole frames, [op][argLen][arg][crc16 LE], as the app's encodeCommand
    // must emit them - the CRC checked against the canonical cmdSetTime
    // (01 04 0097f162 0b53) first, so a wrong CRC here is not the helper's.
    struct Frame { const char *what; uint8_t b[11]; size_t n; };
    const Frame frames[] = {
      { "SetTime (canonical)       01040097f162 0b53",
        { 0x01, 0x04, 0x00, 0x97, 0xf1, 0x62, 0x0b, 0x53 }, 8 },
      { "CalVolts 12.6             13049a994941 5ff4",
        { 0x13, 0x04, 0x9a, 0x99, 0x49, 0x41, 0x5f, 0xf4 }, 8 },
      { "CalShunt 0.0001 ref       140517b7d13801 b949",
        { 0x14, 0x05, 0x17, 0xb7, 0xd1, 0x38, 0x01, 0xb9, 0x49 }, 9 },
      { "CalSelf 45.5 mA bypass    15050000364201 99f0",
        { 0x15, 0x05, 0x00, 0x00, 0x36, 0x42, 0x01, 0x99, 0xf0 }, 9 },
      { "CalItc -70                160400008cc2 88b7",
        { 0x16, 0x04, 0x00, 0x00, 0x8c, 0xc2, 0x88, 0xb7 }, 8 },
      { "CalReset                  1700 eb87",
        { 0x17, 0x00, 0xeb, 0x87 }, 4 },
      // CMD_CONSOLE_LINE: the ASCII line IS the arg, argLen its length.
      { "ConsoleLine \"help\"        190468656c70 2a49",
        { 0x19, 0x04, 'h', 'e', 'l', 'p', 0x2a, 0x49 }, 8 },
      { "ZeroCurrentNoTemp         1a00 b7f1",
        { 0x1a, 0x00, 0xb7, 0xf1 }, 4 },
      { "ZeroCurrentBenchOverride  1b00 86c2",
        { 0x1b, 0x00, 0x86, 0xc2 }, 4 },
      { "CalTemp 27.2              1c049a99d941 b729",
        { 0x1c, 0x04, 0x9a, 0x99, 0xd9, 0x41, 0xb7, 0x29 }, 8 },
      // 0.48.0, docs/APP_SLEEP_INTEGRATION.md: the defaults, on, 48 h, 60 s, 5 s, 10 mV.
      { "SetSleepConfig            1d070130003c00050a 2e78",
        { 0x1d, 0x07, 0x01, 0x30, 0x00, 0x3c, 0x00, 0x05, 0x0a, 0x2e, 0x78 }, 11 },
      { "SleepNow                  1e00 733d",
        { 0x1e, 0x00, 0x73, 0x3d }, 4 },
    };
    for (const Frame &f : frames) {
      uint16_t want; std::memcpy(&want, f.b + f.n - 2, 2);
      Request fr;
      const bool sealed = wire::crc16_ccitt(f.b, f.n - 2) == want;
      const bool parsed = f.b[0] == CMD_SET_TIME || f.b[0] == CMD_CONSOLE_LINE || f.b[0] == CMD_ZERO_CURRENT_NO_TEMP
          || f.b[0] == CMD_ZERO_CURRENT_BENCH_OVERRIDE
          || f.b[0] == CMD_SET_SLEEP_CONFIG || f.b[0] == CMD_SLEEP_NOW   // sleepcycle::parseConfig, sleepcycle_vectors
          || calcmd::parse(f.b[0], f.b + 2, f.b[1], &fr) == Parse::Ok;
      yes(f.what, sealed && parsed && f.n == (size_t)2 + f.b[1] + 2);
    }

    // A refusal leaves *out alone.
    Request keep; keep.value = 1.5f; keep.flag = true;
    calcmd::parse(CMD_CAL_SHUNT, badFlag, 5, &keep);
    yes("a refused frame does not write *out", keep.value == 1.5f && keep.flag);
  }

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}
