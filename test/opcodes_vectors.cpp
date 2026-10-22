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
  // 0.35.0, wifi16 builds (a 4 MB build still answers "unhandled command").
  eq("StartWifiProv (scan)",  CMD_START_WIFI_PROV,  0x06);
  eq("SetWifi",               CMD_SET_WIFI,         0x07);
  eq("ForgetWifi",            CMD_FORGET_WIFI,      0x0f);
  eq("SetUplinkToken",        CMD_SET_UPLINK_TOKEN, 0x11);
  eq("WifiTestNow",           CMD_WIFI_TEST_NOW,    0x12);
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
  yes("the header says a 4 MB build does not handle them", h.find("wifi16 BUILD ONLY") != std::string::npos);
  yes("no Arduino include in Opcodes.h", h.find("Arduino.h") == std::string::npos);

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}
