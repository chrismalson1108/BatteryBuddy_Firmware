// The crash report - the breadcrumbs the watchdog ISR stamps, the boot-time
// decision that turns them into DeviceInfo bytes 16-29, and the enum values the
// app copies - pinned on a host.
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/crashreport_vectors.cpp -o /tmp/cr && /tmp/cr
//
// ⚠️ THE ENUM VALUES ARE PINNED ONE BY ONE, BECAUSE THE APP COPIES THEM. A
// renumbered LoopPhase compiles on both sides and the phone names the wrong
// step of loop() for every death from then on - the diagnostic saying
// "StatusLed" when the board died in Store.poll. Renumbering must break this.
//
// ⚠️ THE GOLDEN HEX BELOW IS GENERATED HERE AND COPIED TO THE APP, not the
// other way round: this is the first firmware to populate bytes 16-29, so there
// is no app literal yet. Every field of it is also unpacked and asserted
// individually, so the literal is checked against the layout table rather than
// against itself. The app lane pins the identical string in
// __tests__/fixtures/firmware_vectors.json; the lead compares the two.
#include "../src/CrashReport.h"
#include "../lib/Ble/src/BleWire.h"
#include <cstdio>
#include <cstring>
#include <string>

// ⚠️ THE TWO BLE PHASE BYTES ARE SIMULATED HERE. CrashReport.cpp defines the
// swap setters over the RTC crumbs on the board; this suite defines them over a
// local Crumbs so the RAII scopes can be driven through the cross-core
// interleaving that a single shared byte got wrong (see "two BLE bytes" below).
static crash::Crumbs g_sim = {};
uint8_t crash::blePhaseSwap(uint8_t p)       { const uint8_t prev = g_sim.blePhase;       g_sim.blePhase = p;       return prev; }
uint8_t crash::bleNotifyPhaseSwap(uint8_t p) { const uint8_t prev = g_sim.bleNotifyPhase; g_sim.bleNotifyPhase = p; return prev; }

static int fails = 0;
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-74s %s\n", what, got ? "ok" : "FAIL");
}
static void eq(const char* what, long got, long want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-74s got %ld want %ld %s\n", what, got, want, ok ? "ok" : "FAIL");
}
static std::string hex(const uint8_t* b, size_t n) {
  std::string s; char t[3];
  for (size_t i = 0; i < n; ++i) { std::snprintf(t, sizeof t, "%02x", b[i]); s += t; }
  return s;
}
static void hexeq(const char* what, const std::string& got, const char* want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-74s %s\n", what, ok ? "ok" : "FAIL");
  if (!ok) std::printf("    got  %s\n    want %s\n", got.c_str(), want);
}

// ---- the goldens ------------------------------------------------------------
// deviceInfoFlash from wire_vectors.cpp / firmware_vectors.json: bytes 16-29
// zero, which is what every firmware before 0.28 sends.
static const char* kDeviceInfoZeroReport =
  "0201001c0004441d645096ae420f080000000000000000000000000000000a2a";
// The same board, with a fully populated report in 16-29 (see the Crumbs below).
static const char* kDeviceInfoDeath =
  "0201001c0004441d645096ae420f0800068f040d020330210d406e0067005026";

int main() {
  using namespace crash;

  std::printf("-- the fixed layout --------------------------------------------------\n");
  eq("sizeof(Crumbs) == 32 (RTC_NOINIT: the layout must not drift between builds)", (long)sizeof(Crumbs), 32);
  eq("kReportBytes == 14 (DeviceInfo 16..29)", kReportBytes, 14);
  eq("kReportOffset == 16", kReportOffset, 16);
  yes("the two magics differ and neither is 0 or ~0",
      kDeathMagic != kLiveMagic && kDeathMagic != 0 && kLiveMagic != 0
      && kDeathMagic != 0xFFFFFFFFu && kLiveMagic != 0xFFFFFFFFu);

  std::printf("\n-- LoopPhase values (the app copies these) -----------------------------\n");
  eq("LP_Idle",         LP_Idle,         0);
  eq("LP_BlePoll",      LP_BlePoll,      1);
  eq("LP_BleAdvertise", LP_BleAdvertise, 2);
  eq("LP_BlePending",   LP_BlePending,   3);
  eq("LP_BleBulk",      LP_BleBulk,      4);
  eq("LP_BleTelemetry", LP_BleTelemetry, 5);
  eq("LP_Estimators",   LP_Estimators,   6);
  eq("LP_SocStore",     LP_SocStore,     7);
  eq("LP_Console",      LP_Console,      8);
  eq("LP_TempSense",    LP_TempSense,    9);
  eq("LP_Monitor",      LP_Monitor,      10);
  eq("LP_FlashHold",    LP_FlashHold,    11);
  eq("LP_StorePoll",    LP_StorePoll,    12);
  eq("LP_StatusLed",    LP_StatusLed,    13);
  eq("LP_OtaHealth",    LP_OtaHealth,    14);
  eq("LP_Yield",        LP_Yield,        15);
  eq("LP_Wifi (0.35.0)", LP_Wifi,         16);
  eq("kLoopPhaseCount", kLoopPhaseCount, 17);
  yes("every LoopPhase has a name and 16 has none",
      std::strcmp(loopPhaseName(LP_Idle), "Idle") == 0 && std::strcmp(loopPhaseName(LP_StorePoll), "StorePoll") == 0
      && std::strcmp(loopPhaseName(LP_Yield), "Yield") == 0 && std::strcmp(loopPhaseName(LP_Wifi), "Wifi") == 0 && std::strcmp(loopPhaseName(17), "?") == 0);

  std::printf("\n-- BlePhase values ------------------------------------------------------\n");
  eq("BP_None",            BP_None,            0);
  eq("BP_OnConnect",       BP_OnConnect,       1);
  eq("BP_OnDisconnect",    BP_OnDisconnect,    2);
  eq("BP_CommandWrite",    BP_CommandWrite,    3);
  eq("BP_CmdOtaBegin",     BP_CmdOtaBegin,     4);
  eq("BP_CmdOtaFinish",    BP_CmdOtaFinish,    5);
  eq("BP_ConfigWrite",     BP_ConfigWrite,     6);
  eq("BP_BulkCtrlWrite",   BP_BulkCtrlWrite,   7);
  eq("BP_OtaDataWrite",    BP_OtaDataWrite,    8);
  eq("BP_RawStateRead",    BP_RawStateRead,    9);
  eq("BP_OnStatus",        BP_OnStatus,        10);
  eq("BP_NotifyTelemetry", BP_NotifyTelemetry, 11);
  eq("BP_NotifyStatus",    BP_NotifyStatus,    12);
  eq("BP_NotifyBulk",      BP_NotifyBulk,      13);
  eq("BP_NotifyOta",       BP_NotifyOta,       14);
  eq("BP_NotifyWifi (0.35.0)", BP_NotifyWifi, 15);
  eq("BP_WifiRead (0.35.0)",   BP_WifiRead,   16);
  eq("BP_NotifyConsole (0.36.0)", BP_NotifyConsole, 17);
  eq("BP_StatusRead (0.47.0)", BP_StatusRead, 18);
  eq("kBlePhaseCount",     kBlePhaseCount,     19);
  yes("every BlePhase has a name and 19 has none",
      std::strcmp(blePhaseName(BP_None), "None") == 0 && std::strcmp(blePhaseName(BP_NotifyBulk), "NotifyBulk") == 0
      && std::strcmp(blePhaseName(BP_NotifyWifi), "NotifyWifi") == 0 && std::strcmp(blePhaseName(BP_WifiRead), "WifiRead") == 0
      && std::strcmp(blePhaseName(BP_NotifyConsole), "NotifyConsole") == 0
      && std::strcmp(blePhaseName(BP_StatusRead), "StatusRead") == 0
      && std::strcmp(blePhaseName(19), "?") == 0);

  std::printf("\n-- SamplerPhase values --------------------------------------------------\n");
  eq("SP_Top",         SP_Top,         0);
  eq("SP_Parked",      SP_Parked,      1);
  eq("SP_WaitDrdy",    SP_WaitDrdy,    2);
  eq("SP_Sample",      SP_Sample,      3);
  eq("SP_Accumulate",  SP_Accumulate,  4);
  eq("SP_FinishCrank", SP_FinishCrank, 5);
  eq("SP_CrankTemp",   SP_CrankTemp,   6);
  eq("SP_SaveCrank",   SP_SaveCrank,   7);
  eq("kSamplerPhaseCount", kSamplerPhaseCount, 8);
  yes("every SamplerPhase has a name and 8 has none",
      std::strcmp(samplerPhaseName(SP_Top), "Top") == 0 && std::strcmp(samplerPhaseName(SP_SaveCrank), "SaveCrank") == 0
      && std::strcmp(samplerPhaseName(8), "?") == 0);

  std::printf("\n-- report flag bits -----------------------------------------------------\n");
  eq("kFlagPresent (bit0)",        kFlagPresent,        0x01);
  eq("kFlagCoreSummaryOk (bit1)",  kFlagCoreSummaryOk,  0x02);
  eq("kFlagCrumbsValid (bit2)",    kFlagCrumbsValid,    0x04);
  eq("kFlagStarvedLoop (bit3)",    kFlagStarvedLoop,    0x08);
  eq("kFlagStarvedSampler (bit4)", kFlagStarvedSampler, 0x10);
  eq("kFlagStarvedIdle0 (bit5)",   kFlagStarvedIdle0,   0x20);
  eq("kFlagCoredumpStale (bit6)",  kFlagCoredumpStale,  0x40);
  eq("kFlagWasConnected (bit7)",   kFlagWasConnected,   0x80);
  eq("kStarvedLoop (crumb bit0)",    kStarvedLoop,    0x01);
  eq("kStarvedSampler (crumb bit1)", kStarvedSampler, 0x02);
  eq("kStarvedIdle0 (crumb bit2)",   kStarvedIdle0,   0x04);

  std::printf("\n-- reset reasons: numbering, names, which ones write a core dump -----------\n");
  eq("RR_TaskWdt == 6 (Status byte 28 numbering)", RR_TaskWdt, 6);
  eq("RR_Panic == 4", RR_Panic, 4);
  eq("RR_IntWdt == 5", RR_IntWdt, 5);
  eq("RR_Brownout == 9", RR_Brownout, 9);
  yes("names", std::strcmp(resetReasonName(6), "TASK_WDT") == 0 && std::strcmp(resetReasonName(1), "POWERON") == 0
      && std::strcmp(resetReasonName(9), "BROWNOUT") == 0 && std::strcmp(resetReasonName(0), "UNKNOWN") == 0
      && std::strcmp(resetReasonName(11), "?") == 0);
  // The panic handler is the only writer of the dump. TASK_WDT aborts into it,
  // INT_WDT is a pseudo-exception through it, PANIC is it. Brownout resets via
  // esp_restart_noos; the RTC/other watchdogs, power-on, EXT, SW and deep sleep
  // never run it.
  const bool writes[11] = { false, false, false, false, true, true, true, false, false, false, false };
  for (int r = 0; r <= 10; ++r) {
    char what[80];
    std::snprintf(what, sizeof what, "resetWritesCoredump(%d %s) == %s", r, resetReasonName((uint8_t)r), writes[r] ? "true" : "false");
    yes(what, resetWritesCoredump((uint8_t)r) == writes[r]);
  }
  yes("...and an unknown code does not", !resetWritesCoredump(200));

  std::printf("\n-- starvedBits truth table (threshold 9000 ms) ----------------------------\n");
  eq("both fresh -> IDLE0 by elimination",                 starvedBits(31000, 30990, 30999, true),  kStarvedIdle0);
  eq("loop stale -> loop",                                 starvedBits(31000, 20000, 30999, true),  kStarvedLoop);
  eq("sampler stale and subscribed -> sampler",            starvedBits(31000, 30990, 20000, true),  kStarvedSampler);
  eq("both stale -> both bits, never IDLE0",               starvedBits(31000, 20000, 20000, true),  kStarvedLoop | kStarvedSampler);
  eq("sampler stale but NOT subscribed -> not blamed",     starvedBits(31000, 30990, 20000, false), kStarvedIdle0);
  eq("sampler never ran (fed 0, unsubscribed), loop stale", starvedBits(31000, 20000, 0, false),    kStarvedLoop);
  eq("exactly 9000 ms is NOT stale (strictly greater)",    starvedBits(31000, 22000, 30999, true),  kStarvedIdle0);
  eq("9001 ms is",                                         starvedBits(31000, 21999, 30999, true),  kStarvedLoop);
  // The wrap: fed 256 ms before the 32-bit millisecond counter wrapped, death 100 ms after.
  eq("wrap at 2^32: a 356 ms gap across the wrap is fresh", starvedBits(100, 0xFFFFFF00u, 50, true), kStarvedIdle0);
  eq("wrap at 2^32: a 10 s gap across the wrap is stale",   starvedBits(100, 0xFFFFD8F0u, 50, true), kStarvedLoop);
  eq("a custom threshold is honoured",                     starvedBits(31000, 30000, 30999, true, 500), kStarvedLoop);

  std::printf("\n-- deciseconds with the 0xFFFF / 0xFFFE sentinels ---------------------------\n");
  eq("unknown -> 0xFFFF",                        deciseconds(20000, 31000, false), 0xFFFF);
  eq("11.0 s -> 110",                            deciseconds(20000, 31000, true),  110);
  eq("0 ms -> 0",                                deciseconds(31000, 31000, true),  0);
  eq("99 ms -> 0 (truncated, not rounded)",      deciseconds(31000, 31099, true),  0);
  eq("6553.4 s -> 0xFFFE, the saturation value", deciseconds(0, 6553400, true),    0xFFFE);
  eq("6553.5 s saturates at 0xFFFE too",         deciseconds(0, 6553500, true),    0xFFFE);
  eq("a day saturates at 0xFFFE, never 0xFFFF",  deciseconds(0, 86400000, true),   0xFFFE);
  eq("wrap-safe",                                deciseconds(0xFFFFFF00u, 100, true), 3);

  std::printf("\n-- pack / unpack: every field at its byte -----------------------------------\n");
  {
    Report r = {};
    r.resetReason = 6; r.flags = 0x8F; r.loopPhase = 4; r.blePhase = 13; r.samplerPhase = 2; r.bulkOp = 3;
    r.excPc = 0x400d2130u; r.dsSinceConnect = 110; r.dsSinceBulk = 103;
    uint8_t b[kReportBytes];
    packDeathReport(b, r);
    eq("byte 16 resetReason", b[0], 6);
    eq("byte 17 flags",       b[1], 0x8F);
    eq("byte 18 loopPhase",   b[2], 4);
    eq("byte 19 blePhase",    b[3], 13);
    eq("byte 20 samplerPhase", b[4], 2);
    eq("byte 21 bulkOp",      b[5], 3);
    uint32_t pc; std::memcpy(&pc, b + 6, 4);
    eq("bytes 22-25 excPc, little-endian", (long)pc, 0x400d2130L);
    eq("byte 22 is the low byte", b[6], 0x30);
    eq("bytes 26-27 dsSinceConnect LE", b[10] | (b[11] << 8), 110);
    eq("bytes 28-29 dsSinceBulk LE",    b[12] | (b[13] << 8), 103);
    Report u = {};
    unpackDeathReport(b, &u);
    yes("round trip", u.resetReason == 6 && u.flags == 0x8F && u.loopPhase == 4 && u.blePhase == 13
        && u.samplerPhase == 2 && u.bulkOp == 3 && u.excPc == 0x400d2130u && u.dsSinceConnect == 110 && u.dsSinceBulk == 103);
    // The sentinels survive the trip.
    r.dsSinceConnect = 0xFFFF; r.dsSinceBulk = 0xFFFE; packDeathReport(b, r); unpackDeathReport(b, &u);
    yes("0xFFFF / 0xFFFE round trip", u.dsSinceConnect == 0xFFFF && u.dsSinceBulk == 0xFFFE);
  }

  std::printf("\n-- two BLE bytes: the Bluedroid callback's and loopTask's notify site -----------\n");
  {
    // ⚠️ WHY TWO BYTES. The GATT callbacks run on the Bluedroid host task (core
    // 0) and the notify() calls on loopTask (core 1), truly concurrently. With
    // ONE byte saved and restored by both, the interleaving loop-enter,
    // callback-enter, loop-exit, callback-exit leaves the byte holding the
    // loopTask value for ever: every later scope faithfully restores the stale
    // base, and the next TASK_WDT death anywhere is reported as "loopTask in
    // notify()" - a false confirmation of exactly the hypothesis the byte
    // exists to test. So each task owns a byte, and byte 19 of the wire is
    // derived from the two at boot.
    g_sim = Crumbs{};
    LoopNotifyScope* loop = new LoopNotifyScope(BP_NotifyTelemetry);   // loopTask enters notify
    BleScope*        cb   = new BleScope(BP_RawStateRead);             // a callback lands on core 0
    eq("during the overlap: callback byte = RawStateRead", g_sim.blePhase,       BP_RawStateRead);
    eq("during the overlap: notify byte = NotifyTelemetry", g_sim.bleNotifyPhase, BP_NotifyTelemetry);
    delete loop;                                                       // loopTask leaves first
    eq("loop left, callback still in: callback byte kept", g_sim.blePhase, BP_RawStateRead);
    eq("...and the notify byte is None", g_sim.bleNotifyPhase, BP_None);
    delete cb;
    yes("both bytes None after the overlap", g_sim.blePhase == BP_None && g_sim.bleNotifyPhase == BP_None);
    // The mirror order.
    cb = new BleScope(BP_BulkCtrlWrite); loop = new LoopNotifyScope(BP_NotifyStatus);
    delete cb; delete loop;
    yes("mirror order: both bytes None after the overlap", g_sim.blePhase == BP_None && g_sim.bleNotifyPhase == BP_None);
    // Same-task nesting still restores (notifyOtaStatus inside CommandCallbacks::onWrite).
    {
      BleScope outer(BP_CommandWrite);
      { BleScope inner(BP_NotifyOta); eq("nested on one task: inner phase", g_sim.blePhase, BP_NotifyOta); }
      eq("nested on one task: outer phase restored", g_sim.blePhase, BP_CommandWrite);
    }
    eq("nested on one task: None after both", g_sim.blePhase, BP_None);
    // The hazard the split removes, demonstrated on one byte: the same overlap
    // through two BleScopes leaves the loopTask value behind.
    BleScope* a = new BleScope(BP_NotifyTelemetry); BleScope* b = new BleScope(BP_RawStateRead);
    delete a; delete b;
    eq("the same overlap on ONE shared byte: stale NotifyTelemetry - why loopTask has its own", g_sim.blePhase, BP_NotifyTelemetry);
    g_sim = Crumbs{};

    // ⚠️ WHY onStatus HOLDS NO SCOPE (BP_OnStatus = 10 is reserved, never set).
    // BLECharacteristic::notify() calls onStatus() synchronously on the task
    // that called notify, and NotifyStatusCallbacks is installed on the
    // telemetry and bulk characteristics that loopTask notifies - so a
    // BleScope inside onStatus made loopTask a second writer of the HOST
    // task's byte, and the split above was not the whole fix. Driven here: the
    // bulk pump is inside its notify (its own byte, correct), a bulk-control
    // write lands on the host task, loopTask's onStatus opens a BleScope, the
    // host callback returns, loopTask's onStatus returns.
    {
      LoopNotifyScope* pump   = new LoopNotifyScope(BP_NotifyBulk);   // loopTask, in sendBulkFrame's notify
      BleScope*        host   = new BleScope(BP_BulkCtrlWrite);       // the host task's callback enters
      BleScope*        status = new BleScope(BP_OnStatus);            // loopTask's onStatus, had it a scope
      delete host;                                                    // host callback returns -> restores None
      delete status;                                                  // loopTask's onStatus returns -> restores BulkCtrlWrite
      delete pump;
      eq("a BleScope in onStatus (loop side): host byte stale at BulkCtrlWrite after the overlap", g_sim.blePhase, BP_BulkCtrlWrite);
      eq("...loopTask's own byte is None, as it should be", g_sim.bleNotifyPhase, BP_None);
      // The consequence: a later TASK_WDT death with loopTask FED (sampler or
      // IDLE0 starved) publishes byte 19 = a callback that was not running.
      Crumbs later = {};
      later.magic = kDeathMagic; later.loopFedMs = 30995; later.samplerFedMs = 20000; later.lastConnectMs = 20000;
      later.deathMs = 31000; later.loopPhase = LP_StorePoll; later.blePhase = g_sim.blePhase; later.bleNotifyPhase = BP_None;
      later.connected = 1; later.starved = starvedBits(later.deathMs, later.loopFedMs, later.samplerFedMs, true);
      eq("...and a later death with loopTask fed would publish BulkCtrlWrite: the host task was idle",
         buildReport(RR_TaskWdt, later, false, false, 0).blePhase, BP_BulkCtrlWrite);
      // The mirror order leaves OnStatus itself behind.
      g_sim = Crumbs{};
      status = new BleScope(BP_OnStatus); host = new BleScope(BP_BulkCtrlWrite);
      delete status; delete host;
      eq("mirror order: host byte stale at OnStatus", g_sim.blePhase, BP_OnStatus);
      // Without the scope, onStatus touches nothing and the overlap is clean.
      g_sim = Crumbs{};
      pump = new LoopNotifyScope(BP_NotifyBulk); host = new BleScope(BP_BulkCtrlWrite);
      delete host; delete pump;
      yes("no scope in onStatus: both bytes None after the same overlap", g_sim.blePhase == BP_None && g_sim.bleNotifyPhase == BP_None);
      g_sim = Crumbs{};
    }

    // Byte 19 from the two: the starved task's own site when loopTask is the
    // victim; otherwise the callback in progress, if any; else the notify site.
    eq("reportedBlePhase(none, none, loop not starved) = None",             reportedBlePhase(BP_None, BP_None, false),                  BP_None);
    eq("(callback, none, not starved) = the callback",                      reportedBlePhase(BP_RawStateRead, BP_None, false),          BP_RawStateRead);
    eq("(none, notify, not starved) = the notify site",                     reportedBlePhase(BP_None, BP_NotifyBulk, false),            BP_NotifyBulk);
    eq("(callback, notify, not starved) = the callback wins",               reportedBlePhase(BP_RawStateRead, BP_NotifyBulk, false),    BP_RawStateRead);
    eq("(callback, notify, LOOP STARVED) = loopTask's own site",            reportedBlePhase(BP_RawStateRead, BP_NotifyBulk, true),     BP_NotifyBulk);
    eq("(callback, none, LOOP STARVED) = None: loopTask was NOT in notify",  reportedBlePhase(BP_RawStateRead, BP_None, true),           BP_None);
    eq("(none, notify, LOOP STARVED) = the notify site",                    reportedBlePhase(BP_None, BP_NotifyTelemetry, true),        BP_NotifyTelemetry);
  }

  std::printf("\n-- buildReport: the boot-time decision ---------------------------------------\n");
  // The death that the data describe: a sync starts (bulk Samples request at
  // 20.7 s), loopTask stops feeding, and the watchdog fires at 31.0 s with the
  // loop in the bulk pump, inside a bulk-data notify; the Bluedroid task is in
  // no callback. The ISR stamped deathMs and starved; the panic handler wrote
  // a core dump.
  Crumbs c = {};
  c.magic = kDeathMagic; c.loopFedMs = 20000; c.samplerFedMs = 30990; c.lastConnectMs = 20000;
  c.lastBulkReqMs = 20700; c.deathMs = 31000; c.loopPhase = LP_BleBulk; c.blePhase = BP_None;
  c.bleNotifyPhase = BP_NotifyBulk; c.samplerPhase = SP_WaitDrdy; c.bulkOp = 3; c.connected = 1;
  c.starved = starvedBits(c.deathMs, c.loopFedMs, c.samplerFedMs, true);
  eq("the ISR's starved byte for these crumbs: loop", c.starved, kStarvedLoop);
  eq("sizeof(Crumbs) still 32 with bleNotifyPhase in the former pad[0]", (long)sizeof(Crumbs), 32);
  yes("bleNotifyPhase sits at offset 30 (pad[0]'s), pad is now one byte at 31",
      (const uint8_t*)&c.bleNotifyPhase - (const uint8_t*)&c == 30 && (const uint8_t*)&c.pad[0] - (const uint8_t*)&c == 31);
  {
    const Report r = buildReport(RR_TaskWdt, c, true, true, 0x400d2130u);
    eq("TASK_WDT + death magic: PRESENT|SUMMARY_OK|CRUMBS_VALID|STARVED_LOOP|CONNECTED = 0x8f", r.flags, 0x8F);
    eq("resetReason 6",            r.resetReason, 6);
    eq("loopPhase BleBulk",        r.loopPhase, LP_BleBulk);
    eq("blePhase NotifyBulk (loopTask starved: its notify byte, not the idle callback byte)", r.blePhase, BP_NotifyBulk);
    // The host task busy in a callback at the same instant does not hide
    // where the starved task was...
    Crumbs both = c; both.blePhase = BP_RawStateRead;
    eq("...callback in progress too, loop starved: still NotifyBulk", buildReport(RR_TaskWdt, both, true, true, 1).blePhase, BP_NotifyBulk);
    // ...but when loopTask was fed (IDLE0 by elimination) the callback is the news.
    Crumbs fed = both; fed.loopFedMs = 30995; fed.starved = starvedBits(fed.deathMs, fed.loopFedMs, fed.samplerFedMs, true);
    eq("...loop fed, callback in progress: RawStateRead", buildReport(RR_TaskWdt, fed, true, true, 1).blePhase, BP_RawStateRead);
    // And after the cross-core overlap that used to poison the shared byte,
    // a later death outside any BLE call reports None, not NotifyTelemetry.
    Crumbs after = c; after.blePhase = BP_None; after.bleNotifyPhase = BP_None; after.loopPhase = LP_StorePoll;
    eq("a later death outside BLE after an overlap: None", buildReport(RR_TaskWdt, after, true, true, 1).blePhase, BP_None);
    eq("samplerPhase WaitDrdy",    r.samplerPhase, SP_WaitDrdy);
    eq("bulkOp 3",                 r.bulkOp, 3);
    eq("excPc from the summary",   (long)r.excPc, 0x400d2130L);
    eq("11.0 s since connect",     r.dsSinceConnect, 110);
    eq("10.3 s since the bulk request", r.dsSinceBulk, 103);
  }
  {
    // Same death, no core dump image on the partition at all.
    const Report r = buildReport(RR_TaskWdt, c, false, false, 0);
    eq("no image: SUMMARY_OK clear, STALE clear, excPc 0", r.flags, 0x8F & ~kFlagCoreSummaryOk);
    eq("excPc 0", (long)r.excPc, 0);
  }
  {
    // A sampler death: both bits, as the ISR would compute them.
    Crumbs s = c; s.samplerFedMs = 15000; s.starved = starvedBits(s.deathMs, s.loopFedMs, s.samplerFedMs, true);
    const Report r = buildReport(RR_TaskWdt, s, true, true, 1);
    eq("loop and sampler both stale -> both flag bits", r.flags & (kFlagStarvedLoop | kFlagStarvedSampler | kFlagStarvedIdle0),
       kFlagStarvedLoop | kFlagStarvedSampler);
    Crumbs i = c; i.loopFedMs = 30995; i.starved = starvedBits(i.deathMs, i.loopFedMs, i.samplerFedMs, true);
    const Report q = buildReport(RR_TaskWdt, i, true, true, 1);
    eq("neither stale -> IDLE0 by elimination", q.flags & (kFlagStarvedLoop | kFlagStarvedSampler | kFlagStarvedIdle0), kFlagStarvedIdle0);
  }
  {
    // A PANIC with the live magic: the crumbs are this boot's, the ISR never
    // ran, so the starved bits are unknown and deathMs is approximated by the
    // most recent feed (the loop fed at 30980, the sampler at 30990). The
    // starved crumb is deliberately NON-ZERO here (stale RTC content from a
    // build that did not clear it, say): without the death magic it must be
    // ignored, and a vector with starved == 0 could not tell that it was.
    Crumbs p = c; p.magic = kLiveMagic; p.deathMs = 0; p.starved = kStarvedLoop; p.loopFedMs = 30980;
    const Report r = buildReport(RR_Panic, p, true, true, 0x4008aaaau);
    eq("PANIC + live magic: PRESENT|SUMMARY_OK|CRUMBS_VALID|CONNECTED, no starved bits", r.flags, 0x87);
    eq("since connect from the last feed: (30990-20000)/100 = 109", r.dsSinceConnect, 109);
    eq("since bulk: (30990-20700)/100 = 102", r.dsSinceBulk, 102);
    // The later of the two feeds wins, with wrap.
    Crumbs w = p; w.loopFedMs = 0xFFFFFFF0u; w.samplerFedMs = 0x00000010u; w.lastConnectMs = 0xFFFFF000u;
    const Report rw = buildReport(RR_IntWdt, w, false, false, 0);
    eq("INT_WDT + live magic across the wrap: (0x10 - 0xFFFFF000)/100 = 41", rw.dsSinceConnect, 41);
    yes("INT_WDT takes the crumbs too", (rw.flags & kFlagCrumbsValid) != 0);
    yes("BROWNOUT and WDT take the crumbs too",
        (buildReport(RR_Brownout, p, false, false, 0).flags & kFlagCrumbsValid) != 0
        && (buildReport(RR_Wdt, p, false, false, 0).flags & kFlagCrumbsValid) != 0);
  }
  {
    // The live magic on a reset that is not a fault: the board was rebooted on
    // purpose (SW), so the crumbs describe nothing worth reporting.
    Crumbs p = c; p.magic = kLiveMagic;
    const Report r = buildReport(RR_Sw, p, false, false, 0);
    eq("SW + live magic: PRESENT only", r.flags, kFlagPresent);
    yes("phases, bulkOp, deciseconds all cleared/sentinel",
        r.loopPhase == 0 && r.blePhase == 0 && r.samplerPhase == 0 && r.bulkOp == 0
        && r.dsSinceConnect == 0xFFFF && r.dsSinceBulk == 0xFFFF);
  }
  {
    // Power-on: RTC RAM is whatever it is. No magic matches, nothing is taken.
    Crumbs g = c; g.magic = 0x12345678u;
    const Report r = buildReport(RR_Poweron, g, false, false, 0);
    eq("POWERON, random magic, no dump: flags = PRESENT (0x01) - the 'older firmware' value is 0, never this",
       r.flags, kFlagPresent);
    eq("resetReason still reported", r.resetReason, RR_Poweron);
  }
  {
    // Not connected at death: both deciseconds are the sentinel, whatever the stamps say.
    Crumbs d = c; d.connected = 0;
    const Report r = buildReport(RR_TaskWdt, d, false, false, 0);
    yes("disconnected -> 0xFFFF / 0xFFFF and WAS_CONNECTED clear",
        r.dsSinceConnect == 0xFFFF && r.dsSinceBulk == 0xFFFF && (r.flags & kFlagWasConnected) == 0);
    // Connected, but no bulk request yet this session.
    Crumbs n = c; n.lastBulkReqMs = 0;
    const Report rn = buildReport(RR_TaskWdt, n, false, false, 0);
    yes("connected, no bulk request armed -> connect known, bulk 0xFFFF", rn.dsSinceConnect == 110 && rn.dsSinceBulk == 0xFFFF);
    // A connect 2 hours before death saturates.
    Crumbs l = c; l.lastConnectMs = 31000 - 7200000; l.deathMs = 31000;
    eq("a 2 h session saturates at 0xFFFE", buildReport(RR_TaskWdt, l, false, false, 0).dsSinceConnect, 0xFFFE);
  }
  std::printf("\n-- COREDUMP_STALE for each reset reason, image present -----------------------\n");
  for (int rr = 0; rr <= 10; ++rr) {
    Crumbs g = {}; g.magic = 0;
    const Report r = buildReport((uint8_t)rr, g, true, true, 0x400d0000u);
    char what[96];
    std::snprintf(what, sizeof what, "reason %d %s: STALE %s", rr, resetReasonName((uint8_t)rr), writes[rr] ? "clear" : "set");
    eq(what, (r.flags & kFlagCoredumpStale) != 0, !writes[rr]);
    eq("  ...SUMMARY_OK set, excPc kept (the app reads STALE and labels it)", (r.flags & kFlagCoreSummaryOk) != 0 && r.excPc == 0x400d0000u, 1);
  }
  {
    Crumbs g = {};
    const Report r = buildReport(RR_Poweron, g, false, false, 0);
    eq("no image at all: STALE clear on POWERON", r.flags & kFlagCoredumpStale, 0);
  }

  std::printf("\n-- DeviceInfo goldens ---------------------------------------------------------\n");
  {
    wire::DeviceInfoInputs in = {};
    in.fwMajor = 0; in.fwMinor = 28; in.fwPatch = 0; in.flashMb = 4;
    const uint8_t mac[6] = { 0x44, 0x1d, 0x64, 0x50, 0x96, 0xae };
    std::memcpy(in.mac, mac, 6);
    in.sampleRateHz = 3906; in.crankCapacity = 8;
    uint8_t b[wire::SIZE_DEVICE_INFO];
    wire::packDeviceInfo(in, b);
    hexeq("all-zero report: deviceInfoFlash is byte-identical to the 0.27 golden", hex(b, sizeof b), kDeviceInfoZeroReport);

    const Report r = buildReport(RR_TaskWdt, c, true, true, 0x400d2130u);
    packDeathReport(in.death, r);
    wire::packDeviceInfo(in, b);
    const std::string h = hex(b, sizeof b);
    hexeq("deviceInfoDeath: the populated report at 16-29, CRC moved with it", h, kDeviceInfoDeath);
    yes("bytes 0-15 unchanged by the report", h.substr(0, 32) == std::string(kDeviceInfoZeroReport).substr(0, 32));
    yes("bytes 30-31 are a different CRC", h.substr(60, 4) != std::string(kDeviceInfoZeroReport).substr(60, 4));
    uint16_t crc; std::memcpy(&crc, b + 30, 2);
    eq("...and it is the CRC-16 of bytes 0-29", crc, wire::crc16_ccitt(b, 30));
    Report u = {};
    unpackDeathReport(b + kReportOffset, &u);
    yes("unpacking bytes 16-29 of the golden gives the report back",
        u.resetReason == 6 && u.flags == 0x8F && u.loopPhase == LP_BleBulk && u.blePhase == BP_NotifyBulk
        && u.samplerPhase == SP_WaitDrdy && u.bulkOp == 3 && u.excPc == 0x400d2130u
        && u.dsSinceConnect == 110 && u.dsSinceBulk == 103);
    yes("every report field in the golden is distinct and non-zero",
        u.resetReason && u.flags && u.loopPhase && u.blePhase && u.samplerPhase && u.bulkOp && u.excPc
        && u.dsSinceConnect && u.dsSinceBulk
        && u.resetReason != u.loopPhase && u.loopPhase != u.blePhase && u.blePhase != u.samplerPhase
        && u.samplerPhase != u.bulkOp && u.bulkOp != u.resetReason && u.dsSinceConnect != u.dsSinceBulk);

    std::printf("\n-- JSON (the app lane copies these verbatim) --\n{\n");
    std::printf("  \"deviceInfoDeath\": \"%s\",\n", h.c_str());
    std::printf("  \"deviceInfoDeathReport\": {\"resetReason\": %u, \"flags\": %u, \"loopPhase\": %u, \"blePhase\": %u, "
                "\"samplerPhase\": %u, \"bulkOp\": %u, \"excPc\": %lu, \"dsSinceConnect\": %u, \"dsSinceBulk\": %u},\n",
                u.resetReason, u.flags, u.loopPhase, u.blePhase, u.samplerPhase, u.bulkOp,
                (unsigned long)u.excPc, u.dsSinceConnect, u.dsSinceBulk);
    std::printf("  \"loopPhaseNames\": {");
    for (int i = 0; i < kLoopPhaseCount; ++i) std::printf("%s\"%d\": \"%s\"", i ? ", " : "", i, loopPhaseName((uint8_t)i));
    std::printf("},\n  \"blePhaseNames\": {");
    for (int i = 0; i < kBlePhaseCount; ++i) std::printf("%s\"%d\": \"%s\"", i ? ", " : "", i, blePhaseName((uint8_t)i));
    std::printf("},\n  \"samplerPhaseNames\": {");
    for (int i = 0; i < kSamplerPhaseCount; ++i) std::printf("%s\"%d\": \"%s\"", i ? ", " : "", i, samplerPhaseName((uint8_t)i));
    std::printf("},\n  \"reportFlags\": {\"present\": 1, \"coreSummaryOk\": 2, \"crumbsValid\": 4, \"starvedLoop\": 8, "
                "\"starvedSampler\": 16, \"starvedIdle0\": 32, \"coredumpStale\": 64, \"wasConnected\": 128}\n}\n");
  }

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}
