// The crash report: what the board was doing when it died, carried over BLE in
// DeviceInfo bytes 16-29 so a reset in a car park is self-describing with no
// USB cable. The pure half - layouts, enum values, the decision logic - so
// test/crashreport_vectors.cpp can pin every byte on a host:
//   g++ -std=gnu++17 -O1 -Wall -Wextra -I src -I lib test/crashreport_vectors.cpp -o /tmp/cr && /tmp/cr
// CrashReport.cpp is the ESP32 half: the RTC_NOINIT crumbs, the watchdog ISR
// hook, the core-dump summary and the boot report.
//
// ⚠️ THIS EXISTS BECAUSE THE DATA COULD NOT SAY WHICH TASK STARVED. The board
// on Chris's car resets about 11 s after EVERY app sync starts - 341 times in
// 2.53 h connected, 0 in 28.83 h disconnected - and the reset reason alone
// (TASK_WDT, Status byte 28) names the mechanism but not the victim: the 10 s
// watchdog watches loopTask, the sampler and IDLE0, and the root-cause report
// could not separate "loopTask blocked in notify()", "IDLE0 parked behind
// core-1 flash sequences" and "the sampler stalled" from the link_events
// alone. Three wrong diagnoses have already shipped on one fault in this
// project. So this is DIAGNOSTICS ONLY: nothing here changes a timeout, a
// priority, a core or a subscription. Masking the watchdog would destroy the
// evidence this collects.
//
// How it works. Each task leaves CRUMBS in RTC slow memory, which survives
// every reset but a power-on: loopTask stamps the time at the top of each pass
// and a phase before each step; the sampler does the same; every Bluedroid
// callback brackets itself. The task-watchdog ISR - esp_task_wdt_isr_user_
// handler, a weak symbol in libesp_system.a that this firmware overrides -
// stamps the time of death and works out who starved from the two feed stamps.
// setup() reads the crumbs, pairs them with esp_reset_reason() and the summary
// of the ELF core dump the panic handler wrote, packs 14 bytes into DeviceInfo,
// then clears the crumbs so a later reset never re-reports them.
//
// ⚠️ THE ENUM VALUES BELOW ARE THE WIRE. The app copies them (value -> name) and
// the vector suite pins each one individually, so renumbering must break a test
// rather than silently relabel every death from then on. Append; never insert.
//
// C++11 on purpose: the ESP32 build is -std=gnu++11 and only that build would
// notice a C++14 construct here, because the host suites compile with gnu++17.

#pragma once
#include <stdint.h>
#include <string.h>

namespace crash {

/** Where DeviceInfo carries the report: 14 bytes at 16..29. BleWire.h packs them. */
constexpr int kReportOffset = 16;
constexpr int kReportBytes  = 14;

/**
 * The step of loop() in progress (main.cpp, in call order; the BLE sub-steps
 * are set inside Ble::poll). Idle = between passes. One value per distinct
 * step, so a death names the call it died in rather than "somewhere in loop".
 */
enum LoopPhase : uint8_t {
  LP_Idle         = 0,
  LP_BlePoll      = 1,    // Ble::poll entered
  LP_BleAdvertise = 2,    //   startAdvertising after a disconnect
  LP_BlePending   = 3,    //   servicePending: clock sync, watermarks, NVS, zero, reboot
  LP_BleBulk      = 4,    //   serviceBulk: the pump (LittleFS reads + notifies) and arming
  LP_BleTelemetry = 5,    //   notifyTelemetry, the STATUS notify, publishConfig
  LP_Estimators   = 6,    // pollEstimators: snapshot, classifier, counter, OCV windows, SOH
  LP_SocStore     = 7,    //   socstore::saveNow / socstore::poll - the NVS writes inside it
  LP_Console      = 8,    // Console.poll (a command may block for seconds with the loop WDT paused)
  LP_TempSense    = 9,    // TempSense.poll + the cached temperature + the zero's tempco
  LP_Monitor      = 10,   // AdcSense.poll (sampler stopped) + Monitor.poll, under `mon`
  LP_FlashHold    = 11,   // applyFlashHold
  LP_StorePoll    = 12,   // Store.poll: the slow-log row, an O(file) LittleFS rewrite
  LP_StatusLed    = 13,   // StatusLed.update
  LP_OtaHealth    = 14,   // ota::pollHealth (one NVS write when the image confirms)
  LP_Yield        = 15,   // the delay(20) at the end of the pass
  // 0.35.0: wifi::poll - the uplink's decisions, NVS writes for new credentials
  // and the hand-off to its own task.
  // Called between StorePoll and StatusLed; the network I/O itself runs on the
  // uplink task, never here.
  LP_Wifi         = 16,
};
constexpr int kLoopPhaseCount = 17;

/**
 * Where the BLE stack was. One value set, two crumb bytes carry them:
 *
 *  - Crumbs::blePhase is the Bluedroid host task's (core 0): 1-9 are its GATT
 *    callbacks, 14 the OTA status notify that only ever runs inside one of
 *    them.
 *  - Crumbs::bleNotifyPhase is loopTask's (core 1): 11-13, the three notify()
 *    sites that post to the BTC queue with an infinite timeout. Hypothesis 2 of
 *    the root-cause report is loopTask blocked there, so each has its own value.
 *  - 10 (OnStatus) is RESERVED AND NEVER SET. onStatus is invoked synchronously
 *    from inside notify() on whichever task called notify - loopTask for
 *    telemetry, status and bulk, the host task for the OTA status - so a scope
 *    there would make loopTask a second writer of the host task's byte (the
 *    overlap below, in a smaller window). It is a counter increment that cannot
 *    stall, and the enclosing notify scope already names the site. The value
 *    stays so the wire and the app's copied name table do not move.
 *
 * ⚠️ TWO BYTES BECAUSE THE TWO TASKS RUN CONCURRENTLY, AND ONE WRITER TASK PER
 * BYTE. With one byte saved and restored by both, the overlap loop-enter /
 * callback-enter / loop-exit / callback-exit left it holding the loopTask value
 * until the next reboot, and every later death read "loopTask in notify()" - a
 * false confirmation of the very hypothesis the byte exists to test. Byte 19 of
 * the wire is derived from the two at boot (reportedBlePhase). Set on entry and
 * restored on every exit (crash::BleScope on the host task,
 * crash::LoopNotifyScope on loopTask), and nowhere that runs on both.
 */
enum BlePhase : uint8_t {
  BP_None            = 0,
  BP_OnConnect       = 1,
  BP_OnDisconnect    = 2,
  BP_CommandWrite    = 3,    // CommandCallbacks::onWrite
  BP_CmdOtaBegin     = 4,    //   its OTA_BEGIN branch (Update.begin on the host task)
  BP_CmdOtaFinish    = 5,    //   its OTA_FINISH branch (verify + arm + restart)
  BP_ConfigWrite     = 6,
  BP_BulkCtrlWrite   = 7,
  BP_OtaDataWrite    = 8,    // an image chunk written to the inactive partition
  BP_RawStateRead    = 9,
  BP_OnStatus        = 10,   // RESERVED, never set: onStatus runs on the notify caller's task (see above)
  BP_NotifyTelemetry = 11,   // loopTask in g_telemetry->notify()        (bleNotifyPhase)
  BP_NotifyStatus    = 12,   // loopTask in g_status->notify()           (bleNotifyPhase)
  BP_NotifyBulk      = 13,   // loopTask in g_bulk->notify(), sendBulkFrame (bleNotifyPhase)
  BP_NotifyOta       = 14,   // g_ota_status->notify(), inside a command/OTA-data callback (blePhase)
  // 0.35.0, wifi16 builds only.
  BP_NotifyWifi      = 15,   // loopTask in g_wifi->notify()               (bleNotifyPhase)
  BP_WifiRead        = 16,   // CHR_WIFI / CHR_WIFI_SCAN onRead (repack)   (blePhase)
  // 0.36.0, both builds: the remote console's reply.
  BP_NotifyConsole   = 17,   // loopTask in g_console_out->notify()        (bleNotifyPhase)
  // RESERVED, never set (0.47.0). A draft repacked Status on read; the review
  // (R-F2) removed it - while connected loopTask repacks every 500 ms push, and
  // the connect-time reads were not stale. The value stays so the app (which
  // names it) and any build that briefly set it agree.
  BP_StatusRead      = 18,
};
constexpr int kBlePhaseCount = 19;

/** The sampler task's step. Top = the feed at the head of a pass. */
enum SamplerPhase : uint8_t {
  SP_Top         = 0,
  SP_Parked      = 1,    // stopped by the console; vTaskDelay(5)
  SP_WaitDrdy    = 2,    // ulTaskNotifyTake, 100 ms timeout
  SP_Sample      = 3,    // AdcSense.sampleNoWait (SPI frame)
  SP_Accumulate  = 4,    // the per-conversion arithmetic and the crank state machine
  SP_FinishCrank = 5,    // finishCrank entered
  SP_CrankTemp   = 6,    //   the crank temperature (blocking I2C before 0.34.0; the cached median since)
  SP_SaveCrank   = 7,    //   Store.saveCrank inside it (32.9 KB to LittleFS)
};
constexpr int kSamplerPhaseCount = 8;

/** esp_reset_reason_t, the numbering Status byte 28 already carries. */
enum ResetReason : uint8_t {
  RR_Unknown = 0, RR_Poweron = 1, RR_Ext = 2, RR_Sw = 3, RR_Panic = 4, RR_IntWdt = 5,
  RR_TaskWdt = 6, RR_Wdt = 7, RR_Deepsleep = 8, RR_Brownout = 9, RR_Sdio = 10,
};

// The `starved` crumb, computed only by the watchdog ISR.
constexpr uint8_t kStarvedLoop    = 0x01;
constexpr uint8_t kStarvedSampler = 0x02;
constexpr uint8_t kStarvedIdle0   = 0x04;   // neither of ours: IDLE0, by elimination

// Byte 17 of DeviceInfo.
constexpr uint8_t kFlagPresent        = 0x01;   // ALWAYS set from 0.29.0; 0 means "older firmware"
constexpr uint8_t kFlagCoreSummaryOk  = 0x02;   // esp_core_dump_get_summary() succeeded; excPc is real
constexpr uint8_t kFlagCrumbsValid    = 0x04;   // phases, bulkOp and the deciseconds describe THIS death
constexpr uint8_t kFlagStarvedLoop    = 0x08;
constexpr uint8_t kFlagStarvedSampler = 0x10;
constexpr uint8_t kFlagStarvedIdle0   = 0x20;
constexpr uint8_t kFlagCoredumpStale  = 0x40;   // an image exists but this reset wrote none: an EARLIER crash
constexpr uint8_t kFlagWasConnected   = 0x80;

/**
 * Two magics, because the crumbs answer two different questions.
 *  kDeathMagic  written by the watchdog ISR and by nothing else: deathMs and
 *               starved are real, this was a TASK_WDT death.
 *  kLiveMagic   written by bootReport() once it has consumed the last report:
 *               the crumbs are being maintained this boot, so after a PANIC,
 *               INT_WDT, WDT or BROWNOUT - resets that run no ISR of ours -
 *               the phases and stamps still describe the moment of death,
 *               only who starved is unknown.
 * RTC slow memory is random after a power-on, which is why neither 0 nor ~0
 * will do, and why bootReport() zeroes the whole struct before re-arming.
 */
constexpr uint32_t kDeathMagic = 0xDEAD5EEDu;
constexpr uint32_t kLiveMagic  = 0x11FEB007u;

/**
 * The breadcrumbs, in RTC_NOINIT memory on the board. POD with a fixed layout:
 * the struct is read back by the NEXT boot's firmware, which may be a different
 * build, so a field may be appended at the end and nothing may move.
 *
 * Every ms value is esp_timer_get_time()/1000 truncated to 32 bits - NOT
 * millis(): the ISR must not call code outside IRAM, and esp_timer_get_time is
 * in .iram1 (checked against libesp_timer.a). They wrap at 49.7 days; every
 * difference taken from them is unsigned.
 */
struct Crumbs {
  uint32_t magic;
  uint32_t loopFedMs;       // top of the last loop() pass
  uint32_t samplerFedMs;    // top of the last sampler pass
  uint32_t lastConnectMs;   // onConnect
  uint32_t lastBulkReqMs;   // the last bulk request ARMED (every sync starts with one)
  uint32_t deathMs;         // the ISR's stamp; 0 unless magic == kDeathMagic
  uint8_t  loopPhase, blePhase, samplerPhase, bulkOp;   // blePhase: the Bluedroid host task's
  uint8_t  starved;         // kStarved*; the ISR's verdict
  uint8_t  connected;       // 1 while a central is connected
  uint8_t  bleNotifyPhase;  // loopTask's notify() site (BP_Notify*), 0 outside one; was pad[0]
  uint8_t  pad[1];
};
static_assert(sizeof(Crumbs) == 32, "Crumbs is read back by the next boot: the layout is fixed");

/**
 * Who failed to feed the watchdog, from the two feed stamps.
 *
 * ⚠️ 9000 ms, NOT 10000. The watchdog period is 10 s and the ISR runs when it
 * expires, but the stamps are taken at the TOP of a pass and the hardware
 * timer and the millisecond clock are not phase-locked; a task that last fed
 * 9.0-10.0 s ago is the one that was late. A fresh stamp is one pass old at
 * most (~25 ms loop, ~0.26 ms sampler), so the band between is empty.
 *
 * The sampler is blamed only while it is subscribed: Sampler.stop() deletes its
 * subscription and the parked task keeps feeding a stamp the watchdog is not
 * watching. Neither stale means the third watched task, IDLE0 - the one none
 * of our code runs on - was starved; that is reported by elimination and the
 * app must say so. Unsigned arithmetic throughout, so the 2^32 wrap is just a
 * difference. always_inline so the ISR (IRAM) never calls into flash for it.
 */
inline __attribute__((always_inline))
uint8_t starvedBits(uint32_t nowMs, uint32_t loopFedMs, uint32_t samplerFedMs,
                    bool samplerSubscribed, uint32_t thresholdMs = 9000) {
  uint8_t s = 0;
  if ((uint32_t)(nowMs - loopFedMs) > thresholdMs) s |= kStarvedLoop;
  if (samplerSubscribed && (uint32_t)(nowMs - samplerFedMs) > thresholdMs) s |= kStarvedSampler;
  return s ? s : kStarvedIdle0;
}

/**
 * Deciseconds from `fromMs` to `toMs`: 0xFFFF when unknown, saturating at
 * 0xFFFE so a long session can never alias the sentinel. Truncated, not
 * rounded - 99 ms is 0.
 */
inline uint16_t deciseconds(uint32_t fromMs, uint32_t toMs, bool known) {
  if (!known) return 0xFFFF;
  const uint32_t ds = (uint32_t)(toMs - fromMs) / 100u;
  return ds > 0xFFFEu ? (uint16_t)0xFFFE : (uint16_t)ds;
}

/**
 * Which reset reasons leave a core dump. The panic handler is the only writer:
 * TASK_WDT aborts into it (task_wdt.c sets the reason hint, then abort()),
 * INT_WDT is a pseudo-exception through it, PANIC is it. A brownout goes to
 * esp_restart_noos; the RTC and other watchdogs, power-on, EXT, SW and deep
 * sleep never run it (checked against the symbols libesp_system.a references).
 * So an image found after any other reason is from an EARLIER crash - reported,
 * but flagged STALE rather than attributed to this reset. The converse is not
 * detectable: after a TASK_WDT whose dump write failed, an older image present
 * reads as this reset's - the flash holds one image and no timestamp, so the
 * flag can only say "a reason that writes none", never "this one wrote it".
 */
inline bool resetWritesCoredump(uint8_t reason) {
  return reason == RR_Panic || reason == RR_IntWdt || reason == RR_TaskWdt;
}

/**
 * Byte 19 from the two BLE crumb bytes.
 *
 *  - loopTask starved: ITS notify site, whatever the host task was doing. That
 *    is the question the byte exists to answer, and None here is an answer too:
 *    loopTask starved while NOT inside notify(), so hypothesis 2 is refused for
 *    that death rather than confirmed by a stale value.
 *  - otherwise the callback in progress, if any, else the notify site - the
 *    sampler or IDLE0 starved, and the news is what the BLE stack was busy with.
 * The console prints both raw bytes, so nothing is lost on the bench.
 */
inline uint8_t reportedBlePhase(uint8_t callbackPhase, uint8_t notifyPhase, bool loopStarved) {
  if (loopStarved) return notifyPhase;
  return callbackPhase ? callbackPhase : notifyPhase;
}

/** The 14 bytes, as fields. */
struct Report {
  uint8_t  resetReason;      // byte 16: esp_reset_reason() this boot
  uint8_t  flags;            // byte 17: kFlag*
  uint8_t  loopPhase;        // byte 18
  uint8_t  blePhase;         // byte 19
  uint8_t  samplerPhase;     // byte 20
  uint8_t  bulkOp;           // byte 21: BULK_* in flight at death, 0 = none
  uint32_t excPc;            // bytes 22-25: the core dump's exception PC, 0 = none
  uint16_t dsSinceConnect;   // bytes 26-27: deciseconds, last connect -> death; 0xFFFF unknown / not connected
  uint16_t dsSinceBulk;      // bytes 28-29: deciseconds, last bulk request armed -> death; same sentinels
};

inline void packDeathReport(uint8_t *b14, const Report &r) {
  b14[0] = r.resetReason;
  b14[1] = r.flags;
  b14[2] = r.loopPhase;
  b14[3] = r.blePhase;
  b14[4] = r.samplerPhase;
  b14[5] = r.bulkOp;
  memcpy(b14 + 6,  &r.excPc, 4);           // little-endian, the ESP32's and the app's order
  memcpy(b14 + 10, &r.dsSinceConnect, 2);
  memcpy(b14 + 12, &r.dsSinceBulk, 2);
}

inline void unpackDeathReport(const uint8_t *b14, Report *r) {
  r->resetReason  = b14[0];
  r->flags        = b14[1];
  r->loopPhase    = b14[2];
  r->blePhase     = b14[3];
  r->samplerPhase = b14[4];
  r->bulkOp       = b14[5];
  memcpy(&r->excPc, b14 + 6, 4);
  memcpy(&r->dsSinceConnect, b14 + 10, 2);
  memcpy(&r->dsSinceBulk, b14 + 12, 2);
}

/**
 * The boot-time decision, as a pure function of what setup() can read.
 *
 *  - kDeathMagic: the watchdog ISR ran. Phases, stamps, deathMs and starved
 *    are all this death's, whatever the reason byte says beside them.
 *  - kLiveMagic and a fault reason (PANIC, INT_WDT, WDT, BROWNOUT): the ISR
 *    never ran, but the crumbs were being maintained up to the instant of
 *    death. Phases and stamps are taken with CRUMBS_VALID and the starved bits
 *    CLEAR - starved is only ever the ISR's verdict. deathMs is approximated
 *    by the LATER of the two feed stamps: the last moment a task of ours is
 *    known to have run, at most one pass (~25 ms) before the death.
 *  - kLiveMagic and a deliberate reset (SW, POWERON, ...): nothing to report
 *    beyond the reason; a reboot command is not a crash.
 *  - anything else: RTC RAM after a power-on. Nothing is taken.
 *
 * The deciseconds are 0xFFFF unless the board was connected at death; the bulk
 * one additionally needs a request armed this session (lastBulkReqMs != 0,
 * which connected(true) clears). A dump present after a reason that writes
 * none is reported with COREDUMP_STALE so the app labels it an earlier crash.
 */
inline Report buildReport(uint8_t resetReason, const Crumbs &c, bool coredumpPresent,
                          bool summaryOk, uint32_t excPc) {
  Report r = {};
  r.resetReason    = resetReason;
  r.flags          = kFlagPresent;
  r.dsSinceConnect = 0xFFFF;
  r.dsSinceBulk    = 0xFFFF;

  const bool fault = resetReason == RR_Panic || resetReason == RR_IntWdt
                  || resetReason == RR_Wdt   || resetReason == RR_Brownout;
  const bool fromIsr = c.magic == kDeathMagic;
  const bool valid   = fromIsr || (c.magic == kLiveMagic && fault);
  if (valid) {
    r.flags |= kFlagCrumbsValid;
    if (fromIsr) {
      if (c.starved & kStarvedLoop)    r.flags |= kFlagStarvedLoop;
      if (c.starved & kStarvedSampler) r.flags |= kFlagStarvedSampler;
      if (c.starved & kStarvedIdle0)   r.flags |= kFlagStarvedIdle0;
    }
    if (c.connected) r.flags |= kFlagWasConnected;
    r.loopPhase    = c.loopPhase;
    r.blePhase     = reportedBlePhase(c.blePhase, c.bleNotifyPhase, (r.flags & kFlagStarvedLoop) != 0);
    r.samplerPhase = c.samplerPhase;
    r.bulkOp       = c.bulkOp;
    // The later of the two feeds, by signed difference so a wrap between them
    // still picks the recent one.
    const uint32_t lastFed = ((int32_t)(c.samplerFedMs - c.loopFedMs) > 0) ? c.samplerFedMs : c.loopFedMs;
    const uint32_t death   = fromIsr ? c.deathMs : lastFed;
    r.dsSinceConnect = deciseconds(c.lastConnectMs, death, c.connected != 0);
    r.dsSinceBulk    = deciseconds(c.lastBulkReqMs, death, c.connected != 0 && c.lastBulkReqMs != 0);
  }
  if (summaryOk) { r.flags |= kFlagCoreSummaryOk; r.excPc = excPc; }
  if (coredumpPresent && !resetWritesCoredump(resetReason)) r.flags |= kFlagCoredumpStale;
  return r;
}

// ---- names, for the console and for the app's copy ---------------------------
inline const char *loopPhaseName(uint8_t p) {
  switch (p) {
    case LP_Idle:         return "Idle";
    case LP_BlePoll:      return "BlePoll";
    case LP_BleAdvertise: return "BleAdvertise";
    case LP_BlePending:   return "BlePending";
    case LP_BleBulk:      return "BleBulk";
    case LP_BleTelemetry: return "BleTelemetry";
    case LP_Estimators:   return "Estimators";
    case LP_SocStore:     return "SocStore";
    case LP_Console:      return "Console";
    case LP_TempSense:    return "TempSense";
    case LP_Monitor:      return "Monitor";
    case LP_FlashHold:    return "FlashHold";
    case LP_StorePoll:    return "StorePoll";
    case LP_StatusLed:    return "StatusLed";
    case LP_OtaHealth:    return "OtaHealth";
    case LP_Yield:        return "Yield";
    case LP_Wifi:         return "Wifi";
    default:              return "?";
  }
}
inline const char *blePhaseName(uint8_t p) {
  switch (p) {
    case BP_None:            return "None";
    case BP_OnConnect:       return "OnConnect";
    case BP_OnDisconnect:    return "OnDisconnect";
    case BP_CommandWrite:    return "CommandWrite";
    case BP_CmdOtaBegin:     return "CmdOtaBegin";
    case BP_CmdOtaFinish:    return "CmdOtaFinish";
    case BP_ConfigWrite:     return "ConfigWrite";
    case BP_BulkCtrlWrite:   return "BulkCtrlWrite";
    case BP_OtaDataWrite:    return "OtaDataWrite";
    case BP_RawStateRead:    return "RawStateRead";
    case BP_OnStatus:        return "OnStatus";
    case BP_NotifyTelemetry: return "NotifyTelemetry";
    case BP_NotifyStatus:    return "NotifyStatus";
    case BP_NotifyBulk:      return "NotifyBulk";
    case BP_NotifyOta:       return "NotifyOta";
    case BP_NotifyWifi:      return "NotifyWifi";
    case BP_WifiRead:        return "WifiRead";
    case BP_NotifyConsole:   return "NotifyConsole";
    case BP_StatusRead:      return "StatusRead";
    default:                 return "?";
  }
}
inline const char *samplerPhaseName(uint8_t p) {
  switch (p) {
    case SP_Top:         return "Top";
    case SP_Parked:      return "Parked";
    case SP_WaitDrdy:    return "WaitDrdy";
    case SP_Sample:      return "Sample";
    case SP_Accumulate:  return "Accumulate";
    case SP_FinishCrank: return "FinishCrank";
    case SP_CrankTemp:   return "CrankTemp";
    case SP_SaveCrank:   return "SaveCrank";
    default:             return "?";
  }
}
inline const char *resetReasonName(uint8_t r) {
  switch (r) {
    case RR_Unknown:   return "UNKNOWN";
    case RR_Poweron:   return "POWERON";
    case RR_Ext:       return "EXT";
    case RR_Sw:        return "SW";
    case RR_Panic:     return "PANIC";
    case RR_IntWdt:    return "INT_WDT";
    case RR_TaskWdt:   return "TASK_WDT";
    case RR_Wdt:       return "WDT";
    case RR_Deepsleep: return "DEEPSLEEP";
    case RR_Brownout:  return "BROWNOUT";
    case RR_Sdio:      return "SDIO";
    default:           return "?";
  }
}

// ---- the setters the tasks call (CrashReport.cpp) ------------------------------
// Plain volatile stores into RTC memory, lock-free, no LOG, no flash: the
// sampler's run at ~3.9 kHz and the BLE ones on the Bluedroid task.
void loopFed();                      // top of every loop() pass
void loopPhase(uint8_t p);           // before each step of loop(); LP_Idle at the end
void samplerFed();                   // beside the sampler's esp_task_wdt_reset()
void samplerPhase(uint8_t p);
void samplerSubscribed(bool on);     // at the sampler's esp_task_wdt_add / _delete sites
uint8_t blePhaseSwap(uint8_t p);        // the host task's byte: set, returning the previous value - see BleScope
uint8_t bleNotifyPhaseSwap(uint8_t p);  // loopTask's byte - see LoopNotifyScope
void connected(bool on);             // onConnect (stamps lastConnectMs, clears the bulk stamp) / onDisconnect
void bulkReq(uint8_t op);            // a bulk request armed (stamps lastBulkReqMs); 0 when the transfer ends

/**
 * Brackets a Bluedroid callback (and notifyOtaStatus, which runs inside one):
 * sets the host task's phase on entry and restores the PREVIOUS one on every
 * exit, including early returns, so a callback that returns from six places
 * cannot leave a stale phase behind - a missed exit is a lie in the report.
 * Restoring rather than clearing lets the nested notify restore its caller.
 *
 * ⚠️ HOST TASK ONLY. A save/restore pair is only correct when every pair on
 * the same byte runs on one task; loopTask's notify() sites use
 * LoopNotifyScope and the other byte (see BlePhase). The swap is a plain
 * load+store, which is fine with one writer task per byte and wrong with two.
 */
struct BleScope {
  explicit BleScope(uint8_t p) : prev_(blePhaseSwap(p)) {}
  ~BleScope() { blePhaseSwap(prev_); }
  BleScope(const BleScope &) = delete;
  BleScope &operator=(const BleScope &) = delete;
 private:
  uint8_t prev_;
};

/** The same bracket for loopTask's three notify() sites, on loopTask's byte. */
struct LoopNotifyScope {
  explicit LoopNotifyScope(uint8_t p) : prev_(bleNotifyPhaseSwap(p)) {}
  ~LoopNotifyScope() { bleNotifyPhaseSwap(prev_); }
  LoopNotifyScope(const LoopNotifyScope &) = delete;
  LoopNotifyScope &operator=(const LoopNotifyScope &) = delete;
 private:
  uint8_t prev_;
};

// ---- the boot report (CrashReport.cpp) -----------------------------------------
void bootReport();                   // setup(), after LOG.begin() and before BLE.begin()
const Report &report();              // the 14-byte report this boot publishes
const Crumbs &lastCrumbs();          // the crumbs as read at boot (zero when none were valid)
void printReport();                  // the console's `crash`
bool eraseCoredump();                // the console's `crash erase`; never reachable over BLE

}  // namespace crash
