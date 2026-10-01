// The ESP32 half of the crash report - see CrashReport.h for what and why.
//
// Three things live here and nowhere else: the RTC_NOINIT crumbs, the override
// of the task watchdog's ISR hook, and the one read of the core-dump summary at
// boot. Everything that decides what the bytes MEAN is in the header, where the
// host suite can reach it; this file only gathers and stores.

#include "CrashReport.h"

#include <esp_attr.h>
#include <esp_timer.h>
#include <esp_system.h>
#include <esp_core_dump.h>
#include <Log.h>
#include <Opcodes.h>   // BULK_* names for the console (lib/Ble, pinned by opcodes_vectors)

namespace {

/* ---- the crumbs ---------------------------------------------------------- *
 * ⚠️ RTC SLOW MEMORY, NOT .bss. A task-watchdog panic, an exception, an
 * interrupt-watchdog or a brownout all reset the digital core and leave the
 * 8 KB RTC slow memory exactly as it was; only a power-on randomises it,
 * which is what the magic is for. Volatile because three tasks and an ISR
 * write it and the next boot reads it: every store must land in memory, in
 * order, not in a register the panic throws away.
 * -------------------------------------------------------------------------- */
RTC_NOINIT_ATTR volatile crash::Crumbs g_crumbs;

// Sampler.cpp maintains this at its esp_task_wdt_add / _delete sites; the ISR
// reads it to decide whether a stale sampler stamp means a starved task or a
// parked one the watchdog was not watching.
volatile bool g_sampler_subscribed = false;

/* ---- what this boot read ----------------------------------------------- *
 * ⚠️ STATIC, IN .bss, NEVER ON THE loopTask STACK. esp_core_dump_summary_t is
 * a few hundred bytes (sizeof is logged at boot) and loopTask has 8 KB with
 * two 768-byte LogSample arrays already in pumpBulk; a console command that
 * put it on the stack would be a second way for a diagnostic to crash the
 * board it is diagnosing.
 * -------------------------------------------------------------------------- */
esp_core_dump_summary_t g_summary;
bool                    g_summary_ok    = false;
bool                    g_image_present = false;
uint8_t                 g_reason        = crash::RR_Unknown;
crash::Report           g_report        = {};
crash::Crumbs           g_last          = {};

/**
 * esp_timer_get_time()/1000 as u32.
 *
 * ⚠️ always_inline, NOT plain inline. The watchdog ISR hook below is IRAM_ATTR
 * and calls this; a plain `inline` with five call sites is one -Os keeps out of
 * line, and the linker then puts that body in .flash.text - the first build
 * did exactly that (nm: `400da214 t nowMs`, inside .flash.text at 0x400d0020+),
 * so the hook's first instruction was a call into flash. With always_inline
 * there is no body to place, and what the hook calls is esp_timer_get_time
 * (.iram0.text, 0x4008xxxx) and the signed 64-bit divide __divdi3 (ROM,
 * 0x4000ca84 in esp32.rom.libgcc.ld; signed because esp_timer_get_time returns
 * int64_t) - both resident whether or not the cache is up. Check it on every build:
 *   xtensa-esp32-elf-objdump -d firmware.elf | sed -n '/<esp_task_wdt_isr_user_handler>:/,/^$/p'
 * every call target must be 0x4008xxxx / 0x4009xxxx (IRAM) or 0x4000xxxx (ROM).
 */
inline __attribute__((always_inline)) uint32_t nowMs() { return (uint32_t)(esp_timer_get_time() / 1000); }

void clearCrumbs() {
  g_crumbs.magic = 0;
  g_crumbs.loopFedMs = 0; g_crumbs.samplerFedMs = 0;
  g_crumbs.lastConnectMs = 0; g_crumbs.lastBulkReqMs = 0; g_crumbs.deathMs = 0;
  g_crumbs.loopPhase = 0; g_crumbs.blePhase = 0; g_crumbs.samplerPhase = 0; g_crumbs.bulkOp = 0;
  g_crumbs.starved = 0; g_crumbs.connected = 0; g_crumbs.bleNotifyPhase = 0; g_crumbs.pad[0] = 0;
}

crash::Crumbs snapshotCrumbs() {
  crash::Crumbs c;
  c.magic = g_crumbs.magic;
  c.loopFedMs = g_crumbs.loopFedMs;         c.samplerFedMs = g_crumbs.samplerFedMs;
  c.lastConnectMs = g_crumbs.lastConnectMs; c.lastBulkReqMs = g_crumbs.lastBulkReqMs;
  c.deathMs = g_crumbs.deathMs;
  c.loopPhase = g_crumbs.loopPhase; c.blePhase = g_crumbs.blePhase;
  c.samplerPhase = g_crumbs.samplerPhase; c.bulkOp = g_crumbs.bulkOp;
  c.starved = g_crumbs.starved; c.connected = g_crumbs.connected;
  c.bleNotifyPhase = g_crumbs.bleNotifyPhase;
  c.pad[0] = 0;
  return c;
}

const char *bulkOpName(uint8_t op) {
  switch (op) {
    case 0:                   return "none";
    case BULK_LIST_CRANKS:    return "ListCranks";
    case BULK_CRANK_WAVEFORM: return "CrankWaveform";
    case BULK_SAMPLES:        return "Samples";
    case BULK_ABORT:          return "Abort";
    default:                  return "?";
  }
}

/** "11.0 s" from deciseconds, or "n/a" for the sentinel. */
void fmtDs(char *out, size_t n, uint16_t ds) {
  if (ds == 0xFFFF) snprintf(out, n, "n/a");
  else              snprintf(out, n, "%s%u.%u s", ds == 0xFFFE ? ">" : "", ds / 10u, ds % 10u);
}

}  // namespace

/* -------------------------------------------------------------------------- *
 * The task watchdog's ISR hook.
 *
 * ⚠️ THIS OVERRIDES A WEAK SYMBOL IN libesp_system.a (task_wdt.c.obj: `w F
 * esp_task_wdt_isr_user_handler`, checked with nm). IDF 4.4's task_wdt_isr
 * prints the starved task list, calls this, sets the TASK_WDT reset hint and
 * abort()s into the panic handler, which writes the core dump and restarts.
 * It runs with the TWDT spinlock HELD, so: no TWDT API, no LOG, no flash, no
 * malloc, no FreeRTOS call. What it does: one esp_timer_get_time (IRAM), one
 * __divdi3 (ROM) for the /1000, three loads and three stores to RTC memory -
 * nowMs() and starvedBits() are both always_inline, so nothing of ours is
 * called out of line (see nowMs for the build that got this wrong). The
 * verdict is computed HERE, at the instant of death, because nothing after
 * abort() runs our code again until the next boot.
 *
 * ⚠️ IT IS IN A src/ FILE ON PURPOSE. PlatformIO links src/ objects directly;
 * an object in lib/ goes into an archive, and the linker only pulls an archive
 * member that resolves an undefined reference - a weak override nobody
 * references would be silently dropped and the hook would stay the empty one.
 * -------------------------------------------------------------------------- */
extern "C" void IRAM_ATTR esp_task_wdt_isr_user_handler(void) {
  const uint32_t now = nowMs();
  g_crumbs.deathMs = now;
  g_crumbs.starved = crash::starvedBits(now, g_crumbs.loopFedMs, g_crumbs.samplerFedMs,
                                        g_sampler_subscribed);
  g_crumbs.magic   = crash::kDeathMagic;   // last: everything above is in place when this says so
}

namespace crash {

// ---- the setters ------------------------------------------------------------
void loopFed()                { g_crumbs.loopFedMs = nowMs(); }
void loopPhase(uint8_t p)     { g_crumbs.loopPhase = p; }
void samplerFed()             { g_crumbs.samplerFedMs = nowMs(); }
void samplerPhase(uint8_t p)  { g_crumbs.samplerPhase = p; }
void samplerSubscribed(bool on) { g_sampler_subscribed = on; }
// ⚠️ ONE WRITER TASK PER BYTE. blePhase is written only from Bluedroid callbacks
// (core 0), bleNotifyPhase only from loopTask (core 1): that is what makes a
// plain load+store swap, and the save/restore pairs built on it, correct. The
// invariant had to be ENFORCED rather than assumed: NotifyStatusCallbacks::
// onStatus is a "callback" that the framework runs on whichever task called
// notify() - loopTask for telemetry and bulk - and a BleScope in it made
// loopTask a second writer of blePhase; it now holds no scope. A scope of the
// wrong kind at any call site reintroduces the cross-core stale value that
// test/wire_vectors.cpp and test/crashreport_vectors.cpp pin against.
uint8_t blePhaseSwap(uint8_t p) {
  const uint8_t prev = g_crumbs.blePhase;
  g_crumbs.blePhase = p;
  return prev;
}
uint8_t bleNotifyPhaseSwap(uint8_t p) {
  const uint8_t prev = g_crumbs.bleNotifyPhase;
  g_crumbs.bleNotifyPhase = p;
  return prev;
}
void connected(bool on) {
  if (on) {
    // A new session: the bulk stamp belongs to the last one. Cleared so
    // "since the bulk request" is this session's, and 0xFFFF until one is armed.
    g_crumbs.lastBulkReqMs = 0;
    g_crumbs.bulkOp        = 0;
    g_crumbs.lastConnectMs = nowMs();
    g_crumbs.connected     = 1;
  } else {
    g_crumbs.connected = 0;
    g_crumbs.bulkOp    = 0;        // onDisconnect drops the parked request too
  }
}
void bulkReq(uint8_t op) {
  // The stamp is the moment a request was ARMED - sync start - and it stays
  // through the transfer's end so "death 11 s after the request" is readable
  // whether or not the transfer had finished. Only the in-flight marker clears.
  if (op) g_crumbs.lastBulkReqMs = nowMs();
  g_crumbs.bulkOp = op;
}

/* -------------------------------------------------------------------------- *
 * The boot report. Called from setup() after LOG.begin() and before BLE.begin()
 * - Ble::begin packs DeviceInfo once, so the report has to exist by then.
 * -------------------------------------------------------------------------- */
void bootReport() {
  // 1. The reason, 2. the crumbs - BEFORE anything else can touch them.
  g_reason = (uint8_t)esp_reset_reason();
  const Crumbs c = snapshotCrumbs();
  // 3. Clear, then arm the live magic: a later power-on never re-reports this
  //    death, and a later PANIC still has this boot's phases to show.
  clearCrumbs();
  g_crumbs.magic = kLiveMagic;

  // 4. The core dump the panic handler wrote - if one is there. The image is
  //    KEPT: Chris may still want to pull it over USB. `crash erase` is the
  //    only eraser, and it is console-only.
  g_image_present = (esp_core_dump_image_check() == ESP_OK);
  g_summary_ok    = g_image_present && (esp_core_dump_get_summary(&g_summary) == ESP_OK);

  // 5. The decision, pure and pinned on the host.
  g_report = buildReport(g_reason, c, g_image_present, g_summary_ok,
                         g_summary_ok ? g_summary.exc_pc : 0u);
  g_last   = (g_report.flags & kFlagCrumbsValid) ? c : Crumbs{};

  LOG("Crash report: summary struct", (unsigned)sizeof(g_summary), "bytes in .bss");
  printReport();
}

const Report &report()     { return g_report; }
const Crumbs &lastCrumbs() { return g_last; }

void printReport() {
  const Report &r = g_report;
  char line[208];   // "  backtrace:" + 16 x " 0x%08lX" + " (corrupted)" = 200 + NUL
  snprintf(line, sizeof line, "Crash report (DeviceInfo 16-29): reset %u %s, flags 0x%02X",
           r.resetReason, resetReasonName(r.resetReason), r.flags);
  LOG(line);
  LOG(" ", (r.flags & kFlagCrumbsValid)    ? "crumbs valid;" : "no crumbs for this reset (power-on, or a deliberate reboot);",
           (r.flags & kFlagStarvedLoop)    ? "loopTask STARVED;" : "",
           (r.flags & kFlagStarvedSampler) ? "sampler STARVED;" : "",
           (r.flags & kFlagStarvedIdle0)   ? "IDLE0 starved (by elimination: both of ours fed);" : "",
           (r.flags & kFlagWasConnected)   ? "phone connected at death;" : "",
           (r.flags & kFlagCoreSummaryOk)  ? "core dump summary ok;" : "no core dump summary;",
           (r.flags & kFlagCoredumpStale)  ? "dump is STALE (an earlier crash)" : "");
  if (r.flags & kFlagCrumbsValid) {
    snprintf(line, sizeof line, "  loop phase %u %s | BLE phase %u %s | sampler phase %u %s | bulk op %u %s",
             r.loopPhase, loopPhaseName(r.loopPhase), r.blePhase, blePhaseName(r.blePhase),
             r.samplerPhase, samplerPhaseName(r.samplerPhase), r.bulkOp, bulkOpName(r.bulkOp));
    LOG(line);
    // Byte 19 above is derived (CrashReport.h reportedBlePhase); the two bytes it
    // came from, so the bench sees what each task was doing.
    snprintf(line, sizeof line, "  BLE raw: host-task callback %u %s | loopTask notify %u %s",
             g_last.blePhase, blePhaseName(g_last.blePhase),
             g_last.bleNotifyPhase, blePhaseName(g_last.bleNotifyPhase));
    LOG(line);
    char a[16], b[16];
    fmtDs(a, sizeof a, r.dsSinceConnect);
    fmtDs(b, sizeof b, r.dsSinceBulk);
    snprintf(line, sizeof line, "  death %s after the last connect, %s after the last bulk request", a, b);
    LOG(line, g_last.magic == kDeathMagic ? "" : "(death time = the last feed; the ISR did not run)");
    snprintf(line, sizeof line, "  crumbs ms: loopFed %lu samplerFed %lu connect %lu bulkReq %lu death %lu",
             (unsigned long)g_last.loopFedMs, (unsigned long)g_last.samplerFedMs,
             (unsigned long)g_last.lastConnectMs, (unsigned long)g_last.lastBulkReqMs,
             (unsigned long)g_last.deathMs);
    LOG(line);
  }
  if (!g_image_present) {
    LOG("Core dump: none on the partition");
    return;
  }
  if (!g_summary_ok) {
    LOG("Core dump: an image is on the partition but its summary could not be read -"
        " pull it over USB (below)");
  } else {
    // exc_task is char[16] with no guarantee of a terminator; the SHA is a string.
    char task[17]; memcpy(task, g_summary.exc_task, 16); task[16] = '\0';
    char sha[APP_ELF_SHA256_SZ]; memcpy(sha, g_summary.app_elf_sha256, sizeof sha); sha[sizeof sha - 1] = '\0';
    snprintf(line, sizeof line, "Core dump: task \"%s\" pc 0x%08lX cause %lu vaddr 0x%08lX%s",
             task, (unsigned long)g_summary.exc_pc, (unsigned long)g_summary.ex_info.exc_cause,
             (unsigned long)g_summary.ex_info.exc_vaddr,
             (r.flags & kFlagCoredumpStale) ? "  (STALE: from an EARLIER crash, not this reset)" : "  (this reset)");
    LOG(line);
    // For a TASK_WDT death this is the task the ISR interrupted on core 0, not
    // the starved one - the crumbs above carry that. The other tasks' frames
    // are in the full dump.
    size_t n = 0;
    n += snprintf(line + n, sizeof line - n, "  backtrace:");
    const uint32_t depth = g_summary.exc_bt_info.depth > 16 ? 16 : g_summary.exc_bt_info.depth;
    for (uint32_t i = 0; i < depth && n < sizeof line - 12; ++i)
      n += snprintf(line + n, sizeof line - n, " 0x%08lX", (unsigned long)g_summary.exc_bt_info.bt[i]);
    if (g_summary.exc_bt_info.corrupted) snprintf(line + n, sizeof line - n, " (corrupted)");
    LOG(line);
    snprintf(line, sizeof line, "  app ELF sha256 starts %s - match `esptool.py image_info --version 2 firmware.bin`", sha);
    LOG(line);
  }
  LOG("  To decode (needs the EXACT firmware.elf of the build that crashed; the release run archives it):");
  LOG("    esptool.py --chip esp32 read_flash 0x3F0000 0x10000 coredump.bin");
  LOG("    esp-coredump --chip esp32 info_corefile --core coredump.bin --core-format raw firmware.elf");
  LOG("  `crash erase` erases the image once it has been pulled.");
}

bool eraseCoredump() {
  const esp_err_t e = esp_core_dump_image_erase();
  if (e == ESP_OK) {
    g_image_present = false;
    g_summary_ok    = false;
    g_report.flags &= (uint8_t)~(kFlagCoreSummaryOk | kFlagCoredumpStale);
    g_report.excPc  = 0;
    LOG("Core dump erased. DeviceInfo re-publishes without it at the next boot.");
    return true;
  }
  LOG("Core dump erase FAILED, esp_err", (int)e);
  return false;
}

}  // namespace crash
