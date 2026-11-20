// The main.cpp wiring that no host build can execute, pinned as SOURCE TEXT.
//
//   c++ -std=c++17 -O1 -Wall -Wextra -o /tmp/mwv test/mainwiring_vectors.cpp && /tmp/mwv
//   (run from the repository root: it reads src/main.cpp, src/SocStore.*, src/Sampler.cpp)
//
// ⚠️ main.cpp INCLUDES Arduino.h AND CANNOT BE COMPILED ON A HOST, so every
// wiring defect it has ever shipped - a tracker fed and never anchored, a
// virgin RawState published as a measurement, markHealthy() at the end of
// setup() - compiled, passed every pure vector suite, and reached the board.
// These checks are the same shape as ota_vectors.cpp's last section: they read
// the file and assert that the call that fixes each finding is present, in the
// function it must be in, and in the order the comments say is load-bearing.
// They cannot prove the board behaves; they prove the wiring was not dropped.
// Written 2026-10-01; scripts/run_host_tests.sh runs it with every other suite.

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>
#include <algorithm>
#include <dirent.h>

static int fails = 0;

static std::string readAll(const char* path) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return std::string();
  std::string all;
  char chunk[4096];
  size_t n;
  while ((n = std::fread(chunk, 1, sizeof(chunk), f)) > 0) all.append(chunk, n);
  std::fclose(f);
  return all;
}

/** The text of one function, from its signature to the first "\n}\n". */
static std::string functionBody(const std::string& all, const char* signature) {
  const size_t at = all.find(signature);
  if (at == std::string::npos) return std::string();
  const size_t end = all.find("\n}\n", at);
  return end == std::string::npos ? std::string() : all.substr(at, end - at);
}
static size_t count(const std::string& s, const char* needle) {
  size_t n = 0;
  for (size_t at = s.find(needle); at != std::string::npos; at = s.find(needle, at + 1)) ++n;
  return n;
}
static bool has(const std::string& s, const char* needle) { return s.find(needle) != std::string::npos; }
/** The text from `from` up to (not including) the first `to` after it; empty if either is missing. */
static std::string between(const std::string& s, const char* from, const char* to) {
  const size_t a = s.find(from);
  if (a == std::string::npos) return std::string();
  const size_t b = s.find(to, a);
  return b == std::string::npos ? std::string() : s.substr(a, b - a);
}
static bool endsWith(const std::string& s, const char* tail) {
  const size_t n = std::strlen(tail);
  return s.size() >= n && s.compare(s.size() - n, n, tail) == 0;
}
/** dir/<name> for every .cpp/.h directly in dir, sorted (no recursion). */
static void listSources(const char* dir, std::vector<std::string>& out) {
  DIR* d = opendir(dir);
  if (!d) return;
  std::vector<std::string> found;
  while (dirent* e = readdir(d)) {
    const std::string name = e->d_name;
    if (endsWith(name, ".cpp") || endsWith(name, ".h")) found.push_back(std::string(dir) + "/" + name);
  }
  closedir(d);
  std::sort(found.begin(), found.end());
  out.insert(out.end(), found.begin(), found.end());
}
/** dir/<name> for every subdirectory of dir. */
static void listDirs(const char* dir, std::vector<std::string>& out) {
  DIR* d = opendir(dir);
  if (!d) return;
  while (dirent* e = readdir(d)) {
    if (e->d_name[0] == '.') continue;
    const std::string path = std::string(dir) + "/" + e->d_name;
    if (DIR* sub = opendir(path.c_str())) { closedir(sub); out.push_back(path); }
  }
  closedir(d);
  std::sort(out.begin(), out.end());
}
/** a appears, b appears, and a appears before b. */
static bool before(const std::string& s, const char* a, const char* b) {
  const size_t ia = s.find(a), ib = s.find(b);
  return ia != std::string::npos && ib != std::string::npos && ia < ib;
}
static void boolv(const char* what, bool got, bool want = true) {
  if (got != want) fails++;
  std::printf("%-78s %s\n", what, got == want ? "ok" : "FAIL");
}

int main() {
  const std::string mainCpp  = readAll("src/main.cpp");
  const std::string socH     = readAll("src/SocStore.h");
  const std::string socCpp   = readAll("src/SocStore.cpp");
  const std::string sampler  = readAll("src/Sampler.cpp");
  boolv("src/main.cpp readable (run from the tree root)",     !mainCpp.empty());
  boolv("src/SocStore.h / .cpp readable",                      !socH.empty() && !socCpp.empty());
  boolv("src/Sampler.cpp readable",                            !sampler.empty());
  if (fails) { std::puts("cannot continue"); return 1; }

  const std::string setupB = functionBody(mainCpp, "void setup() {");
  const std::string loopB  = functionBody(mainCpp, "void loop() {");
  const std::string pollB  = functionBody(mainCpp, "static void pollEstimators() {");
  boolv("setup(), loop() and pollEstimators() found", !setupB.empty() && !loopB.empty() && !pollB.empty());

  std::puts("\n-- X-04: the publish block runs on every pass, and a virgin frame is marked --");
  boolv("pollEstimators has no unconditional `if (!isfinite(a.volts)) return;`",
        !has(pollB, "if (!isfinite(a.volts)) return;"));
  boolv("pollEstimators publishes live::kRawEstimatorsRan",      has(pollB, "kRawEstimatorsRan"));
  boolv("pollEstimators publishes socstore::lastSaveEpoch()",    has(pollB, "socstore::lastSaveEpoch()"));
  boolv("main.cpp no longer publishes snapshot().savedAtEpoch",  !has(mainCpp, "snapshot().savedAtEpoch"));
  boolv("setup() fills RawState (seqlocked) after socstore::applyTo",
        before(setupB, "socstore::applyTo", "live::beginRawWrite"));
  boolv("SocStore.h declares uint32_t lastSaveEpoch()",         has(socH, "uint32_t lastSaveEpoch();"));
  boolv("SocStore.cpp keeps last_save_epoch_ separate from snap_",
        has(socCpp, "last_save_epoch_") && has(functionBody(socCpp, "bool saveNow("), "last_save_epoch_ = nowEpoch"));
  boolv("SocStore::begin seeds last_save_epoch_ from the restored stamp",
        has(functionBody(socCpp, "void begin() {"), "last_save_epoch_ = snap_.savedAtEpoch"));
  boolv("saveNow() does not mutate snap_ (restore/guard semantics kept)",
        !has(functionBody(socCpp, "bool saveNow("), "snap_."));

  std::puts("\n-- FW-02: every RawState write block is bracketed by the seqlock helpers --");
  boolv("at least two beginRawWrite blocks in pollEstimators",  count(pollB, "live::beginRawWrite(") >= 2);
  boolv("begin and end counts match across main.cpp",
        count(mainCpp, "live::beginRawWrite(") == count(mainCpp, "live::endRawWrite(") && count(mainCpp, "live::beginRawWrite(") >= 3);
  boolv("no bare seq++ on the shared struct",                   !has(mainCpp, ".seq++"));

  std::puts("\n-- X-05 / X-03 / FW-03: the new RawState fields are written every pass --");
  boolv("rs.carState written from the classifier state",       has(pollB, "rs.carState"));
  boolv("rs.capacityAh written",                                has(pollB, "rs.capacityAh"));
  boolv("rs.minFreeHeap = esp_get_minimum_free_heap_size()",
        has(pollB, "rs.minFreeHeap") && has(pollB, "esp_get_minimum_free_heap_size()"));
  boolv("capacity re-read from BLE.ratedCca() AND BLE.ratedAh()",
        has(mainCpp, "BLE.ratedAh()") && has(mainCpp, "BLE.ratedCca()"));
  boolv("two-argument setCapacity(cca, ah) in use",            has(mainCpp, "setCapacity((float)cca, (float)ah)") || has(mainCpp, "g_soc.setCapacity(cca, ah)"));
  boolv("socPct published only when anchored AND capacityAh() > 0",
        has(pollB, "g_soc.anchored() && g_soc.capacityAh() > 0.0f"));
  boolv("rs.anchored is never cleared by main.cpp (no `anchored = 0` store)", !has(mainCpp, "rs.anchored     = 0;"));

  std::puts("\n-- X-01 / X-10: OCV -> SOC uses the commissioned chemistry; the settled method is named --");
  boolv("socFromOcv(ocv.volts, BLE.chemistry(), ...) in use",  has(pollB, "est::socFromOcv(ocv.volts, commissionedChemistry(), g_temp_c)") && has(mainCpp, "BLE.chemistry()"));
  boolv("the one-argument socFromOcv(ocv.volts) is gone",      !has(mainCpp, "est::socFromOcv(ocv.volts)"));
  boolv("unknown chemistry byte is LOGged (est::isChemistry)", has(mainCpp, "est::isChemistry("));
  boolv("log lines name 'settled window-2 mean' for SettledTerminal",
        has(mainCpp, "settled window-2 mean") && has(mainCpp, "Method::SettledTerminal"));

  std::puts("\n-- X-02 (+B07): SOH from the finished-crank mailbox through the fail-closed gate --");
  boolv("Sampler.takeFinishedCrank() consumed",                has(pollB, "Sampler.takeFinishedCrank("));
  boolv("the crankCount() diff (g_last_crank_count) is gone",  !has(mainCpp, "g_last_crank_count") && !has(pollB, "Sampler.crankCount()"));
  boolv("one boot-time loadCrankMeta(0) in setup()",           has(setupB, "Store.loadCrankMeta(0") && !has(pollB, "Store.loadCrankMeta("));
  boolv("g_last_soh_seq set from Store.highestCrankSeq() in setup()",
        has(setupB, "g_last_soh_seq = Store.highestCrankSeq()"));
  // 0.40.0: R_new comes through rintrend::rNewOf - a new battery's learned
  // R25, else est::rNewRuleOfThumb (pinned in rintrend_vectors.cpp).
  boolv("est::sohGate / sohGateName / sohRatioPct / rintrend::rNewOf in use",
        has(mainCpp, "est::sohGate(") && has(mainCpp, "est::sohGateName(") &&
        has(mainCpp, "est::sohRatioPct(") && has(mainCpp, "rintrend::rNewOf("));
  boolv("the CDR comparison forms are no longer the published SOH",
        !has(mainCpp, "est::sohFromR0(") && !has(mainCpp, "est::rNewFromCca("));
  boolv("R0 normalised with the RECORD's temp_c, never a 25 C substitute",
        has(mainCpp, "est::normaliseR0(m.r_int, m.temp_c)") && !has(functionBody(mainCpp, "static void evaluateCrankForSoh("), "25.0f") && !has(functionBody(mainCpp, "static void evaluateCrankForSoh("), "g_temp_c"));
  boolv("static_assert pins kSohRejectCflags against CrankRecord.h",
        has(mainCpp, "static_assert(est::kSohRejectCflags == (kCflagCurrentClipped | kCflagRestUncertain | kCflagNoStart)"));

  std::puts("\n-- FD2: the conversion path never prints; loopTask prints what it noted --");
  {
    const std::string samplerCpp = readAll("src/Sampler.cpp");
    const std::string task = functionBody(samplerCpp, "void samplerTask(");
    boolv("samplerTask has a body to read", !task.empty());
    boolv("no CRANK MISSED print on the conversion path", !has(task, "CRANK MISSED"));
    boolv("no CRANK: triggered print on the conversion path", !has(task, "CRANK: triggered"));
    boolv("the sampler notes the near miss", has(task, "g_deferred.miss = true"));
    boolv("the sampler notes the trigger", has(task, "g_deferred.trig = true"));
    boolv("printDeferredLog prints both", has(samplerCpp, "CRANK MISSED") && has(samplerCpp, "CRANK: triggered"));
    boolv("loopTask calls printDeferredLog", has(mainCpp, "Sampler.printDeferredLog();"));
  }

  std::puts("\n-- FW-04: the flash hold is decided every pass, before Store.poll() --");
  boolv("Store.setFlashHold(store::flashHold(...)) called",     has(mainCpp, "Store.setFlashHold(store::flashHold("));
  boolv("g_left_key_ms tracked; never-left passes UINT32_MAX",  has(mainCpp, "g_left_key_ms") && has(mainCpp, "UINT32_MAX"));
  boolv("in loop(), the hold is set BEFORE Store.poll()",       before(loopB, "FlashHold", "Store.poll();"));

  std::puts("\n-- FW-11: the image confirms itself from loop(), not from setup() --");
  boolv("ota::markHealthy() no longer called from setup()",     !has(setupB, "ota::markHealthy();"));
  boolv("rollback decision FIRST, then LOG.begin, then bootReport",
        before(setupB, "ota::beginAndCheckRollback();", "LOG.begin(") && before(setupB, "LOG.begin(", "ota::bootReport()"));
  boolv("ota::pollHealth(millis(), ++g_loop_passes, Sampler.snapshot().samples, AdcSense.isOnline()) in loop()",
        has(loopB, "ota::pollHealth(millis(), ++g_loop_passes, Sampler.snapshot().samples, AdcSense.isOnline())"));

  std::puts("\n-- FW-10 / FW-06: temperature is read whatever `mon` says; only the printing is gated --");
  boolv("TempSense.poll() runs before (outside) the monitorEnabled block",
        before(loopB, "TempSense.poll();", "if (Console.monitorEnabled())"));
  boolv("TempSense.setVerbose(Console.monitorEnabled()) called",
        has(loopB, "TempSense.setVerbose(Console.monitorEnabled())"));
  boolv("zero correction refreshed from the cached temperature, outside the block",
        before(loopB, "AdcSense.refreshZeroForTemperature(TempSense.cachedCelsius())", "if (Console.monitorEnabled())"));
  boolv("the parameterless refreshZeroForTemperature() (I2C per pass) is not used in loop()",
        !has(loopB, "refreshZeroForTemperature()"));

  std::puts("\n-- FW-13 / FW-17 / FW-COMMENTS: dead constant and stale comments --");
  boolv("kRestForOcvMs deleted",                                !has(mainCpp, "kRestForOcvMs"));
  boolv("header no longer claims a Battery Service placeholder or an RX echo",
        !has(mainCpp, "0x180F") && !has(mainCpp, "echoes it on TX"));
  boolv("reset reason comment says it is on the wire as STATUS byte 28",   has(mainCpp, "STATUS byte 28"));
  boolv("'placeholder' gone from main.cpp",                     !has(mainCpp, "placeholder"));

  std::puts("\n-- W2-094: live::Estimates.r0Ohm was written and read nowhere - deleted --");
  {
    // ⚠️ A WRITE-ONLY FIELD IN A STRUCT NAMED "Estimates" READS AS PUBLISHED.
    // r0Ohm was set in pollEstimators() and read by nothing - not the wire,
    // not the console - so a reader of Live.h believed the board published
    // its smoothed R25. Only the dead copy went; if a reader is ever wanted,
    // add the field back WITH the reader.
    const std::string liveH = readAll("src/Live.h");
    boolv("src/Live.h readable",                                   !liveH.empty());
    boolv("Live.h no longer declares r0Ohm",                       !has(liveH, "r0Ohm"));
    boolv("main.cpp no longer writes est.r0Ohm",                   !has(mainCpp, "r0Ohm"));
    // 0.40.0: the RAM-only g_r0_smoothed re-seeded at every boot (about one
    // per app sync); at 5 % new weight that would pin SOH to the first crank
    // after each reset. SOH reads the PERSISTED Rin baseline instead.
    boolv("...and SOH comes from the persisted Rin baseline, g_r0_smoothed gone",
          has(mainCpp, "est::sohRatioPct(base.r25, rNew)") && !has(mainCpp, "g_r0_smoothed"));
  }

  std::puts("\n-- fw-final: comments that would mislead the next diagnosis --");
  {
    // ⚠️ A CODE COMMENT IS WHERE THE NEXT SESSION STARTS ITS DIAGNOSIS. Ble.cpp
    // named the SetTime/NVS path "the first suspect" for the ~13 s resets;
    // docs/RESET_INVESTIGATION_2026-10-01.md refuted that from data (the
    // resets also follow periodic syncs that send no SetTime). Three wrong
    // diagnoses have already shipped on one fault in this project.
    const std::string ble = readAll("lib/Ble/src/Ble.cpp");
    const std::string est = readAll("src/Estimate.h");
    boolv("lib/Ble/src/Ble.cpp and src/Estimate.h readable",      !ble.empty() && !est.empty());
    boolv("Ble.cpp no longer calls SetTime/NVS 'the first suspect'", !has(ble, "first suspect"));
    boolv("...and points at docs/RESET_INVESTIGATION_2026-10-01.md",
          has(ble, "docs/RESET_INVESTIGATION_2026-10-01.md"));
    boolv("...and says the block is hygiene, not the reset's cause",
          has(ble, "hygiene") && has(ble, "periodic sync"));
    // Estimate.h claimed sohGate was "the app's isMeasurementGrade, in the
    // same order". It is not: the board refuses cold cranks (tempC <= 0 C)
    // that the app admits and normalises. The gate is NOT changed here (a
    // product decision recorded in OPEN_WORK); only the claim is.
    boolv("Estimate.h no longer claims sohGate is the app's gate 'in the same order'",
          !has(est, "isMeasurementGrade, in the same order"));
    boolv("...and states the cold-crank divergence",
          has(est, "NOT THE APP'S GATE") && has(est, "admits and") && has(est, "normalises cold cranks"));
    boolv("the board's Cold refusal itself is unchanged (tempC <= 0.0f -> Cold)",
          has(est, "if (tempC <= 0.0f)                           return SohGate::Cold;"));
  }

  std::puts("\n-- Sampler.cpp (wave-2 hand-off): seq seed and the busy-scratch message --");
  boolv("Sampler::begin seeds g_seq from BOTH rings",
        has(functionBody(sampler, "bool SamplerClass::begin() {"), "Store.highestMetaSeq()"));
  boolv("printCrank says why scratch was refused during a transfer",
        has(sampler, "scratch busy with a BLE transfer"));

  /* ---- fw-diag: the crash report's crumbs ---------------------------------- *
   * The watchdog ISR can only name the starved task and its phase if every
   * step of loop() and of the sampler pass leaves a crumb BEFORE it runs, and
   * the feed stamp is the first thing in the pass. A step added to loop()
   * without a phase before it inherits the previous step's name in every
   * report from then on, so the order is pinned, not just the presence.
   * -------------------------------------------------------------------------- */
  std::puts("\n-- fw-diag: crash::loopFed() first, a phase before every step of loop(), Idle last --");
  boolv("main.cpp includes CrashReport.h",                       has(mainCpp, "#include \"CrashReport.h\""));
  boolv("crash::loopFed() is the FIRST statement of loop()",
        has(loopB, "crash::loopFed();") && before(loopB, "crash::loopFed();", "BLE.poll();")
        && loopB.find("crash::loopFed();") < loopB.find("crash::loopPhase("));
  boolv("LP_BlePoll before BLE.poll()",                          before(loopB, "crash::loopPhase(crash::LP_BlePoll);", "BLE.poll();"));
  boolv("LP_Estimators before pollEstimators()",                 before(loopB, "crash::loopPhase(crash::LP_Estimators);", "pollEstimators();"));
  boolv("LP_Console before Console.poll()",                      before(loopB, "crash::loopPhase(crash::LP_Console);", "Console.poll();"));
  boolv("LP_TempSense before TempSense.poll()",                  before(loopB, "crash::loopPhase(crash::LP_TempSense);", "TempSense.poll();"));
  boolv("LP_Monitor before the monitorEnabled block",            before(loopB, "crash::loopPhase(crash::LP_Monitor);", "if (Console.monitorEnabled())"));
  boolv("LP_FlashHold before applyFlashHold()",                  before(loopB, "crash::loopPhase(crash::LP_FlashHold);", "applyFlashHold();"));
  boolv("LP_StorePoll before Store.poll()",                      before(loopB, "crash::loopPhase(crash::LP_StorePoll);", "Store.poll();"));
  boolv("LP_StatusLed before StatusLed.update()",                before(loopB, "crash::loopPhase(crash::LP_StatusLed);", "StatusLed.update();"));
  boolv("LP_OtaHealth before ota::pollHealth()",                 before(loopB, "crash::loopPhase(crash::LP_OtaHealth);", "ota::pollHealth("));
  boolv("LP_Yield before delay(20)",                             before(loopB, "crash::loopPhase(crash::LP_Yield);", "delay(20);"));
  boolv("LP_Idle AFTER delay(20), the last statement",
        before(loopB, "delay(20);", "crash::loopPhase(crash::LP_Idle);")
        && loopB.rfind("crash::loopPhase(") == loopB.find("crash::loopPhase(crash::LP_Idle);"));
  boolv("the steps are in call order: BlePoll < Estimators < Console < TempSense < Monitor < FlashHold < StorePoll < StatusLed < OtaHealth < Yield",
        before(loopB, "LP_BlePoll", "LP_Estimators") && before(loopB, "LP_Estimators", "LP_Console")
        && before(loopB, "LP_Console", "LP_TempSense") && before(loopB, "LP_TempSense", "LP_Monitor")
        && before(loopB, "LP_Monitor", "LP_FlashHold") && before(loopB, "LP_FlashHold", "LP_StorePoll")
        && before(loopB, "LP_StorePoll", "LP_StatusLed") && before(loopB, "LP_StatusLed", "LP_OtaHealth")
        && before(loopB, "LP_OtaHealth", "LP_Yield"));
  boolv("pollEstimators brackets BOTH socstore writes with LP_SocStore and restores LP_Estimators",
        count(pollB, "crash::loopPhase(crash::LP_SocStore);") == 2
        && count(pollB, "crash::loopPhase(crash::LP_Estimators);") == 2
        && before(pollB, "crash::loopPhase(crash::LP_SocStore);", "socstore::saveNow(")
        && before(pollB, "socstore::saveNow(", "crash::loopPhase(crash::LP_Estimators);")
        && pollB.rfind("crash::loopPhase(crash::LP_SocStore);") < pollB.find("socstore::poll(")
        && pollB.find("socstore::poll(") < pollB.rfind("crash::loopPhase(crash::LP_Estimators);"));

  std::puts("\n-- fw-diag: setup() takes the boot report after LOG.begin and BEFORE BLE.begin() --");
  boolv("crash::bootReport() in setup()",                        has(setupB, "crash::bootReport();"));
  // The OTA line is printed through bootlog::update() since 0.29.2 (a field of
  // the LAST RESET section); the order it pins is unchanged.
  boolv("...after the OTA line, bootlog::update(ota::bootReport())",
        before(setupB, "bootlog::update(ota::bootReport());", "crash::bootReport();"));
  boolv("...before BLE.begin(), which packs DeviceInfo once",    before(setupB, "crash::bootReport();", "BLE.begin();"));

  std::puts("\n-- fw-diag: the sampler feeds the crumb beside the watchdog and names its steps --");
  const std::string task = functionBody(sampler, "static void samplerTask(void *) {");
  const std::string fin  = functionBody(sampler, "void finishCrank() {");
  boolv("Sampler.cpp includes CrashReport.h",                    has(sampler, "#include \"CrashReport.h\""));
  boolv("samplerTask found",                                     !task.empty() && !fin.empty());
  boolv("crash::samplerFed() right after esp_task_wdt_reset() at the top of the pass",
        has(task, "esp_task_wdt_reset();\n    crash::samplerFed();"));
  boolv("SP_Parked before vTaskDelay",                           before(task, "crash::samplerPhase(crash::SP_Parked);", "vTaskDelay("));
  boolv("SP_WaitDrdy before ulTaskNotifyTake",                   before(task, "crash::samplerPhase(crash::SP_WaitDrdy);", "ulTaskNotifyTake("));
  boolv("SP_Sample before AdcSense.sampleNoWait()",              before(task, "crash::samplerPhase(crash::SP_Sample);", "AdcSense.sampleNoWait()"));
  boolv("SP_Accumulate after it, before the arithmetic",         before(task, "AdcSense.sampleNoWait()", "crash::samplerPhase(crash::SP_Accumulate);")
        && before(task, "crash::samplerPhase(crash::SP_Accumulate);", "portENTER_CRITICAL(&g_mux);"));
  boolv("SP_Top at the head of the pass",                        before(task, "crash::samplerPhase(crash::SP_Top);", "if (!g_want_run)"));
  // 0.34.0 (TEM-3) replaces "SP_CrankTemp before readCelsius": the crank no
  // longer reads the sensor at all - it takes the cached median, gated by
  // tempstuck::stampable (finite, in range, not stuck, <= 5 s old).
  boolv("finishCrank: SP_FinishCrank first, SP_CrankTemp before cachedCelsius, SP_SaveCrank before Store.saveCrank",
        fin.find("crash::samplerPhase(crash::SP_FinishCrank);") < fin.find("closeBucket();")
        && before(fin, "crash::samplerPhase(crash::SP_CrankTemp);", "TempSense.cachedCelsius()")
        && before(fin, "crash::samplerPhase(crash::SP_SaveCrank);", "Store.saveCrank("));
  // finishCrank ends on SP_FinishCrank (restored after SaveCrank) and returns
  // early from the gate, so the caller restores SP_Accumulate for the rest of
  // the conversion - otherwise the arithmetic after it reported FinishCrank.
  boolv("the caller restores SP_Accumulate right after finishCrank() returns",
        has(task, "finishCrank();\n        crash::samplerPhase(crash::SP_Accumulate);"));
  boolv("the subscribed flag follows every esp_task_wdt_add / _delete of the sampler task",
        count(sampler, "esp_task_wdt_add(g_task);\n  crash::samplerSubscribed(true);") == count(sampler, "esp_task_wdt_add(g_task);")
        && count(sampler, "esp_task_wdt_add(g_task);") == 2
        && count(sampler, "esp_task_wdt_delete(g_task);\n  crash::samplerSubscribed(false);") == count(sampler, "esp_task_wdt_delete(g_task);")
        && count(sampler, "esp_task_wdt_delete(g_task);") == 1);
  boolv("no crumb inside the per-conversion critical section",
        !has(task.substr(task.find("portENTER_CRITICAL(&g_mux);"), task.find("portEXIT_CRITICAL(&g_mux);") - task.find("portENTER_CRITICAL(&g_mux);")), "crash::"));

  /* ---- fw-diag: the watchdog ISR hook makes no call into flash ---------------- *
   * esp_task_wdt_isr_user_handler is IRAM_ATTR, but an IRAM function that CALLS
   * a flash-resident helper is only as IRAM as its callee. The first build of
   * the hook did exactly that: its ms helper was a plain `inline` that -Os kept
   * out of line (five call sites), so the hook's one call went to
   * .flash.text (0x400da214, found with nm/objdump on the ELF). A host cannot
   * see the linker's placement, so this pins the source: the helper must be
   * always_inline, which leaves no out-of-line body for the linker to place
   * anywhere, and the ISR must call nothing else of ours. The objdump of each
   * build is the real check; the commit that fixed it quotes one.
   * -------------------------------------------------------------------------- */
  std::puts("\n-- fw-diag: the TWDT ISR hook calls nothing in flash --");
  const std::string crashCpp = readAll("src/CrashReport.cpp");
  const std::string hook     = functionBody(crashCpp, "extern \"C\" void IRAM_ATTR esp_task_wdt_isr_user_handler(void) {");
  boolv("src/CrashReport.cpp readable; the hook found",             !crashCpp.empty() && !hook.empty());
  boolv("the ms helper is always_inline (no out-of-line copy for the linker to put in flash)",
        has(crashCpp, "inline __attribute__((always_inline)) uint32_t nowMs()"));
  boolv("the hook calls only nowMs() and crash::starvedBits() (both always_inline)",
        count(hook, "(") == count(hook, "nowMs()") + count(hook, "crash::starvedBits(") + 1 /* its own signature */
        && has(hook, "nowMs()") && has(hook, "crash::starvedBits("));
  boolv("the hook's comment names its real callees (esp_timer_get_time, the ROM __divdi3), not 'one ROM divide'",
        !has(crashCpp, "Four stores and one ROM divide") && has(crashCpp, "esp_timer_get_time") && has(crashCpp, "__divdi3")
        && !has(crashCpp, "__udivdi3"));

  /* ---- fw-diag: the console's `crash` and `crash erase` ---------------------- *
   * The boot report is printed once, at boot, before anything else; on a bench
   * that scrolls away. `crash` reprints it on demand; `crash erase` is the ONLY
   * eraser of the core-dump image and lives on the serial console alone -
   * never behind a BLE opcode (test/wire_vectors.cpp pins Ble.cpp free of it),
   * because the GATT server is unauthenticated and the dump is the evidence.
   * -------------------------------------------------------------------------- */
  std::puts("\n-- fw-diag: Console `crash` prints the report, `crash erase` is the only eraser --");
  const std::string console = readAll("src/Console.cpp");
  const std::string disp    = functionBody(console, "void ConsoleClass::dispatch(char *line) {");
  const std::string helpB   = functionBody(console, "void ConsoleClass::help() const {");
  boolv("src/Console.cpp readable; dispatch() and help() found",   !console.empty() && !disp.empty() && !helpB.empty());
  boolv("Console.cpp includes CrashReport.h",                       has(console, "#include \"CrashReport.h\""));
  boolv("dispatch handles `crash`",                                 has(disp, "is(line, \"crash\")"));
  boolv("`crash` prints the boot report: crash::printReport()",     has(disp, "crash::printReport();"));
  boolv("`crash erase` erases the image: crash::eraseCoredump()",   has(disp, "is(arg, \"erase\")") && has(disp, "crash::eraseCoredump();"));
  boolv("...and the erase is gated on the argument, not the bare command",
        before(disp, "is(arg, \"erase\")", "crash::eraseCoredump();")
        && disp.find("is(line, \"crash\")") < disp.find("is(arg, \"erase\")"));
  boolv("a `crash` argument that is not `erase` prints a usage line", has(disp, "usage: crash | crash erase"));
  boolv("help lists `crash`",                                        has(helpB, "LOG(\"crash "));
  boolv("help lists `crash erase`",                                  has(helpB, "LOG(\"crash erase"));
  boolv("eraseCoredump is called from Console.cpp and nowhere else in src/",
        count(console, "crash::eraseCoredump(") == 1 && !has(mainCpp, "eraseCoredump") && !has(sampler, "eraseCoredump"));
  boolv("the console never touches the crumbs or the ISR's verdict (read-only diagnostics)",
        !has(console, "crash::loopPhase") && !has(console, "crash::loopFed") && !has(console, "crash::connected")
        && !has(console, "crash::bulkReq") && !has(console, "crash::blePhaseSwap"));

  /* --------------------------------------------------------------------------
   * Audit item 18 (2026-10-09): the SOC counter is fed the sampler's full-rate
   * mean over the pass, from its OWN accumulator - never a.amps, and never by
   * draining intervalMean() or rewriting g_net_as, which telemetry owns.
   * -------------------------------------------------------------------------- */
  std::puts("\n-- item 18: g_soc.sample() integrates the full-rate interval, not one conversion --");
  // 0.34.0 (B4.7): the same full-rate interval, now through the current guard - the four-argument
  // chargeInterval and soc::passCharge replace intervalAmps on this path (pinned in the B4.7 block below).
  boolv("pollEstimators drains Sampler.chargeInterval before g_soc.sample",
        before(pollB, "Sampler.chargeInterval(&passAs, &passSeconds, &refusedAs, &refusedS);", "g_soc.sample(pc.amps, g_temp_c, pc.dt)"));
  boolv("pollEstimators no longer integrates the single conversion `g_soc.sample(a.amps`",
        !has(pollB, "g_soc.sample(a.amps"));
  boolv("pollEstimators never drains intervalMean (telemetry's) or re-anchors g_net_as",
        !has(pollB, "intervalMean") && !has(pollB, "anchorCoulomb"));
  boolv("the sampler task feeds every conversion to the guard's accumulator beside g_net_as",
        has(functionBody(sampler, "static void samplerTask(void *) {"), "g_guard.add(v, a, fs, dt_s);")
        && has(functionBody(sampler, "static void samplerTask(void *) {"), "if (usable) g_net_as += (double)a * dt_s;"));
  boolv("chargeInterval drains only the guard's accumulator, never g_net_as",
        has(functionBody(sampler, "void SamplerClass::chargeInterval("), "g_guard.drain();")
        && !has(functionBody(sampler, "void SamplerClass::chargeInterval("), "g_net_as"));

  /* --------------------------------------------------------------------------
   * 0.34.0 B4.7 (SOC-2, SOH-1, SOH-2, SOH-4/TEM-8, SOC-5): the guard on the
   * integrator, the sign-aware crank gate, the pre-trigger clip, the crank
   * stamps and the self-current - each wired where it must be.
   * -------------------------------------------------------------------------- */
  std::puts("\n-- 0.34.0 B4.7: the current guard, the crank gate's sign, the clip, the stamps --");
  {
    const std::string task = functionBody(sampler, "static void samplerTask(void *) {");
    const std::string fin  = functionBody(sampler, "void finishCrank() {");
    const std::string ci   = functionBody(sampler, "void SamplerClass::chargeInterval(");
    const std::string st   = functionBody(sampler, "void SamplerClass::start() {");
    boolv("chargeInterval is four-argument and drains accepted AND refused together",
          has(ci, "double *refused_as, double *refused_s)") && has(ci, "g_guard.acceptedAs")
          && has(ci, "g_guard.refusedAs") && has(ci, "g_guard.blankedAs") && before(ci, "g_guard.refusedS", "g_guard.drain();"));
    boolv("the four-argument chargeInterval feeds sample() through soc::passCharge (refused time unfilled)",
          before(pollB, "Sampler.chargeInterval(&passAs, &passSeconds, &refusedAs, &refusedS);",
                 "soc::passCharge(passAs, passSeconds, refusedS, a.amps, fallbackOk, dt)")
          && before(pollB, "soc::passCharge(", "if (pc.integrate) g_soc.sample(pc.amps, g_temp_c, pc.dt);")
          && count(pollB, "g_soc.sample(") - count(pollB, "g_soc.sample()") == 1);   // the prose says "g_soc.sample()"
    boolv("refused passes do not call sample(): the only call is behind pc.integrate",
          has(pollB, "if (pc.integrate) g_soc.sample(") && !has(pollB, "g_soc.sample(soc::intervalAmps("));
    boolv("the refusal minus the blanked part is noted on the tracker",
          has(pollB, "Sampler.lastBlanked(&blankedAs, &blankedS);")
          && has(pollB, "g_soc.noteRefused(refusedAs - blankedAs, refusedS - blankedS);"));
    boolv("the fallback conversion is judged by the same guard",
          has(pollB, "iguard::currentVerdict(a.volts, a.amps, fs) == iguard::IVerdict::Accept"));
    boolv("start() and a failed frame restart the blanking; only a CRC or non-finite frame's counts toward the flag",
          has(st, "g_blank_request = true;")
          && has(task, "if (!AdcSense.sampleNoWait()) { ++g_dropped; g_guard.restartBlanking(AdcSense.lastFailWasCrc()); continue; }")
          && has(task, "if (g_blank_request) { g_blank_request = false; g_guard.restartBlanking(false); }")
          && has(task, "if (!isfinite(v) || !isfinite(a)) { ++g_dropped; g_guard.restartBlanking(true); continue; }")
          && count(task, "restartBlanking(") == 3);
    boolv("full scale follows the calibrated shunt",
          has(task, "const float fs = iguard::fullScaleAmps(Calib.shuntOhms());"));
    boolv("RawState byte 2 bit 6 follows the tracker's refusals since the anchor",
          has(mainCpp, "if (g_soc.currentRefused()) rs.flags |= live::kRawCurrentRefused;"));
    boolv("the self-current is subtracted only under Calib.selfCurrentSet() (C15)",
          has(pollB, "g_soc.setSelfCurrent(Calib.selfCurrentSet() ? Calib.selfCurrentA() : 0.0f);")
          && count(mainCpp, "setSelfCurrent(") == 1);
    boolv("the crank gate feeds the sign watch and its Fault before any return",
          before(fin, "crank::gate(g_live.i_at_vmin, g_live.v_rest, g_live.v_min)",
                 "Fault.set(FaultId::CurrentSign, g_sign_watch.note(why, g_live.i_at_vmin));")
          && before(fin, "Fault.set(FaultId::CurrentSign", "if (why == crank::Reject::ChargeNotDraw) {")
          && has(fin, "CRANK REJECTED: current into battery"));
    boolv("the clip flag is cleared BEFORE the pre-trigger scan, and the scan can set it",
          before(task, "g_clipped_this_crank = false;", "crank::scanPreTrigger(g_live.wave, g_pre_points, bucketUs(),")
          && has(task, "crank::kPreClipFrac * fs, &g_live, &g_clipped_this_crank);")
          && count(task, "g_clipped_this_crank = false;") == 1);
    boolv("the stamps are applied after every other flag and before the save",
          before(fin, "if (g_clipped_this_crank) g_live.flags |= kCflagCurrentClipped;",
                 "g_live.flags = stampFlags(g_live.flags, r8, kCaptureRev, g_live.lost_samples);")
          && before(fin, "if (g_lost_this_crank > 0) g_live.flags |= kCflagSamplesLost;", "stampFlags(")
          && before(fin, "g_live.flags |= kCflagTempValid;", "stampFlags(")
          && before(fin, "stampFlags(", "Store.saveCrank(g_live);"));
    boolv("REST_8H uses the reference latched at the trigger, a synced clock and its residual",
          has(fin, "crank::rest8h(g_live.epoch_s, g_rest_ref_at_trigger,")
          && has(fin, "clk::confidence() != clk::Confidence::Never")
          && has(fin, "soc::clockAllowanceS(sinceSync)")
          && has(task, "const uint32_t ref = g_engine_ref;"));
    // B4.7 review: a non-zero epoch is not a synced one (the floor clock after a reset), so every engine
    // stamp goes through crank::engineEvidenceEpoch(clockTrusted(), ...) - both note() sites and the
    // sampler's crank end.
    boolv("every engine-clock note gets an epoch only on a clock synced this boot",
          count(mainCpp, "g_engine.note(") == 2
          && count(mainCpp, "const uint32_t ep = crank::engineEvidenceEpoch(clockTrusted(), Store.epochNow());") == 2
          && !has(mainCpp, "const uint32_t ep = Store.epochNow();")
          && has(mainCpp, "static bool clockTrusted() { return clk::confidence() != clk::Confidence::Never; }"));
    boolv("the sampler's crank end is engine evidence only on a synced clock",
          has(fin, "const bool synced = clk::confidence() != clk::Confidence::Never;")
          && has(fin, "const uint32_t endEp = crank::engineEvidenceEpoch(synced, g_live.epoch_s);")
          && has(fin, "g_last_crank_end = endEp ? endEp + soc::clockAllowanceReadS(sinceSync) : 0u;")
          && count(sampler, "g_last_crank_end = ") == 2);   // the declaration and this one store
    boolv("the 5 A engine evidence is the ratchet-pinned crank::kEngineEvidenceAmps",
          has(pollB, "|| fabsf(allA) >= crank::kEngineEvidenceAmps;") && !has(mainCpp, "kEngineEvidenceAmps = "));
    boolv("main feeds the engine clock every pass, queues it for NVS, publishes the reference",
          has(pollB, "g_engine.note(engine, ep, soc::clockAllowanceReadS(clk::secondsSinceSync()));")
          && has(pollB, "socstore::noteEngineEpoch(g_engine.persistValue());")
          && has(pollB, "Sampler.setRestReference(g_engine.refForCrankNow(ep));")
          && has(pollB, "(car::telemetryFlags(st) & car::kTfEngineRunning) != 0"));
    boolv("setup restores the engine clock from a recorded eng_ep no older than the newest crank, else unknown",
          has(setupB, "g_engine.restore(crank::engineRestoreValue(saved, crankEp));")
          && count(setupB, "g_engine.restore(") == 1
          && before(setupB, "socstore::begin();", "g_engine.restore("));
    boolv("SocStore: refs before the magic, restored with the anchor; refs/eng_ep cleared by clear()",
          before(functionBody(socCpp, "bool saveNow("), "putBytes(kRefs", "putUInt(kMagic")
          && has(functionBody(socCpp, "bool applyTo("), "t.restoreRefused(snap_.refusedAs, snap_.refusedS);")
          && has(socCpp, "kRefs, kEngEp,   // 0.34.0 (B4.7)")
          && has(socCpp, "kRefs    = \"refs\"") && has(socCpp, "kEngEp   = \"eng_ep\""));
    boolv("the old clip comment's direction is gone (a clipped |I| makes dV/dI read HIGH)",
          !has(sampler, "computed from a clipped peak understates the internal resistance")
          && has(sampler, "UNDERSTATES dI, SO dV/dI READS HIGH"));
  }

  /* --------------------------------------------------------------------------
   * Audit item 17 (2026-10-09): every gated crank is compared with the
   * persisted Rin baseline, and the verdict reaches RawState byte 2.
   * -------------------------------------------------------------------------- */
  std::puts("\n-- item 17: a sharp Rin rise is detected per gated crank and published --");
  {
    const std::string soh = functionBody(mainCpp, "static void evaluateCrankForSoh(");
    const std::string trend = functionBody(mainCpp, "static float noteRinTrend(");
    boolv("evaluateCrankForSoh calls noteRinTrend on the normalised R25, after the gate",
          before(soh, "if (gate != est::SohGate::Ok)", "noteRinTrend(m, r25);")
          && before(soh, "est::normaliseR0(m.r_int, m.temp_c)", "noteRinTrend(m, r25);"));
    boolv("0.40.0: noteRinTrend returns rintrend::rNewOf of the FOLDED baseline, on every path",
          before(trend, "rintrend::fold(", "const float rNew = rintrend::rNewOf(b, g_battery_cca);")
          && before(trend, "const float rNew = rintrend::rNewOf(b, g_battery_cca);", "if (r.v == rintrend::Verdict::Duplicate) return rNew;")
          && trend.size() > 14 && trend.compare(trend.size() - 14, 14, "  return rNew;") == 0);
    boolv("0.40.0: SOH is computed AFTER the fold, from the baseline it left",
          before(soh, "noteRinTrend(m, r25);", "const rintrend::Baseline& base = socstore::rinBaseline();")
          && before(soh, "const rintrend::Baseline& base = socstore::rinBaseline();", "est::sohRatioPct(base.r25, rNew)"));
    boolv("0.40.0: noteRinTrend passes the crank's own temperature to fold()",
          has(trend, "rintrend::fold(b, r25, m.seq, m.epoch_s, g_battery_cca, m.temp_c)"));
    boolv("noteRinTrend folds into the PERSISTED baseline and queues it for NVS",
          has(trend, "socstore::rinBaseline()") && has(trend, "rintrend::fold(")
          && has(trend, "socstore::noteRinBaseline(b);"));
    boolv("noteRinTrend uses est::daysToEol (dR0PerDay comes from rintrend::fold)",
          has(trend, "est::daysToEol("));
    boolv("pollEstimators publishes live::kRawRinJump from the persisted baseline",
          before(pollB, "rs.flags = live::kRawParkRestIsNet", "if (socstore::rinBaseline().jumped) rs.flags |= live::kRawRinJump;"));
    const std::string poll = functionBody(socCpp, "void poll(");
    const std::string pollRin = functionBody(socCpp, "static void pollRin(");
    boolv("pollRin writes the queued baseline only outside the flash hold",
          before(pollRin, "if (!rin_dirty_ || Store.flashHeld()) return;", "saveRin()"));
    boolv("SocStore::poll calls pollRin BEFORE the unanchored-over-anchored early return",
          before(poll, "pollRin(now);", "if (!t.anchored() && restored_ && snap_.anchored) return;"));
  }

  /* --------------------------------------------------------------------------
   * 0.31.1: a re-commission clears the Rin baseline and kRawRinJump AT ONCE,
   * not at the next gated crank - and a same-rating swap clears it at all.
   * -------------------------------------------------------------------------- */
  std::puts("\n-- 0.31.1: a re-commissioned battery drops the old battery's Rin verdict --");
  {
    const std::string rc = functionBody(mainCpp, "static void refreshRinCommissioning(bool atBoot = false, uint32_t bootCrankSeq = 0) {");
    boolv("refreshRinCommissioning runs rintrend::recommission on the latched rating, the date and the newest crank seq",
          has(rc, "rintrend::recommission(b, g_battery_cca, installedAt, newestSeq)"));
    boolv("...newestSeq is the max of the sampler, the estimator's last crank and the boot crank",
          has(rc, "uint32_t newestSeq = Sampler.lastSeq();") && has(rc, "if (g_last_soh_seq > newestSeq) newestSeq = g_last_soh_seq;")
          && has(rc, "if (bootCrankSeq > newestSeq) newestSeq = bootCrankSeq;"));
    boolv("...it acts only on a date two passes read alike, or at boot (no phone yet)",
          before(rc, "const bool settled = atBoot || (g_rin_inst_valid && installedAt == g_rin_inst_seen);", "if (!settled) return;")
          && before(rc, "if (!settled) return;", "rintrend::recommission("));
    boolv("...and queues the changed baseline for NVS (straight after the Same early return)",
          has(rc, "if (c == rintrend::Recommission::Same) return;\n  socstore::noteRinBaseline(b);"));
    boolv("...at boot, a cleared mark above a restarted crank numbering comes down first",
          before(rc, "if (atBoot && rintrend::renumbered(b, newestSeq)) {", "rintrend::recommission("));
    boolv("setup() calls it after socstore::begin, BLE.begin and Sampler.begin (seq seeded)",
          before(setupB, "socstore::begin();", "refreshRinCommissioning(true, haveCrank ? m.seq : 0);")
          && before(setupB, "BLE.begin();", "refreshRinCommissioning(true, haveCrank ? m.seq : 0);")
          && before(setupB, "Sampler.begin();", "refreshRinCommissioning(true, haveCrank ? m.seq : 0);"));
    boolv("...ACTING, immediately before the boot-time evaluation of the newest crank",
          before(setupB, "const bool haveCrank = Store.loadCrankMeta(0, &m);", "refreshRinCommissioning(true, haveCrank ? m.seq : 0);")
          && before(setupB, "refreshRinCommissioning(true, haveCrank ? m.seq : 0);", "if (haveCrank) evaluateCrankForSoh(m, false);"));
    boolv("refreshCapacity() latches g_battery_cca before it in pollEstimators",
          before(pollB, "refreshCapacity();", "refreshRinCommissioning();"));
    boolv("0.31.2: a clear also drops the published SOH (the old battery's)",
          before(rc, "if (c == rintrend::Recommission::Cleared) {", "live::get().sohPct = NAN;"));
    const std::string sohB = functionBody(mainCpp, "static void evaluateCrankForSoh(");
    boolv("0.31.2: evaluateCrankForSoh refuses a crank the previous battery took, BEFORE the gate",
          before(sohB, "if (!isfinite(rb.r25) && rb.seq && m.seq <= rb.seq) {", "est::sohGate(")
          && before(sohB, "if (!isfinite(rb.r25) && rb.seq && m.seq <= rb.seq) {", "est.sohPct ="));
    boolv("0.31.2: Sampler.begin() runs whether or not the ADC is online (it seeds crankCount first)",
          before(setupB, "if (AdcSense.isOnline()) {", "\n  Sampler.begin();")
          && !has(setupB, "\n    Sampler.begin();"));
    boolv("pollEstimators calls it before publishing kRawRinJump, so the flag clears on the same pass",
          before(pollB, "refreshRinCommissioning();",
                 "if (socstore::rinBaseline().jumped) rs.flags |= live::kRawRinJump;"));
    const std::string save = functionBody(socCpp, "bool saveRin() {");
    const std::string begin = functionBody(socCpp, "void begin() {");
    boolv("saveRin persists the install date (rininst)", has(save, "prefs.putUInt(kRinInst, rin_.installedAt)"));
    boolv("saveRin writes r25 FIRST when the baseline or NVS has none, LAST otherwise",
          has(save, "const bool rFirst = !isfinite(rin_.r25) || !rin_stored_finite_;")
          && before(save, "if (rFirst) ok &= prefs.putFloat(kRinR, rin_.r25) > 0;", "prefs.putUInt(kRinSeq,")
          && before(save, "prefs.putFloat(kRinJump,", "if (!rFirst) ok &= prefs.putFloat(kRinR, rin_.r25) > 0;")
          && has(save, "if (ok) { rin_stored_finite_ = isfinite(rin_.r25); rin_clear_pending_ = false; }"));
    boolv("...and a clear + first seed saved together write NaN first, the seed last",
          has(save, "const bool wipeFirst = !rFirst && rin_clear_pending_;")
          && before(save, "if (wipeFirst) ok &= prefs.putFloat(kRinR, NAN) > 0;", "prefs.putUInt(kRinSeq,")
          && has(functionBody(socCpp, "void noteRinBaseline("), "if (!isfinite(b.r25)) rin_clear_pending_ = true;"));
    boolv("...and begin()/clear() keep rin_stored_finite_ in step with NVS",
          before(begin, "if (isfinite(r) && r > 0.0f && r < 1.0f) {", "rin_stored_finite_ = true;")
          && has(functionBody(socCpp, "bool clear() {"), "rin_stored_finite_ = false;"));
    boolv("begin restores seq, epoch and the date even with no r25 (the old crank stays a duplicate)",
          before(begin, "rin_.seq         = prefs.getUInt(kRinSeq, 0);", "if (isfinite(r) && r > 0.0f && r < 1.0f)")
          && before(begin, "rin_.epoch       = prefs.getUInt(kRinAt, 0);", "if (isfinite(r) && r > 0.0f && r < 1.0f)")
          && before(begin, "rin_.installedAt = prefs.getUInt(kRinInst, 0);", "if (isfinite(r) && r > 0.0f && r < 1.0f)"));
  }

  /* --------------------------------------------------------------------------
   * 0.33.0: the stuck temperature sensor (board 441d644f733a, 55 h at 19.625 C).
   * TempStuck.h is host-tested on its own (tempstuck_vectors); these pin the
   * three places main.cpp has to hand it what it needs and act on its verdict.
   * ------------------------------------------------------------------------ */
  std::puts("\n-- 0.33.0: stuck temperature sensor - engine state in, verdict out --");
  {
    boolv("loop() hands the engine-running state to TempSense BEFORE poll()",
          before(loopB, "TempSense.setEngineRunning(tempstuck::engineRunning(", "TempSense.poll();"));
    boolv("...from the classifier state pollEstimators() wrote this pass",
          has(loopB, "tempstuck::engineRunning(static_cast<car::State>(live::get().carState))")
          && before(loopB, "pollEstimators();", "TempSense.setEngineRunning("));
    boolv("g_temp_c comes from tempstuck::estimatorTemp (NaN when stuck, or after 60 s of failed reads)",
          has(loopB, "g_temp_c = tempstuck::estimatorTemp(g_temp_c, t, TempSense.stuck(), nowMs - g_temp_live_ms);")
          && before(loopB, "TempSense.poll();", "g_temp_c = tempstuck::estimatorTemp(")
          && has(loopB, "if (isfinite(t)) g_temp_live_ms = nowMs;"));
    boolv("...and the unlimited hold (`if (isfinite(t)) g_temp_c = t;`) is gone",
          !has(mainCpp, "if (isfinite(t)) g_temp_c = t;"));
    boolv("pollEstimators publishes live::kRawTempStuck after the flags are reset",
          before(pollB, "rs.flags = live::kRawParkRestIsNet", "if (TempSense.stuck()) rs.flags |= live::kRawTempStuck;"));
    const std::string ts = readAll("src/TempSense.cpp");
    boolv("src/TempSense.cpp readable", !ts.empty());
    boolv("TempSense.cpp never calls the library's unchecked reads (read_r16/read_r8/temp()/bit_op8)",
          !has(ts, "->read_r16(") && !has(ts, "->read_r8(") && !has(ts, "->temp()") && !has(ts, "->bit_op8("));
    // 0.34.0: the filtered overload (median of 3 + glitch-aware detector).
    boolv("poll() reads through the filtered tempstuck::sample() (the host-tested path)",
          has(functionBody(ts, "void TempSenseClass::poll() {"), "tempstuck::sample(Wire, addr_, det_, filt_, now, engineRunning_)"));
    boolv("readCelsius() is NaN while stuck",
          has(functionBody(ts, "float TempSenseClass::readCelsius() {"), "if (stuck_)"));
    boolv("the fault follows a stuck reading as well as a missing one (poll and boot)",
          count(ts, "Fault.set(FaultId::TempSense, !online_ || stuck_);") == 2);
    boolv("the detector is saved to RTC memory every poll and restored at boot",
          has(ts, "RTC_NOINIT_ATTR tempstuck::Saved g_saved;")
          && has(functionBody(ts, "void TempSenseClass::poll() {"), "g_saved = tempstuck::save(det_);")
          && before(functionBody(ts, "bool TempSenseClass::configure("), "tempstuck::restore(det_, g_saved, millis())", "printStatus();"));
    const std::string con = readAll("src/Console.cpp");
    boolv("`temp conf` reaches printConfig() and `temp reinit` reaches reinit()",
          has(con, "if (is(arg, \"conf\"))   { TempSense.printConfig(); return; }")
          && has(con, "if (is(arg, \"reinit\")) { TempSense.reinit();"));
  }

  /* --------------------------------------------------------------------------
   * 0.34.0 (TEM-3): one reader, one value. Every consumer takes poll()'s cached
   * median; nothing but the console reads the sensor itself.
   * ------------------------------------------------------------------------ */
  std::puts("\n-- 0.34.0: every consumer takes TempSense.cachedCelsius(), none reads the sensor --");
  {
    const std::string store = readAll("src/Store.cpp");
    const std::string ble   = readAll("lib/Ble/src/Ble.cpp");
    const std::string adc   = readAll("src/AdcSense.cpp");
    const std::string ts    = readAll("src/TempSense.cpp");
    const std::string con   = readAll("src/Console.cpp");
    boolv("src/Store.cpp, lib/Ble/src/Ble.cpp, src/AdcSense.cpp readable",
          !store.empty() && !ble.empty() && !adc.empty());
    const std::string row  = functionBody(store, "bool StoreClass::buildRow(LogSample *out) const {");
    const std::string tele = functionBody(ble, "void Ble::notifyTelemetry() {");
    const std::string zero = functionBody(adc, "bool AdcSenseClass::zeroCurrent(uint16_t n, calpol::ZeroMode mode) {");
    const std::string drift = functionBody(adc, "void AdcSenseClass::updateZeroForTemp() {");
    boolv("finishCrank, buildRow, notifyTelemetry, zeroCurrent and updateZeroForTemp found",
          !fin.empty() && !row.empty() && !tele.empty() && !zero.empty() && !drift.empty());
    boolv("finishCrank calls cachedCelsius and never readCelsius",
          has(fin, "TempSense.cachedCelsius()") && !has(fin, "TempSense.readCelsius("));
    boolv("...TEMP_VALID only through tempstuck::stampable(t, TempSense.stuck(), t_age)",
          has(fin, "const uint32_t t_age = TempSense.cachedAgeMs();")
          && before(fin, "if (tempstuck::stampable(t, TempSense.stuck(), t_age)) {", "g_live.flags |= kCflagTempValid;")
          && count(fin, "kCflagTempValid") == 1);
    boolv("buildRow calls cachedCelsius and never readCelsius",
          has(row, "TempSense.cachedCelsius()") && !has(row, "TempSense.readCelsius("));
    boolv("notifyTelemetry calls cachedCelsius and never readCelsius",
          has(tele, "TempSense.cachedCelsius()") && !has(tele, "TempSense.readCelsius("));
    boolv("zeroCurrent stamps with cachedCelsius through stampable(), never readCelsius",
          has(zero, "TempSense.cachedCelsius()") && !has(zero, "TempSense.readCelsius(")
          && has(zero, "tempstuck::stampable(tc, TempSense.stuck(), TempSense.cachedAgeMs()) ? tc : NAN"));
    boolv("updateZeroForTemp (the drift correction) uses cachedCelsius, never readCelsius",
          has(drift, "TempSense.cachedCelsius()") && !has(drift, "TempSense.readCelsius("));
    // The whole tree: every src/*.cpp|.h and lib/*/src/*.cpp|.h, walked, not
    // listed, so a file added later is scanned too. Only the console's instant
    // read (and TempSense itself) may reach the bus for a temperature; every
    // fresh-read entry point counts, not just readCelsius.
    std::vector<std::string> scanned;
    listSources("src", scanned);
    std::vector<std::string> libs;
    listDirs("lib", libs);
    for (const std::string& l : libs) listSources((l + "/src").c_str(), scanned);
    // readRaw / readRegister16 are fresh bus reads too, unfiltered and NOT
    // gated by stuck_ (readRaw returns the frozen count while stuck).
    const char* freshReads[] = { "TempSense.readCelsius(", "TempSense.readFahrenheit(", "TempSense.readOneShot(",
                                 "TempSense.readRaw(", "TempSense.readRegister16(" };
    bool noneElse = true, sawMonitor = false, sawBle = false;
    for (const std::string& f : scanned) {
      if (f == "src/Console.cpp" || f == "src/TempSense.cpp" || f == "src/TempSense.h") continue;
      sawMonitor = sawMonitor || f == "src/Monitor.cpp";
      sawBle     = sawBle || f == "lib/Ble/src/Ble.cpp";
      const std::string text = readAll(f.c_str());
      for (const char* n : freshReads)
        if (has(text, n)) { noneElse = false; std::printf("    fresh temperature read in %s: %s\n", f.c_str(), n); }
    }
    std::printf("    scanned %zu source files under src/ and lib/*/src/\n", scanned.size());
    boolv("the walk found the tree (>= 30 files, Monitor.cpp and Ble.cpp among them)",
          scanned.size() >= 30 && sawMonitor && sawBle);
    boolv("no readCelsius/readFahrenheit/readOneShot/readRaw/readRegister16 call outside Console and TempSense", noneElse);
    boolv("poll() publishes the median with its stamp first, and only when finite and not stuck",
          before(functionBody(ts, "void TempSenseClass::poll() {"), "if (!s.valid || stuck_) {", "liveMs_ = now;")
          && before(functionBody(ts, "void TempSenseClass::poll() {"), "if (isnan(c)) { lastC_ = NAN; return; }", "liveMs_ = now;")
          && before(functionBody(ts, "void TempSenseClass::poll() {"), "liveMs_ = now;", "lastC_  = c;"));
    boolv("the Conf read-back runs in poll() every kConfCheckMs, before the save and the publish",
          before(functionBody(ts, "void TempSenseClass::poll() {"), "now - lastConfCheckMs_ >= tempstuck::kConfCheckMs", "checkConf(now);")
          && before(functionBody(ts, "void TempSenseClass::poll() {"), "checkConf(now);", "g_saved = tempstuck::save(det_);")
          && before(functionBody(ts, "void TempSenseClass::poll() {"), "checkConf(now);", "Fault.set(FaultId::TempSense, !online_ || stuck_);"));
    // Round-3 review: the boot look at Conf is a Conf check. SD = 1 there trips
    // the latch (after restore(), before the boot report and the re-init), and
    // the first poll() runs the periodic check instead of waiting 10 min.
    const std::string cfg = functionBody(ts, "bool TempSenseClass::configure(");
    boolv("configure: SD = 1 at boot trips via tempstuck::tripConfAtBoot, after restore(), before printStatus/reinit",
          has(cfg, "const bool bootSawShutdown = readConf(&conf) && (conf & CONF_SD);")
          && has(cfg, "if (bootSawShutdown) {\n    if (tempstuck::tripConfAtBoot(")
          && before(cfg, "tempstuck::restore(det_, g_saved, millis())",
                    "tempstuck::tripConfAtBoot(det_, millis(), bootRestarted, online_, tempstuck::countFromReg(reg))")
          && before(cfg, "online_ = readTempReg(&reg);", "tempstuck::tripConfAtBoot(")
          && before(cfg, "tempstuck::tripConfAtBoot(", "stuck_ = det_.stuck;\n    LOG.field(\"\", \"stuck detector\", \"STUCK - reason conf")
          && before(cfg, "tempstuck::tripConfAtBoot(", "printStatus();")
          && before(cfg, "tempstuck::tripConfAtBoot(", "if (stuck_) reinit();"));
    boolv("configure: the first poll() runs the Conf check (lastConfCheckMs_ one period back), never 'now'",
          has(cfg, "lastConfCheckMs_ = millis() - tempstuck::kConfCheckMs;")
          && !has(cfg, "lastConfCheckMs_ = millis();"));
    const std::string cc = functionBody(ts, "void TempSenseClass::checkConf(uint32_t now) {");
    boolv("checkConf: the host-tested tempstuck::checkConf decides, against expectedConf_",
          has(cc, "tempstuck::checkConf(Wire, addr_, expectedConf_, det_, now)"));
    boolv("checkConf: a failed read is counted and returns before any verdict",
          before(cc, "if (!c.readOk) {", "++confReadsFailed_;")
          && before(cc, "++confReadsFailed_;", "if (c.ok) return;"));
    boolv("checkConf: a failed check withholds at once, re-initialises, then waits a conversion",
          before(cc, "if (c.ok) return;", "stuck_ = true;")
          && before(cc, "stuck_ = true;", "reinit();") && before(cc, "reinit();", "delay(convDelayMs());"));
    boolv("configOk is the per-part p3t1755 rule against the last value written",
          has(ts, "return tempstuck::p3t1755::configOk(conf, expectedConf_);")
          && has(functionBody(ts, "bool TempSenseClass::writeConf(uint8_t conf) {"), "if (ok) expectedConf_ = conf;"));
    boolv("`temp` prints the stuck reason",
          has(functionBody(ts, "void TempSenseClass::printHealth() {"), "tempstuck::reasonName("));
    boolv("the console's instant `read` is the only readCelsius caller left",
          has(con, "TempSense.readCelsius()"));
  }

  std::puts("\n-- 0.34.0 B2.6: the anchor policy, anchor kind and age, learning off --");
  {
    const std::string ocvH  = readAll("src/OcvWindows.h");
    const std::string socTH = readAll("src/Soc.h");
    const std::string liveH = readAll("src/Live.h");
    boolv("src/OcvWindows.h, src/Soc.h, src/Live.h readable", !ocvH.empty() && !socTH.empty() && !liveH.empty());
    const std::string ocvBlock = pollB.substr(pollB.find("g_ocv.evaluate("));
    boolv("main.cpp includes OcvAnchor.h", has(mainCpp, "#include \"OcvAnchor.h\""));
    boolv("the anchor block calls est::ocvAnchorDecision(ocv.method, ocv.volts, g_temp_c, g_soc.anchored())",
          has(pollB, "est::ocvAnchorDecision(ocv.method, ocv.volts, g_temp_c, g_soc.anchored())"));
    boolv("setSoc only under the decision: `if (d.anchor)` before g_soc.setSoc(",
          before(ocvBlock, "est::ocvAnchorDecision(", "if (d.anchor) {")
          && before(ocvBlock, "if (d.anchor) {", "g_soc.setSoc(socTrue, d.kind, millis(), clockTrustedToStamp() ? anchorStampNow() : 0u)"));
    boolv("exactly one g_soc.setSoc( in main.cpp, and no provenance-free g_soc.setSoc(socTrue)",
          count(mainCpp, "g_soc.setSoc(") == 1 && !has(mainCpp, "g_soc.setSoc(socTrue);"));
    boolv("g_ocv_unanchored = !d.anchor, set with the reading",
          before(ocvBlock, "if (d.anchor) {", "g_ocv_unanchored = !d.anchor;")
          && before(ocvBlock, "g_ocv_unanchored = !d.anchor;", "rs.lastOcvVolts   = ocv.volts;"));
    // B2.6 review (mutation M2): an order check alone passed with the latch moved
    // under `if (d.anchor)`. Pin the exact statement pair, and that nothing
    // inside the anchor branch touches the latch.
    {
      const size_t a0 = ocvBlock.find("if (d.anchor) {");
      const size_t a1 = ocvBlock.find("}\n        g_ocv_unanchored", a0 == std::string::npos ? 0 : a0);
      const std::string anchorBranch = (a0 == std::string::npos || a1 == std::string::npos)
                                           ? std::string() : ocvBlock.substr(a0, a1 - a0);
      boolv("g_last_ocv_method set whatever the decision (no retry every pass): the exact pair after the branch",
            has(ocvBlock, "g_ocv_unanchored = !d.anchor;\n        g_last_ocv_method = ocv.method;"));
      boolv("...and the `if (d.anchor)` branch found and free of g_last_ocv_method",
            !anchorBranch.empty() && has(anchorBranch, "g_soc.setSoc(") && !has(anchorBranch, "g_last_ocv_method"));
      // E45 F1 (review R-F1): two now - the publish path, and the path that HOLDS a lesser result
      // when this park already has a 12-hour reading. Each latches the method beside the horizon.
      boolv("exactly two `g_last_ocv_method = ocv.method;` in main.cpp (publish, and the E45 hold), each beside the horizon",
            count(mainCpp, "g_last_ocv_method = ocv.method;") == 2
            && count(mainCpp, "g_last_ocv_method = ocv.method;\n        g_last_ocv_horizon = ocv.horizon;") == 2);
      // 0.41.0: the 12-hour projection is one method at five horizons, so a new
      // horizon must count as a new reading - and be latched beside the method.
      boolv("0.41.0: a new horizon is a new reading (the method-change test also compares ocv.horizon)",
            has(mainCpp, "const bool newResult = ocv.method != g_last_ocv_method || ocv.horizon != g_last_ocv_horizon;")
            && has(mainCpp, "} else if (newResult) {"));
      boolv("...latched right after the method, whatever the decision",
            has(ocvBlock, "g_last_ocv_method = ocv.method;\n        g_last_ocv_horizon = ocv.horizon;"));
      boolv("...and cleared with the method when the rest ends",
            has(mainCpp, "g_last_ocv_method = ocvw::Method::None;\n    g_last_ocv_horizon = 0;"));
    }
    // B2.6 review: bit 5 and byte 1 go out in the SAME seqlock section as
    // lastOcv*, so a BLE copy never pairs this reading with the last one's bit.
    {
      const size_t w0 = ocvBlock.find("live::beginRawWrite(rs);");
      const size_t w1 = ocvBlock.find("live::endRawWrite(rs);", w0 == std::string::npos ? 0 : w0);
      const std::string sect = (w0 == std::string::npos || w1 == std::string::npos)
                                   ? std::string() : ocvBlock.substr(w0, w1 - w0);
      boolv("the lastOcv* section holds the reading AND its bit 5, anchored, kind and age",
            has(sect, "rs.lastOcvVolts   = ocv.volts;")
            && has(sect, "rs.flags = (uint8_t)((rs.flags & ~live::kRawOcvUnanchored) | (d.anchor ? 0 : live::kRawOcvUnanchored));")
            && has(sect, "rs.anchored      = g_soc.anchored() ? 1 : 0;")
            && has(sect, "rs.anchorKind    = g_soc.wireKindBit();")
            && has(sect, "rs.anchorAgeCode = g_soc.wireAgeCode(millis(), anchorAgeNow(), clockTrusted());"));
      boolv("...and the anchor decision precedes that section (d is this reading's)",
            w0 != std::string::npos && ocvBlock.find("est::ocvAnchorDecision(") < w0);
    }
    boolv("the reading is published whether or not it anchored (lastOcv* outside `if (d.anchor)`)",
          before(ocvBlock, "if (d.anchor) {", "}\n        g_ocv_unanchored") && has(ocvBlock, "rs.lastOcvTempC   = g_temp_c;"));
    boolv("the reason is LOGged (est::anchorReasonName(d.reason))", has(ocvBlock, "est::anchorReasonName(d.reason)"));
    boolv("pollEstimators ORs live::kRawOcvUnanchored while g_ocv_unanchored",
          has(pollB, "if (g_ocv_unanchored) rs.flags |= live::kRawOcvUnanchored;"));
    boolv("kRawOcvUnanchored is 0x20 in Live.h", has(liveH, "constexpr uint8_t kRawOcvUnanchored = 0x20;"));
    boolv("learn is gated on soc::Tracker::kLearnEnabled (and a measured temperature)",
          before(ocvBlock, "if (soc::Tracker::kLearnEnabled && isfinite(g_temp_c)) {", "g_soc.learn(socTrue, tAvg);")
          && count(mainCpp, "g_soc.learn(") == 1);
    boolv("...otherwise the trip is closed without learning (g_soc.closeTrip())",
          before(ocvBlock, "g_soc.learn(socTrue, tAvg);", "g_soc.closeTrip();"));
    boolv("...and the trip is closed BEFORE the anchor decision",
          before(ocvBlock, "g_soc.closeTrip();", "est::ocvAnchorDecision("));
    boolv("kLearnEnabled is false in Soc.h (D8)", has(socTH, "static constexpr bool kLearnEnabled = false;"));
    boolv("the learn step no longer falls back to 25 C", !has(ocvBlock, ": 25.0f)") && !has(ocvBlock, "? g_temp_c : 25.0f"));
    boolv("RawState byte 1 fields written every pass (wireKindBit / wireAgeCode)",
          has(pollB, "rs.anchorKind    = g_soc.wireKindBit();")
          && has(pollB, "rs.anchorAgeCode = g_soc.wireAgeCode(millis(), anchorAgeNow(), clockTrusted());"));
    boolv("...and in setup()'s first fill, after applyTo",
          before(setupB, "socstore::applyTo", "rs.anchorKind    = g_soc.wireKindBit();")
          && has(setupB, "rs.anchorAgeCode = g_soc.wireAgeCode(millis(), anchorAgeNow(), clockTrusted());"));
    boolv("clockTrusted() is 'synced since power-on' (Confidence::Never)",
          has(mainCpp, "return clk::confidence() != clk::Confidence::Never;"));
    // B2.6 review: the anchor's epoch is STAMPED only on a clock synced within a
    // day (Fresh or Good) - a Stale clock can be RC-drift minutes ahead, and the
    // stamp outlives the boot as anc_ep.
    boolv("clockTrustedToStamp() is Fresh or Good (not Never, not Stale)",
          has(functionBody(mainCpp, "static bool clockTrustedToStamp() {"),
              "return c == clk::Confidence::Fresh || c == clk::Confidence::Good;"));
    // B2.6 review: both wall-clock ends are widened by the clock residual, and
    // nothing in main.cpp ages or stamps an anchor from the bare clock.
    boolv("anchorStampNow / anchorAgeNow are soc::anchorStampEpoch / anchorAgeNowEpoch on clk::secondsSinceSync()",
          has(mainCpp, "static uint32_t anchorStampNow() { return soc::anchorStampEpoch(Store.epochNow(), clk::secondsSinceSync()); }")
          && has(mainCpp, "static uint32_t anchorAgeNow()   { return soc::anchorAgeNowEpoch(Store.epochNow(), clk::secondsSinceSync()); }"));
    boolv("no wireAgeCode( or setSoc( fed Store.epochNow() directly",
          !has(mainCpp, "wireAgeCode(millis(), Store.epochNow()") && !has(mainCpp, "clockTrustedToStamp() ? Store.epochNow()")
          && count(mainCpp, "g_soc.wireAgeCode(") == 3
          && count(mainCpp, "g_soc.wireAgeCode(millis(), anchorAgeNow(), clockTrusted())") == 3);
    boolv("O5: the log's soc uses the published predicate (anchored AND a capacity)",
          has(pollB, "Store.setSoc(g_soc.soc(), g_soc.anchored() && g_soc.capacityAh() > 0.0f);")
          && !has(pollB, "Store.setSoc(g_soc.soc(), g_soc.anchored());"));
    // The stale strings (OCV-8 firmware items 12-13).
    boolv("stale: 'the ADC being duty cycled' gone from main.cpp", !has(mainCpp, "the ADC being duty cycled"));
    boolv("stale: OcvWindows.h no longer says the ADC is duty cycled while resting",
          !has(ocvH, "The ADC is duty\n// cycled while resting") && has(ocvH, "Duty cycling is\n// disabled"));
    boolv("stale: 'k between 0.29 and 0.51' replaced by the 733a figures",
          !has(ocvH, "Every real rest measured so far had k between 0.29 and 0.51.")
          && has(ocvH, "median d2/d1 is 1.250 (quartiles 0.997 / 1.617") && has(ocvH, "35 of 37")
          && !has(ocvH, "1.27 (IQR 0.99-1.71)") && has(ocvH, "above V2 on 28 of the 35 refusals"));
    boolv("stale: main.cpp no longer says every estimator treats NaN as 25 C",
          !has(mainCpp, "each estimator already treats NaN\n    // as \"use 25 C\" (socFromOcv, the Soc.h window, the learn step)."));
    // SocStore: the C8 restore, the anchor keys, the v2 gains migration and its backup.
    const std::string apply = functionBody(socCpp, "bool applyTo(");
    const std::string save  = functionBody(socCpp, "bool saveNow(");
    const std::string beg   = functionBody(socCpp, "void begin() {");
    boolv("applyTo restores through restoreSoc (reported as restored, C8), never setSoc",
          has(apply, "t.restoreSoc(snap_.soc, (soc::AnchorKind)snap_.anchorKind, snap_.anchorEpoch);")
          && !has(apply, "t.setSoc("));
    boolv("saveNow writes anc_k, anc_ep and gver BEFORE the magic",
          before(save, "putUChar(kAncK", "putUInt(kMagic") && before(save, "putUInt(kAncEp", "putUInt(kMagic")
          && before(save, "putUChar(kGver", "putUInt(kMagic"));
    // The empty-key test is isKey() since the B2.6 review (getBytes on an absent
    // key logs a NOT_FOUND error on the board); the order it pins is unchanged.
    boolv("begin: the v1 blob is copied to gains_v1 BEFORE the seeds are written, only into an empty key",
          before(beg, "!prefs.isKey(kGainsV1)", "prefs.putBytes(kGainsV1")
          && before(beg, "prefs.putBytes(kGainsV1", "prefs.putBytes(kChg, gl.gains.chg")
          && before(beg, "prefs.putBytes(kChg, gl.gains.chg", "prefs.putUChar(kGver, kGainsVersion)"));
    // B2.6 review: a failed gains_v1 backup must not be labelled v2 by a later save.
    boolv("begin: gains_v2_ follows the backup (false while the v1 blob has none)",
          has(beg, "const bool backedUp = !(nc || nd) || prefs.isKey(kGainsV1);")
          && before(beg, "const bool backedUp", "gains_v2_ = backedUp;"));
    boolv("saveNow writes chg/dsg and gver ONLY under gains_v2_",
          has(save, "if (gains_v2_) {\n    ok &= prefs.putBytes(kChg, g.chg")
          && has(save, "if (gains_v2_) ok &= prefs.putUChar(kGver, kGainsVersion) > 0;")
          && count(save, "putBytes(kChg") == 1 && count(save, "putUChar(kGver") == 1);
    boolv("the NVS key names fit the 15-character limit",
          has(socCpp, "kAncK    = \"anc_k\"") && has(socCpp, "kAncEp   = \"anc_ep\"")
          && has(socCpp, "kGver    = \"gver\"") && has(socCpp, "kGainsV1 = \"gains_v1\""));
    boolv("printStatus prints the gains_v1 backup (C28), and the console has `soc`",
          has(functionBody(socCpp, "void printStatus("), "gains_v1 backup chg")
          && has(readAll("src/Console.cpp"), "if (is(line, \"soc\")) {"));
  }

  std::puts("\n-- 0.34.0 B5.2: a log row at every parked load transition; the last OCV reading across a reboot --");
  {
    const std::string storeCpp = readAll("src/Store.cpp");
    const std::string storeH   = readAll("src/Store.h");
    boolv("src/Store.cpp / Store.h readable", !storeCpp.empty() && !storeH.empty());
    // OCV-11: the trigger, after the classifier's update, into Store.requestRow().
    boolv("main.cpp includes LogTrigger.h and OcvSnapshot.h",
          has(mainCpp, "#include \"LogTrigger.h\"") && has(mainCpp, "#include \"OcvSnapshot.h\""));
    boolv("the previous state is taken BEFORE g_car.update, the trigger asked AFTER it",
          before(pollB, "const car::State prevSt = st;", "st = g_car.update(a.volts, a.amps, dt);")
          && before(pollB, "st = g_car.update(a.volts, a.amps, dt);", "g_load_rows.step(prevSt, st, !g_car.engineOn(), now)"));
    boolv("...one per-boot logtrigger::EdgeLogger (rate limit + deferred edge), Store.requestRow() under its step()",
          has(mainCpp, "static logtrigger::EdgeLogger g_load_rows;")
          && has(pollB, "if (g_load_rows.step(prevSt, st, !g_car.engineOn(), now)) {\n      Store.requestRow();")
          && count(mainCpp, "g_load_rows.step(") == 1
          && count(mainCpp, "Store.requestRow()") == 1);
    boolv("Store.h declares requestRow(); Store.cpp defines it as a flag",
          has(storeH, "void requestRow();") && has(storeCpp, "void StoreClass::requestRow() { row_requested_ = true; }"));
    const std::string spoll = functionBody(storeCpp, "void StoreClass::poll() {");
    boolv("Store::poll: the request is served AFTER the log-off return and BEFORE the held flush and the cadence",
          before(spoll, "if (!mounted_ || log_interval_s_ == 0) return;", "logtrigger::requestedRowDue(row_requested_")
          && before(spoll, "logtrigger::requestedRowDue(row_requested_", "if (!flash_hold_ && held_.count) {")
          && before(spoll, "logtrigger::requestedRowDue(row_requested_", "} else if (now - last_log_ms_ < (uint32_t)log_interval_s_ * 1000u) {"));
    // RE-PINNED 0.47.0 (app OPEN_WORK E45 F2): the routing moved into
    // StoreClass::placeRow, shared by the requested and the cadence row, and
    // gained one case - pre-sync rows held for the first SetTime (PreSync.h),
    // and restamped rows still to be written count as a queue to go behind.
    const std::string place = functionBody(storeCpp, "bool StoreClass::placeRow(const LogSample &s, bool requested) {");
    boolv("...written directly only with no hold and an empty queue, otherwise pushed behind the queue",
          has(spoll, "if (placeRow(s, true)) return;")
          && has(place, "if (flash_hold_ || held_.count || presync_.pending()) { held_.push(s); return false; }\n  writeRow(s);")
          && before(place, "if (presync_.holding) { presync_.push(millis(), s, requested); return false; }", "held_.push(s)"));
    boolv("...and it restarts the cadence (last_log_ms_ = now)",
          has(between(spoll, "logtrigger::requestedRowDue(row_requested_", "if (!flash_hold_ && held_.count) {"), "last_log_ms_ = now;"));
    boolv("the rest-capture cadence IS the trigger's rate limit (one constant, LogTrigger.h)",
          has(storeCpp, "constexpr uint16_t kRestLogIntervalS = logtrigger::kRestLogIntervalS;"));
    // OCV-12 and amendment C9.
    const std::string restoreB = functionBody(mainCpp, "static void pollOcvRestore() {");
    boolv("pollOcvRestore() found", !restoreB.empty());
    boolv("C9: the restore path never anchors - no setSoc, restoreSoc, ocvAnchorDecision, learn",
          !has(restoreB, "setSoc(") && !has(restoreB, "restoreSoc(") && !has(restoreB, "ocvAnchorDecision(")
          && !has(restoreB, "learn("));
    boolv("C9: ...it sets g_ocv_unanchored = true before publishing",
          before(restoreB, "g_ocv_unanchored = true;", "ocvsnap::applyTo(g_ocv_snap, rs);"));
    boolv("C9: still exactly one g_soc.setSoc( in main.cpp (the anchor block's)", count(mainCpp, "g_soc.setSoc(") == 1);
    boolv("the rest is not restored: no g_resting_since_ms, g_ocv., g_last_ocv_method in the restore",
          !has(restoreB, "g_resting_since_ms") && !has(restoreB, "g_ocv.") && !has(restoreB, "g_last_ocv_method"));
    boolv("the decision is ocvsnap::restoreDecision on the snapshot's stampSynced, the board clock and clockTrusted() (synced THIS boot)",
          has(restoreB, "ocvsnap::restoreDecision(g_ocv_snap.epoch, g_ocv_snap.stampSynced, Store.epochNow(), clockTrusted());"));
    boolv("a snapshot removed by `soc clear` since boot is dropped BEFORE the decision (never published)",
          before(restoreB, "if (socstore::ocvSnapshot(nullptr) != ocvsnap::Decode::Ok) {", "ocvsnap::restoreDecision(")
          && has(between(restoreB, "if (socstore::ocvSnapshot(nullptr) != ocvsnap::Decode::Ok) {", "ocvsnap::restoreDecision("),
                 "g_ocv_snap_pending = false;")
          && has(between(restoreB, "if (socstore::ocvSnapshot(nullptr) != ocvsnap::Decode::Ok) {", "ocvsnap::restoreDecision("),
                 "return;"));
    boolv("a reading predating the commissioned install date (BLE.installedAt()) is dropped BEFORE the decision",
          before(restoreB, "if (ocvsnap::predatesInstall(g_ocv_snap.epoch, BLE.installedAt())) {", "ocvsnap::restoreDecision(")
          && has(between(restoreB, "if (ocvsnap::predatesInstall(g_ocv_snap.epoch, BLE.installedAt())) {", "ocvsnap::restoreDecision("),
                 "g_ocv_snap_pending = false;"));
    boolv("Defer returns before the pending flag is cleared; any other verdict clears it (decided once)",
          has(restoreB, "if (r == ocvsnap::Restore::Defer) return;\n  g_ocv_snap_pending = false;\n  if (r == ocvsnap::Restore::Apply) {"));
    boolv("the publish is seqlocked (one frame, one reading, bit 5 with it)",
          before(restoreB, "live::beginRawWrite(rs);", "ocvsnap::applyTo(g_ocv_snap, rs);")
          && before(restoreB, "ocvsnap::applyTo(g_ocv_snap, rs);", "live::endRawWrite(rs);"));
    boolv("setup() LOADS the snapshot after socstore::begin and never publishes it there",
          before(setupB, "socstore::begin();", "socstore::ocvSnapshot(&g_ocv_snap)")
          && !has(setupB, "ocvsnap::applyTo(") && !has(setupB, "pollOcvRestore();"));
    boolv("pollEstimators calls pollOcvRestore() AFTER the anchor block and BEFORE the per-pass publish",
          before(pollB, "g_ocv_unanchored = !d.anchor;", "pollOcvRestore();")
          && before(pollB, "pollOcvRestore();", "if (g_ocv_unanchored) rs.flags |= live::kRawOcvUnanchored;")
          && count(mainCpp, "pollOcvRestore();") == 1);
    const std::string ocvB = pollB.substr(pollB.find("g_ocv.evaluate("));
    boolv("a reading taken this boot supersedes the pending restore and is queued for NVS as published",
          before(ocvB, "live::endRawWrite(rs);", "g_ocv_snap_pending = false;")
          && has(ocvB, "socstore::noteOcvReading(ocvsnap::fromRaw(rs, !d.anchor, clockTrusted()));")
          && count(mainCpp, "socstore::noteOcvReading(") == 1);
    boolv("SocStore: ocvsnap is its own key (15-char limit), outside the SOC magic, written by poll() after the hold",
          has(socCpp, "kOcvSnap = \"ocvsnap\"") && has(functionBody(socCpp, "void poll("), "pollOcv(now);")
          && before(functionBody(socCpp, "void poll("), "pollOcv(now);", "if (!t.anchored() && restored_ && snap_.anchored) return;")
          && has(functionBody(socCpp, "static void pollOcv("), "if (!ocv_dirty_ || Store.flashHeld()) return;"));
    boolv("SocStore: begin() reads ocvsnap BEFORE the SOC magic check (a reading survives a missing snapshot)",
          before(functionBody(socCpp, "void begin() {"), "prefs.getBytes(kOcvSnap", "if (prefs.getUInt(kMagic, 0) != kMagicV1) {"));
    boolv("SocStore: clear() removes ocvsnap and still lists refs and eng_ep (B4.7 hand-off)",
          has(functionBody(socCpp, "bool clear() {"), "kRefs, kEngEp,") && has(functionBody(socCpp, "bool clear() {"), "kOcvSnap,"));
    // Review round 2: the after-flash restore check reads `soc`. "last OCV at
    // boot" is the PREVIOUS boot's snapshot, so the reading a reboot will
    // restore must be printed from the queue this boot filled.
    boolv("SocStore: noteOcvReading marks ocv_noted_, clear() resets it, printStatus prints 'newest OCV this boot' from ocv_q_",
          has(functionBody(socCpp, "void noteOcvReading("), "ocv_noted_ = true;")
          && has(functionBody(socCpp, "bool clear() {"), "ocv_noted_ = false;")
          && has(socCpp, "\"  newest OCV this boot:\"")
          && has(socCpp, "ocvsnap::decode(ocv_q_, sizeof(ocv_q_), &q)"));
    boolv("setup()'s 'last OCV' line does not promise to publish a snapshot stamped on an unsynced clock",
          has(setupB, "g_ocv_snap.stampSynced ? \"published once the app syncs the clock\"")
          && has(setupB, "\"will be refused: stamped on an unsynced clock\""));
  }

  std::puts("\n-- E45 F1: battery swap, the 12-hour rest across a wake, the SOH gate's charge --");
  {
    const std::string rc = functionBody(mainCpp, "static void refreshRinCommissioning(bool atBoot = false, uint32_t bootCrankSeq = 0) {");
    const std::string inst = functionBody(mainCpp, "static void applyInstallDate(uint32_t installedAt, bool dateChanged) {");
    const std::string sohB = functionBody(mainCpp, "static void evaluateCrankForSoh(");
    boolv("refreshRinCommissioning: the date change is read from the baseline (or a rating-first clear) BEFORE recommission",
          before(rc, "const uint32_t actedDate = b.installedAt ? b.installedAt : b.clearedDate;", "rintrend::recommission(")
          && has(rc, "const bool dateChanged = installedAt != 0u && actedDate != 0u && installedAt != actedDate;"));
    boolv("...applyInstallDate runs on EVERY settled pass (before the Same return) and before the baseline is queued",
          before(rc, "applyInstallDate(installedAt, dateChanged);", "if (c == rintrend::Recommission::Same) return;")
          && before(rc, "applyInstallDate(installedAt, dateChanged);", "socstore::noteRinBaseline(b);\n  if (c == rintrend::Recommission::Cleared)"));
    boolv("applyInstallDate: ocvsnap::installCheck on the tracker's anchor and RawState's reading",
          has(inst, "ocvsnap::installCheck(installedAt, dateChanged, g_soc.anchored(),")
          && has(inst, "g_soc.anchorEpoch(), haveShown, rs.lastOcvEpoch);"));
    boolv("...unanchors the tracker AND SocStore (so no reboot restores it), and the gate's charge goes back to v_rest",
          has(inst, "g_soc.unanchor();") && has(inst, "socstore::forgetAnchor();") && has(inst, "g_soh_latch.markCharged();"));
    boolv("...withdraws the reading in one seqlocked frame and clears bit 5's source",
          before(inst, "live::beginRawWrite(rs);", "ocvsnap::clearReading(rs);")
          && before(inst, "ocvsnap::clearReading(rs);", "live::endRawWrite(rs);") && has(inst, "g_ocv_unanchored = false;"));
    boolv("...and every saved copy: all of them on a change, those before the date otherwise",
          has(inst, "socstore::forgetOcvBefore(dateChanged ? UINT32_MAX : installedAt)"));
    boolv("still exactly one g_soc.setSoc( (applyInstallDate never anchors)", count(mainCpp, "g_soc.setSoc(") == 1);
    boolv("pollEstimators: the rest clock is fed every pass with a reading, after the classifier, on the pass's mean current",
          before(pollB, "st = g_car.update(a.volts, a.amps, dt);", "g_rest_clock.update(st, g_car.engineOn(), passA, now);")
          && has(pollB, "const float passA = soc::intervalAmps(passAs, passSeconds, a.amps);"));
    boolv("...the 12-hour tier is the rest clock's (evaluate's third argument), the windows still restart at each load",
          has(pollB, "g_ocv.evaluate(Sampler.restVolts(), ocvw::kPublishProjection,\n                                            g_rest_clock.trueRestReady(now));")
          && has(pollB, "if (g_resting_since_ms != 0) g_ocv.reset();"));
    boolv("...a 12-hour reading carries the rest clock's quiet seconds, and the console line prints them",
          has(pollB, "const uint32_t readingRestMs = trueRest ? g_rest_clock.quietMs(now) : restedMs;")
          && has(pollB, "rs.lastOcvRestedS = readingRestMs / 1000u;") && has(pollB, "\"% after\", readingRestMs / 60000u,"));
    boolv("...a 12-hour reading spanning a tolerated wake publishes V0-V2 and the fit as NaN (review R-F1)",
          has(pollB, "const bool spansWake = trueRest && g_rest_clock.wakes() > 0;")
          && has(pollB, "rs.ocvV0          = spansWake ? NAN : ocv.v0;") && has(pollB, "rs.ocvV2          = spansWake ? NAN : ocv.v2;")
          && has(pollB, "rs.ocvExtrapolated = spansWake ? NAN : ocv.extrapolated;"));
    boolv("...within one park a later lesser result never replaces the 12-hour reading; an engine run ends the park",
          before(pollB, "if (newResult && !g_park_hold.mayPublish(ocv.method)) {", "} else if (newResult) {")
          && has(pollB, "g_park_hold.published(ocv.method);") && has(pollB, "if (g_car.engineOn()) g_park_hold.engineRan();"));
    boolv("...and a battery swap ends the park's hold too: both applyInstallDate branches (review R-RC)",
          count(functionBody(mainCpp, "static void applyInstallDate(uint32_t installedAt, bool dateChanged) {"), "g_park_hold.swapped();") == 2);
    boolv("...the gate's latch (est::SohChargeLatch) is fed every pass with the engine-on hold, the anchor's generation"
          " and whether it was taken THIS boot, and the commissioned chemistry",
          has(pollB, "g_soh_latch.pass(st, g_car.engineOn(), passA, g_soc.anchorGeneration(),")
          && has(pollB, "g_soc.anchored() && !g_soc.anchorRestored(), now, sc);") && has(pollB, "sc.chem = commissionedChemistry();"));
    boolv("evaluateCrankForSoh: the counter only for a crank this boot saw, from the latch at its trigger",
          has(sohB, "if (live) counterSoc = g_soh_latch.forCrank(m.uptime_ms - m.duration_ms, &why);"));
    boolv("...and est::sohGate gets it as its eighth argument; every other test is the gate's own",
          has(sohB, "m.v_rest, chem, cca, counterSoc);"));
    boolv("setup() evaluates the boot-time crank on v_rest (live = false); the mailbox crank live",
          has(setupB, "if (haveCrank) evaluateCrankForSoh(m, false);") && has(pollB, "evaluateCrankForSoh(m, true);"));
    boolv("SocStore::poll writes the swap's drops BEFORE the Rin baseline, and ONLY the baseline waits on them",
          before(functionBody(socCpp, "void poll(const soc::Tracker &t, uint32_t nowEpoch) {"), "const bool dropsDone = pollSwapDrops(now, t, nowEpoch);", "if (dropsDone) pollRin(now);")
          && !has(functionBody(socCpp, "void poll(const soc::Tracker &t, uint32_t nowEpoch) {"), "if (!pollSwapDrops(now)) return;"));
    boolv("SocStore: any snapshot save that lands, and a newer ocvsnap write, each complete the pending drop",
          has(functionBody(socCpp, "bool saveNow(const soc::Tracker &t, uint32_t nowEpoch) {"), "anchor_drop_pending_ = false;")
          && has(socCpp, "ocv_remove_pending_ = false;   // E45 F1: the key now holds"));
    boolv("SocStore: with a NEW anchor since the swap the drop saves it instead of writing anch = 0 (review R-RC)",
          before(socCpp, "if (anchor_drop_pending_ && t.anchored()) {", "} else if (anchor_drop_pending_) {"));
    boolv("SocStore: clearedDate persists (rinclr), written after the date and cleared by clear()",
          before(functionBody(socCpp, "bool saveRin() {"), "prefs.putUInt(kRinInst, rin_.installedAt)", "prefs.putUInt(kRinClr, rin_.clearedDate)")
          && has(socCpp, "rin_.clearedDate = prefs.getUInt(kRinClr, 0);") && has(socCpp, "kRinInst, kRinClr,"));
    boolv("SocStore::forgetAnchor clears the boot snapshot's anchored flag (poll's never-unanchored-over-anchored guard)",
          has(functionBody(socCpp, "void forgetAnchor() {"), "snap_.anchored = false;"));
  }

  std::printf("\n%s (%d failures)\n", fails ? "SOME CHECKS FAIL" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
