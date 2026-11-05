// The wifi16 uplink's wiring that no host build can execute, pinned as SOURCE
// TEXT (the mainwiring_vectors.cpp approach). 0.35.0, docs/PLAN_WIFI_UPLINK.md.
//
//   c++ -std=c++17 -O1 -Wall -Wextra -o /tmp/wwv test/wifiwiring_vectors.cpp && /tmp/wwv
//   (run from the repository root: it reads src/, lib/Ble/src/ and platformio.ini)
//
// ⚠️ WifiLink.cpp, Ble.cpp AND main.cpp NEED ARDUINO. The rules are in
// WifiPolicy.h and host-tested there; what is pinned here is that the Arduino
// half still obeys them, and the properties a review is most likely to miss:
//   - the radio code stays behind BB_WIFI, in the blocks this file reads;
//   - TLS always verifies against the pinned roots - never setInsecure();
//   - the password and the token are never logged and never readable over BLE;
//   - no NVS write and no radio call on the Bluedroid task;
//   - the waveform scratch is taken before WiFi ever touches the heap;
//   - the uplink task is on core 1 at priority 1, and the radio goes off after
//     every job;
//   - loop()'s new step has its crash phase, between StorePoll and StatusLed.
// They prove the wiring was not dropped, not that the board behaves - only the
// bench (PLAN_WIFI_UPLINK.md section 9.2) does that.

#include <cstdio>
#include <cstring>
#include <string>

static int fails = 0;
static void boolv(const char* what, bool ok) {
  if (!ok) fails++;
  std::printf("%-92s %s\n", what, ok ? "ok" : "FAIL");
}
static std::string readAll(const char* path) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return std::string();
  std::string all; char chunk[4096]; size_t n;
  while ((n = std::fread(chunk, 1, sizeof chunk, f)) > 0) all.append(chunk, n);
  std::fclose(f);
  return all;
}
static bool has(const std::string& s, const char* needle) { return s.find(needle) != std::string::npos; }
static size_t count(const std::string& s, const char* needle) {
  size_t n = 0;
  for (size_t at = s.find(needle); at != std::string::npos; at = s.find(needle, at + 1)) ++n;
  return n;
}
static bool before(const std::string& s, const char* a, const char* b) {
  const size_t i = s.find(a), j = s.find(b);
  return i != std::string::npos && j != std::string::npos && i < j;
}
/** From `from` to the first "\n}\n" after it. */
static std::string functionBody(const std::string& s, const char* from) {
  const size_t a = s.find(from);
  if (a == std::string::npos) return std::string();
  const size_t b = s.find("\n}\n", a);
  return b == std::string::npos ? std::string() : s.substr(a, b - a);
}
/** `s` with line and block comments blanked, so prose naming a symbol is not code. */
static std::string codeOnly(const std::string& s) {
  std::string out; out.reserve(s.size());
  for (size_t i = 0; i < s.size();) {
    if (s.compare(i, 2, "//") == 0) { while (i < s.size() && s[i] != '\n') ++i; continue; }
    if (s.compare(i, 2, "/*") == 0) { const size_t e = s.find("*/", i + 2); i = e == std::string::npos ? s.size() : e + 2; continue; }
    out += s[i++];
  }
  return out;
}
/** Every LOG(...) / LOG.field(...) statement, up to its terminating ");". */
static std::string logStatements(const std::string& s) {
  std::string out;
  for (size_t at = s.find("LOG"); at != std::string::npos; at = s.find("LOG", at + 3)) {
    const size_t open = s.find('(', at);
    if (open == std::string::npos || open > at + 7) continue;
    const size_t end = s.find(");", open);
    if (end == std::string::npos) break;
    out += s.substr(at, end + 2 - at) + "\n";
  }
  return out;
}
/** The text of every `#if BB_WIFI ... #endif` block, concatenated. */
static std::string wifiBlocks(const std::string& s) {
  std::string out;
  for (size_t at = s.find("#if BB_WIFI"); at != std::string::npos; at = s.find("#if BB_WIFI", at + 1)) {
    const size_t end = s.find("#endif", at);
    if (end == std::string::npos) break;
    out += s.substr(at, end - at);
  }
  return out;
}
/** `s` with every `#if BB_WIFI ... #endif` block removed: what a build with BB_WIFI 0 compiles. */
static std::string withoutWifiBlocks(const std::string& s) {
  std::string out; size_t from = 0;
  for (size_t at = s.find("#if BB_WIFI"); at != std::string::npos; at = s.find("#if BB_WIFI", from)) {
    out += s.substr(from, at - from);
    const size_t end = s.find("#endif", at);
    if (end == std::string::npos) { from = s.size(); break; }
    from = end + 6;
  }
  return out + s.substr(from);
}

int main() {
  const std::string link = readAll("src/WifiLink.cpp");
  const std::string linkH = readAll("src/WifiLink.h");
  const std::string ble = readAll("lib/Ble/src/Ble.cpp");
  const std::string mainCpp = readAll("src/main.cpp");
  const std::string console = readAll("src/Console.cpp");
  const std::string boot = readAll("src/BootLog.cpp");
  const std::string ini = readAll("platformio.ini");
  boolv("the sources were found (run from the repository root)",
        !link.empty() && !ble.empty() && !mainCpp.empty() && !ini.empty() && !linkH.empty());

  std::puts("\n-- the radio code stays behind BB_WIFI --");
  {
    const size_t split = link.find("#else");
    const std::string stubs = split == std::string::npos ? std::string() : link.substr(0, split);
    const std::string radio = split == std::string::npos ? std::string() : link.substr(split);
    boolv("WifiLink.cpp: the stub half is `#if !BB_WIFI`, the radio half after `#else`",
          has(link, "#if !BB_WIFI") && split != std::string::npos && has(link, "#endif  // BB_WIFI"));
    boolv("no WiFi/HTTP/TLS include in the stub half",
          !has(stubs, "<WiFi.h>") && !has(stubs, "<HTTPClient.h>") && !has(stubs, "<WiFiClientSecure.h>"));
    boolv("the radio half includes them", has(radio, "<WiFi.h>") && has(radio, "<HTTPClient.h>")
                                         && has(radio, "<WiFiClientSecure.h>"));
    boolv("WifiLink.h defaults BB_WIFI to 0", has(linkH, "#ifndef BB_WIFI\n#define BB_WIFI 0"));
    const std::string bleClassic = codeOnly(withoutWifiBlocks(ble));
    boolv("Ble.cpp outside #if BB_WIFI: no CHR_WIFI, no WiFi opcode case, no esp_bt controller call",
          !has(bleClassic, "CHR_WIFI") && !has(bleClassic, "case CMD_SET_WIFI") && !has(bleClassic, "case CMD_START_WIFI_PROV")
          && !has(bleClassic, "case CMD_FORGET_WIFI") && !has(bleClassic, "case CMD_SET_UPLINK_TOKEN")
          && !has(bleClassic, "case CMD_WIFI_TEST_NOW") && !has(bleClassic, "esp_bt_controller_mem_release"));
    boolv("Ble.cpp inside #if BB_WIFI: both characteristics and all five cases",
          has(wifiBlocks(ble), "CHR_WIFI_SCAN") && has(wifiBlocks(ble), "case CMD_SET_UPLINK_TOKEN")
          && has(wifiBlocks(ble), "case CMD_WIFI_TEST_NOW") && has(wifiBlocks(ble), "case CMD_FORGET_WIFI"));
    boolv("main.cpp: the WiFi boot section and loop step are behind wifi::kBuilt",
          has(mainCpp, "if (wifi::kBuilt) {\n    LOG.section(\"WiFi\");") && has(mainCpp, "crash::loopPhase(crash::LP_Wifi);\n  if (wifi::kBuilt) {"));
    boolv("BootLog: the wifi row only on the wifi16 build", has(boot, "if (wifi::kBuilt) {"));
  }

  std::puts("\n-- TLS verifies, secrets stay secret --");
  {
    boolv("never setInsecure()", !has(link, "setInsecure"));
    boolv("setCACert(caroots::kPem) on the client that posts", has(link, "client.setCACert(caroots::kPem);"));
    boolv("the token goes in the Authorization header via uplink::bearer", has(link, "uplink::bearer(g_job.token, auth);")
          && has(link, "http.addHeader(\"Authorization\", auth);"));
    const std::string logs = logStatements(link) + logStatements(ble);
    const char* secrets[] = { "g_creds.psk,", "g_creds.psk)", "p.c.psk", "c.psk", "g_job.psk", "g_token", "p.tok",
                              "g_job.token", ", auth,", ", auth)", "(auth", ", arg,", ", arg)" };
    bool clean = !logs.empty();
    for (const char* x : secrets) if (has(logs, x)) { clean = false; std::printf("    a LOG statement names %s\n", x); }
    boolv("no LOG statement in WifiLink.cpp or Ble.cpp names the password, the token or a raw argument", clean);
    boolv("WiFi.persistent(false) before every WiFi.mode(WIFI_STA) (no copy in the IDF's NVS)",
          count(link, "WiFi.persistent(false);") == count(link, "WiFi.mode(WIFI_STA)")
          && before(functionBody(link, "bool associate(Outcome &o) {"), "WiFi.persistent(false);", "WiFi.mode(WIFI_STA)")
          && before(functionBody(link, "void runScan(Outcome &o) {"), "WiFi.persistent(false);", "WiFi.mode(WIFI_STA)"));
    boolv("secrets are wiped with the volatile wipe(), not memset (a dead store the optimiser may drop)",
          has(link, "wipe(auth, sizeof auth);") && has(link, "wipe(&p.c, sizeof p.c);") && has(link, "wipe(p.tok, sizeof p.tok);"));
    boolv("packLink packs from the published copy only (no password or token field exists to leak)",
          !has(functionBody(link, "void packLink(uint8_t *out) {"), "psk")
          && !has(functionBody(link, "void packLink(uint8_t *out) {"), "token"));
    boolv("Ble.cpp logs nothing secret from the WiFi command cases",
          !has(wifiBlocks(ble), "LOG(\"BLE: WiFi network received\", ") && !has(wifiBlocks(ble), "arg)"));
  }

  std::puts("\n-- the Bluedroid task only copies --");
  {
    const std::string cmd = wifiBlocks(ble);
    boolv("the WiFi command cases call only wifi::queue*", has(cmd, "wifi::queueScan();") && has(cmd, "wifi::queueCredentials(arg, arglen)")
          && has(cmd, "wifi::queueToken(arg, arglen)") && has(cmd, "wifi::queueForget();") && has(cmd, "wifi::queueTest();"));
    const std::string qc = functionBody(link, "bool queueCredentials(const uint8_t *arg, uint8_t argLen) {");
    const std::string qt = functionBody(link, "bool queueToken(const uint8_t *arg, uint8_t argLen) {");
    boolv("queueCredentials / queueToken validate with WifiPolicy and touch no NVS",
          has(qc, "wifipol::parseSetWifi(") && has(qt, "wifipol::tokenValid(") && !has(qc, "g_nvs") && !has(qt, "g_nvs"));
    boolv("NVS is written only in applyPending (loopTask)",
          count(link, "g_nvs.put") == count(functionBody(link, "void applyPending(uint32_t now) {"), "g_nvs.put"));
    boolv("ForgetWifi removes all three keys", has(link, "g_nvs.remove(\"ssid\"); g_nvs.remove(\"psk\"); g_nvs.remove(\"tok\");"));
  }

  std::puts("\n-- the heap and the tasks --");
  {
    const size_t radioAt = link.find("#else");
    const std::string radio = radioAt == std::string::npos ? std::string() : link.substr(radioAt);
    const std::string beginB = functionBody(radio, "void begin() {");
    boolv("wifi::begin takes Store.scratch() before anything else touches WiFi",
          has(beginB, "Store.scratch()") && before(beginB, "Store.scratch()", "loadNvs();"));
    boolv("the uplink task: core 1, priority 1", has(link, "xTaskCreatePinnedToCore(uplinkTask, \"uplink\", kTaskStack, nullptr, 1, &h, 1)"));
    boolv("the radio goes off after every job, in the task", before(functionBody(link, "void uplinkTask(void *) {"), "runUpload(g_out);", "radioOff();"));
    boolv("radioOff ends in WiFi.mode(WIFI_OFF) (esp_wifi_deinit returns the driver's heap)",
          has(functionBody(link, "void radioOff() {"), "WiFi.mode(WIFI_OFF);"));
    boolv("the task deletes itself after signalling done", before(functionBody(link, "void uplinkTask(void *) {"), "g_done = true;", "vTaskDelete(nullptr);"));
    boolv("the heap gate is the policy's decide(), fed the free heap and the largest block",
          has(link, "g_heap_free = esp_get_free_heap_size();") && has(link, "g_heap_block = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);")
          && has(link, "g.freeHeap = mayAct ? g_heap_free : UINT32_MAX;") && has(link, "g_sched.decide(g, now)"));
    boolv("a pending scan is always measured, configured or not (the gate is never bypassed)",
          has(link, "(g_scan_wanted || (g_have_creds && g_have_token") && has(link, "if (g_scan_wanted && wifipol::scanAllowed(g))"));
    boolv("a running UPLOAD aborts on key-on/crank, OTA, a bulk transfer, or a phone (not its own test); a scan never",
          has(link, "if (in.crankOrKeyOn || in.otaActive || in.bulkActive || phoneArrived) {")
          && has(link, "const bool phoneArrived = in.bleConnected && !g_job_is_test;")
          && has(link, "} else if (!g_abort && g_job.kind == JobKind::Upload) {"));
    boolv("a scan held for heap answers Failed instead of leaving the setup screen waiting",
          before(link, "if (g_scan_wanted && g.freeHeap < wifipol::kMinFreeHeapScan) {", "g_scan_state = wire::kScanFailed;"));
    boolv("Ble.cpp starts the controller BLE-only before BLEDevice::init (wifi16)",
          before(ble, "esp_bt_controller_mem_release(ESP_BT_MODE_CLASSIC_BT)", "BLEDevice::init(name_);")
          && has(wifiBlocks(ble), "cfg.mode = ESP_BT_MODE_BLE;"));
    boolv("the CHR_WIFI notify has its crash scope", has(ble, "crash::LoopNotifyScope scope(crash::BP_NotifyWifi);"));
    boolv("the WiFi read callbacks carry BleScope(BP_WifiRead)", has(ble, "crash::BleScope scope(crash::BP_WifiRead);"));
  }

  std::puts("\n-- loop(): LP_Wifi between StorePoll and StatusLed --");
  {
    const std::string loopB = functionBody(mainCpp, "void loop() {");
    boolv("LP_Wifi before wifi::poll", before(loopB, "crash::loopPhase(crash::LP_Wifi);", "wifi::poll(w);"));
    boolv("after Store.poll(), before StatusLed", before(loopB, "Store.poll();", "crash::loopPhase(crash::LP_Wifi);")
          && before(loopB, "wifi::poll(w);", "crash::loopPhase(crash::LP_StatusLed);"));
    boolv("the parked low-battery hold reads the classifier's settled rest level", has(loopB, "g_car.restVolts()"));
    boolv("key-on, cranking and the sampler's crank flag all count as a crank",
          has(loopB, "cs == car::State::KeyOn || cs == car::State::Cranking || a.cranking"));
    boolv("wifi::begin after BLE.begin (its frames are BLE's)", before(mainCpp, "BLE.begin();", "wifi::begin();"));
    boolv("console: `wifi` dispatches to wifi::console", has(console, "if (is(line, \"wifi\")) { wifi::console(arg); return; }"));
  }

  std::puts("\n-- platformio.ini --");
  // 0.45.0, Chris 2026-11-05: no WiFi for now, and it does not fit the 1.5 MiB slot.
  boolv("no env passes -DBB_WIFI=1; the one env builds with -DBB_WIFI=0 (test_partitions.py checks it)",
        count(ini, "-DBB_WIFI=1") == 0 && has(ini, "build_flags = -Wall -Wextra -DBB_WIFI=0"));

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}
