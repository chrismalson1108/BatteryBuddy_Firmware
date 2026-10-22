#include "WifiLink.h"

#include <Arduino.h>
#include <Log.h>

#if !BB_WIFI
// ===========================================================================
//  4 MB build: no radio code at all. These stubs are everything that links.
// ===========================================================================
namespace wifi {
void begin() {}
void poll(const LoopInputs &) {}
void queueScan() {}
bool queueCredentials(const uint8_t *, uint8_t) { return false; }
bool queueToken(const uint8_t *, uint8_t) { return false; }
void queueForget() {}
void queueTest() {}
void packLink(uint8_t *) {}
void packScan(uint8_t *) {}
bool takeLinkChanged() { return false; }
void console(const char *) {
  LOG("wifi: this is the 4 MB build - it has no WiFi. The 16 MB module needs the");
  LOG("      batterybuddy_wifi16 build, flashed over USB once (docs/PLAN_WIFI_UPLINK.md).");
}
void bootFields() {}
const char *summaryText(bool *ok) { if (ok) *ok = true; return ""; }
}  // namespace wifi

#else
// ===========================================================================
//  wifi16 build.
// ===========================================================================
#include <WiFi.h>
#include <WiFiClientSecure.h>
#include <HTTPClient.h>
#include <Preferences.h>
#include <esp_heap_caps.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <esp_wifi_types.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <string.h>
#include <math.h>

#include "WifiPolicy.h"
#include "UplinkPayload.h"
#include "CaRoots.h"
#include "Version.h"
#include "Sampler.h"
#include "Store.h"
#include "Clock.h"
#include "../lib/Ble/src/Ble.h"
#include "../lib/Ble/src/BleWire.h"

namespace wifi {
namespace {

using wifipol::Result;
using wifipol::State;
using wifipol::Hold;

// The ingest endpoint. The project ref is public (CLAUDE.md names it); the
// security is the per-device token and TLS, not the URL.
constexpr const char *kHost = "nykujnarummkpzvabcqc.supabase.co";
constexpr const char *kIngestUrl = "https://nykujnarummkpzvabcqc.supabase.co/functions/v1/device-ingest";

constexpr uint32_t kTaskStack       = 10240;   // TLS handshake + HTTPClient; freed after each attempt
constexpr uint32_t kProvisionDelayMs = 2000;   // token + SetWifi arrive back to back: one test covers both
constexpr uint32_t kIdleMeanEveryMs = 1000;    // see drainIdleMean
// The strongest 16 named networks are kept. CHR_WIFI_SCAN fits 5-11 of them
// anyway, and every entry is 36 bytes of DRAM on a build that is short of it.
constexpr uint8_t  kScanMax         = 16;

// ---- loopTask-owned state ----------------------------------------------------
Preferences          g_nvs;
bool                 g_nvs_ok = false;
wifipol::Creds       g_creds;
bool                 g_have_creds = false;
uint8_t              g_token[wifipol::kTokenBytes] = {0};
bool                 g_have_token = false;
bool                 g_auth_rejected = false;
wifipol::Scheduler   g_sched;
uint32_t             g_provision_at_ms = 0;   // 0 = no provisioning test pending
bool                 g_scan_wanted = false;
bool                 g_job_is_test = false;

// What CHR_WIFI says.
State    g_state = State::Unconfigured;
Hold     g_hold = Hold::None;
Result   g_result = Result::None;
uint16_t g_http = 0;
int8_t   g_rssi = 0;
uint32_t g_ip = 0;
uint32_t g_ok = 0, g_failed = 0, g_seq = 0;
uint32_t g_attempt_ms = 0, g_success_ms = 0;
bool     g_attempted = false, g_succeeded = false;
uint32_t g_heap_before = 0, g_heap_min_last = 0;
uint16_t g_duration_ds = 0;
int      g_tls_err = 0;
uint32_t g_server_epoch = 0;
uint32_t g_min_free_override = 0, g_min_block_override = 0;   // console `wifi heap`; 0 = the policy's
uint32_t g_app_slot = 0;
char     g_dev[13] = {0};

// Edges for noteEvent.
bool     g_prev_ble = false, g_prev_engine = false, g_have_prev = false;
uint16_t g_prev_cranks = 0;

// The heap gate's last measurement (see poll: at most once a second, only when due).
bool     g_heap_sampled = false;
uint32_t g_heap_sample_ms = 0, g_heap_free = 0, g_heap_block = 0;

// The BLE-idle telemetry mean (see drainIdleMean).
float    g_idle_v = NAN, g_idle_a = NAN;
uint32_t g_idle_mean_ms = 0;

// ---- shared with the Bluedroid task (pending) and Ble.cpp (published) -------
portMUX_TYPE g_mux = portMUX_INITIALIZER_UNLOCKED;
struct Pending {
  bool scan = false, creds = false, token = false, forget = false, test = false;
  wifipol::Creds c;
  uint8_t tok[wifipol::kTokenBytes] = {0};
};
Pending g_pending;

wire::WifiLinkInputs g_pub = {};           // under g_mux
uint8_t  g_scan_state = wire::kScanNever;  // under g_mux
uint8_t  g_scan_n = 0, g_scan_seen = 0;    // under g_mux
wifipol::ScanEntry g_scan[kScanMax];       // under g_mux
volatile bool g_link_changed = false;

// ---- shared with the uplink task -----------------------------------------------
enum class JobKind : uint8_t { Upload, Scan };
enum TaskPhase : uint8_t { TP_None = 0, TP_Scanning, TP_Connecting, TP_Uploading };

struct Job {
  JobKind  kind = JobKind::Upload;
  char     ssid[wifipol::kSsidMax + 1] = {0};
  char     psk[wifipol::kPskMax + 1] = {0};
  uint8_t  pskLen = 0;
  uint8_t  token[wifipol::kTokenBytes] = {0};
  uint8_t  tel[wire::SIZE_TELEMETRY] = {0};
  uint8_t  raw[wire::SIZE_RAW_STATE] = {0};
  uint8_t  st[wire::SIZE_STATUS] = {0};
  uint32_t seq = 0, boots = 0, uptimeMs = 0, epoch = 0, heap = 0;
  bool     synced = false;
  uint16_t fails = 0;
};
struct Outcome {
  Result   result = Result::None;
  uint16_t http = 0;
  int8_t   rssi = 0;
  uint32_t ip = 0;
  uint32_t heapMin = 0;
  uint32_t durationMs = 0;
  int      tlsErr = 0;
  bool     haveServerEpoch = false;
  uint32_t serverEpoch = 0;
  uint8_t  scanState = wire::kScanNever;
  uint8_t  scanN = 0, scanSeen = 0;
  wifipol::ScanEntry scan[kScanMax];
};
Job      g_job;                 // written by loopTask before the task starts; read-only after
Outcome  g_out;                 // written by the task; read by loopTask after g_done
char     g_body[uplink::kJsonMax];
volatile bool    g_running = false;
volatile bool    g_done = false;
volatile bool    g_abort = false;
volatile uint8_t g_phase = TP_None;
volatile uint8_t g_disc_reason = 0;
volatile uint32_t g_heap_min = 0;

// ---------------------------------------------------------------------------
//  The uplink task. Owns the radio from WiFi.mode(STA) to WiFi.mode(OFF).
// ---------------------------------------------------------------------------
/** Zeroes a secret (password, token) in a way the optimiser may not drop as a dead store. */
void wipe(void *p, size_t n) {
  volatile uint8_t *v = static_cast<volatile uint8_t *>(p);
  while (n--) *v++ = 0;
}

void sampleHeap() {
  const uint32_t f = esp_get_free_heap_size();
  if (f < g_heap_min) g_heap_min = f;
}

bool authReason(uint8_t r) {
  return r == WIFI_REASON_AUTH_FAIL || r == WIFI_REASON_4WAY_HANDSHAKE_TIMEOUT
      || r == WIFI_REASON_HANDSHAKE_TIMEOUT || r == WIFI_REASON_AUTH_EXPIRE
      || r == WIFI_REASON_MIC_FAILURE || r == WIFI_REASON_802_1X_AUTH_FAILED;
}

/** Associate and get a lease. On failure fills o.result and returns false. */
bool associate(Outcome &o) {
  g_disc_reason = 0;
  WiFi.persistent(false);              // never copy the credentials into the IDF's own NVS namespace
  if (!WiFi.mode(WIFI_STA)) {          // esp_wifi_init: in practice ESP_ERR_NO_MEM
    o.result = Result::LowMemory;
    return false;
  }
  sampleHeap();
  WiFi.setAutoReconnect(false);
  WiFi.begin(g_job.ssid, g_job.pskLen ? g_job.psk : nullptr);
  const uint32_t t0 = millis();
  for (;;) {
    const wl_status_t s = WiFi.status();
    if (s == WL_CONNECTED) return true;
    if (g_abort) { o.result = Result::Aborted; return false; }
    const uint8_t why = g_disc_reason;
    if (s == WL_NO_SSID_AVAIL || why == WIFI_REASON_NO_AP_FOUND) { o.result = Result::NoSsid; return false; }
    if (s == WL_CONNECT_FAILED || authReason(why)) { o.result = Result::AuthFail; return false; }
    if (millis() - t0 > wifipol::kConnectTimeoutMs) { o.result = Result::ConnectTimeout; return false; }
    vTaskDelay(pdMS_TO_TICKS(100));
    sampleHeap();
  }
}

void runUpload(Outcome &o) {
  g_phase = TP_Connecting;
  if (!associate(o)) return;
  o.rssi = (int8_t)WiFi.RSSI();
  o.ip = (uint32_t)WiFi.localIP();
  if (g_abort) { o.result = Result::Aborted; return; }

  g_phase = TP_Uploading;
  IPAddress addr;
  if (!WiFi.hostByName(kHost, addr)) { o.result = Result::DnsFail; return; }
  sampleHeap();

  uplink::Payload p;
  p.dev = g_dev;
  p.fwMajor = fwver::kMajor; p.fwMinor = fwver::kMinor; p.fwPatch = fwver::kPatch;
  p.variant = wire::kVariantWifi16;
  p.seq = g_job.seq; p.boots = g_job.boots; p.uptimeMs = g_job.uptimeMs;
  p.epoch = g_job.epoch; p.synced = g_job.synced; p.rssi = o.rssi;
  p.heap = g_job.heap; p.fails = g_job.fails;
  p.tel = g_job.tel; p.raw = g_job.raw; p.st = g_job.st;
  const size_t n = uplink::buildJson(p, g_body, sizeof g_body);
  if (!n) { o.result = Result::HttpError; return; }   // cannot happen: kJsonMax has ~300 B of room

  char auth[72];
  uplink::bearer(g_job.token, auth);
  {
    WiFiClientSecure client;
    client.setCACert(caroots::kPem);
    client.setHandshakeTimeout(wifipol::kHttpTimeoutMs / 1000u);
    HTTPClient http;
    http.setReuse(false);
    http.setConnectTimeout(wifipol::kHttpTimeoutMs);
    http.setTimeout(wifipol::kHttpTimeoutMs);
    if (!http.begin(client, kIngestUrl)) {
      o.result = Result::HttpError;
    } else {
      http.addHeader("Content-Type", "application/json");
      http.addHeader("Authorization", auth);
      const int code = http.POST((uint8_t *)g_body, n);
      sampleHeap();
      if (code > 0) {
        o.http = (uint16_t)code;
        if (code >= 200 && code < 300) {
          o.result = Result::Ok;
          const String body = http.getString();
          o.haveServerEpoch = uplink::parseServerEpoch(body.c_str(), &o.serverEpoch);
        } else if (code == 401 || code == 403) {
          o.result = Result::TokenRejected;
        } else {
          o.result = Result::HttpError;
        }
      } else {
        o.result = code == HTTPC_ERROR_READ_TIMEOUT ? Result::Timeout : Result::TlsFail;
        char eb[8];
        o.tlsErr = client.lastError(eb, sizeof eb);
      }
      http.end();
    }
    client.stop();
  }
  wipe(auth, sizeof auth);
}

void runScan(Outcome &o) {
  g_phase = TP_Scanning;
  o.scanState = wire::kScanFailed;
  WiFi.persistent(false);
  if (!WiFi.mode(WIFI_STA)) { o.result = Result::LowMemory; return; }
  sampleHeap();
  const int16_t n = WiFi.scanNetworks(false, false, false, 300);
  sampleHeap();
  if (n < 0) return;
  // Keep the kScanMax strongest, whatever order the driver lists them in, in
  // the outcome itself (task-owned until g_done) - no second buffer.
  uint8_t m = 0;
  for (int16_t i = 0; i < n; ++i) {
    const int8_t rssi = (int8_t)WiFi.RSSI(i);
    uint8_t slot = m;
    if (m == kScanMax) {
      uint8_t weakest = 0;
      for (uint8_t k = 1; k < m; ++k) if (o.scan[k].rssi < o.scan[weakest].rssi) weakest = k;
      if (rssi <= o.scan[weakest].rssi) continue;
      slot = weakest;
    } else {
      ++m;
    }
    const String s = WiFi.SSID(i);
    wifipol::ScanEntry &e = o.scan[slot];
    e = wifipol::ScanEntry{};
    e.rssi = rssi;
    e.auth = (uint8_t)WiFi.encryptionType(i);
    e.ssidLen = (uint8_t)(s.length() > wifipol::kSsidMax ? wifipol::kSsidMax : s.length());
    memcpy(e.ssid, s.c_str(), e.ssidLen);
  }
  WiFi.scanDelete();
  m = wifipol::sortDedup(o.scan, m);
  o.scanN = m;
  o.scanSeen = m;
  o.scanState = wire::kScanDone;
  o.result = Result::None;
}

void radioOff() {
  WiFi.disconnect(true, false);
  WiFi.mode(WIFI_OFF);                 // esp_wifi_stop + esp_wifi_deinit: the driver's heap comes back
}

void uplinkTask(void *) {
  const uint32_t t0 = millis();
  const uint32_t globalMinBefore = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);
  g_heap_min = esp_get_free_heap_size();
  g_out = Outcome{};
  if (g_job.kind == JobKind::Scan) runScan(g_out); else runUpload(g_out);
  radioOff();
  sampleHeap();
  // ⚠️ THE TRUE LOW POINT IS INSIDE THE TLS HANDSHAKE, BETWEEN TWO SAMPLES.
  // The heap's all-time minimum catches it - but only if this attempt set a
  // new low; otherwise the samples above are the best this can say.
  const uint32_t globalMinAfter = heap_caps_get_minimum_free_size(MALLOC_CAP_8BIT);
  uint32_t lo = g_heap_min;
  if (globalMinAfter < globalMinBefore && globalMinAfter < lo) lo = globalMinAfter;
  g_out.heapMin = lo;
  g_out.durationMs = millis() - t0;
  portENTER_CRITICAL(&g_mux);
  g_phase = TP_None;
  g_done = true;
  portEXIT_CRITICAL(&g_mux);
  vTaskDelete(nullptr);
}

// ---------------------------------------------------------------------------
//  loopTask side.
// ---------------------------------------------------------------------------
void loadNvs() {
  g_nvs_ok = g_nvs.begin("wifi", false);
  if (!g_nvs_ok) return;
  g_creds = wifipol::Creds{};
  g_have_creds = false;
  if (g_nvs.isKey("ssid")) {
    const size_t sl = g_nvs.getString("ssid", g_creds.ssid, sizeof g_creds.ssid);
    if (sl > 1) {                                  // getString counts the NUL
      g_creds.ssidLen = (uint8_t)strlen(g_creds.ssid);
      if (g_nvs.isKey("psk")) g_nvs.getString("psk", g_creds.psk, sizeof g_creds.psk);
      g_creds.pskLen = (uint8_t)strlen(g_creds.psk);
      g_have_creds = g_creds.ssidLen > 0;
    }
  }
  g_have_token = g_nvs.isKey("tok")
              && g_nvs.getBytes("tok", g_token, sizeof g_token) == sizeof g_token
              && wifipol::tokenValid(g_token, sizeof g_token);
}

void markChanged() { g_link_changed = true; }

void applyPending(uint32_t now) {
  Pending p;
  portENTER_CRITICAL(&g_mux);
  p = g_pending;
  g_pending = Pending{};
  portEXIT_CRITICAL(&g_mux);

  if (p.forget) {
    if (g_running) g_abort = true;
    if (g_nvs_ok) { g_nvs.remove("ssid"); g_nvs.remove("psk"); g_nvs.remove("tok"); }
    g_creds = wifipol::Creds{}; g_have_creds = false;
    memset(g_token, 0, sizeof g_token); g_have_token = false;
    g_auth_rejected = false; g_provision_at_ms = 0;
    g_sched.resetFailures();
    LOG("WiFi: forgotten - SSID, password and token erased; the radio stays off");
    markChanged();
  }
  if (p.creds) {
    bool ok = g_nvs_ok;
    if (ok) ok = g_nvs.putString("ssid", p.c.ssid) > 0;
    if (ok) ok = p.c.pskLen ? g_nvs.putString("psk", p.c.psk) > 0 : (g_nvs.remove("psk"), true);
    if (ok) {
      g_creds = p.c; g_have_creds = true;
      g_sched.resetFailures();
      g_provision_at_ms = now + kProvisionDelayMs;
      LOG("WiFi: network set to", g_creds.ssid, g_creds.pskLen ? "(password stored)" : "(open network)",
          "- testing in 2 s");
    } else {
      LOG("WiFi: could not store the network in NVS - nothing changed");
    }
    wipe(&p.c, sizeof p.c);
    markChanged();
  }
  if (p.token) {
    if (g_nvs_ok && g_nvs.putBytes("tok", p.tok, sizeof p.tok) == sizeof p.tok) {
      memcpy(g_token, p.tok, sizeof g_token); g_have_token = true;
      g_auth_rejected = false;
      g_sched.resetFailures();
      g_provision_at_ms = now + kProvisionDelayMs;
      LOG("WiFi: uplink token stored - testing in 2 s");
    } else {
      LOG("WiFi: could not store the uplink token in NVS - nothing changed");
    }
    wipe(p.tok, sizeof p.tok);
    markChanged();
  }
  if (p.test) { g_sched.requestTest(); markChanged(); }
  if (p.scan) { g_scan_wanted = true; markChanged(); }
}

/**
 * ⚠️ THE TELEMETRY MEAN, KEPT FRESH WHILE NO PHONE IS CONNECTED. The telemetry
 * frame's volts and amps are Sampler::intervalMean - "the mean since the last
 * push" - and only Ble's notifyTelemetry drains it, only while a phone is
 * connected. Parked for a day with no phone, the "since" would be a day. So
 * on the wifi16 build, while no phone is connected, this drains it once a
 * second and keeps the last second's mean for the uplink frame. A phone that
 * then connects gets a first push averaged over at most a second instead of
 * over the whole disconnection - which is also the more honest number.
 */
void drainIdleMean(uint32_t now, bool bleConnected) {
  if (bleConnected) return;
  if (now - g_idle_mean_ms < kIdleMeanEveryMs) return;
  g_idle_mean_ms = now;
  float v = NAN, a = NAN; uint32_t n = 0;
  Sampler.intervalMean(&v, &a, &n);
  if (n > 0) { g_idle_v = v; g_idle_a = a; }
}

bool startTask(JobKind kind) {
  g_done = false;
  g_abort = false;
  g_phase = kind == JobKind::Scan ? TP_Scanning : TP_Connecting;
  g_running = true;
  TaskHandle_t h = nullptr;
  // Core 1, priority 1: the sampler (priority 5) preempts it and loopTask
  // time-slices with it, so the crank capture and the watchdog's loopTask
  // feed are unaffected; and core 0's IDLE task - which the watchdog DOES
  // watch - is never starved by a TLS handshake.
  if (xTaskCreatePinnedToCore(uplinkTask, "uplink", kTaskStack, nullptr, 1, &h, 1) != pdPASS) {
    g_running = false;
    g_phase = TP_None;
    return false;
  }
  return true;
}

bool startUpload(uint32_t now, uint32_t freeHeap) {
  Ble::UplinkFrames f;
  if (!BLE.uplinkFrames(&f, g_idle_v, g_idle_a)) return false;
  Job &j = g_job;
  j = Job{};
  j.kind = JobKind::Upload;
  memcpy(j.ssid, g_creds.ssid, sizeof j.ssid);
  memcpy(j.psk, g_creds.psk, sizeof j.psk);
  j.pskLen = g_creds.pskLen;
  memcpy(j.token, g_token, sizeof j.token);
  memcpy(j.tel, f.tel, sizeof j.tel);
  memcpy(j.raw, f.raw, sizeof j.raw);
  memcpy(j.st, f.st, sizeof j.st);
  j.seq = g_seq + 1;
  j.boots = f.reboots;
  j.uptimeMs = now;
  j.epoch = Store.epochNow();
  j.synced = clk::secondsSinceSync() != UINT32_MAX;
  j.heap = freeHeap;
  j.fails = g_sched.consecutiveFails();
  g_heap_before = freeHeap;
  g_job_is_test = g_sched.testPending();
  return startTask(JobKind::Upload);
}

void consumeOutcome(uint32_t now, const LoopInputs &in) {
  g_running = false;
  g_done = false;
  const Outcome &o = g_out;
  if (g_job.kind == JobKind::Scan) {
    portENTER_CRITICAL(&g_mux);
    g_scan_state = o.scanState;
    g_scan_n = o.scanN;
    g_scan_seen = o.scanSeen;
    memcpy(g_scan, o.scan, sizeof(wifipol::ScanEntry) * o.scanN);
    portEXIT_CRITICAL(&g_mux);
    LOG("WiFi: scan", o.scanState == wire::kScanDone ? "done -" : "FAILED -", (uint32_t)o.scanN,
        "named networks; heap low point", o.heapMin, "B");
    markChanged();
    return;
  }
  g_attempted = true;
  g_attempt_ms = now;
  g_result = o.result;
  g_http = o.http;
  g_heap_min_last = o.heapMin;
  g_duration_ds = (uint16_t)(o.durationMs / 100u > 0xFFFFu ? 0xFFFFu : o.durationMs / 100u);
  g_tls_err = o.tlsErr;
  if (o.rssi) { g_rssi = o.rssi; g_ip = o.ip; }
  if (o.result == Result::Ok) {
    ++g_ok; ++g_seq;
    g_succeeded = true; g_success_ms = now;
    if (o.haveServerEpoch) g_server_epoch = o.serverEpoch;
  } else if (o.result != Result::Aborted) {
    ++g_failed;
  }
  if (o.result == Result::TokenRejected) g_auth_rejected = true;
  g_sched.noteAttempt(now, o.result, in.engineOn, in.volts);
  // One line per attempt: the numbers the bench test (B3) is for.
  LOG("WiFi:", wifipol::resultName(o.result), o.http ? "HTTP" : "", o.http ? (uint32_t)o.http : 0u,
      "| rssi", (int)o.rssi, "dBm | heap", g_heap_before, "->", o.heapMin, "B | radio",
      o.durationMs, "ms", o.tlsErr ? "| tls err" : "", o.tlsErr ? o.tlsErr : 0);
  markChanged();
}

State reportedState(const wifipol::Decision &d) {
  if (g_running) {
    switch (g_phase) {
      case TP_Scanning:   return State::Scanning;
      case TP_Connecting: return State::Connecting;
      case TP_Uploading:  return State::Uploading;
      default:            break;
    }
  }
  return d.state;
}

uint32_t ageS(bool have, uint32_t since, uint32_t now) {
  return have ? (now - since) / 1000u : wire::kWifiAgeNever;
}

void publish(uint32_t now) {
  wire::WifiLinkInputs in = {};
  in.variant = wire::kVariantWifi16;
  in.state = (uint8_t)g_state;
  in.result = (uint8_t)g_result;
  in.flags = wire::WLF_UPLINK_BUILD
           | (g_have_creds ? wire::WLF_SSID_SET : 0)
           | (g_have_token ? wire::WLF_TOKEN_SET : 0)
           | ((g_sched.testPending() || g_provision_at_ms || (g_running && g_job_is_test)) ? wire::WLF_TEST_PENDING : 0)
           | (g_scan_state == wire::kScanDone ? wire::WLF_SCAN_READY : 0)
           | ((g_running && g_phase == TP_Uploading) ? wire::WLF_ASSOCIATED : 0);
  in.rssi = g_rssi;
  in.lastHttp = g_http;
  in.lastAttemptAgeS = ageS(g_attempted, g_attempt_ms, now);
  in.lastSuccessAgeS = ageS(g_succeeded, g_success_ms, now);
  in.okCount = g_ok;
  in.failCount = g_failed;
  in.consecutiveFails = g_sched.consecutiveFails();
  in.nextAttemptInS = (g_state == State::Idle || g_state == State::Held) ? g_sched.nextInS(now) : wire::kWifiNextNone;
  in.ip = g_ip;
  in.appSlotBytes = g_app_slot;
  in.heapBefore = g_heap_before;
  in.heapMin = g_heap_min_last;
  in.lastDurationDs = g_duration_ds;
  in.hold = (uint8_t)g_hold;
  in.ssidLen = g_have_creds ? g_creds.ssidLen : 0;
  memcpy(in.ssid, g_creds.ssid, in.ssidLen);

  portENTER_CRITICAL(&g_mux);
  const bool moved = in.state != g_pub.state || in.result != g_pub.result || in.flags != g_pub.flags
                  || in.hold != g_pub.hold || in.okCount != g_pub.okCount || in.failCount != g_pub.failCount;
  g_pub = in;
  portEXIT_CRITICAL(&g_mux);
  if (moved) markChanged();
}

}  // namespace

// ===========================================================================
//  Public API.
// ===========================================================================
void begin() {
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_BT);                 // the same id DeviceInfo carries (Ble.cpp)
  uplink::hexLower(mac, 6, g_dev);
  const esp_partition_t *run = esp_ota_get_running_partition();
  g_app_slot = run ? run->size : 0;
  WiFi.onEvent([](WiFiEvent_t, WiFiEventInfo_t info) {
    g_disc_reason = info.wifi_sta_disconnected.reason;
  }, ARDUINO_EVENT_WIFI_STA_DISCONNECTED);
  // ⚠️ THE WAVEFORM SCRATCH IS TAKEN BEFORE WIFI EVER TOUCHES THE HEAP.
  // Store allocates its 32.9 KB scratch on the first waveform transfer and
  // keeps it; the first WiFi attempt permanently allocates lwIP's and the
  // event loop's tasks and leaves the heap cut up by the driver's buffers. If
  // the attempt came first, the 32.9 KB contiguous block a waveform download
  // needs might never be found again - and the crank waveform is what this
  // product exists for, the uplink is not. So on this build it is taken here,
  // at boot, while the heap is whole; the heap figures below are AFTER it.
  if (!Store.scratch()) LOG.field("scratch", "the waveform buffer could NOT be allocated at boot");
  loadNvs();
  g_sched.begin(millis());
  g_state = (g_have_creds && g_have_token) ? State::Idle : State::Unconfigured;
  publish(millis());
}

void bootFields() {
  LOG.field("variant", "wifi16 - 16 MB, app slot", g_app_slot, "B");
  if (!g_nvs_ok) { LOG.field("settings", "NVS namespace 'wifi' would not open"); return; }
  LOG.field("network", g_have_creds ? g_creds.ssid : "(none)",
            g_have_creds ? (g_creds.pskLen ? "- password stored" : "- open network") : "");
  LOG.field("token", g_have_token ? "stored" : "(none) - run WiFi setup in the app");
  LOG.field("schedule", "first attempt", wifipol::kBootDelayS, "s after boot; then every",
            wifipol::kParkedIntervalS / 60u, "min parked,", wifipol::kRunningIntervalS, "s running");
  LOG.field("heap now", (uint32_t)esp_get_free_heap_size(), "B free, largest block",
            (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT), "B (needs",
            wifipol::kMinFreeHeap, "/", wifipol::kMinLargestBlock, "- PROVISIONAL)");
}

const char *summaryText(bool *ok) {
  static char t[96];
  if (g_have_creds && g_have_token) {
    snprintf(t, sizeof t, "uplink to the cloud via '%s' - first post in %lu s", g_creds.ssid,
             (unsigned long)wifipol::kBootDelayS);
    if (ok) *ok = true;
  } else {
    snprintf(t, sizeof t, "wifi16 build, not configured - run WiFi setup in the app");
    if (ok) *ok = false;
  }
  return t;
}

void poll(const LoopInputs &in) {
  const uint32_t now = millis();
  applyPending(now);
  drainIdleMean(now, in.bleConnected);

  if (g_have_prev) {
    if (g_prev_ble && !in.bleConnected) g_sched.noteEvent(now);      // the phone left
    if (g_prev_engine && !in.engineOn)  g_sched.noteEvent(now);      // parked after a drive
    if (in.crankCount != g_prev_cranks) g_sched.noteEvent(now);      // a new crank: post it soon
  }
  g_prev_ble = in.bleConnected; g_prev_engine = in.engineOn; g_prev_cranks = in.crankCount;
  g_have_prev = true;

  if (g_provision_at_ms && wifipol::reached(now, g_provision_at_ms)) {
    g_provision_at_ms = 0;
    g_sched.requestTest();
  }

  if (g_running) {
    if (g_done) {
      consumeOutcome(now, in);
    } else if (!g_abort && g_job.kind == JobKind::Upload) {
      // A scan is never aborted: the phone asked for it (so it is connected
      // by design) and scanNetworks() is one bounded blocking call anyway.
      const bool phoneArrived = in.bleConnected && !g_job_is_test;
      if (in.crankOrKeyOn || in.otaActive || in.bulkActive || phoneArrived) {
        g_abort = true;                // the task stops at its next step
        LOG("WiFi: attempt aborting -", in.crankOrKeyOn ? "key-on/crank" : in.otaActive ? "OTA"
            : in.bulkActive ? "BLE transfer" : "phone connected");
      }
    }
  }

  wifipol::Gates g;
  g.configured = g_have_creds;
  g.hasToken = g_have_token;
  g.authRejected = g_auth_rejected;
  g.bleConnected = in.bleConnected;
  g.otaActive = in.otaActive;
  g.bulkActive = in.bulkActive;
  g.crankOrKeyOn = in.crankOrKeyOn;
  g.engineRunning = in.engineOn;
  g.volts = in.volts;
  // ⚠️ THE HEAP IS MEASURED ONLY WHEN SOMETHING COULD START, AT MOST ONCE A
  // SECOND. heap_caps_get_largest_free_block walks every block of every heap
  // under the heap lock; on every 20 ms pass of loopTask, for a board that
  // spends days idle between attempts, that is pure cost. When nothing is due
  // the gate is never reached (decide() answers Idle first), so the numbers
  // given to it then do not matter.
  // A scan is the first step of setup, so it is measured configured or not.
  const bool mayAct = !g_running
                   && (g_scan_wanted || (g_have_creds && g_have_token
                                         && (g_sched.testPending() || wifipol::reached(now, g_sched.dueMs()))));
  if (mayAct && (!g_heap_sampled || now - g_heap_sample_ms >= 1000u)) {
    g_heap_sampled = true;
    g_heap_sample_ms = now;
    g_heap_free = esp_get_free_heap_size();
    g_heap_block = heap_caps_get_largest_free_block(MALLOC_CAP_8BIT);
  }
  g.freeHeap = mayAct ? g_heap_free : UINT32_MAX;
  g.largestBlock = mayAct ? g_heap_block : UINT32_MAX;
  if (g_min_free_override)  g.minFreeHeap = g_min_free_override;
  if (g_min_block_override) g.minLargestBlock = g_min_block_override;

  wifipol::Decision d = g_sched.decide(g, now);
  if (!g_running) {
    if (g_scan_wanted && g.freeHeap < wifipol::kMinFreeHeapScan) {
      // Too little heap to start the driver: answer the setup screen now
      // (scan state Failed) rather than leave it waiting on a scan that may
      // never be allowed. OTA, a transfer or a crank only make it wait.
      g_scan_wanted = false;
      portENTER_CRITICAL(&g_mux);
      g_scan_state = wire::kScanFailed;
      g_scan_n = 0;
      portEXIT_CRITICAL(&g_mux);
      LOG("WiFi: scan refused - free heap", g.freeHeap, "B, needs", wifipol::kMinFreeHeapScan);
      markChanged();
    } else if (g_scan_wanted && wifipol::scanAllowed(g)) {
      g_scan_wanted = false;
      g_job = Job{};
      g_job.kind = JobKind::Scan;
      portENTER_CRITICAL(&g_mux);
      g_scan_state = wire::kScanRunning;
      portEXIT_CRITICAL(&g_mux);
      if (!startTask(JobKind::Scan)) {
        portENTER_CRITICAL(&g_mux);
        g_scan_state = wire::kScanFailed;
        portEXIT_CRITICAL(&g_mux);
      }
      markChanged();
    } else if (d.refuseTest) {
      g_heap_before = g.freeHeap;
      g_result = Result::LowMemory;
      g_attempted = true; g_attempt_ms = now; ++g_failed;
      g_sched.noteAttempt(now, Result::LowMemory, in.engineOn, in.volts);
      LOG("WiFi: test refused - free heap", g.freeHeap, "B, largest block", g.largestBlock,
          "B; needs", g.minFreeHeap, "/", g.minLargestBlock);
      markChanged();
    } else if (d.start) {
      if (!startUpload(now, g.freeHeap)) {
        // No frames yet (the RawState seqlock was busy three times) or no task
        // memory: try again next pass - nothing has been spent.
        d.state = State::Held;
        d.hold = Hold::LowMemory;
      }
    }
  }
  g_state = reportedState(d);
  g_hold = g_running ? Hold::None : d.hold;
  publish(now);
}

void queueScan() {
  portENTER_CRITICAL(&g_mux); g_pending.scan = true; portEXIT_CRITICAL(&g_mux);
}

bool queueCredentials(const uint8_t *arg, uint8_t argLen) {
  wifipol::Creds c;
  if (!wifipol::parseSetWifi(arg, argLen, &c)) return false;
  portENTER_CRITICAL(&g_mux);
  g_pending.c = c;
  g_pending.creds = true;
  portEXIT_CRITICAL(&g_mux);
  wipe(&c, sizeof c);
  return true;
}

bool queueToken(const uint8_t *arg, uint8_t argLen) {
  if (!wifipol::tokenValid(arg, argLen)) return false;
  portENTER_CRITICAL(&g_mux);
  memcpy(g_pending.tok, arg, wifipol::kTokenBytes);
  g_pending.token = true;
  portEXIT_CRITICAL(&g_mux);
  return true;
}

void queueForget() {
  portENTER_CRITICAL(&g_mux); g_pending.forget = true; portEXIT_CRITICAL(&g_mux);
}

void queueTest() {
  portENTER_CRITICAL(&g_mux); g_pending.test = true; portEXIT_CRITICAL(&g_mux);
}

void packLink(uint8_t *out) {
  wire::WifiLinkInputs in;
  portENTER_CRITICAL(&g_mux);
  in = g_pub;
  portEXIT_CRITICAL(&g_mux);
  // Ages tick every second without a publish; recompute them at read time
  // would need loopTask's clock state, so they are as of the last poll() -
  // at most one loop pass (~20 ms) old.
  wire::packWifiLink(in, out);
}

void packScan(uint8_t *out) {
  // Packed under the lock straight from the published list: a few hundred
  // bytes of copying, microseconds, and no second 576-byte buffer.
  wire::WifiScanItem items[kScanMax];
  portENTER_CRITICAL(&g_mux);
  for (uint8_t i = 0; i < g_scan_n; ++i)
    items[i] = wire::WifiScanItem{ g_scan[i].rssi, g_scan[i].auth, g_scan[i].ssidLen, g_scan[i].ssid };
  wire::packWifiScan(g_scan_state, items, g_scan_n, g_scan_seen, out);
  portEXIT_CRITICAL(&g_mux);
}

bool takeLinkChanged() {
  const bool c = g_link_changed;
  g_link_changed = false;
  return c;
}

void console(const char *arg) {
  const uint32_t now = millis();
  auto starts = [](const char *a, const char *w) { return strncmp(a, w, strlen(w)) == 0; };
  if (!arg || !*arg) {
    LOG("----------------------------------------");
    LOG("WiFi (wifi16):", wifipol::stateName(g_state), g_state == State::Held ? "-" : "",
        g_state == State::Held ? wifipol::holdName(g_hold) : "");
    LOG("  network   ", g_have_creds ? g_creds.ssid : "(none)", "| token", g_have_token ? "stored" : "(none)",
        g_auth_rejected ? "| REJECTED by the server - run setup in the app" : "");
    LOG("  last      ", wifipol::resultName(g_result), g_http ? "HTTP" : "", g_http ? (uint32_t)g_http : 0u,
        g_attempted ? "|" : "", g_attempted ? (now - g_attempt_ms) / 1000u : 0u, g_attempted ? "s ago" : "");
    LOG("  ok/failed ", g_ok, "/", g_failed, "this boot,", (uint32_t)g_sched.consecutiveFails(),
        "in a row | next in", (uint32_t)g_sched.nextInS(now), "s");
    LOG("  signal    ", (int)g_rssi, "dBm (", wifipol::rssiWord(g_rssi), ")");
    LOG("  heap      ", g_heap_before, "B before the last attempt,", g_heap_min_last,
        "B at its lowest; radio on", (uint32_t)g_duration_ds * 100u, "ms");
    LOG("  heap now  ", (uint32_t)esp_get_free_heap_size(), "B free, largest block",
        (uint32_t)heap_caps_get_largest_free_block(MALLOC_CAP_8BIT), "B; thresholds",
        g_min_free_override ? g_min_free_override : wifipol::kMinFreeHeap, "/",
        g_min_block_override ? g_min_block_override : wifipol::kMinLargestBlock,
        g_min_free_override || g_min_block_override ? "(console override)" : "(PROVISIONAL)");
    if (g_tls_err) LOG("  tls error ", g_tls_err, "(mbedTLS, last failure)");
    if (g_server_epoch) LOG("  server time at the last post:", g_server_epoch, "(logged only - not a clock source)");
    LOG("  wifi ssid <name> | wifi psk <password> | wifi token <64 hex> | wifi test");
    LOG("  wifi scan | wifi forget | wifi heap <free> <block> (0 0 = defaults)");
    LOG("----------------------------------------");
    return;
  }
  if (starts(arg, "ssid ")) {
    const char *s = arg + 5;
    const size_t sl = strlen(s);
    const char *psk = g_have_creds ? g_creds.psk : "";
    const size_t pl = strlen(psk);
    uint8_t b[2 + 32 + 64];
    if (sl < 1 || sl > 32) { LOG("wifi: an SSID is 1-32 bytes"); return; }
    b[0] = (uint8_t)sl; memcpy(b + 1, s, sl); b[1 + sl] = (uint8_t)pl; memcpy(b + 2 + sl, psk, pl);
    if (!queueCredentials(b, (uint8_t)(2 + sl + pl))) LOG("wifi: refused (see the SetWifi rules in WifiPolicy.h)");
    wipe(b, sizeof b);
    return;
  }
  if (starts(arg, "psk ") || strcmp(arg, "psk") == 0) {
    if (!g_have_creds) { LOG("wifi: set the SSID first ('wifi ssid <name>')"); return; }
    const char *p = arg[3] ? arg + 4 : "";
    const size_t pl = strlen(p), sl = g_creds.ssidLen;
    uint8_t b[2 + 32 + 64];
    if (pl > 64) { LOG("wifi: a password is at most 64 characters"); return; }
    b[0] = (uint8_t)sl; memcpy(b + 1, g_creds.ssid, sl); b[1 + sl] = (uint8_t)pl; memcpy(b + 2 + sl, p, pl);
    if (!queueCredentials(b, (uint8_t)(2 + sl + pl)))
      LOG("wifi: refused - a password is empty (open network), 8-63 printable characters, or 64 hex digits");
    wipe(b, sizeof b);
    return;
  }
  if (starts(arg, "token ")) {
    const char *h = arg + 6;
    uint8_t t[32];
    if (strlen(h) != 64) { LOG("wifi: a token is 64 hex digits"); return; }
    for (int i = 0; i < 32; ++i) {
      unsigned v = 0;
      if (!wifipol::isHexDigit((uint8_t)h[2 * i]) || !wifipol::isHexDigit((uint8_t)h[2 * i + 1])
          || sscanf(h + 2 * i, "%2x", &v) != 1) { LOG("wifi: not hex"); return; }
      t[i] = (uint8_t)v;
    }
    if (!queueToken(t, 32)) LOG("wifi: refused (all zero?)");
    wipe(t, sizeof t);
    return;
  }
  if (strcmp(arg, "test") == 0)   { queueTest();   LOG("wifi: test queued"); return; }
  if (strcmp(arg, "scan") == 0)   { queueScan();   LOG("wifi: scan queued - 'wifi scan list' in a few seconds"); return; }
  if (strcmp(arg, "forget") == 0) { queueForget(); return; }
  if (strcmp(arg, "scan list") == 0) {
    uint8_t state, n;
    portENTER_CRITICAL(&g_mux); state = g_scan_state; n = g_scan_n; portEXIT_CRITICAL(&g_mux);
    LOG("wifi scan:", state == wire::kScanDone ? "done" : state == wire::kScanRunning ? "running"
        : state == wire::kScanFailed ? "failed" : "never run", "-", (uint32_t)n, "named networks");
    for (uint8_t i = 0; i < n; ++i) {
      char s[33];
      memcpy(s, g_scan[i].ssid, g_scan[i].ssidLen); s[g_scan[i].ssidLen] = '\0';
      LOG("  ", (int)g_scan[i].rssi, "dBm", wifipol::rssiWord(g_scan[i].rssi), "auth", (uint32_t)g_scan[i].auth, "", s);
    }
    return;
  }
  if (starts(arg, "heap ")) {
    unsigned long f = 0, b = 0;
    if (sscanf(arg + 5, "%lu %lu", &f, &b) != 2) { LOG("wifi heap <free> <block>  (0 0 restores the defaults)"); return; }
    g_min_free_override = (uint32_t)f; g_min_block_override = (uint32_t)b;
    LOG("wifi: heap thresholds", f ? (uint32_t)f : wifipol::kMinFreeHeap, "/",
        b ? (uint32_t)b : wifipol::kMinLargestBlock, "until reboot");
    return;
  }
  LOG("wifi: unknown - type 'wifi' for the commands");
}

}  // namespace wifi

#endif  // BB_WIFI
