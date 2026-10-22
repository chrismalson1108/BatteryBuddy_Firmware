// WifiPolicy.h: when the wifi16 build may use the radio, the backoff, the
// credential parser and the scan list - every rule, on a host.
//   c++ -std=c++17 -O1 -Wall -Wextra -I src -o /tmp/wp test/wifipolicy_vectors.cpp && /tmp/wp
#include "../src/WifiPolicy.h"
#include <cstdio>
#include <cstring>
#include <cmath>
#include <string>

using namespace wifipol;

static int fails = 0;
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-70s %s\n", what, got ? "ok" : "FAIL");
}
static void eq(const char* what, long got, long want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-70s got %ld want %ld %s\n", what, got, want, ok ? "ok" : "FAIL");
}

static Gates ready() {
  Gates g;
  g.configured = true; g.hasToken = true;
  g.volts = 12.6f; g.freeHeap = 100000; g.largestBlock = 60000;
  return g;
}

static uint8_t setWifiArg(uint8_t* b, const char* ssid, const char* psk) {
  const uint8_t sl = (uint8_t)std::strlen(ssid), pl = (uint8_t)std::strlen(psk);
  b[0] = sl; std::memcpy(b + 1, ssid, sl);
  b[1 + sl] = pl; std::memcpy(b + 2 + sl, psk, pl);
  return (uint8_t)(2 + sl + pl);
}

int main() {
  std::printf("-- the schedule ------------------------------------------------------\n");
  {
    eq("parked interval 15 min", baseIntervalS(false, 12.6f), 900);
    eq("engine running 60 s", baseIntervalS(true, 12.0f), 60);
    eq("parked below 12.2 V: x4 = 60 min", baseIntervalS(false, 12.1f), 3600);
    eq("unknown volts is the normal parked interval", baseIntervalS(false, NAN), 900);
    eq("parked backoff: 1 failure -> 15 min", retryDelayS(1, false, 12.6f), 900);
    eq("parked backoff: 2 failures -> 30 min", retryDelayS(2, false, 12.6f), 1800);
    eq("parked backoff: 3 failures -> 60 min (cap)", retryDelayS(3, false, 12.6f), 3600);
    eq("parked backoff: 20 failures stays at the cap", retryDelayS(20, false, 12.6f), 3600);
    eq("running backoff: 1 -> 60 s", retryDelayS(1, true, 14.1f), 60);
    eq("running backoff: 4 -> 480 s", retryDelayS(4, true, 14.1f), 480);
    eq("running backoff: 5 -> 600 s (cap)", retryDelayS(5, true, 14.1f), 600);
    eq("slow parked backoff never below its own base", retryDelayS(3, false, 12.0f), 3600);
    eq("no overflow at 65535 failures", retryDelayS(65535, false, 12.6f), 3600);
  }

  std::printf("\n-- decide(): the gates, in order ---------------------------------------\n");
  {
    Scheduler s; s.begin(1000);
    Gates g = ready();
    Decision d = s.decide(g, 1000);
    yes("not due before the 60 s boot delay -> Idle", !d.start && d.state == State::Idle);
    eq("next attempt in 60 s", s.nextInS(1000), 60);
    d = s.decide(g, 61000);
    yes("due at 60 s -> start", d.start && d.state == State::Connecting);

    Gates u = g; u.configured = false;
    yes("no SSID -> Unconfigured, never starts", !s.decide(u, 61000).start && s.decide(u, 61000).state == State::Unconfigured);
    u = g; u.hasToken = false;
    yes("no token -> Unconfigured", s.decide(u, 61000).state == State::Unconfigured);
    u = g; u.authRejected = true;
    yes("token rejected -> AuthRejected, never starts", !s.decide(u, 61000).start && s.decide(u, 61000).state == State::AuthRejected);

    struct { const char* what; void (*set)(Gates&); Hold want; } holds[] = {
      { "OTA in progress holds",            [](Gates& x) { x.otaActive = true; },    Hold::Ota },
      { "bulk transfer holds",              [](Gates& x) { x.bulkActive = true; },   Hold::Bulk },
      { "key-on / crank holds",             [](Gates& x) { x.crankOrKeyOn = true; }, Hold::Crank },
      { "a connected phone holds",          [](Gates& x) { x.bleConnected = true; }, Hold::Ble },
      { "parked below 11.8 V holds",        [](Gates& x) { x.volts = 11.7f; },       Hold::LowBattery },
      { "free heap under 72 KB holds",      [](Gates& x) { x.freeHeap = 70000; },    Hold::LowMemory },
      { "largest block under 20 KB holds",  [](Gates& x) { x.largestBlock = 16000; }, Hold::LowMemory },
    };
    for (auto& h : holds) {
      Gates x = g; h.set(x);
      const Decision dh = s.decide(x, 61000);
      yes(h.what, !dh.start && dh.state == State::Held && dh.hold == h.want);
    }
    Gates x = g; x.volts = 11.7f; x.engineRunning = true;
    yes("11.7 V with the engine running does NOT hold (alternator pays)", s.decide(x, 61000).start);
    x = g; x.volts = NAN;
    yes("unknown volts does not hold", s.decide(x, 61000).start);
    x = g; x.otaActive = true; x.crankOrKeyOn = true; x.bleConnected = true;
    yes("OTA outranks crank and phone", s.decide(x, 61000).hold == Hold::Ota);
    x = g; x.freeHeap = 50000; x.minFreeHeap = 40000;
    yes("a console threshold override is honoured", s.decide(x, 61000).start);
  }

  std::printf("\n-- a test from the setup screen ----------------------------------------\n");
  {
    Scheduler s; s.begin(0);
    s.requestTest();
    Gates g = ready(); g.bleConnected = true;
    yes("a test runs with the phone connected", s.decide(g, 10).start);
    yes("a test ignores the boot delay", s.nextInS(10) == 0);
    g.authRejected = true;
    yes("a test runs even after a token rejection (it may be a new token)", s.decide(g, 10).start);
    g = ready(); g.volts = 11.0f;
    yes("a test ignores the parked low-battery hold", s.decide(g, 10).start);
    g = ready(); g.crankOrKeyOn = true;
    yes("a test still waits for a crank", !s.decide(g, 10).start && s.decide(g, 10).hold == Hold::Crank);
    g = ready(); g.freeHeap = 1000;
    const Decision d = s.decide(g, 10);
    yes("a test on too little heap is refused, not left waiting", !d.start && d.refuseTest && d.hold == Hold::LowMemory);
    s.noteAttempt(20, Result::LowMemory, false, 12.6f);
    yes("noting the attempt clears the test", !s.testPending());
  }

  std::printf("\n-- results move the schedule --------------------------------------------\n");
  {
    Scheduler s; s.begin(0);
    s.noteAttempt(100000, Result::Ok, false, 12.6f);
    eq("ok parked -> next in 900 s", s.nextInS(100000), 900);
    eq("ok resets the failure count", s.consecutiveFails(), 0);
    s.noteAttempt(200000, Result::NoSsid, false, 12.6f);
    s.noteAttempt(300000, Result::NoSsid, false, 12.6f);
    eq("two failures counted", s.consecutiveFails(), 2);
    eq("two failures parked -> 1800 s", s.nextInS(300000), 1800);
    s.noteAttempt(400000, Result::Aborted, false, 12.6f);
    eq("an abort does not count as a failure", s.consecutiveFails(), 2);
    eq("an abort retries in 60 s", s.nextInS(400000), 60);
    s.resetFailures();
    eq("new credentials reset the count", s.consecutiveFails(), 0);
  }

  std::printf("\n-- events pull the attempt earlier, never later ---------------------------\n");
  {
    Scheduler s; s.begin(0);
    s.noteAttempt(1000000, Result::Ok, false, 12.6f);     // next at 1,900,000
    s.noteEvent(1005000);                                 // engine stop 5 s later
    eq("an event 5 s after an attempt waits for the 20 s gap... and the 30 s delay",
       (long)s.dueMs(), 1035000);
    s.noteEvent(1500000);
    eq("a later event cannot push it later", (long)s.dueMs(), 1035000);
    Scheduler t; t.begin(0);
    t.noteAttempt(1000000, Result::Ok, false, 12.6f);
    t.noteEvent(1000000 + 1000);
    eq("min gap: due no earlier than last + 20 s (30 s delay already later)", (long)t.dueMs(), 1031000);
  }

  std::printf("\n-- millis() wraps at 49.7 days ------------------------------------------\n");
  {
    Scheduler s; s.begin(0xFFFFFFFFu - 30000u);           // due 30 s after the wrap
    Gates g = ready();
    yes("not due just before the wrap", !s.decide(g, 0xFFFFFFFFu - 1000u).start);
    yes("due after the wrap", s.decide(g, 40000u).start);
    eq("nextInS across the wrap", s.nextInS(0xFFFFFFFFu - 1000u), 31);
  }

  std::printf("\n-- SetWifi argument (contract.ts: u8 ssidLen, ssid, u8 pskLen, psk) --------\n");
  {
    uint8_t b[160]; Creds c;
    uint8_t n = setWifiArg(b, "ImpulseLab", "batterybuddy");
    yes("a normal network parses", parseSetWifi(b, n, &c) && std::string(c.ssid) == "ImpulseLab"
                                   && std::string(c.psk) == "batterybuddy" && c.pskLen == 12);
    n = setWifiArg(b, "Open Cafe", "");
    yes("an open network (pskLen 0) parses", parseSetWifi(b, n, &c) && c.pskLen == 0 && c.psk[0] == 0);
    n = setWifiArg(b, "x", "1234567");
    yes("a 7-character password is refused", !parseSetWifi(b, n, &c));
    n = setWifiArg(b, "x", "12345678");
    yes("8 characters is the WPA minimum", parseSetWifi(b, n, &c));
    std::string p63(63, 'a');
    n = setWifiArg(b, "x", p63.c_str());
    yes("a 63-character passphrase parses", parseSetWifi(b, n, &c) && c.pskLen == 63);
    std::string p64(64, 'f');
    n = setWifiArg(b, "x", p64.c_str());
    yes("64 hex digits is a raw PSK", parseSetWifi(b, n, &c) && c.pskLen == 64);
    std::string p64bad(64, 'g');
    n = setWifiArg(b, "x", p64bad.c_str());
    yes("64 characters that are not hex is refused", !parseSetWifi(b, n, &c));
    std::string s32(32, 'S');
    n = setWifiArg(b, s32.c_str(), "password");
    yes("a 32-byte SSID parses", parseSetWifi(b, n, &c) && c.ssidLen == 32);
    b[0] = 33;
    yes("a 33-byte SSID is refused", !parseSetWifi(b, n, &c));
    n = setWifiArg(b, "net", "password");
    yes("a trailing byte is refused", !parseSetWifi(b, (uint8_t)(n + 1), &c));
    yes("a truncated frame is refused", !parseSetWifi(b, (uint8_t)(n - 1), &c));
    n = setWifiArg(b, "net", "pass\x01word");
    yes("a control character in the password is refused", !parseSetWifi(b, n, &c));
    n = setWifiArg(b, "net", "password"); b[2] = 0;
    yes("a NUL inside the SSID is refused", !parseSetWifi(b, n, &c));
    b[0] = 0; b[1] = 0;
    yes("an empty SSID is refused", !parseSetWifi(b, 2, &c));
    yes("null input is refused", !parseSetWifi(nullptr, 10, &c));
    n = setWifiArg(b, "Caf\xc3\xa9 WiFi", "password");
    yes("a UTF-8 SSID parses byte for byte", parseSetWifi(b, n, &c) && c.ssidLen == 10);
  }

  std::printf("\n-- SetUplinkToken -----------------------------------------------------------\n");
  {
    uint8_t t[32]; for (int i = 0; i < 32; ++i) t[i] = (uint8_t)(i * 7 + 1);
    yes("32 bytes is a token", tokenValid(t, 32));
    yes("31 bytes is not", !tokenValid(t, 31));
    yes("33 bytes is not", !tokenValid(t, 33));
    uint8_t z[32] = {0};
    yes("32 zero bytes is not (an erased buffer)", !tokenValid(z, 32));
  }

  std::printf("\n-- scan list: hidden dropped, one per SSID, strongest first ---------------\n");
  {
    ScanEntry e[6];
    auto set = [&](int i, int8_t rssi, const char* s, uint8_t auth) {
      e[i] = ScanEntry{}; e[i].rssi = rssi; e[i].auth = auth;
      e[i].ssidLen = (uint8_t)std::strlen(s); std::memcpy(e[i].ssid, s, e[i].ssidLen);
    };
    set(0, -80, "Neighbour", 3);
    set(1, -55, "Home", 3);
    set(2, -90, "", 3);            // hidden
    set(3, -62, "Home", 3);        // the same AP, weaker
    set(4, -70, "Alpha", 0);
    set(5, -70, "Aardvark", 7);
    const uint8_t n = sortDedup(e, 6);
    eq("four named networks remain", n, 4);
    yes("strongest first: Home -55", e[0].rssi == -55 && std::memcmp(e[0].ssid, "Home", 4) == 0);
    yes("ties ordered by SSID: Aardvark before Alpha",
        std::memcmp(e[1].ssid, "Aardvark", 8) == 0 && std::memcmp(e[2].ssid, "Alpha", 5) == 0);
    yes("weakest last: Neighbour", std::memcmp(e[3].ssid, "Neighbour", 9) == 0);
    yes("the auth mode travels with its SSID", e[1].auth == 7 && e[2].auth == 0);
    ScanEntry one[1]; one[0].ssidLen = 0;
    eq("only hidden networks -> empty", sortDedup(one, 1), 0);
  }

  std::printf("\n-- words ---------------------------------------------------------------------\n");
  {
    yes("-55 dBm is good", std::string(rssiWord(-55)) == "good");
    yes("-65 dBm is fair", std::string(rssiWord(-65)) == "fair");
    yes("-75 dBm is weak", std::string(rssiWord(-75)) == "weak");
    yes("-85 dBm is unusable", std::string(rssiWord(-85)) == "unusable");
    yes("every result has a name", std::string(resultName(Result::Aborted)) != "?"
                                   && std::string(resultName(Result::TokenRejected)) != "?");
    yes("the wire values are pinned: Ok 1, TokenRejected 10, Aborted 11",
        (int)Result::Ok == 1 && (int)Result::TokenRejected == 10 && (int)Result::Aborted == 11);
    yes("states pinned: Unconfigured 0, Held 5, AuthRejected 6",
        (int)State::Unconfigured == 0 && (int)State::Held == 5 && (int)State::AuthRejected == 6);
    yes("holds pinned: Ble 1, LowMemory 5, Bulk 6",
        (int)Hold::Ble == 1 && (int)Hold::LowMemory == 5 && (int)Hold::Bulk == 6);
  }

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}
