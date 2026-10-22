// UplinkPayload.h and CaRoots.h: the bytes the wifi16 build sends to
// device-ingest, and the roots it trusts while sending them.
//   c++ -std=c++17 -O1 -Wall -Wextra -I src -I lib -o /tmp/up test/uplinkpayload_vectors.cpp && /tmp/up
//
// ⚠️ kUplinkJson IS A SHARED LITERAL. The app repo's
// supabase/functions/_shared/uplink_golden.ts holds this exact string, and
// uplink.test.ts and __tests__/wifiUplinkCloud.test.ts parse it with the
// edge function's own validator and asserts the decoded numbers below
// (12.61 V, -0.12 A, 18.5 C, 82.4 %, crank 79). Change one side, change both.
#include "../src/UplinkPayload.h"
#include "../src/CaRoots.h"
#include "../lib/Ble/src/BleWire.h"
#include <cstdio>
#include <cstring>
#include <cmath>
#include <string>
#include <vector>

static int fails = 0;
static void yes(const char* what, bool got) {
  if (!got) fails++;
  std::printf("%-70s %s\n", what, got ? "ok" : "FAIL");
}
static void streq(const char* what, const std::string& got, const char* want) {
  const bool ok = got == want;
  if (!ok) fails++;
  std::printf("%-70s %s\n", what, ok ? "ok" : "FAIL");
  if (!ok) std::printf("    got  %s\n    want %s\n", got.c_str(), want);
}
static std::vector<uint8_t> unhex(const char* s) {
  std::vector<uint8_t> v(std::strlen(s) / 2);
  for (size_t i = 0; i < v.size(); ++i) { unsigned x; std::sscanf(s + 2 * i, "%2x", &x); v[i] = (uint8_t)x; }
  return v;
}

// ---- a small SHA-256, to re-derive the CA fingerprints from the PEM text ----
struct Sha256 {
  uint32_t h[8]; uint64_t len = 0; uint8_t buf[64]; size_t n = 0;
  static uint32_t r(uint32_t x, int k) { return (x >> k) | (x << (32 - k)); }
  Sha256() {
    const uint32_t i[8] = {0x6a09e667,0xbb67ae85,0x3c6ef372,0xa54ff53a,0x510e527f,0x9b05688c,0x1f83d9ab,0x5be0cd19};
    std::memcpy(h, i, sizeof h);
  }
  void block(const uint8_t* p) {
    static const uint32_t k[64] = {
      0x428a2f98,0x71374491,0xb5c0fbcf,0xe9b5dba5,0x3956c25b,0x59f111f1,0x923f82a4,0xab1c5ed5,
      0xd807aa98,0x12835b01,0x243185be,0x550c7dc3,0x72be5d74,0x80deb1fe,0x9bdc06a7,0xc19bf174,
      0xe49b69c1,0xefbe4786,0x0fc19dc6,0x240ca1cc,0x2de92c6f,0x4a7484aa,0x5cb0a9dc,0x76f988da,
      0x983e5152,0xa831c66d,0xb00327c8,0xbf597fc7,0xc6e00bf3,0xd5a79147,0x06ca6351,0x14292967,
      0x27b70a85,0x2e1b2138,0x4d2c6dfc,0x53380d13,0x650a7354,0x766a0abb,0x81c2c92e,0x92722c85,
      0xa2bfe8a1,0xa81a664b,0xc24b8b70,0xc76c51a3,0xd192e819,0xd6990624,0xf40e3585,0x106aa070,
      0x19a4c116,0x1e376c08,0x2748774c,0x34b0bcb5,0x391c0cb3,0x4ed8aa4a,0x5b9cca4f,0x682e6ff3,
      0x748f82ee,0x78a5636f,0x84c87814,0x8cc70208,0x90befffa,0xa4506ceb,0xbef9a3f7,0xc67178f2};
    uint32_t w[64];
    for (int i = 0; i < 16; ++i) w[i] = (uint32_t)p[4*i] << 24 | (uint32_t)p[4*i+1] << 16 | (uint32_t)p[4*i+2] << 8 | p[4*i+3];
    for (int i = 16; i < 64; ++i) {
      const uint32_t s0 = r(w[i-15], 7) ^ r(w[i-15], 18) ^ (w[i-15] >> 3);
      const uint32_t s1 = r(w[i-2], 17) ^ r(w[i-2], 19) ^ (w[i-2] >> 10);
      w[i] = w[i-16] + s0 + w[i-7] + s1;
    }
    uint32_t a=h[0],b=h[1],c=h[2],d=h[3],e=h[4],f=h[5],g=h[6],hh=h[7];
    for (int i = 0; i < 64; ++i) {
      const uint32_t t1 = hh + (r(e,6)^r(e,11)^r(e,25)) + ((e&f)^(~e&g)) + k[i] + w[i];
      const uint32_t t2 = (r(a,2)^r(a,13)^r(a,22)) + ((a&b)^(a&c)^(b&c));
      hh=g; g=f; f=e; e=d+t1; d=c; c=b; b=a; a=t1+t2;
    }
    h[0]+=a; h[1]+=b; h[2]+=c; h[3]+=d; h[4]+=e; h[5]+=f; h[6]+=g; h[7]+=hh;
  }
  void add(const uint8_t* p, size_t m) {
    len += m;
    while (m--) { buf[n++] = *p++; if (n == 64) { block(buf); n = 0; } }
  }
  std::string hexDigest() {
    const uint64_t bits = len * 8;
    uint8_t pad = 0x80; add(&pad, 1); len -= 1;
    uint8_t z = 0; while (n != 56) { add(&z, 1); len -= 1; }
    uint8_t L[8]; for (int i = 0; i < 8; ++i) L[i] = (uint8_t)(bits >> (56 - 8*i));
    add(L, 8);
    std::string s; char t[3];
    for (int i = 0; i < 8; ++i) for (int j = 3; j >= 0; --j) { std::snprintf(t, 3, "%02X", (h[i] >> (8*j)) & 0xFF); s += t; }
    return s;
  }
};
static std::vector<uint8_t> unbase64(const std::string& s) {
  std::vector<uint8_t> out; uint32_t acc = 0; int bits = 0;
  for (char c : s) {
    int v;
    if (c >= 'A' && c <= 'Z') v = c - 'A'; else if (c >= 'a' && c <= 'z') v = c - 'a' + 26;
    else if (c >= '0' && c <= '9') v = c - '0' + 52; else if (c == '+') v = 62; else if (c == '/') v = 63;
    else continue;
    acc = (acc << 6) | (uint32_t)v; bits += 6;
    if (bits >= 8) { bits -= 8; out.push_back((uint8_t)(acc >> bits)); }
  }
  return out;
}

// ---- the goldens -------------------------------------------------------------
static const char* kStatus =   // wire_vectors.cpp / firmware_vectors.json statusReset6
  "0200000000000000000000000000000000000000000000000000000006000c300000905f01009c2b";
static const char* kRawState = // wire_vectors.cpp / firmware_vectors.json rawStateCurrentRefused
  "01fd410100a4964500889dc43333333fcdcc4c3fc3f5683fae47613f7b146e3f3333733fec51783fa4707d3fcdcc48410000ac4150a8b56a201c000008b4b56a0f00000000401c4403320000583944416abc4441c3f5444168224541010000003c0f000040e20100000070c34c1d0000000034c3201c000001003482";
static const char* kTelemetryParked =   // packed below; also the app's firmware_vectors.json telemetryParked
  "02d200ca5b07d069c000402bfeff3a073803000024faffff4f00076c";
static const char* kUplinkJson =        // the whole body; the edge function's test parses this string
  "{\"v\":1,\"dev\":\"441d644f733a\",\"fw\":\"0.35.0\",\"var\":1,\"seq\":7,\"boots\":42,"
  "\"up\":123456000,\"ep\":1792687796,\"sync\":true,\"rssi\":-63,\"heap\":81234,\"fails\":0,"
  "\"tel\":\"AtIAylsH0GnAAEAr/v86BzgDAAAk+v//TwAHbA==\","
  "\"raw\":\"Af1BAQCklkUAiJ3EMzMzP83MTD/D9Wg/rkdhP3sUbj8zM3M/7FF4P6RwfT/NzEhBAACsQVCotWogHAAACLS1ag8AAAAAQBxEAzIAAFg5REFqvERBw/VEQWgiRUEBAAAAPA8AAEDiAQAAAHDDTB0AAAAANMMgHAAAAQA0gg==\","
  "\"st\":\"AgAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAAYADDAAAJBfAQCcKw==\"}";

int main() {
  std::printf("-- base64, RFC 4648 section 10 ------------------------------------------\n");
  {
    const char* in[]  = { "", "f", "fo", "foo", "foob", "fooba", "foobar" };
    const char* out[] = { "", "Zg==", "Zm8=", "Zm9v", "Zm9vYg==", "Zm9vYmE=", "Zm9vYmFy" };
    for (int i = 0; i < 7; ++i) {
      char b[16];
      const size_t n = uplink::base64((const uint8_t*)in[i], std::strlen(in[i]), b, sizeof b);
      char what[48]; std::snprintf(what, sizeof what, "base64(\"%s\")", in[i]);
      streq(what, std::string(b, n), out[i]);
    }
    char small[4];
    yes("a buffer one short of the output plus NUL is refused", uplink::base64((const uint8_t*)"foo", 3, small, 4) == 0);
    yes("base64Len(124) = 168", uplink::base64Len(124) == 168);
  }

  std::printf("\n-- hex and the bearer header --------------------------------------------\n");
  {
    uint8_t t[32]; for (int i = 0; i < 32; ++i) t[i] = (uint8_t)(0xa0 + i);
    char b[72];
    uplink::bearer(t, b);
    streq("Bearer + 64 lowercase hex", b,
          "Bearer a0a1a2a3a4a5a6a7a8a9aaabacadaeafb0b1b2b3b4b5b6b7b8b9babbbcbdbebf");
    yes("the header is 71 characters", std::strlen(b) == 71);
  }

  std::printf("\n-- the telemetry frame the golden uses ----------------------------------\n");
  std::vector<uint8_t> tel(wire::SIZE_TELEMETRY);
  {
    wire::TelemetryInputs in = {};
    in.flags = wire::TF_AT_REST | wire::TF_SOC_VALID | wire::TF_TIME_SYNCED | wire::TF_CONFIG_VALID;
    in.uptimeMs = 123456000; in.volts = 12.61f; in.amps = -0.12f; in.tempC = 18.5f;
    in.socPct = 82.4f; in.sohPct = NAN; in.netAs = -1.5 * 3600.0; in.crankCount = 79;
    wire::packTelemetry(in, tel.data());
    std::string h; char t[3];
    for (uint8_t c : tel) { std::snprintf(t, 3, "%02x", c); h += t; }
    streq("telemetryParked", h, kTelemetryParked);
  }

  std::printf("\n-- the JSON body ---------------------------------------------------------\n");
  {
    const std::vector<uint8_t> raw = unhex(kRawState), st = unhex(kStatus);
    yes("rawStateCurrentRefused is 124 bytes", raw.size() == 124);
    yes("statusReset6 is 40 bytes", st.size() == 40);
    uplink::Payload p;
    p.dev = "441d644f733a"; p.fwMajor = 0; p.fwMinor = 35; p.fwPatch = 0; p.variant = 1;
    p.seq = 7; p.boots = 42; p.uptimeMs = 123456000; p.epoch = 1792687796; p.synced = true;
    p.rssi = -63; p.heap = 81234; p.fails = 0;
    p.tel = tel.data(); p.raw = raw.data(); p.st = st.data();
    char out[uplink::kJsonMax];
    const size_t n = uplink::buildJson(p, out, sizeof out);
    streq("uplinkJson", std::string(out, n), kUplinkJson);
    std::printf("    %zu bytes\n", n);
    yes("fits kJsonMax with room", n > 0 && n < uplink::kJsonMax - 100);

    uplink::Payload w = p;
    w.seq = 0xFFFFFFFFu; w.boots = 0xFFFFFFFFu; w.uptimeMs = 0xFFFFFFFFu; w.epoch = 0xFFFFFFFFu;
    w.rssi = -128; w.heap = 0xFFFFFFFFu; w.fails = 0xFFFF; w.fwMajor = w.fwMinor = w.fwPatch = 255;
    const size_t nw = uplink::buildJson(w, out, sizeof out);
    yes("every number at its widest still fits", nw > 0 && nw < uplink::kJsonMax);
    std::printf("    widest %zu bytes\n", nw);
    yes("a short buffer returns 0, never a truncated body", uplink::buildJson(p, out, 200) == 0);
    uplink::Payload m = p; m.raw = nullptr;
    yes("a missing frame returns 0", uplink::buildJson(m, out, sizeof out) == 0);
  }

  std::printf("\n-- the server's answer -----------------------------------------------------\n");
  {
    uint32_t e = 0;
    yes("server_epoch parsed", uplink::parseServerEpoch("{\"ok\":true,\"server_epoch\":1792690000}", &e) && e == 1792690000u);
    yes("with a space", uplink::parseServerEpoch("{\"server_epoch\": 17}", &e) && e == 17u);
    yes("absent -> false", !uplink::parseServerEpoch("{\"ok\":true}", &e));
    yes("overflow -> false", !uplink::parseServerEpoch("{\"server_epoch\":99999999999}", &e));
    yes("not a number -> false", !uplink::parseServerEpoch("{\"server_epoch\":\"x\"}", &e));
    yes("null body -> false", !uplink::parseServerEpoch(nullptr, &e));
  }

  std::printf("\n-- the pinned roots are the fingerprinted roots ---------------------------\n");
  {
    const std::string pem = caroots::kPem;
    const char* want[] = {
      "2A575471E31340BC21581CBD2CF13E158463203ECE94BCF9D3CC196BF09A5472",   // GTS Root R1
      "71CCA5391F9E794B04802530B363E121DA8A3043BB26662FEA4DCA7FC951A4BD",   // GTS Root R4
      "96BCEC06264976F37460779ACF28C5A7CFE8A3C0AAE11A8FFCEE05C0BDDF08C6",   // ISRG Root X1
    };
    size_t at = 0; int i = 0;
    while ((at = pem.find("-----BEGIN CERTIFICATE-----", at)) != std::string::npos && i < 3) {
      const size_t b = at + 27, e = pem.find("-----END CERTIFICATE-----", b);
      const std::vector<uint8_t> der = unbase64(pem.substr(b, e - b));
      Sha256 s; s.add(der.data(), der.size());
      char what[64]; std::snprintf(what, sizeof what, "root %d SHA-256 matches CaRoots.h's comment", i + 1);
      streq(what, s.hexDigest(), want[i]);
      at = e; ++i;
    }
    yes("exactly three roots", i == 3 && pem.find("-----BEGIN CERTIFICATE-----", at) == std::string::npos);
    bool ascii = true; for (char c : pem) if ((unsigned char)c > 0x7E) ascii = false;
    yes("the PEM text is ASCII", ascii);
  }

  std::printf("\n%s (%d failures)\n", fails ? "FAILED" : "all ok", fails);
  return fails ? 1 : 0;
}
