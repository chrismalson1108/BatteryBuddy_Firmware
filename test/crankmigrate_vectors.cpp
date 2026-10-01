// The crank-ring migration, run on the host under AddressSanitizer
// (src/CrankLayouts.h), plus the read-side validation in src/CrankRecord.h.
//
//   g++ -std=gnu++17 -O1 -g -fsanitize=address -fno-omit-frame-pointer -I src -I lib test/crankmigrate_vectors.cpp -o /tmp/cm && /tmp/cm
//   (run from the repository root: the last section reads src/Store.cpp)
//
// ⚠️ THE DEFECT THIS EXISTS FOR (W1-016): the v1 and v2 branches of
// migrateCrankRing copied sizeof(dst->wave) = 32,768 bytes out of a 1,024-byte
// source array - a 31,744-byte heap over-read that a plain build cannot see,
// because the bytes land in wave[256..8191], past `points`, where nothing reads
// them. Each source record here is malloc'd at EXACTLY its own size, as
// Store.cpp does, so ASan sees the first byte past it.

#include "../src/CrankLayouts.h"
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

static int fails = 0;
static void eq(const char* what, long long got, long long want) {
  if (got != want) fails++;
  std::printf("%-66s got %8lld  want %8lld  %s\n", what, got, want, got == want ? "ok" : "FAIL");
}
static void boolv(const char* what, bool got, bool want) {
  if (got != want) fails++;
  std::printf("%-66s got %8s  want %8s  %s\n", what, got ? "true" : "false",
              want ? "true" : "false", got == want ? "ok" : "FAIL");
}

/** The text of one function in a source file, from its signature to the first "\n}\n". */
static std::string functionBody(const char* path, const char* signature) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return std::string();
  std::string all;
  char chunk[4096];
  size_t n;
  while ((n = std::fread(chunk, 1, sizeof(chunk), f)) > 0) all.append(chunk, n);
  std::fclose(f);
  const size_t at = all.find(signature);
  if (at == std::string::npos) return std::string();
  const size_t end = all.find("\n}\n", at);
  return end == std::string::npos ? std::string() : all.substr(at, end - at);
}
static std::string wholeFile(const char* path) {
  std::FILE* f = std::fopen(path, "rb");
  if (!f) return std::string();
  std::string all;
  char chunk[4096];
  size_t n;
  while ((n = std::fread(chunk, 1, sizeof(chunk), f)) > 0) all.append(chunk, n);
  std::fclose(f);
  return all;
}

// A recognisable waveform: point k is (1000 + k mV, -k dA). Zero is never a
// valid encoding of it except at k = 0, so a copied tail and an untouched tail
// cannot be confused.
template <typename R>
static void fillWave(R* r, uint16_t n) {
  for (uint16_t k = 0; k < n; ++k) { r->wave[k].v_mv = (uint16_t)(1000 + k); r->wave[k].i_da = (int16_t)(-k); }
}
static bool waveMatches(const CrankRecord& r, uint16_t n) {
  for (uint16_t k = 0; k < n; ++k)
    if (r.wave[k].v_mv != (uint16_t)(1000 + k) || r.wave[k].i_da != (int16_t)(-k)) return false;
  return true;
}
static bool tailIsZero(const CrankRecord& r, uint16_t from) {
  for (uint32_t k = from; k < kWaveformPoints; ++k)
    if (r.wave[k].v_mv != 0 || r.wave[k].i_da != 0) return false;
  return true;
}

int main() {
  using namespace cranklayout;
  CrankRecord* dst = (CrankRecord*)std::malloc(sizeof(CrankRecord));
  if (!dst) { std::puts("no heap for the destination record"); return 1; }

  std::puts("-- v1: the pre-epoch_s layout (W1-016, the 31,744-byte over-read) --");
  {
    // ⚠️ EXACTLY sizeof(CrankRecordV1), AS Store.cpp ALLOCATES IT. The old
    // memcpy read 32,768 bytes from here; under ASan that is a heap-buffer-
    // overflow READ at the byte after this block.
    CrankRecordV1* v1 = (CrankRecordV1*)std::malloc(sizeof(CrankRecordV1));
    std::memset(v1, 0, sizeof(*v1));
    v1->seq = 7; v1->uptime_ms = 123456; v1->v_rest = 12.5f; v1->v_min = 9.8f;
    v1->i_peak = -310.0f; v1->duration_ms = 900; v1->r_int = 0.0087f; v1->cca_est = 620;
    v1->temp_c = 21.5f; v1->sample_count = 3500; v1->flags = kCflagTempValid; v1->points = 256;
    fillWave(v1, 256);
    std::memset(dst, 0x5a, sizeof(*dst));   // anything left over is visible
    boolv("a written v1 slot migrates", migrateV1(*v1, dst), true);
    eq("points stays 256", dst->points, 256);
    boolv("wave[0..255] copied exactly", waveMatches(*dst, 256), true);
    boolv("wave[256..8191] untouched zeros - nothing read past the source", tailIsZero(*dst, 256), true);
    eq("seq carried", dst->seq, 7);
    eq("epoch_s is 0 - v1 had no clock, and it is not back-dated", dst->epoch_s, 0);
    boolv("flags carry PreSignFix", (dst->flags & kCflagPreSignFix) != 0, true);
    boolv("TempValid kept", (dst->flags & kCflagTempValid) != 0, true);
    boolv("i_max takes the old i_peak (it measured alternator charge)", dst->i_max == -310.0f, true);
    boolv("i_peak is NaN - not a starter measurement", std::isnan(dst->i_peak), true);
    boolv("r_int is NaN", std::isnan(dst->r_int), true);
    eq("cca_est cleared", dst->cca_est, 0);
    boolv("v_max NaN (not recorded by v1)", std::isnan(dst->v_max), true);
    eq("bucket_us 0 (not recorded by v1)", dst->bucket_us, 0);

    // A corrupt count cannot make the migrated record claim points it never had.
    v1->points = 60000;
    boolv("v1 with points = 60000 still migrates", migrateV1(*v1, dst), true);
    eq("...and is clamped to the SOURCE length, 256", dst->points, 256);

    v1->seq = 0;
    boolv("a never-written slot (seq 0) is skipped", migrateV1(*v1, dst), false);
    std::free(v1);
  }

  std::puts("\n-- v2: epoch_s added, summary fields not yet -----------------------");
  {
    CrankRecordV2* v2 = (CrankRecordV2*)std::malloc(sizeof(CrankRecordV2));
    std::memset(v2, 0, sizeof(*v2));
    v2->seq = 9; v2->epoch_s = 1758000000u; v2->i_peak = -280.0f; v2->points = 256;
    fillWave(v2, 256);
    std::memset(dst, 0x5a, sizeof(*dst));
    boolv("a written v2 slot migrates", migrateV2(*v2, dst), true);
    eq("epoch_s carried", dst->epoch_s, 1758000000LL);
    eq("points stays 256", dst->points, 256);
    boolv("wave[0..255] copied exactly", waveMatches(*dst, 256), true);
    boolv("wave[256..8191] untouched zeros", tailIsZero(*dst, 256), true);
    boolv("flags carry PreSignFix", (dst->flags & kCflagPreSignFix) != 0, true);
    boolv("i_max takes the old i_peak", dst->i_max == -280.0f, true);
    v2->points = 60000;
    migrateV2(*v2, dst);
    eq("v2 points = 60000 clamps to 256", dst->points, 256);
    std::free(v2);
  }

  std::puts("\n-- v3 (256 points) and v4 (1024 points) through one conversion ----");
  {
    CrankRecordV3* v3 = (CrankRecordV3*)std::malloc(sizeof(CrankRecordV3));
    std::memset(v3, 0, sizeof(*v3));
    v3->seq = 11; v3->epoch_s = 1758000100u; v3->v_max = 14.1f; v3->i_max = 55.0f;
    v3->i_peak = -300.0f; v3->r_int = 0.0051f; v3->t_vmin_ms = (uint32_t)-3;  // signed on the new layout
    v3->bucket_ms = 8; v3->pre_points = 24; v3->points = 300;   // claims more than it holds
    fillWave(v3, 256);
    std::memset(dst, 0x5a, sizeof(*dst));
    boolv("v3 migrates", migrateV34(v3, v3->wave, 256, dst), true);
    eq("points clamped to the v3 length, 256", dst->points, 256);
    boolv("wave[0..255] copied", waveMatches(*dst, 256), true);
    boolv("wave[256..] zeros", tailIsZero(*dst, 256), true);
    eq("bucket_ms 8 -> bucket_us 8000", dst->bucket_us, 8000);
    eq("pre_points carried", dst->pre_points, 24);
    eq("t_vmin_ms -3 survives the signed reinterpretation", dst->t_vmin_ms, -3);
    boolv("v3 does NOT get PreSignFix - it was captured after the fix",
          (dst->flags & kCflagPreSignFix) != 0, false);
    boolv("i_peak kept as a measurement on v3", dst->i_peak == -300.0f, true);
    boolv("r_int kept on v3", dst->r_int == 0.0051f, true);
    std::free(v3);

    CrankRecordV4* v4 = (CrankRecordV4*)std::malloc(sizeof(CrankRecordV4));
    std::memset(v4, 0, sizeof(*v4));
    v4->seq = 12; v4->points = 1024; v4->bucket_ms = 2;
    fillWave(v4, 1024);
    std::memset(dst, 0x5a, sizeof(*dst));
    boolv("v4 migrates through the V3 prefix", migrateV34((const CrankRecordV3*)v4, v4->wave, 1024, dst), true);
    eq("1024 points kept", dst->points, 1024);
    boolv("wave[0..1023] copied", waveMatches(*dst, 1024), true);
    boolv("wave[1024..] zeros", tailIsZero(*dst, 1024), true);
    v4->seq = 0;
    boolv("seq 0 v4 skipped", migrateV34((const CrankRecordV3*)v4, v4->wave, 1024, dst), false);
    std::free(v4);
  }

  std::puts("\n-- the old magics are derived from the old sizes, not today's -----");
  eq("V1 magic", kCrankMagicV1, 0x43524e4bLL);
  eq("V2 magic = base ^ 1072", kCrankMagicV2, (long long)(0x43524e4bu ^ 1072u));
  eq("V3 magic = base ^ 1120", kCrankMagicV3, (long long)(0x43524e4bu ^ 1120u));
  eq("V4 magic = base ^ 4192", kCrankMagicV4, (long long)(0x43524e4bu ^ 4192u));
  eq("old rings were 32 deep", kOldCranksOnDisk, 32);

  std::puts("\n-- crankMetaSane: the read-side refusal (W1-018) -------------------");
  {
    CrankMeta m{};
    m.seq = 1; m.points = kWaveformPoints;
    boolv("8192 points, seq 1: sane", crankMetaSane(m), true);
    m.points = 40000;
    boolv("40000 points is REFUSED, not clamped", crankMetaSane(m), false);
    m.points = 0xFFFF;
    boolv("an erased slot (0xFFFF) is refused", crankMetaSane(m), false);
    m.points = 100; m.seq = 0;
    boolv("seq 0 is refused - seq starts at 1", crankMetaSane(m), false);
    m.points = 0; m.seq = 3;
    boolv("0 points (a RAM-ring summary) is sane", crankMetaSane(m), true);
  }

  std::puts("\n-- Store.cpp is Arduino-bound; pin what its read path must do -----");
  {
    const std::string store = wholeFile("src/Store.cpp");
    boolv("src/Store.cpp readable (run from the repo root)", !store.empty(), true);
    boolv("Store.cpp no longer copies sizeof(v2->wave) out of a 1 KB source",
          store.find("sizeof(v2->wave)") == std::string::npos, true);
    boolv("Store.cpp converts through CrankLayouts.h, not its own copies",
          store.find("cranklayout::migrateV1") != std::string::npos &&
          store.find("cranklayout::migrateV2") != std::string::npos &&
          store.find("cranklayout::migrateV34") != std::string::npos, true);
    // Both slot loaders refuse through one helper, and the helper is the only
    // thing that may decide: pin the chain, not just the word.
    const std::string ri = functionBody("src/Store.cpp", "static bool refuseInsane(");
    boolv("refuseInsane() decides with crankMetaSane()",
          ri.find("crankMetaSane(") != std::string::npos, true);
    const std::string lc = functionBody("src/Store.cpp", "bool StoreClass::loadCrankBySlot(");
    boolv("loadCrankBySlot exists", !lc.empty(), true);
    boolv("loadCrankBySlot refuses a record crankMetaSane rejects",
          lc.find("refuseInsane(") != std::string::npos, true);
    const std::string lm = functionBody("src/Store.cpp", "bool StoreClass::loadCrankMetaBySlot(");
    boolv("loadCrankMetaBySlot exists", !lm.empty(), true);
    boolv("loadCrankMetaBySlot refuses a record crankMetaSane rejects",
          lm.find("refuseInsane(") != std::string::npos, true);
    // ...and the age-indexed loaders inherit it by delegating, so no reader
    // can reach a record without passing the check.
    const std::string l0 = functionBody("src/Store.cpp", "bool StoreClass::loadCrank(");
    boolv("loadCrank delegates to loadCrankBySlot", l0.find("loadCrankBySlot(") != std::string::npos, true);
    const std::string l1 = functionBody("src/Store.cpp", "bool StoreClass::loadCrankMeta(");
    boolv("loadCrankMeta delegates to loadCrankMetaBySlot", l1.find("loadCrankMetaBySlot(") != std::string::npos, true);
    const std::string fs = functionBody("src/Store.cpp", "int StoreClass::findSlotBySeq(");
    boolv("findSlotBySeq exists", !fs.empty(), true);
    boolv("findSlotBySeq looks up through the pure slots::findSeq",
          fs.find("slots::findSeq(") != std::string::npos, true);
    const std::string sc = functionBody("src/Store.cpp", "CrankRecord *StoreClass::scratch(");
    boolv("scratch() refuses a second reader while a transfer holds it",
          sc.find("scratch_busy_") != std::string::npos, true);

    // ⚠️ THE SUMMARY RING IS A READER TOO. loadMeta served whatever
    // /crankmeta.bin held, and highestMetaSeq returned loadMeta(0).seq
    // unchecked. An erased newest entry (seq 0xFFFFFFFF) would then seed the
    // sampler's counter at 0xFFFFFFFF, the next crank's ++seq would wrap to 0,
    // and saveCrank would write a record every loader refuses: a crank
    // invisible to the app and the console, looking like nothing happened.
    const std::string lmeta = functionBody("src/Store.cpp", "bool StoreClass::loadMeta(");
    boolv("loadMeta exists", !lmeta.empty(), true);
    boolv("loadMeta refuses a summary crankMetaSane rejects",
          lmeta.find("refuseInsane(") != std::string::npos ||
          lmeta.find("crankMetaSane(") != std::string::npos, true);
    const std::string hms = functionBody("src/Store.cpp", "uint32_t StoreClass::highestMetaSeq(");
    boolv("highestMetaSeq exists", !hms.empty(), true);
    boolv("highestMetaSeq never returns an UNVALIDATED loadMeta(0).seq",
          hms.find("loadMeta(0, &m) ? m.seq") == std::string::npos, true);
    boolv("highestMetaSeq walks newest-first to the first ACCEPTED entry",
          hms.find("for (") != std::string::npos && hms.find("loadMeta(") != std::string::npos, true);
    boolv("...bounded by metaCount(), returning 0 when none is accepted",
          hms.find("metaCount()") != std::string::npos && hms.find("return 0;") != std::string::npos, true);
  }

  std::free(dst);
  std::printf("\n%s (%d failure%s)\n", fails ? "FAILED" : "all vectors pass", fails, fails == 1 ? "" : "s");
  return fails ? 1 : 0;
}
