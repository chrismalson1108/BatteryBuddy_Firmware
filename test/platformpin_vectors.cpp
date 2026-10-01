// The build platform CI really uses, pinned as SOURCE TEXT (W1-103).
//
//   c++ -std=c++17 -O1 -Wall -Wextra -o /tmp/ppv test/platformpin_vectors.cpp && /tmp/ppv
//   (run from the repository root: it reads platformio.ini and .github/workflows/*.yml)
//
// ⚠️ AN UNPINNED `platform = espressif32` IS A DIFFERENT COMPILER ON EVERY CACHE
// MISS. PlatformIO resolves the newest Espressif 32 platform - and with it the
// Arduino core and the xtensa toolchain - whenever the runner's package cache
// is cold, so an unrelated platformio.ini edit or a fresh runner could publish
// an image built on a core nobody tested, through the release workflow, to
// every phone. The pin is the version the last published image was built on.
// These checks cannot prove the build is reproducible; they prove the pin was
// not dropped, and that the CI cache is still keyed on the file that holds it.

#include <cstdio>
#include <string>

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
static bool has(const std::string& s, const char* needle) { return s.find(needle) != std::string::npos; }
static void boolv(const char* what, bool got, bool want = true) {
  if (got != want) fails++;
  std::printf("%-78s %s\n", what, got == want ? "ok" : "FAIL");
}

int main() {
  const std::string ini  = readAll("platformio.ini");
  const std::string test = readAll(".github/workflows/firmware-test.yml");
  const std::string rel  = readAll(".github/workflows/firmware-release.yml");
  boolv("platformio.ini readable (run from the tree root)", !ini.empty());
  boolv("both firmware workflows readable",                 !test.empty() && !rel.empty());
  if (fails) { std::puts("cannot continue"); return 1; }

  std::puts("\n-- W1-103: the platform is pinned to what CI published on --");
  // Release run 23 (0.28.0): "PLATFORM: Espressif 32 (7.1.3)",
  // framework-arduinoespressif32 4.20017.260907 (arduino-esp32 2.0.17),
  // toolchain-xtensa-esp32 8.4.0+2021r2-patch5.
  boolv("platformio.ini pins `platform = espressif32@7.1.3`",
        has(ini, "\nplatform = espressif32@7.1.3\n"));
  boolv("...and carries no unpinned `platform = espressif32` line",
        !has(ini, "\nplatform = espressif32\n"));
  // The cache key must change WHEN the pin does, so a pin bump cannot be built
  // from a cache that still holds the old platform. hashFiles over the file
  // that carries the pin does exactly that.
  boolv("firmware-test.yml caches on hashFiles('platformio.ini')",
        has(test, "key: pio-${{ hashFiles('platformio.ini') }}"));
  boolv("firmware-release.yml caches on hashFiles('platformio.ini')",
        has(rel, "key: pio-${{ hashFiles('platformio.ini') }}"));
  boolv("PlatformIO itself stays pinned in both workflows (platformio==6.2.0)",
        has(test, "pip install platformio==6.2.0") && has(rel, "pip install platformio==6.2.0"));

  std::printf("\n%s (%d failures)\n", fails ? "SOME CHECKS FAIL" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
