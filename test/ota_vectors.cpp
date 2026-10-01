// The OTA rollback decisions, pinned as pure functions (src/OtaPolicy.h).
//
//   c++ -std=c++17 -O1 -Wall -Wextra -o /tmp/otav test/ota_vectors.cpp && /tmp/otav
//
// ⚠️ THE FAILURE THESE GUARD IS AN IMAGE THAT CONFIRMS ITSELF TOO EARLY. Until
// 0.28 markHealthy() ran at the end of setup(), before loop() had run once and
// before the task watchdog was even armed - so an image that panicked in
// loop() thirty seconds after every boot was blessed on boot 1 and the
// fallback partition, the whole point of the dual-OTA layout, was never used.
// The criteria below are what "this image actually works" now has to mean.

#include "../src/OtaPolicy.h"
#include <cstdio>

static int fails = 0;
static void boolv(const char* what, bool got, bool want) {
  if (got != want) fails++;
  std::printf("%-66s got %-5s want %-5s %s\n", what, got ? "true" : "false",
              want ? "true" : "false", got == want ? "ok" : "FAIL");
}

int main() {
  using namespace ota;

  std::puts("-- confirmCriteria(uptimeMs, samplesSinceBoot, adcOnline, loopPasses) --");
  boolv("89.999 s is not yet 90 s", confirmCriteria(89999, 1000000, true, 2000), false);
  boolv("90 s, sampler busy, loop running: confirm", confirmCriteria(90000, 1000000, true, 2000), true);
  // The STANDBY-zero fault shape: the ADC answered at boot, the sampler then
  // produced almost nothing. That image is not healthy and must not confirm.
  boolv("ADC online but sampler produced 100 conversions: refuse", confirmCriteria(90000, 100, true, 2000), false);
  // A bench board with no ADC fitted must still be able to confirm, or every
  // OTA onto it reverts on the fourth boot.
  boolv("no ADC (bench board): uptime and loop alone confirm", confirmCriteria(90000, 0, false, 2000), true);
  // loop() at its normal 20-50 ms cadence makes >= 1800 passes in 90 s; 50
  // passes in two minutes means it was stalled, which is what a WDT reset
  // loop looks like from inside.
  boolv("loop stalled (50 passes in 120 s): refuse", confirmCriteria(120000, 1000000, true, 50), false);
  boolv("999 loop passes: refuse", confirmCriteria(90000, 1000000, true, 999), false);
  boolv("1000 loop passes: confirm", confirmCriteria(90000, 1000000, true, 1000), true);
  boolv("exactly 90*3000 conversions is not MORE than 90*3000", confirmCriteria(90000, 270000, true, 2000), false);
  boolv("270001 conversions: confirm", confirmCriteria(90000, 270001, true, 2000), true);
  // The fixed point of the old behaviour: end of setup(), loop never ran.
  boolv("end of setup() (2 s, 0 loop passes) never confirms", confirmCriteria(2000, 7800, true, 0), false);
  boolv("confirmDue(5000)", confirmDue(5000), false);
  boolv("confirmDue(90000)", confirmDue(90000), true);

  std::puts("\n-- beginAllowed(total, partitionSize, crc32) --");
  // ⚠️ crc32 == 0 USED TO MEAN "DO NOT VERIFY". Every published release
  // carries a non-zero CRC and the app never sends 0, so 0 now only means a
  // frame nobody should have sent - refuse it before a multi-minute transfer.
  boolv("crc32 0 refused", beginAllowed(1000000, 0x180000, 0), false);
  boolv("normal image with a crc accepted", beginAllowed(1000000, 0x180000, 0xCBF43926u), true);
  boolv("empty image refused", beginAllowed(0, 0x180000, 0xCBF43926u), false);
  boolv("image exactly the slot size accepted", beginAllowed(0x180000, 0x180000, 1), true);
  boolv("image one byte over the slot refused", beginAllowed(0x180001, 0x180000, 1), false);

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
