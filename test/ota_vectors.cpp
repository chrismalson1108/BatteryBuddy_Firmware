// The OTA rollback decisions, pinned as pure functions (src/OtaPolicy.h).
//
//   c++ -std=c++17 -O1 -Wall -Wextra -o /tmp/otav test/ota_vectors.cpp && /tmp/otav
//   (run from the repository root: the last section reads src/Ota.cpp)
//
// ⚠️ THE FAILURE THESE GUARD IS AN IMAGE THAT CONFIRMS ITSELF TOO EARLY. Until
// 0.28 markHealthy() ran at the end of setup(), before loop() had run once and
// before the task watchdog was even armed - so an image that panicked in
// loop() thirty seconds after every boot was blessed on boot 1 and the
// fallback partition, the whole point of the dual-OTA layout, was never used.
// The criteria below are what "this image actually works" now has to mean.

#include "../src/OtaPolicy.h"
#include <cstdio>
#include <cstring>
#include <string>

static int fails = 0;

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
  // OTA onto it reverts on its third boot.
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

  std::puts("\n-- arming the counter before Update.end(true) moves the boot pointer --");
  // ⚠️ AN UNVERIFIED WRITE IS NOT AN ARMED COUNTER. A full or failing NVS
  // returns 0 from putUInt with the handle open; arming on that and then
  // moving the boot pointer gives an image that boots with boots == 0 - read
  // as "already confirmed" - and no rollback at all.
  boolv("NVS never opened: not armed", armVerified(false, 4, 1), false);
  boolv("put wrote nothing: not armed", armVerified(true, 0, 1), false);
  boolv("read back 0: not armed", armVerified(true, 4, 0), false);
  boolv("read back 2: not armed", armVerified(true, 4, 2), false);
  boolv("put wrote 4 bytes and 1 reads back: armed", armVerified(true, 4, 1), true);

  std::puts("\n-- abort() and the armed counter --");
  boolv("abort while Idle leaves the counter", abortMustDisarm(State::Idle), false);
  boolv("abort while Receiving leaves the counter (never armed)", abortMustDisarm(State::Receiving), false);
  boolv("abort while Verifying disarms", abortMustDisarm(State::Verifying), true);
  boolv("abort while Ready disarms", abortMustDisarm(State::Ready), true);
  boolv("abort while Failed leaves the counter", abortMustDisarm(State::Failed), false);
  // Ready is the one state in which Update.end(true) has already moved the
  // boot pointer: disarming WITHOUT putting the pointer back would boot the
  // new image with no rollback, which is worse than not aborting.
  boolv("Ready: boot pointer already moved", bootPointerMoved(State::Ready), true);
  boolv("Verifying: boot pointer not moved", bootPointerMoved(State::Verifying), false);

  std::puts("\n-- confirmAllowedIn(state, armed): no confirmation while an update is in flight --");
  // ⚠️ pollHealth() RUNS ON loop()'s TASK AND finish() ON THE BLE TASK. The
  // counter is shared: once finish() has armed it at 1 for the NEW image, a
  // confirmation of the RUNNING image would write 0 over that arm, and the new
  // image would boot reading "already confirmed" with no rollback. Receiving
  // is refused too, because it lasts the whole transfer and so closes the
  // window between the state check and the counter write.
  boolv("Idle, not armed: may confirm", confirmAllowedIn(State::Idle, false), true);
  boolv("Failed (disarmed), not armed: may confirm", confirmAllowedIn(State::Failed, false), true);
  boolv("Receiving: wait", confirmAllowedIn(State::Receiving, false), false);
  boolv("Verifying: wait (finish() may be arming right now)", confirmAllowedIn(State::Verifying, false), false);
  boolv("Ready: wait (the counter belongs to the new image)", confirmAllowedIn(State::Ready, true), false);
  boolv("Idle but still armed (abort could not restore the pointer): wait",
        confirmAllowedIn(State::Idle, true), false);

  std::puts("\n-- shouldRevert(boots, kMaxBoots) --");
  boolv("boots 0 (confirmed or USB-flashed): stay", shouldRevert(0, kMaxBoots), false);
  boolv("boots 2: stay, count a third", shouldRevert(2, kMaxBoots), false);
  // finish() arms 1; the new image's first boot reads 1 and writes 2, its
  // second reads 2 and writes 3, its third reads 3 - and reverts. Two runs
  // to confirm, reverted on the third boot.
  boolv("boots 3: revert (the new image's third boot)", shouldRevert(3, kMaxBoots), true);
  boolv("boots 7 (corrupt or overshot): revert", shouldRevert(7, kMaxBoots), true);

  std::puts("\n-- the boot report: the rollback decision, explained after Serial exists --");
  // ⚠️ THE DECISION IS MADE BEFORE LOG.begin(), so whatever it logged went
  // nowhere. A reverted board then showed a clean boot of the OLD version
  // with no explanation - which reads as "the OTA never took", and the same
  // bad release gets retried. The report survives the revert's reboot in NVS
  // and is printed by the old image once Serial is up.
  {
    const BootEvent evs[] = {BootEvent::None, BootEvent::Unconfirmed, BootEvent::Reverted,
                             BootEvent::RevertFailed, BootEvent::NoAlternate,
                             BootEvent::NvsUnavailable, BootEvent::CounterWriteFailed};
    for (BootEvent e : evs) {
      BootReport r; r.event = e; r.slot = 1; r.boots = 3;
      BootReport back; back.event = BootEvent::None; back.slot = 9; back.boots = 9;
      const bool ok = decodeBootReport(encodeBootReport(r), &back) && back.event == r.event &&
                      back.slot == r.slot && back.boots == r.boots;
      char what[64];
      std::snprintf(what, sizeof(what), "round-trips: event %u slot 1 boots 3", (unsigned)e);
      boolv(what, ok, true);
    }
    BootReport big; big.event = BootEvent::Reverted; big.slot = 0; big.boots = 255;
    BootReport back;
    boolv("round-trips: slot 0 boots 255", decodeBootReport(encodeBootReport(big), &back) &&
          back.slot == 0 && back.boots == 255 && back.event == BootEvent::Reverted, true);
    // An erased key reads 0 and a key from something else reads anything:
    // neither may print an explanation that did not happen.
    boolv("0 (no record) does not decode", decodeBootReport(0, &back), false);
    boolv("wrong tag does not decode", decodeBootReport(0x12000302u, &back), false);
    boolv("event past the last does not decode",
          decodeBootReport(encodeBootReport(big) | 0x7Fu, &back), false);
  }
  {
    char buf[200];
    BootReport none; none.event = BootEvent::None; none.slot = 0; none.boots = 0;
    BootReport rev;  rev.event = BootEvent::Reverted; rev.slot = 1; rev.boots = 3;
    BootReport unc;  unc.event = BootEvent::Unconfirmed; unc.slot = 0; unc.boots = 2;
    BootReport nvs;  nvs.event = BootEvent::NvsUnavailable; nvs.slot = 0; nvs.boots = 0;

    formatBootReports(rev, none, buf, sizeof(buf));
    std::printf("    \"%s\"\n", buf);
    boolv("revert explained, naming app1 and its 3 boots",
          std::strstr(buf, "follows a revert from app1") && std::strstr(buf, "booted 3 times"), true);
    formatBootReports(none, unc, buf, sizeof(buf));
    std::printf("    \"%s\"\n", buf);
    boolv("unconfirmed: says boot 2 and that boot 3 reverts",
          std::strstr(buf, "unconfirmed image, boot 2") && std::strstr(buf, "boot 3"), true);
    formatBootReports(none, nvs, buf, sizeof(buf));
    std::printf("    \"%s\"\n", buf);
    boolv("NVS unavailable says protection is NOT active",
          std::strstr(buf, "NVS unavailable") && std::strstr(buf, "NOT active"), true);
    formatBootReports(none, none, buf, sizeof(buf));
    std::printf("    \"%s\"\n", buf);
    boolv("nothing pending still says a USB flash is unprotected", std::strstr(buf, "USB") != nullptr, true);
    formatBootReports(rev, unc, buf, sizeof(buf));
    boolv("both a revert and this boot's state are kept",
          std::strstr(buf, "follows a revert from app1") && std::strstr(buf, "unconfirmed image, boot 2"), true);
    // formatBootReports() can combine the two, but Ota.cpp no longer hands it
    // both: revertReportApplies() below requires boots == 0 for a revert to
    // be printed, and boots == 0 is exactly the boot whose own report is None.
    char tiny[8];
    formatBootReports(rev, unc, tiny, sizeof(tiny));
    boolv("a short buffer is truncated and terminated", std::strlen(tiny) == 7, true);
  }

  std::puts("\n-- revertReportApplies(): a persisted revert is printed only by the boot it explains --");
  // ⚠️ THE RECORD CAN OUTLIVE THE IMAGE IT WAS WRITTEN FOR. 0.28 reverting to
  // 0.25 leaves it in NVS (0.25 does not know the key); when 0.25 later OTAs
  // 0.28.1 into the same slot, 0.28.1's first boot would decode it and say
  // "this boot follows a revert from app1" - false, and it reads as "the OTA
  // did not take", the misdiagnosis the report exists to prevent. A genuine
  // revert lands with boots == 0 (the revert wrote 0) in the OTHER slot,
  // running the image the revert pointed at; an OTA'd image arrives armed at
  // >= 1, and a USB flash is a different image.
  {
    BootReport rev; rev.event = BootEvent::Reverted; rev.slot = 1; rev.boots = 3;
    const uint32_t target = 0x1A2B3C4Du, other = 0x99887766u;
    boolv("genuine: boots 0, other slot, the image the revert pointed at",
          revertReportApplies(rev, 0, 0, true, target, target), true);
    boolv("genuine, target unidentified at revert time: boots 0, other slot",
          revertReportApplies(rev, 0, 0, false, 0, target), true);
    boolv("stale after a later OTA into the same slot (boots 1): discard",
          revertReportApplies(rev, 1, 1, true, target, other), false);
    boolv("stale after a later OTA, even with no id recorded: discard",
          revertReportApplies(rev, 1, 1, false, 0, other), false);
    // Each condition on its own: two updates later the OTA'd image can sit in
    // the other slot, running the very build the revert named, and only the
    // counter (armed at 1) shows it did not arrive by the revert.
    boolv("boots 1 in the other slot, same build: discard (arrived armed)",
          revertReportApplies(rev, 1, 0, true, target, target), false);
    boolv("boots 0 but running the slot that was reverted FROM: discard",
          revertReportApplies(rev, 0, 1, true, target, target), false);
    boolv("USB reflash after a revert (boots 0, other slot, different image): discard",
          revertReportApplies(rev, 0, 0, true, target, other), false);
    boolv("running partition is not an OTA slot: discard",
          revertReportApplies(rev, 0, 0xFF, true, target, target), false);
    BootReport unc; unc.event = BootEvent::Unconfirmed; unc.slot = 1; unc.boots = 1;
    boolv("a persisted record that is not a revert: discard",
          revertReportApplies(unc, 0, 0, true, target, target), false);
  }

  std::puts("\n-- the counter is not confirmed under an update, and a stale revert is not printed (source text) --");
  // ⚠️ pollHealth()/markHealthy()/beginAndCheckRollback() need NVS and the
  // partition API, so their use of the predicates above is pinned as text.
  {
    const std::string poll = functionBody("src/Ota.cpp", "void pollHealth(");
    const size_t gate = poll.find("confirmAllowedIn(");
    const size_t done = poll.find("confirm_done = true");
    boolv("pollHealth() checks confirmAllowedIn() before it gives up for the boot",
          gate != std::string::npos && done != std::string::npos && gate < done, true);
    const std::string mark = functionBody("src/Ota.cpp", "void markHealthy() {");
    const size_t mgate = mark.find("confirmAllowedIn(");
    const size_t mput = mark.find("nvs.putUInt(kBootsKey, 0)");
    boolv("markHealthy() refuses under an update before it writes the counter",
          mgate != std::string::npos && mput != std::string::npos && mgate < mput, true);
    const std::string boot = functionBody("src/Ota.cpp", "bool beginAndCheckRollback() {");
    boolv("beginAndCheckRollback() gates the persisted revert on revertReportApplies()",
          boot.find("revertReportApplies(") != std::string::npos, true);
  }

  std::puts("\n-- confirmPending() costs no flash read: it is asked every loop pass (review, 0.50.0) --");
  // SleepAuto asks whether a sleep is allowed on every pass, and that reaches
  // confirmPending(). As first written it read NVS there: a flash read with the
  // cache off on both cores, ~40 times a second beside the sampler.
  {
    const std::string cp = functionBody("src/Ota.cpp", "bool confirmPending() {");
    boolv("confirmPending() found", !cp.empty(), true);
    boolv("...and it touches no NVS", cp.find("nvs.") == std::string::npos && cp.find("getUInt") == std::string::npos, true);
    boolv("...answering from `armed` and the tracked flag", cp.find("if (armed) return true;") != std::string::npos && cp.find("return unconfirmed;") != std::string::npos, true);
    const std::string boot = functionBody("src/Ota.cpp", "bool beginAndCheckRollback() {");
    boolv("the flag is set from the counter read at boot, before the early return",
          boot.find("unconfirmed = boots != 0;") != std::string::npos && boot.find("unconfirmed = boots != 0;") < boot.find("if (boots == 0) return false;"), true);
    const std::string mark = functionBody("src/Ota.cpp", "void markHealthy() {");
    const size_t put = mark.find("nvs.putUInt(kBootsKey, 0)"), clr = mark.rfind("unconfirmed = false;");
    boolv("markHealthy() clears it only after the counter is written", put != std::string::npos && clr != std::string::npos && put < clr, true);
    const std::string dis = functionBody("src/Ota.cpp", "void disarm() {");
    boolv("disarm() re-reads what NVS holds", dis.find("rereadUnconfirmed();") != std::string::npos, true);
    const std::string sm = functionBody("src/SleepAuto.cpp", "EntryInputs SleepAutoClass::entryInputs(car::State st) const {");
    boolv("(SleepAuto asks SleepMode.ready() every pass: that is the caller)", sm.find("SleepMode.ready(false)") != std::string::npos, true);
  }

  std::puts("\n-- finish() hands the reboot to its caller (source-text pin on src/Ota.cpp) --");
  // ⚠️ finish() CANNOT BE RUN ON A HOST (Update.h, NVS), SO ITS SHAPE IS PINNED
  // AS TEXT. It used to call esp_restart() itself, which made the caller's
  // notify-then-restart in Ble.cpp CMD_OTA_FINISH unreachable: the app never
  // received the Ready status and saw only the link drop - indistinguishable
  // from a failure at the last chunk. finish() now returns true in Ready and
  // the BLE handler notifies, waits for the radio, and restarts.
  {
    const std::string body = functionBody("src/Ota.cpp", "bool finish() {");
    boolv("src/Ota.cpp readable and finish() found (run from the repo root)", !body.empty(), true);
    boolv("finish() does not call esp_restart()", body.find("esp_restart") == std::string::npos, true);
    const size_t ready = body.find("st.state = State::Ready;");
    boolv("finish() returns true after entering Ready",
          ready != std::string::npos && body.find("return true;", ready) != std::string::npos, true);
    // The CALL, not the words: comments in finish() mention end(true) first.
    const size_t endCall = body.find("if (!Update.end(true))");
    boolv("finish() arms before calling Update.end(true)",
          body.find("armVerified(") != std::string::npos && endCall != std::string::npos &&
          body.find("armVerified(") < endCall, true);
    // ⚠️ begin() refusing crc 0 is the first line; this is the second. It was
    // `if (expected_crc && running_crc != expected_crc)`, which let 0 switch
    // verification off.
    boolv("finish() compares the CRC unconditionally",
          body.find("if (running_crc != expected_crc)") != std::string::npos &&
          body.find("if (expected_crc &&") == std::string::npos, true);
  }

  std::printf("\n%s (%d failing)\n", fails ? "FAILED" : "all vectors pass", fails);
  return fails ? 1 : 0;
}
