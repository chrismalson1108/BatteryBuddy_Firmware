// BootLog - see BootLog.h.

#include "BootLog.h"
#include "WifiLink.h"   // the wifi16 row (0.35.0); absent on a 4 MB build

#include <Arduino.h>
#include <Ble.h>
#include <Fault.h>
#include <LittleFS.h>
#include <Log.h>
#include <esp_arduino_version.h>
#include <esp_ota_ops.h>
#include <esp_system.h>
#include <math.h>
#include <string.h>

#include "AdcSense.h"
#include "Calib.h"
#include "Clock.h"
#include "CrashReport.h"
#include "Live.h"
#include "Sampler.h"
#include "Store.h"
#include "TempSense.h"
#include "Version.h"

namespace bootlog {
namespace {

// The card is 68 columns: a 2-space margin and a 66-character rule.
const char *const kRule = "==================================================================";

/** What the reset reason means, in words, for the card's last line. */
const char *resetMeaning(uint8_t r) {
  switch (r) {
    case crash::RR_Poweron:   return "power was applied";
    case crash::RR_Ext:       return "the EN (reset) pin";
    case crash::RR_Sw:        return "a software restart - reboot command or OTA";
    case crash::RR_Panic:     return "a CRASH - see LAST RESET below";
    case crash::RR_IntWdt:    return "the interrupt watchdog - see LAST RESET below";
    case crash::RR_TaskWdt:   return "the task watchdog: a task stalled - see LAST RESET";
    case crash::RR_Wdt:       return "a watchdog - see LAST RESET below";
    case crash::RR_Deepsleep: return "waking from deep sleep";
    case crash::RR_Brownout:  return "a BROWNOUT - the supply dipped too low";
    case crash::RR_Sdio:      return "the SDIO host";
    default:                  return "unknown";
  }
}

enum class Tag : uint8_t { Ok, Warn, Fail };

const char *tagText(Tag t) {
  switch (t) {
    case Tag::Ok:   return "[ OK ]";
    case Tag::Warn: return "[WARN]";
    default:        return "[FAIL]";
  }
}

/** One summary row, written whole so no other task's line can split it. */
void row(LogBlock &b, Tag t, const char *key, const char *text) {
  b.line("  %s  %-13s %s", tagText(t), key, text);
  b.print();
}

}  // namespace

void banner() {
  // Built whole and written in two blocks (a LogBlock holds 768 bytes); nothing
  // else of ours is running yet, so nothing can land between them.
  LogBlock b;
  char ver[24];
  snprintf(ver, sizeof(ver), "firmware %u.%u.%u", fwver::kMajor, fwver::kMinor, fwver::kPatch);
  b.text("%s", "");
  b.text("  %s", kRule);
  b.text("    %-48s%16s", "B A T T E R Y   B U D D Y", ver);   // 4 + 48 + 16 = the rule's 68
  b.text("    %s", "Impulse Engineering  |  Senior Design 2336");
  b.text("  %s", kRule);
  b.print();

  char name[16];
  Ble::formatName(name, sizeof(name));
  uint8_t mac[6] = {0};
  esp_read_mac(mac, ESP_MAC_BT);
  b.text("    %-9s %s   (BT MAC %02X:%02X:%02X:%02X:%02X:%02X)", "device", name,
         mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
  b.text("    %-9s %s", "built", fwver::kBuildDate);
  b.text("    %-9s %s rev %u, %u cores at %lu MHz, %lu MB flash", "chip", ESP.getChipModel(),
         (unsigned)ESP.getChipRevision(), (unsigned)ESP.getChipCores(),
         (unsigned long)ESP.getCpuFreqMHz(), (unsigned long)(ESP.getFlashChipSize() / (1024UL * 1024UL)));
  b.text("    %-9s arduino-esp32 %d.%d.%d on ESP-IDF %s", "core", ESP_ARDUINO_VERSION_MAJOR,
         ESP_ARDUINO_VERSION_MINOR, ESP_ARDUINO_VERSION_PATCH, esp_get_idf_version());
  const esp_partition_t *app = esp_ota_get_running_partition();
  if (app)
    b.text("    %-9s %s at 0x%06lX (%lu KB slot), %lu KB heap free", "running", app->label,
           (unsigned long)app->address, (unsigned long)(app->size / 1024),
           (unsigned long)(ESP.getFreeHeap() / 1024));
  const uint8_t reason = (uint8_t)esp_reset_reason();
  b.text("    %-9s %s - %s", "reset", crash::resetReasonName(reason), resetMeaning(reason));
  b.text("  %s", kRule);
  b.print();
}

void update(const char *otaReport) {
  // formatBootReports joins a persisted revert and this boot's event with " | ".
  // The section header already says where this is, so the "OTA: " goes.
  char buf[256];
  strncpy(buf, otaReport ? otaReport : "", sizeof(buf) - 1);
  buf[sizeof(buf) - 1] = '\0';
  bool first = true;
  for (char *part = buf; part && *part;) {
    char *next = strstr(part, " | ");
    if (next) { *next = '\0'; next += 3; }
    if (strncmp(part, "OTA: ", 5) == 0) part += 5;
    LOG.field(first ? "update" : "", part);
    first = false;
    part = next;
  }
}

void summary(float socPct, bool socAnchored) {
  LOG.section("Boot summary");
  LogBlock b;
  char t[112];

  if (Store.mounted()) {
    // [FAIL] when the next waveform would be refused - the board keeps running,
    // but a crank's trace would not be kept (Store.cpp, haveRoom).
    const uint32_t freeB = Store.freeBlocks();
    const bool room = freeB >= flash::kWaveformWriteBlocks + flash::kReserveBlocks;
    snprintf(t, sizeof(t), "%u waveforms, %u summaries, %lu log rows - %lu blocks free%s",
             (unsigned)Store.crankCount(), (unsigned)Store.metaCount(), (unsigned long)Store.logRows(),
             (unsigned long)freeB, room ? "" : ", TOO FEW for a waveform");
    row(b, room ? Tag::Ok : Tag::Fail, "storage", t);
  } else {
    row(b, Tag::Fail, "storage", "LittleFS did not mount - nothing is being saved");
  }

  if (Fault.raised(FaultId::Ble)) {
    row(b, Tag::Fail, "bluetooth", "the BLE stack did not start - the app cannot connect");
  } else if (BLE.ratedCca() > 0) {
    snprintf(t, sizeof(t), "advertising as %s - battery %u CCA, %u Ah", BLE.deviceName(),
             (unsigned)BLE.ratedCca(), (unsigned)BLE.ratedAh());
    row(b, Tag::Ok, "bluetooth", t);
  } else {
    snprintf(t, sizeof(t), "advertising as %s - no battery commissioned (set it up in the app)",
             BLE.deviceName());
    row(b, Tag::Warn, "bluetooth", t);
  }

  if (Calib.voltsCalibrated())
    row(b, Tag::Ok, "calibration", "voltage trim fitted against a reference");
  else if (Calib.stored())
    row(b, Tag::Warn, "calibration", "stored, but the voltage trim is not fitted ('cal volts')");
  else
    row(b, Tag::Warn, "calibration", "DEFAULTS - nothing stored ('cal volts' fits the trim)");

  if (!Calib.hasZero()) {
    row(b, Tag::Warn, "current zero", "NEVER zeroed - run 'zero' with no current flowing");
  } else if (isnan(Calib.currentZeroTempC())) {
    snprintf(t, sizeof(t), "%ld counts - no temperature recorded, drift not corrected",
             (long)Calib.currentZeroCounts());
    row(b, Tag::Warn, "current zero", t);
  } else {
    snprintf(t, sizeof(t), "%ld counts, taken at %.1f C", (long)Calib.currentZeroCounts(),
             Calib.currentZeroTempC());
    row(b, Tag::Ok, "current zero", t);
  }

  if (clk::confidence() == clk::Confidence::Never) {
    row(b, Tag::Warn, "clock", "not synced yet - the app sets it when it connects");
  } else {
    snprintf(t, sizeof(t), "synced %lu min ago", (unsigned long)(clk::secondsSinceSync() / 60));
    row(b, Tag::Ok, "clock", t);
  }

  if (TempSense.isOnline() && TempSense.stuck()) {
    // Only after a reset: the detector needs 30 min to trip, and this boot
    // resumed it from RTC memory (TempStuck.h).
    row(b, Tag::Warn, "temperature", "P3T1755 reading STUCK since before the reset - withheld");
  } else if (TempSense.isOnline()) {
    const float c = TempSense.cachedCelsius();
    if (isnan(c)) snprintf(t, sizeof(t), "P3T1755 answering");
    else          snprintf(t, sizeof(t), "%.1f C", c);
    row(b, Tag::Ok, "temperature", t);
  } else {
    row(b, Tag::Fail, "temperature", "no answer from the P3T1755 - check the wiring");
  }

  if (AdcSense.isOnline()) {
    snprintf(t, sizeof(t), "%.2f V   %.2f A", AdcSense.volts(), AdcSense.amps());
    row(b, Tag::Ok, "ADC", t);
  } else {
    row(b, Tag::Fail, "ADC", "the ADS131M02 is not answering - run 'selftest'");
  }

  if (Sampler.running())
    row(b, Tag::Ok, "sampler", "capturing every conversion - cranks are recorded");
  else
    row(b, Tag::Fail, "sampler", AdcSense.isOnline() ? "did not start - no cranks can be recorded"
                                                     : "not started (no ADC) - no cranks can be recorded");

  if (wifi::kBuilt) {
    bool ok = false;
    const char *w = wifi::summaryText(&ok);
    row(b, ok ? Tag::Ok : Tag::Warn, "wifi", w);
  }

  const float soh = live::get().sohPct;
  int n = snprintf(t, sizeof(t), "SOC %.1f %% %s", socPct,
                   socAnchored ? "(anchored)" : "(not anchored - waits for a rest or the app)");
  if (n > 0 && (size_t)n < sizeof(t)) {
    if (isfinite(soh)) snprintf(t + n, sizeof(t) - (size_t)n, ", SOH %.1f %%", soh);
    else               snprintf(t + n, sizeof(t) - (size_t)n, ", SOH not measured yet");
  }
  row(b, socAnchored ? Tag::Ok : Tag::Warn, "battery", t);

  const unsigned faults = (unsigned)__builtin_popcount(Fault.mask());
  b.text("%s", "");
  b.line("  Boot took %.2f s, %u fault%s.  Ready - type 'help' and press Enter.",
         millis() / 1000.0f, faults, faults == 1 ? "" : "s");
  b.line("  (What you type is echoed back; if nothing appears, the link is one-way.)");
  b.print();
}

}  // namespace bootlog
