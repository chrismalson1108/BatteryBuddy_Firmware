// Monitor - see Monitor.h.

#include "Monitor.h"

#include <math.h>
#include <Ble.h>
#include <Fault.h>
#include <Log.h>

#include "Calib.h"
#include "CarState.h"
#include "Live.h"
#include "OcvWindows.h"
#include "Sampler.h"

MonitorClass Monitor;   // the shared instance declared in Monitor.h

namespace {

constexpr uint32_t kPollMs      = 1000;    // at most one block a second
constexpr uint32_t kHeartbeatMs = 60000;   // and at least one a minute
constexpr float    kDeadbandV   = 0.05f;   // AdcSense's reprint threshold

const char* const kRule = "----------------------------------------";

// Indexed by FaultId, so a new id must arrive with a name.
const char* const kFaultNames[] = { "temp sensor", "BLE", "ADC", "current sign?" };
static_assert(sizeof(kFaultNames) / sizeof(kFaultNames[0]) ==
                  static_cast<size_t>(FaultId::Count),
              "every FaultId needs a name in kFaultNames");

// "45 s", "12 min", "3 h 05 min"
void duration(char *out, size_t n, uint32_t s) {
  if (s < 60)        snprintf(out, n, "%lu s", (unsigned long)s);
  else if (s < 3600) snprintf(out, n, "%lu min", (unsigned long)(s / 60));
  else               snprintf(out, n, "%lu h %02lu min", (unsigned long)(s / 3600),
                              (unsigned long)(s / 60 % 60));
}

}  // namespace

void MonitorClass::poll() {
  const uint32_t now = millis();
  if (now - last_poll_ms_ < kPollMs) return;
  last_poll_ms_ = now;

  // With the Sampler stopped, AdcSense.poll() has the ADC and prints its own
  // block, exactly as before the Sampler existed. Printing this one as well
  // would say the same thing twice. Reset so it prints the moment one starts.
  if (!Sampler.running()) { printed_ = false; return; }

  // ⚠️ A STALLED ADC LOOKS EXACTLY LIKE A STEADY BATTERY. snapshot() holds the
  // last conversion indefinitely, so without this the block would go on
  // printing "online, 12.63 V" from a part that stopped converting minutes ago.
  // The sample counter moving is the only evidence that it has not.
  const Aggregates a = Sampler.snapshot();
  const bool converting = a.samples != last_samples_;
  last_samples_ = a.samples;

  const bool moved = isfinite(a.volts) != isfinite(shown_v_) ||
                     (isfinite(a.volts) && fabsf(a.volts - shown_v_) >= kDeadbandV);
  const bool due = !printed_ || moved
                || live::get().carState != shown_car_
                || BLE.isConnected()    != shown_connected_
                || Fault.mask()         != shown_faults_
                || now - last_print_ms_ >= kHeartbeatMs;
  if (due) print(a, converting);
}

void MonitorClass::print(const Aggregates &a, bool converting) {
  const live::Estimates &est = live::get();
  const live::RawState  &rs  = live::raw();
  const bool     connected = BLE.isConnected();
  const uint16_t faults    = Fault.mask();

  LogBlock b;
  b.line("%s", kRule);

  // The headline keeps AdcSense's wording, so it reads as the block it was.
  // ⚠️ AN UNZEROED CURRENT IS SAID ON EVERY BLOCK, NOT ONCE AT BOOT. The
  // MAX40056's worst-case offset through the 100 uOhm shunt is +/-200 mA -
  // larger than the parasitic draw this board exists to measure - and the
  // boot warning has scrolled away long before anybody reads an amp figure.
  const char *zero = Calib.hasZero() ? "" : "   (not zeroed: +/-0.2 A)";
  if (!isfinite(a.volts))
    b.line("ADC: no reading yet");
  else if (converting)
    b.line("ADC: online   Volts: %.2f   Amps: %.2f%s", a.volts, a.amps, zero);
  else
    b.line("ADC: NO NEW SAMPLES - last Volts: %.2f   Amps: %.2f%s",
           a.volts, a.amps, zero);

  // The rest clock is main.cpp's, published for the app; the OCV windows run
  // on it, so this is how long until the CDR's extrapolation can be tried.
  const car::State st = static_cast<car::State>(est.carState);
  if (st == car::State::Resting && rs.resting) {
    char rested[24];
    duration(rested, sizeof(rested), rs.restedS);
    if (rs.restedS < ocvw::kW2EndMs / 1000u)
      b.line("  car    resting %s - CDR windows end at %lu min, projections to %lu h", rested,
             (unsigned long)(ocvw::kW2EndMs / 60000u),
             (unsigned long)(ocvw::kHorizonEndMs[ocvw::kHorizons - 1] / 3600000u));
    else
      b.line("  car    resting %s", rested);
  } else {
    b.line("  car    %s", car::name(st));
  }

  char soc[24], soh[12];
  if (rs.anchored && isfinite(est.socPct)) snprintf(soc, sizeof(soc), "%.1f %%", est.socPct);
  else                                     snprintf(soc, sizeof(soc), "-- (not anchored)");
  if (isfinite(est.sohPct)) snprintf(soh, sizeof(soh), "%.0f %%", est.sohPct);
  else                      snprintf(soh, sizeof(soh), "--");
  b.line("  SOC    %s   SOH %s", soc, soh);

  if (connected) b.line("  app    connected");
  else           b.line("  app    advertising as %s", BLE.deviceName());

  if (faults) {
    char list[48];
    size_t n = 0;
    list[0] = '\0';
    for (uint8_t i = 0; i < static_cast<uint8_t>(FaultId::Count) && n < sizeof(list); ++i)
      if (Fault.raised(static_cast<FaultId>(i)))
        n += snprintf(list + n, sizeof(list) - n, "%s%s", n ? ", " : "", kFaultNames[i]);
    b.line("  FAULT  %s", list);
  }

  b.line("%s", kRule);
  b.print();

  printed_         = true;
  last_print_ms_   = millis();
  shown_v_         = a.volts;
  shown_car_       = est.carState;
  shown_connected_ = connected;
  shown_faults_    = faults;
}
