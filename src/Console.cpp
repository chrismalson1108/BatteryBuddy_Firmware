// Console - serial command line for bring-up (see Console.h).

#include "Console.h"

#include <string.h>
#include <Wire.h>
#include <Ble.h>
#include <Log.h>
#include <Fault.h>

#include "AdcSense.h"
#include "Calib.h"
#include "CrashReport.h"   // `crash` reprints the boot report; `crash erase` is the only core-dump eraser
#include "Sampler.h"
#include "Store.h"
#include "TempSense.h"
#include "SocStore.h"      // `soc`: the saved estimator state and the gains_v1 backup (0.34.0)
#include "Live.h"          // `soc`: the anchor kind and age the wire carries
#include "WifiLink.h"      // `wifi` (0.35.0)
#include "ParkStore.h"     // `park` (0.47.0)
#include "SleepMode.h"     // `sleep [s]` (0.48.0)
#include "SleepAuto.h"     // `sleep auto` (0.48.0)
#include "ZeroStore.h"     // `zero auto` (0.49.0)
#include "DiagStore.h"     // `diag` (0.50.0)

ConsoleClass Console;

namespace {
const char* const kRule = "----------------------------------------";

// ⚠️ NOT atof(). atof("abc") and atof("") both return 0.0 and cannot be told
// from a real "0", so `cal itc banana` silently stored 0 and switched the
// temperature correction off while reporting success. strtod plus its endptr
// is the difference between a rejected typo and a calibration quietly undone.
bool parseNumber(const char *txt, double *out) {
  if (!txt || !*txt) return false;
  char *end = nullptr;
  const double v = strtod(txt, &end);
  if (end == txt) return false;                 // nothing numeric at all
  while (*end == ' ' || *end == '\t') ++end;    // trailing spaces are fine
  if (*end != '\0') return false;               // trailing junk is not
  if (!isfinite(v)) return false;               // "nan", "inf"
  *out = v;
  return true;
}

// Case-insensitive whole-word compare; the input is already NUL-terminated.
bool is(const char *a, const char *b) { return strcasecmp(a, b) == 0; }

// `crank floor [n]` (0.46.0). With no n it reads; with n it RAISES the NVS
// crank-seq floor, never lowers it. For a board whose crank store was wiped -
// a USB flash that moved LittleFS - and whose phone already holds #1..#k:
// `crank floor k` makes the next start #k+1, which the phone keeps instead of
// dropping as a duplicate. Destroys nothing, so the remote console runs it.
// Refused while the flash is held: an NVS write is a flash write, and a crank
// may be about to start (StorePolicy.h).
void crankFloor(const char *txt) {
  if (txt) {
    uint32_t n = 0;
    if (!store::parseSeqFloor(txt, &n)) {
      LOG("usage: crank floor [n]   n = 1 ..", store::kMaxSeqFloor,
          "- the highest crank number the phone already holds");
      return;
    }
    const uint32_t was = Store.seqFloor();
    if (n <= was) {
      LOG("crank floor: already #", was, "- it only rises; nothing written");
    } else if (Store.flashHeld() || Sampler.inCrank()) {
      LOG("refused: a crank is plausible (flash held) - nothing written. Try again with the engine off.");
      return;
    } else if (!Store.raiseSeqFloor(n)) {
      LOG("crank floor: NOT raised - the NVS write failed; still #", Store.seqFloor());
      return;
    } else {
      LOG("crank floor: raised from #", was, "to #", n, "(NVS)");
    }
  }
  const uint32_t floor = Store.seqFloor();
  LOG("crank floor #", floor, "  highest stored #", Store.highestStoredSeq(),
      "  next crank #", store::nextSeq(Sampler.lastSeq(), floor));
}

// Strips a trailing " <flag>" word from txt and says whether it was there, so
// `cal shunt 0.0001 --ref` parses its number with parseNumber's strictness.
bool takeFlag(char *txt, const char *flag) {
  if (!txt) return false;
  char *sp = strrchr(txt, ' ');
  if (!is(sp ? sp + 1 : txt, flag)) return false;
  if (!sp) { *txt = '\0'; return true; }
  while (sp > txt && sp[-1] == ' ') --sp;
  *sp = '\0';
  return true;
}
}  // namespace

void ConsoleClass::begin(uint8_t r_pin, uint8_t g_pin, uint8_t b_pin) {
  r_ = r_pin; g_ = g_pin; b_ = b_pin;
  len_ = 0;
  buf_[0] = '\0';
  // "Ready - type 'help'" is the last line of the boot summary (BootLog.cpp),
  // so it is the line on screen when the boot report finishes.
}

void ConsoleClass::poll() {
  while (Serial.available() > 0) {
    const int c = Serial.read();

    // Terminate on EITHER carriage return or line feed, and swallow the second
    // character of a CRLF pair by ignoring empty lines. Which one arrives is
    // the terminal's choice, not ours: miniterm sends CRLF by default, screen
    // and most Linux terminals send LF, PuTTY and the Arduino IDE's "Carriage
    // return" setting send CR alone. Accepting only LF made this console
    // silently deaf to a whole class of terminal, and a deaf console during
    // bring-up reads as a dead board - which is the exact confusion this
    // module exists to prevent.
    if (c == '\r' || c == '\n') {
      buf_[len_] = '\0';
      if (len_ > 0) { used_ = true; Serial.println(); dispatch(buf_); }
      len_ = 0;
      continue;
    }

    if (c == 8 || c == 127) {                 // backspace / delete
      if (len_ > 0) { len_--; Serial.print("\b \b"); }
      continue;
    }

    if (len_ < sizeof(buf_) - 1) {
      buf_[len_++] = static_cast<char>(c);
      // Echo. A terminal that does not echo locally otherwise shows nothing at
      // all while you type, so there is no way to tell a command that was not
      // understood from one that never arrived.
      Serial.write(static_cast<char>(c));
    }
    // Anything past the buffer is dropped rather than split into two commands -
    // half a command that happens to parse is worse than none.
  }
}

size_t ConsoleClass::runRemote(char *line, char *out, size_t cap, bool *truncated) {
  LOG.beginCapture(out, cap);
  dispatch(line);
  return LOG.endCapture(truncated);
}

/**
 * WARNING: A CONSOLE COMMAND MAY BLOCK loop() FOR AS LONG AS IT LIKES, AND
 * SINCE 0.23.0 THAT REBOOTS THE BOARD.
 *
 * enableLoopWDT() subscribed loopTask to a 10 s PANIC watchdog. netProbe()
 * drives six nets high and low with delay(6000) between each - 72 s inside one
 * loop() call - and `log csv` over a full ring at 115200 baud is in the same
 * class. So the bring-up tool that exists to diagnose a misbehaving board
 * rebooted it a sixth of the way through, and the reboot looked like the fault.
 *
 * Bracketing the whole dispatch is deliberate rather than tagging individual
 * commands: an operator is present, the blocking is intentional, and the list
 * of "long" commands is exactly the kind that grows without the guard being
 * updated. The window is bounded by the command itself and the watchdog is
 * re-armed on every path out, including the early returns, via the guard's
 * destructor.
 */
namespace {
struct LoopWdtPause {
  LoopWdtPause()  { disableLoopWDT(); }
  ~LoopWdtPause() { enableLoopWDT(); }
};
}  // namespace

void ConsoleClass::dispatch(char *line) {
  LoopWdtPause wdt_paused;
  char *arg = strchr(line, ' ');
  if (arg) { *arg = '\0'; ++arg; while (*arg == ' ') ++arg; }

  if (is(line, "help") || is(line, "?")) { help(); return; }

  // 0.35.0: the wifi16 uplink (WifiLink.cpp).
  if (is(line, "wifi")) { wifi::console(arg); return; }

  // 0.48.0: deep sleep with the analog rail off, for measuring quiescent
  // current (SleepMode.h). Queued, not slept here: the reply must leave over
  // BLE first. Also reachable from the app's developer mode via the remote
  // console - it is deliberately NOT in rcon::kConsoleOnly: the measurement is
  // taken with USB unplugged, so the phone is the only way to start it. `force`
  // waives only the car-state check and the flash hold (SleepPolicy.h); it
  // changes nothing stored, and the board wakes by itself within the hour -
  // as a reboot, which loses what only RAM held, as the app's Reboot does.
  if (is(line, "sleep")) {
    // `sleep last`: every step of the last sleep, its result and its timing,
    // kept in RTC SRAM - the phone's link is down while they happen, and the
    // wake is a boot.
    if (sleepmode::subcommand(arg, "last")) { SleepMode.printLast(); return; }
    // `sleep auto ...`: the automatic sleep cycle's status and settings (SleepAuto.cpp).
    if (const char *rest = sleepmode::subcommand(arg, "auto")) { SleepAuto.console(rest); return; }
    // `sleep calc <awake_mA> <sleep_mA> [period_s] [window_s]`: the operator's
    // two meter readings and the on-time per wake, as the report's bullet. The
    // board measures no current here; it only does the arithmetic.
    if (const char *rest = sleepmode::subcommand(arg, "calc")) {
      double awakeMa = 0, sleepMa = 0;
      uint32_t periodS = 0, windowMs = 0;
      if (!sleepmode::parseCalc(rest, &awakeMa, &sleepMa, &periodS, &windowMs)) {
        LOG("usage: sleep calc <awake_mA> <sleep_mA> [period_s] [window_s] - your meter readings;",
            "by default one wake per 60 s, on for 5 s in all");
        return;
      }
      SleepMode.calc(awakeMa, sleepMa, periodS, windowMs);
      return;
    }
    sleepmode::Request r;
    if (!sleepmode::parseArgs(arg, &r)) {
      LOG("usage: sleep [seconds] [force] | sleep auto | sleep last | sleep calc <awake_mA> <sleep_mA> [period_s] [window_s]");
      return;
    }
    SleepMode.request(r.seconds, r.force);
    return;
  }

  if (is(line, "read")) {
    // ⚠️ While the Sampler owns the ADC, `read` must NOT take a frame of its
    // own - two masters on one SPI bus corrupt each other's transfers. The
    // Sampler already has every conversion, so read its snapshot instead.
    if (Sampler.running()) {
      const Aggregates a = Sampler.snapshot();
      LOG(kRule);
      LOG("Volts:", a.volts, " Amps:", a.amps, " TempC:", TempSense.readCelsius());
      LOG("  window Vmin", a.v_min, " Vmax", a.v_max, "   Imin", a.i_min,
          " Imax", a.i_max);
      LOG("  ", a.samples, "samples,", a.dropped, "dropped,",
          (float)(a.net_as / 3600.0), "Ah since anchored");
      if (a.cranking) LOG("  *** CRANK IN PROGRESS ***");
      LOG(kRule);
      return;
    }
    AdcSense.refreshZeroForTemperature();   // poll() may be off via `mon off`
    const bool fresh = AdcSense.sample();
    LOG(kRule);
    LOG("Volts:", AdcSense.volts(), " Amps:", AdcSense.amps(),
        " TempC:", TempSense.readCelsius());
    LOG("  counts V:", AdcSense.rawVoltageCounts(),
        " I:", AdcSense.rawCurrentCounts(),
        " zero:", AdcSense.currentZeroCounts(),
        " shunt:", AdcSense.shuntMillivolts(), "mV");
    if (!fresh) {
      if (AdcSense.lastFailWasCrc())
        LOG("  (frame REJECTED - CRC mismatch; values above are the last GOOD frame)");
      else
        LOG("  (no fresh frame - ADC asleep, or DRDY never asserted)");
    }
    LOG(kRule);
    return;
  }

  // ⚠️ `adc` MUST PARK THE SAMPLER, LIKE EVERY OTHER DIAGNOSTIC BELOW. A
  // register read is TWO frames - RREG, then a NULL frame that carries the
  // answer (AdcSense.cpp, transact()) - and the part answers in whichever frame
  // comes next. With the sampler running, its own NULL frames at 3906 Hz land
  // between the two, take the response, and the console's collection frame
  // reads the following conversion's STATUS word instead. So ID / MODE / CLOCK
  // printed 0x05xx-ish values and said a correctly configured part was
  // misconfigured - on the one command reached for while chasing the zero-volts
  // fault, which already has three wrong diagnoses on record. The SPI mutex
  // only serialises single frames; it cannot make a two-frame exchange atomic.
  if (is(line, "adc")) {
    const bool was = Sampler.running(); if (was) Sampler.stop();
    AdcSense.printRegisters();
    if (was) Sampler.start();
    return;
  }

  // One frame, so with the sampler running the cost was only a stolen or
  // duplicated conversion - but "verbatim" is the whole point of this command,
  // and a frame racing the sampler's own is not that.
  if (is(line, "raw")) {
    const bool was = Sampler.running(); if (was) Sampler.stop();
    AdcSense.printRawFrame();
    if (was) Sampler.start();
    return;
  }

  if (is(line, "selftest")) {
    const bool was = Sampler.running(); if (was) Sampler.stop();
    AdcSense.selfTest();
    if (was) Sampler.start();
    return;
  }
  // WARNING: THESE TWO RUN SPI.end(), SO THE SAMPLER MUST NOT BE ON THE BUS.
  // Sampler.h states the contract - the sampler owns the ADC while it runs, and
  // the bring-up diagnostics stop() first. selftest and probe did; these two
  // did not. SPI.end() detaches the pins and sets _spi = NULL, while the
  // sampler keeps driving CS from its DRDY notification at 3906 Hz, so about a
  // dozen CS releases land inside each hand-clocked frame and abort it at the
  // part. bitBangId then reports id 0x0000 and says "Not a peripheral problem"
  // - the wrong verdict, from the one tool you reach for when the board goes
  // quiet. It only bites when the ADC came up and failed LATER, which is
  // precisely the fault this board has.
  if (is(line, "bridge")) {
    const bool was = Sampler.running(); if (was) Sampler.stop();
    AdcSense.bridgeTest();
    if (was) Sampler.start();
    return;
  }
  if (is(line, "bitbang")) {
    const bool was = Sampler.running(); if (was) Sampler.stop();
    AdcSense.bitBangId();
    if (was) Sampler.start();
    return;
  }
  if (is(line, "probe")) {
    LOG("This holds each SPI net at a fixed level for 6 s, 48 s in total.");
    LOG("Get the meter ready - it starts now.");
    const bool was = Sampler.running(); if (was) Sampler.stop();
    AdcSense.probeNets();
    if (was) Sampler.start();
    return;
  }

  if (is(line, "clkin")) {
    if (arg && is(arg, "off")) AdcSense.setClkin(false);
    else                       AdcSense.setClkin(true);
    return;
  }

  if (is(line, "crc")) {
    if (arg && is(arg, "on"))       { AdcSense.setCrcEnforce(true);  LOG("CRC enforcement ON"); }
    else if (arg && is(arg, "off")) { AdcSense.setCrcEnforce(false); LOG("CRC enforcement OFF - bad frames will be delivered"); }
    AdcSense.printCrc();
    return;
  }
  // temp | temp conf | temp reinit
  // `temp conf` is the bench answer to "is it shut down?": printConfig()
  // existed and nothing called it, so the SD bit - one of the two candidate
  // causes of the 2026-10-18 freeze - could not be read without a reflash.
  if (is(line, "temp")) {
    if (!arg || !*arg)     { TempSense.printStatus(); TempSense.printHealth(); return; }
    if (is(arg, "conf"))   { TempSense.printConfig(); return; }
    if (is(arg, "reinit")) { TempSense.reinit(); TempSense.printConfig(); return; }
    LOG("usage: temp | temp conf | temp reinit");
    return;
  }

  // cal | cal volts <V> | cal shunt <ohms> [--ref] | cal itc <counts/degC> |
  // cal self <mA> [--bypass] | cal temp <degC> | cal reset
  if (is(line, "cal")) {
    if (!arg) {
      LOG.section("Calibration");
      Calib.print();
      // The drift correction's hold (ZeroTemp.h): how long the last corrected
      // zero has stood in for an unusable temperature since boot.
      LOG.field("zero hold s", AdcSense.zeroHeldS(), AdcSense.zeroHolding() ? "HOLDING now" : "");
      return;
    }
    char *val = strchr(arg, ' ');
    if (val) { *val = '\0'; ++val; while (*val == ' ') ++val; }

    double num = 0.0;
    if (is(arg, "volts")) {
      if (!parseNumber(val, &num)) {
        LOG("usage: cal volts 12.600   (apply a KNOWN voltage first)");
        return;
      }
      const bool was = Sampler.running(); if (was) Sampler.stop();
      AdcSense.calibrateVolts(static_cast<float>(num));
      if (was) Sampler.start();
      LOG.section("Calibration");
      Calib.print();
      return;
    }
    if (is(arg, "shunt")) {
      // --ref only after the value was checked against a reference (a known
      // current, or a four-wire measurement of the shunt): it sets
      // SHUNT_VERIFIED. Without it the value is stored as unverified.
      const bool ref = takeFlag(val, "--ref");
      if (!parseNumber(val, &num)) { LOG("usage: cal shunt 0.0001 [--ref]   (ohms)"); return; }
      Calib.setShuntOhms(static_cast<float>(num), ref);
      return;
    }
    if (is(arg, "self")) {
      // P7: the board's own supply current, from a meter in the fused B+ feed
      // (advertising only). --bypass ONLY when the path test showed the
      // board's reported current did NOT follow the meter between advertising
      // and streaming (amendment C15); without it the value is an assumption
      // and SELF_CURRENT_SET stays clear. 0 clears both.
      const bool bypass = takeFlag(val, "--bypass");
      if (!parseNumber(val, &num)) { LOG("usage: cal self <mA> [--bypass]   (0 clears)"); return; }
      Calib.setSelfCurrent(static_cast<float>(num / 1000.0), bypass);
      return;
    }
    if (is(arg, "itc")) {
      if (!val) {
        LOG("usage: cal itc <counts/degC>    (current-offset drift; measure it)");
        LOG("  The datasheet's 500 nV/degC typical is ~35 counts/degC here; the two");
        LOG("  boards MEASURED about 66-77 (9.4-11.0 mA/degC). The SIGN is per-part");
        LOG("  and the datasheet does not give it, so this defaults to 0 - no");
        LOG("  correction - and guessing the");
        LOG("  sign wrong doubles the error. To measure it: 'zero' cold, warm the");
        LOG("  board, 'read', and divide the apparent current drift by the");
        LOG("  temperature change. 0.143 mA of apparent current per degC is one");
        LOG("  count per degC.");
        return;
      }
      if (!parseNumber(val, &num)) {
        LOG("cal: '", val, "' is not a number - nothing changed.");
        return;
      }
      Calib.setCurrentTcCountsPerC(static_cast<float>(num));
      return;
    }
    if (is(arg, "temp")) {
      // An I2C read, not the ADC: no Sampler.stop() (0.39.0).
      if (!parseNumber(val, &num)) {
        LOG("usage: cal temp <degC>   (a reference AT the board)");
        return;
      }
      TempSense.calibrateTemp(static_cast<float>(num));
      LOG.section("Calibration");
      Calib.print();
      return;
    }
    if (is(arg, "reset")) { Calib.reset(); LOG.section("Calibration"); Calib.print(); return; }
    LOG("usage: cal | cal volts <V> | cal shunt <ohms> [--ref] | cal itc <n> | cal self <mA> [--bypass] | cal temp <degC> | cal reset");
    return;
  }

  // The window Vmin/Vmax/Imin/Imax that `read` and `status` print. Without this
  // resetWindow() had exactly one caller - Sampler::begin() - so "window Vmin"
  // meant "the deepest trough since power-up", which after any crank is the
  // crank. Its own comment said it was "the operator's to call"; this is that.
  if (is(line, "window")) {
    Sampler.resetWindow();
    LOG("Window min/max/mean cleared - `read` now reports from this moment.");
    return;
  }

  if (is(line, "zero")) {
    // `zero measure [n]` (0.34.0): reads the offset and STORES NOTHING - the
    // way to take the second-temperature point of plan P6 without overwriting
    // the zero. It calls AdcSense.measureZero and nothing that writes.
    char *nv = arg ? strchr(arg, ' ') : nullptr;
    if (nv) { *nv = '\0'; ++nv; while (*nv == ' ') ++nv; }
    // `zero auto ...` (0.49.0): the zero from the car's own rest. It takes no zero
    // here and now - AutoZero.h decides at known rest.
    if (arg && is(arg, "auto")) { zerostore::console(nv); return; }
    if (arg && is(arg, "measure")) {
      double nn = 1024.0;
      if (nv && *nv && (!parseNumber(nv, &nn) || nn < 16.0 || nn > 16384.0 || (double)(uint32_t)nn != nn)) {
        LOG("usage: zero measure [n]   (16..16384 frames, default 1024)");
        return;
      }
      const bool was = Sampler.running(); if (was) Sampler.stop();
      AdcSense.measureZero(static_cast<uint16_t>(nn));
      if (was) Sampler.start();
      return;
    }
    // `zero force` is console-only on purpose: an operator at a serial cable
    // can see the bench; a phone in a car park cannot. The BLE ZeroCurrent
    // command keeps the strict band (ZeroGuard.h). There is no BLE path: the
    // remote console REFUSES this line (rcon::kConsoleOnly), and the draft
    // opcode 0x18 was removed before 0.36.0 merged (it is refused).
    const bool force = arg && is(arg, "force");
    if ((arg && *arg && !force) || (nv && *nv)) { LOG("usage: zero  |  zero force  |  zero measure [n]  |  zero auto"); return; }
    LOG("Zeroing the current channel - NO current must be flowing through the shunt.");
    LOG("This is saved to NVS with the board temperature and survives a reflash.");
    if (force) LOG("FORCE: an offset outside the normal band will be stored (2 A ceiling).");
    const bool was = Sampler.running(); if (was) Sampler.stop();
    AdcSense.zeroCurrent(256, force ? calpol::ZeroMode::Force : calpol::ZeroMode::Strict);
    if (was) Sampler.start();
    return;
  }

  // ⚠️ REFUSED, NOT BRACKETED, WHILE THE SAMPLER RUNS. The stop()/start()
  // wrapper the diagnostics above use would be wrong here: `standby` would
  // restart the sampler against a part it had just put to sleep, and every
  // measurement would stop with `read` showing a stale snapshot and nothing
  // saying why. A STANDBY sent under the sampler can also lose its echo to
  // the sampler's NULL frames, leaving the part asleep while the driver
  // believes it awake. Power state is the operator's to change only once they
  // own the bus.
  if (is(line, "standby") || is(line, "wake")) {
    if (Sampler.running()) {
      LOG("refused: the sampler owns the ADC - `sampler stop` first (or this "
          "would sleep a part the sampler is reading)");
      return;
    }
    if (is(line, "standby"))
      LOG(AdcSense.standby() ? "ADC -> standby (analog 1.8 mA -> 0.3 uA)"
                             : "ADC standby failed");
    else
      LOG(AdcSense.wake() ? "ADC -> awake" : "ADC wake failed");
    return;
  }

  if (is(line, "led")) { doLed(arg ? arg : "off"); return; }

  if (is(line, "mon")) {
    if (arg && is(arg, "off")) monitor_ = false;
    else if (arg && is(arg, "on")) monitor_ = true;
    else { LOG("usage: mon on | mon off"); return; }
    // The PRINTING pauses, nothing else may: `mon off` once froze the
    // temperature every estimator used, because the sensor read lived inside
    // the same gate as the logging. main.cpp keeps the reads running.
    LOG("Background 1 Hz printing:", monitor_ ? "on" : "off",
        "- measurement carries on either way");
    return;
  }

  if (is(line, "scan")) { scanI2c(); return; }

  // `sampler stop` / `sampler start` hand the ADC to the operator and back -
  // the only way to reach `standby` and `wake`, which refuse while the
  // sampler owns the part.
  //
  // ⚠️ `start` ONLY UNDOES A `stop` TYPED HERE. Sampler::start() sets running()
  // whether or not begin() ever created the task, and main.cpp does not begin
  // the sampler on a board whose ADC did not answer at boot. A bare start on
  // that board would make running() true with nothing sampling, and `read`
  // would then print the sampler's empty snapshot instead of taking a frame.
  if (is(line, "sampler") && arg && is(arg, "stop")) {
    if (!Sampler.running()) { LOG("sampler: already stopped"); return; }
    Sampler.stop();
    sampler_parked_ = true;
    LOG("Sampler STOPPED - the console owns the ADC. Nothing is measured, no");
    LOG("  crank can be captured and the app's figures are frozen until");
    LOG("  `sampler start`.");
    return;
  }
  if (is(line, "sampler") && arg && is(arg, "start")) {
    if (Sampler.running()) { LOG("sampler: already running"); return; }
    if (!sampler_parked_) {
      LOG("sampler: not stopped from this console - nothing to resume");
      return;
    }
    // Refused for the same reason `standby` is refused while running: a
    // sampler started against a sleeping part measures nothing and says so
    // nowhere.
    if (!AdcSense.isAwake()) {
      LOG("refused: the ADC is in STANDBY - `wake` first, then `sampler start`");
      return;
    }
    Sampler.start();
    sampler_parked_ = false;
    LOG("Sampler running - it owns the ADC again");
    return;
  }
  if (is(line, "sampler") || is(line, "agg")) { Sampler.printStatus(); return; }

  if (is(line, "crank")) {
    if (!arg || is(arg, "list")) {
      // Two counts on flash, because they are two different rings: the
      // waveforms wrap at kMaxCranksOnDisk, the 96-byte summaries keep months.
      // Printing only the first made a board with hundreds of recorded cranks
      // look as though it remembered twelve.
      LOG("cranks recorded since boot:", Sampler.crankCount(),
          "  held in RAM:", Sampler.cranksStored(),
          "  on flash:", Store.crankCount(), "with waveform,",
          Store.metaCount(), "summaries");
      for (uint8_t i = 0; i < 8; ++i) {
        const CrankMeta *c = Sampler.crank(i);
        if (!c) break;
        LOG("  [", i, "] #", c->seq, " Vmin", c->v_min, "V  Ipeak", c->i_peak,
            "A  ", c->duration_ms, "ms  Rint", c->r_int * 1000.0f, "mOhm");
      }
      LOG("'crank csv' dumps every stored crank as one table for Excel");
      LOG("'crank dump <n>' prints one crank's waveform; 'crank clear' wipes them");
      return;
    }
    if (is(arg, "clear")) { Sampler.clearCranks(); Store.clearCranks(); return; }
    if (is(arg, "csv"))   { Sampler.printCrankCsv(); return; }
    if (is(arg, "dump")) { LOG("usage: crank dump 0   (0 = most recent)"); return; }
    if (is(arg, "floor")) { crankFloor(nullptr); return; }
    // "crank dump N", "crank floor N"
    char *num = strchr(arg, ' ');
    if (num) { *num = '\0'; ++num; while (*num == ' ') ++num; }
    if (is(arg, "dump") && num) { Sampler.printCrank((uint8_t)atoi(num)); return; }
    if (is(arg, "floor") && num) { crankFloor(*num ? num : nullptr); return; }
    if (is(arg, "trigger") && num) {
      Sampler.setTrigger((float)atof(num), 12.0f, 500);
      return;
    }
    if (is(arg, "dip") && num) { Sampler.setDipVolts((float)atof(num)); return; }
    LOG("usage: crank [list] | crank csv | crank dump <n> | crank clear | crank floor [n]");
    LOG("       crank dip <volts>      how far the 80 ms average must fall below");
    LOG("                              the 3 s average. Lower it to catch a");
    LOG("                              shallower crank. Default 0.4");
    LOG("       crank trigger <volts>  ceiling - above this the engine is");
    LOG("                              assumed to be running. Default 12.6");
    return;
  }

  if (is(line, "ble")) { BLE.printStatus(); return; }

  if (is(line, "store")) { Store.printStatus(); return; }

  // park (0.47.0, ParkStore.cpp): park sleep's tier, clock and settings. Runs
  // over the app's remote console too, EXCEPT `park adcduty`: rcon::kConsoleOnly
  // refuses it before this line sees it - the ADC STANDBY duty is unproven on
  // hardware (CarState.h, 2026-09-25) and is switched only by a cable.
  if (is(line, "park")) { parkstore::console(arg); return; }
  if (is(line, "diag")) { diagstore::console(arg); return; }

  // soc: the counter's anchor as the wire reports it, the snapshot restored at
  // boot, and the learned v1 gains 0.34.0 set aside (NVS gains_v1, amendment
  // C28 - printed here so the values are not only in a boot LOG line).
  if (is(line, "soc")) {
    live::RawState r;
    if (!live::snapshotRaw(&r)) { LOG("SOC: RawState busy - try again"); return; }
    LOG("SOC: anchored", r.anchored, "kind bit", r.anchorKind,
        "(1 = 12h this boot, 0 = 65-min or restored) age code", r.anchorAgeCode,
        "(1-31 h, 32-62 = 31+4(n-31) h, 63 = older or unknown)");
    LOG("  last OCV", r.lastOcvVolts, "V at", r.lastOcvTempC, "C, method", r.ocvMethod,
        (r.flags & live::kRawOcvUnanchored) ? "- did NOT anchor" : "");
    // 0.34.0 (B4.7): what the current guard kept out of the count, and the self-current it subtracts.
    {
      uint32_t c[5];
      Sampler.guardCounts(c);
      LOG("  current guard: refused since the anchor", r.guardRefusedAs, "As over", r.guardRefusedS, "s",
          (r.flags & live::kRawCurrentRefused) ? "(CURRENT_REFUSED set)" : "");
      LOG("  conversions since boot: accept", c[0], "pos-rail", c[1], "neg-rail", c[2],
          "charge-implausible", c[3], "blanked", c[4]);
      LOG("  self-current subtracted", r.selfCurrentA * 1000.0f, "mA (0 = not measured or not shown to bypass the shunt)");
    }
    socstore::printStatus(Store.epochNow());
    return;
  }

  // log | log csv [rows] | log every <seconds> | log clear
  if (is(line, "log")) {
    if (!arg) { Store.printStatus(); return; }
    char *val = strchr(arg, ' ');
    if (val) { *val = '\0'; ++val; while (*val == ' ') ++val; }
    if (is(arg, "csv"))   { Store.printCsv(val ? (uint32_t)atol(val) : 0); return; }
    if (is(arg, "clear")) { Store.clearLog(); return; }
    if (is(arg, "every") && val) { Store.setLogInterval((uint16_t)atoi(val)); return; }
    LOG("usage: log | log csv [rows] | log every <seconds> | log clear");
    return;
  }

  // crash | crash erase
  if (is(line, "crash")) {
    if (!arg) {
      // The report setup() printed at boot - reset reason by name, every flag
      // decoded, each phase by name, the ms stamps, the core-dump summary and
      // whether it is stale, then the esptool/esp-coredump procedure. It
      // scrolls off a bench terminal before anyone reads it; this brings it
      // back without a reboot (CrashReport.h).
      LOG.section("Crash report");
      crash::printReport();
      return;
    }
    if (is(arg, "erase")) {
      // ⚠️ CONSOLE ONLY, NEVER BEHIND A BLE OPCODE. The dump is the evidence
      // of the last death and the GATT server is unauthenticated; the only
      // way to erase it is a cable and this word. The remote console (0.36.0)
      // refuses it before dispatch() sees it (rcon::kConsoleOnly). Pull it first (`crash`
      // prints how). Idempotent: with no image on the partition the IDF
      // call fails and says so.
      crash::eraseCoredump();
      return;
    }
    LOG("usage: crash | crash erase");
    return;
  }

  if (is(line, "faults")) {
    LOG("Fault mask:", Hex(Fault.mask()),
        " TempSense:", Fault.raised(FaultId::TempSense),
        " Ble:", Fault.raised(FaultId::Ble),
        " Adc:", Fault.raised(FaultId::Adc),
        " CurrentSign:", Fault.raised(FaultId::CurrentSign));
    return;
  }

  LOG("unknown command:", line, "- type 'help'");
}

void ConsoleClass::help() const {
  LOG(kRule);
  LOG("read           volts / amps / temperature, one shot");
  LOG("window         clear the min/max/mean `read` reports from");
  LOG("adc            ADS131M02 register dump");
  LOG("crc [on|off]   frame-CRC status and counters");
  LOG("raw            dump one SPI frame verbatim, 12 bytes");
  LOG("clkin [off]    start/stop CLKIN - prove the clock with a DMM");
  LOG("selftest       is the ADC alive? which net is broken? START HERE");
  LOG("bridge         hunt solder bridges on U2 pins 12-17, and DOUT<->DIN");
  LOG("bitbang        clock one frame by hand, bypassing the SPI peripheral");
  LOG("probe          hold each SPI net high/low so you can meter it (48 s)");
  LOG("temp           P3T1755 status block, read counters, stuck-reading detector");
  LOG("temp conf      decode its Conf register - SD=1 means it has stopped converting");
  LOG("temp reinit    rewrite the power-on Conf (0x28: converting, 55 ms) and read it back");
  LOG("zero           re-zero current (no current flowing!) - saved to NVS");
  LOG("zero force     same, but stores an offset outside the normal band, or one with no usable");
  LOG("               board temperature (unstamped, flagged ZERO_FORCED) - bench only");
  LOG("zero measure   print the offset (n frames, default 1024) - stores NOTHING");
  LOG("zero auto      zero+tempco from rest | diag: starter/charging");
  LOG("cal            show calibration; 'cal volts <V>' trims the voltage gain,");
  LOG("               'cal shunt <ohms> [--ref]', 'cal itc <n>', 'cal temp <degC>', 'cal reset',");
  LOG("               'cal self <mA> [--bypass]' (P7; --bypass only after the path test)");
  LOG("sleep [s] [force] | last | calc | auto   deep sleep");
  LOG("standby | wake ADC low-power state - refused while the sampler runs");
  LOG("sampler stop   hand the ADC to the console (stops ALL measurement)");
  LOG("sampler start  give it back - only after a `sampler stop` typed here");
  LOG("  The sampler OWNS the ADC while it runs. adc/raw/selftest/bridge/");
  LOG("  bitbang/probe/zero/cal volts park it and resume it themselves;");
  LOG("  standby/wake refuse until `sampler stop`.");
  LOG("led r|g|b|off  one channel hard, or 'off' to hold it DARK for meter work");
  LOG("led auto       give the LED back to StatusLed (faults light up again)");
  LOG("mon on|off     pauses the background PRINTING (1 Hz status lines);");
  LOG("               measurement, temperature and logging to flash carry on");
  LOG("sampler | agg  live aggregates: Vmin/Vmax/Imin/Imax, charge, sample rate");
  LOG("crank          list stored cranks");
  LOG("crank csv      every stored crank as one CSV table (the report export)");
  LOG("crank dump <n> one crank's full waveform as CSV (n=0 is the newest)");
  LOG("crank floor [n] numbering floor, highest stored, next #; n RAISES it (never lowers)");
  LOG("ble            BLE name, service UUID and stream rate");
  LOG("wifi           the wifi16 uplink: state, last attempt, heap; 'wifi' lists its commands");
  LOG("store          LittleFS usage, cranks on flash, log rows");
  LOG("park           park sleep: tier, days parked, why not BLE-silent; 'park x' lists settings");
  LOG("soc            the counter's anchor (kind, age), guard refusals, saved state, gains_v1 backup");
  LOG("log csv        dump the slow log as CSV to paste into Excel");
  LOG("log every <s>  set the slow-log interval (0 = off)");
  LOG("scan           I2C bus scan");
  LOG("faults         current fault flags");
  LOG("crash          why the board last reset: reason, which task the watchdog");
  LOG("               found starved, the phase each task was in, the core dump's");
  LOG("               task/pc/cause, and how to decode the full dump over USB");
  LOG("crash erase    erase the core-dump image once it has been pulled (console only)");
  LOG(kRule);
}

// Drives one channel with a plain digitalWrite, at whatever the GPIO can
// deliver through the 270R ballast. That is the point: red forwards near 2.0 V
// and green/blue near 3.0-3.2 V, so from a 3.3 V pin red gets several mA while
// green and blue may get almost nothing. Run `led r`, `led g`, `led b` in turn
// and look - if green and blue are much dimmer than red, that is the ballast,
// not the firmware, and V2 needs to address it.
void ConsoleClass::doLed(const char *arg) {
  if (r_ == 0 && g_ == 0 && b_ == 0) { LOG("Console: LED pins not set"); return; }

  // 'off' means OFF. It used to release the pins back to StatusLed, which on a
  // board with a raised fault means the red channel immediately resumes
  // flashing - so the one command whose name promises darkness was the one that
  // guaranteed the opposite. That matters more than it sounds: a bright red
  // flash beside a 0.65 mm pin is the difference between reading a meter and
  // guessing at it, and this bring-up is nothing but meter readings.
  if (is(arg, "off") || is(arg, "dark")) {
    led_override_ = true;               // main() stops calling StatusLed.update()
    pinMode(r_, OUTPUT); pinMode(g_, OUTPUT); pinMode(b_, OUTPUT);
    digitalWrite(r_, LOW); digitalWrite(g_, LOW); digitalWrite(b_, LOW);
    LOG("LED dark and held dark - 'led auto' gives it back to StatusLed");
    return;
  }

  if (is(arg, "auto")) {
    led_override_ = false;
    LOG("LED released back to StatusLed (it will resume showing faults)");
    return;
  }

  uint8_t pin;
  if      (is(arg, "r") || is(arg, "red"))   pin = r_;
  else if (is(arg, "g") || is(arg, "green")) pin = g_;
  else if (is(arg, "b") || is(arg, "blue"))  pin = b_;
  else { LOG("usage: led r | led g | led b | led off | led auto"); return; }

  led_override_ = true;                 // main() stops calling StatusLed.update()
  pinMode(r_, OUTPUT); pinMode(g_, OUTPUT); pinMode(b_, OUTPUT);
  digitalWrite(r_, LOW); digitalWrite(g_, LOW); digitalWrite(b_, LOW);
  digitalWrite(pin, HIGH);
  LOG("LED channel", arg, "on GPIO", pin, "driven high - 'led off' to release");
}

void ConsoleClass::scanI2c() {
  LOG(kRule);
  LOG("I2C scan");
  uint8_t found = 0;
  for (uint8_t a = 0x08; a < 0x78; ++a) {
    Wire.beginTransmission(a);
    if (Wire.endTransmission() == 0) {
      LOG("  device at", Hex(a), a == 0x48 ? "(P3T1755, expected)" : "");
      ++found;
    }
  }
  if (found == 0)
    LOG("  nothing responded - check the 2.2k pull-ups (R18/R19) and 3V3");
  LOG(kRule);
}
