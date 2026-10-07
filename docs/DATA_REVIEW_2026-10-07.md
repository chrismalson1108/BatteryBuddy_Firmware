# Data-review firmware follow-up — 2026-10-07

## Scope and plan

Reviewed firmware main `6ffaf7d` (0.30.2), after `git pull`. This is a source
audit, not a fresh cloud-data query or a board test. The app fixes reported by
the coordinating task are outside this firmware-only review. No OTA, flash,
cloud write, calibration command, or release is performed here.

Plan: trace the loss counter, SoH admission and restart/storage paths; change
behavior only if a cause is demonstrated. Otherwise preserve the quality gate
and correct the diagnostic instructions, with a safe physical-zero checklist.
Check existing host vectors and storage simulation as adjacent coverage.

## What the source establishes

- **SAMPLES_LOST did not first appear in the 0.29 source.** `c518741` added
  the counter/flag and `8ffa60b` added pre-trigger accounting; both are already
  in released 0.28.0 merge `5f6b6f4` (and version commit `6b46d30`). The field
  report groups observed losses under 0.29.x, but that does not establish a
  new 0.29 sampling regression. Pre-field flags clear cannot prove complete
  captures; an actual 0.28 capture needs its own version/count evidence. The
  2026-10-02 report records flags 70 on #19/#20: waveform stored + valid
  temperature + samples lost.
- `Sampler.cpp::samplerTask` timestamps **successful finite sample reads**,
  not DRDY edges; rejected frames leave the preceding timestamp unchanged.
  `CrankRecord.h::lostConversions` returns 0 for gaps <=512 us, then
  `floor(dt_us/256)-1`. Thus this is a timing-derived estimate, not an ADC
  hardware conversion counter. Exactly one missing period can go uncounted
  at 512 us; the field count alone cannot distinguish scheduler/SPI latency
  from every possible cause of missing data. Do not loosen the threshold.
- Gaps are attributed before bucket closure, including the trigger sample;
  `PreLossRing` seeds the retained pre-trigger span and resets with that
  history. `finishCrank` saturates the stored count at 65535 and sets bit 6
  for a positive count. The gap ending at the oldest retained sample is
  conservatively included even if part lies outside the window.
- **The exact count is not transmitted in the 64-byte BLE crank summary.**
  `lib/Ble/src/BleWire.h` packs the flag but not `lost_samples`. No wire or
  flash layout change is proposed. The existing flash field is at offset 82
  of the unchanged 96-byte `CrankMeta`. Old records with zero in that field
  do not prove that loss was measured.
- **Correction to prior instructions: `crank list` does NOT print the count.**
  `Console.cpp` prints only the RAM list's sequence/minimum/peak/duration/Rint.
  Use `crank csv` (`SamplerClass::printCrankCsv`) for `samples_lost,lost_samples`,
  or `crank dump N` for the `! LOST` line. Index 0 means newest, not sequence 0.
  CSV enumerates the retained **waveform ring** (at most 12), not the longer
  summary ring, despite its console help saying every stored crank. After
  older waveforms are evicted, neither command guarantees their old counts
  are accessible; do not claim a missing CSV row means no crank occurred.
- F6 remains a **candidate, not a proven field cause**: BLE `servicePending`
  can write clock/commissioning/ack/durability NVS without the flash hold.
  `Clock::syncFromPhone` can persist drift/floor. In contrast to the old risk
  register, current `SocStore::poll` **does** honor `Store.flashHeld()`; its
  explicit `saveNow` path is separate. Arduino `attachInterrupt` plus an
  `IRAM_ATTR` ISR alone is not evidence of cache-off-safe acquisition. No
  timing-safe ISR or all-writers hold redesign is justified as a confirmed
  solution without capture evidence.

## SoH step: what can and cannot be attributed

`Estimate.h::kSohRejectCflags` includes SAMPLES_LOST; `main.cpp` returns before
normalising/smoothing rejected cranks. Current firmware uses
`100 * clamp((2.268/CCA)/R25, 0, 1)`, smoothing R25 0.25 new / 0.75 previous.
`test/soh_vectors.cpp` pins 5.163 mOhm at 625 CCA to approximately 70.3%, while
the legacy endpoint/CDR method saturates at 100%. A model/source change is
not evidence of overnight physical deterioration.

The firmware estimator is boot-local (`g_r0_smoothed = NAN`): boot evaluates
only the newest retained waveform metadata through the same gate; a rejected
newest crank leaves device SoH unavailable, not a valid zero. Do not equate
that boot-local value with the app's historical estimate. `Estimate.h` also
documents that cold-crank admission differs from the app; the comment above
`main.cpp::evaluateCrankForSoh` still incorrectly claims identical ordering.
No policy alignment or smoothing change is made here.

A specific observed SoH step needs the before/after values, timestamps,
firmware/app versions, display source (device telemetry versus app estimate),
rated CCA/chemistry and the admitted crank set. This source-only pass cannot
attribute that step or claim the app fixes repaired physical battery health.

## Exact live evidence still required

Have Luke capture the following while safely parked, not while driving. Use
a serial connection approved for the installed board/power arrangement;
opening a monitor may toggle reset lines, so record that intervention rather
than calling the resulting boot a spontaneous failure. Save evidence before
any update, erase, power cycle or recalibration. Do not run diagnostic SPI
commands or large dumps during a crank: they can perturb the acquisition.

1. Capture firmware/version, device identity, full boot report and `crash`;
   then `store`, `cal`, `read`, and `crank csv`. Capture the raw console output
   including timestamps and sequence numbers. For relevant retained events,
   also `crank dump 0`, `crank dump 1`, etc., matching each printed sequence.
   These are reads, **not** `crank clear`, `log clear`, `cal reset`, or
   `crash erase`. A busy BLE scratch-buffer message means retry after sync,
   not that the waveform is missing.
2. Loss investigation: capture quiet baseline counters, then one normal
   start with phone disconnected, and a separate normal start with phone
   connected/syncing, without forcing repeated starts solely for testing.
   Record exact start/sync/reset times and serial output continuously; run
   summary commands only after capture finishes. Compare `lost_samples`,
   duration, points, bucket width, temperature, CRC/drop counters and crash
   breadcrumbs. `read`'s dropped count measures failed/nonfinite reads, not
   all missed DRDY conversions, so zero there does not clear SAMPLES_LOST.
   If source remains ambiguous, correlate DRDY/CS/CLKIN with a logic analyzer
   and identified flash operations; pure host arithmetic cannot reproduce
   ESP32 ISR starvation or establish its live duration.
3. **13 restarts:** the historical counter jump 424 -> 437 demonstrates 13
   boots, not 13 independently classified crashes. `SocStore::begin` advances
   that counter on every boot, including power cycles and installs. Obtain
   dated reset reasons, uptime, firmware/update history and the matching
   `crash` report/core dump. A current last-reset report does not reconstruct
   all 13 historical reasons. For a panic, preserve the existing coredump
   and symbolise with the exact release ELF as documented in `CLAUDE.md`;
   do not erase/reflash first. The proven pre-0.30 full-filesystem panic is
   separate and does not establish the cause of the disconnected boot burst.
4. **70-minute hole:** export retained board history with `log csv` only
   while parked and idle (large serial dumps are intrusive), plus `store`
   before/after a completed phone sync. Compare actual `epoch_s`, not the
   CSV `seconds` column (row index times current interval), to phone-local
   and cloud history for the original window. Board present/phone absent
   points to transfer; phone present/cloud absent points to upload; board
   absent needs retention, boot, clock and write-failure evidence. The
   finite 10,000-row ring may already have overwritten the old window, so
   absence now cannot prove it was never recorded. Historical FD4 remains
   unresolved unless an archived export or the actual missing rows survive.

## Luke's current-zero procedure — PHYSICAL WORK STILL OPEN

Engine-off/vehicle-asleep is **not zero current**: parasitic current may be
smaller than the 4000-count acceptance band and be silently calibrated away.
The bench board's previously documented zero does not calibrate Lukesmobile.

1. Park safely, engine and ignition off, chargers/accessories disconnected;
   follow the vehicle's battery service procedure. A person competent with
   high-current battery wiring must identify the installed shunt and its
   battery-side versus vehicle-side connections. Never disconnect a battery
   cable with the engine running. Stop if the wiring/power paths are unclear.
2. With the installation made safe according to that service procedure,
   **physically isolate the vehicle/load-side cable from the shunt/busbar**
   and secure/insulate it against accidental reconnection or shorting. Check
   for auxiliary loads, chargers, and alternate ground/power paths. Do not
   bridge the shunt with a tool or ammeter, and do not remove Kelvin sense
   leads as a substitute for disconnecting the load. Keep the sense pair
   attached to the unloaded shunt.
3. The measurement board must be powered through a verified safe arrangement
   that creates **no current through that shunt**, with its required reference
   intact. Do not improvise USB-plus-vehicle power or a ground bypass; get
   the actual installation checked if isolation removes its power. A powered
   board with an unloaded shunt is required, not merely a near-zero app value.
4. Let readings and board temperature stabilise. Save `cal` and `read` before
   changing anything, then issue normal serial `zero` once. It parks/resumes
   the sampler and averages 256 frames. Save the measured counts, temperature
   and success/refusal messages. Require successful persistence and a usable
   temperature; never infer success merely because the command returned.
5. If refused, stop and inspect the isolation, sensor and offset. **Do not
   use `zero force` on the installed car** or widen the guard. Force is a
   separate bench-only diagnostic, not a fix for this field task. Verify
   repeated unloaded readings fluctuate around zero, retain the residual
   values/temperature, and later verify the stored zero survives a planned
   safe restart. Do not demand exactly 0.000 A from a noisy sensor.
6. Restore/secure the cabling per the vehicle/shunt hardware instructions
   before starting the vehicle. Verify discharge/charge polarity and compare
   a known steady load with an independent suitable meter. Zero removes
   offset; it does **not** calibrate shunt resistance/gain, prove temperature
   drift compensation, or validate past current/Ah data. Do not change
   `cal shunt` just to make CCA or parasitic current look plausible.

Closure needs Luke's before/after evidence, accepted persistent offset and
temperature, verified isolation and restored safe wiring. No physical zero
was performed or declared fixed by this audit.
