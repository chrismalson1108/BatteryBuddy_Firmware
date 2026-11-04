# Device LED states and push notifications

> **STATUS: scoped/designed, not implemented.** No firmware or app code was changed.
> Written 2026-10-27 (overnight job 20261027-231714-ed7a) against firmware `main` 97143b7
> (0.39.0) and app `origin/main` 10e0ad8. Chris's request #12.

## TL;DR

- **The LED today:** three states. `StatusLed::read()` returns Fault if
  `Fault.any()`, else Connected if a phone is connected, else Nominal. All four
  FaultIds (`TempSense`, `Ble`, `Adc`, `CurrentSign`) collapse into **the same fast red
  blink**, so a temperature-sensor failure and a dead ADC look identical.
- **The proposal:**
  - **Colour says the class, blink count says which.**
  - TempSense is removed from the LED's fault set entirely, so **the LED stays green
    for a temperature-sensor failure**, per Chris's exception. The app still notifies
    about it.
  - Firmware cost is small: `StatusLed.cpp` plus one mask, no new hardware, and the
    LED driver already has 8 colours and `blinkTimes`.
- **The phone cannot see most FaultIds today.**
  - `Fault.mask()` is **not on the wire**. Status is full, Telemetry's flag byte is
    full, and Config's last spare bytes went in 0.34.0.
  - The app infers TempSense (RawState `TEMP_STUCK`, or Telemetry temperature
    `INT16_MIN`) and an ADC failure (`INT32_MIN` volts / amps), but **not
    `CurrentSign`**, and nothing below.
  - The design adds the fault mask as **2 bytes appended to RawState**, which the
    app's decoder already accepts at several lengths.
- **Push notifications do not exist.** Corrections to the earlier audit:
  - `expo-notifications` **is installed** (package.json `~57.0.13`) but **imported by
    nothing**.
  - `push_tokens` exists (init migration) and is empty.
  - `alerts.notified_at` exists and is always NULL. `markAlertNotified` has no
    callers.
  - **There is no `alert_deliveries` table** in `supabase/migrations/`. It appears
    only in docs.
  - There is no push sender and no server-side evaluator.
  - Alerts are computed on the phone, inside a BLE sync (`runAlertPass`).
- **Honest scope:** this is a real multi-day job.
  - **Local** notifications raised by the phone at sync time are ~2-3 days of app
    work plus a native build.
  - **Remote** push (APNs / FCM through Expo push, triggered server-side) is
    **~1.5-3 weeks** across app, Supabase and Apple account setup.
  - It is only truly useful for **wifi16 boards**, whose `device-ingest` edge
    function is the one place the cloud hears from a device without a phone.

---

## 1. What exists today

### Firmware

- **`lib/Fault/src/Fault.h`:** `enum class FaultId { TempSense, Ble, Adc, CurrentSign,
  Count }`, an atomic bit set, `Fault.any()`, `Fault.mask()`, and `faultName()` for
  the console.
- **Who raises what:**
  - `TempSense`: `TempSense.cpp:185, 480`, when the sensor is offline OR the reading
    is held stuck.
  - `Adc`: `AdcSense.cpp:456, 1021-1042`, offline, or poll() saw a stale or rejected
    frame.
  - `Ble`: `Ble.cpp:1225`, the stack failed to start; cleared at 1356.
  - `CurrentSign`: `Sampler.cpp:302`, three cranks in a row rejected as charge
    > 300 A; latched.
- **`src/StatusLed.cpp`:**

  | State | Cue on entry | Steady |
  |---|---|---|
  | Fault | red x3 at 100 ms | red blink, 120 ms half-period |
  | Connected | blue x2 | blue blink, 500 ms |
  | Nominal | green x1 | solid green |

- **`src/LEDInterface.h`:** `LedColor {Off, Red, Green, Blue, Yellow, Cyan, Magenta,
  White}`, with `solid()`, `blink()` and `blinkTimes()`. A common-cathode RGB LED,
  red on GPIO16.

### What the app can see of each fault today

| FaultId | On the wire? | How the app knows |
|---|---|---|
| TempSense | indirectly | RawState byte 2 bit 4 `kRawTempStuck` (stuck); Telemetry temp = `INT16_MIN` (offline or stuck). The app already raises **`temp_sensor_fault`** (`alerts.ts`, kinds `TEMP_FROZEN` / `TEMP_STUCK_REPORTED` / `TEMP_ABSENT`) |
| Adc | indirectly | Telemetry volts / amps = `INT32_MIN`. The app has `sensor_fault` |
| Ble | **no** (by definition: if BLE did not start, nothing reaches the phone) | only the LED, or the wifi16 uplink |
| CurrentSign | **no** | nothing. It is console-only (`Fault mask:` in `status`) |

### App and cloud

- **In-app alerts:** `src/domain/alerts.ts` evaluates `AlertKind`s on the phone:
  `soh_replace`, `soh_watch`, `soc_low`, `soc_critical`, `crank_weak`, `no_start`,
  `parasitic_drain`, `alternator_*`, `device_silent`, `battery_age`,
  `temperature_extreme`, `sensor_fault`, `device_unstable`, `rin_jump` and
  `temp_sensor_fault`.
- **Where they go:** they are stored in the `alerts` table and shown on the Alerts
  tab. **Nothing leaves the screen.**
- **The research doc:** `docs/research/fleet-cloud-notifications.md` (app repo) has
  the delivery capability matrix: local notification vs Expo push, and the iOS
  64-pending cap.
- **The project record:** `OPEN_WORK.md` already states "Push / local notifications
  are NOT implemented", and lists the four prerequisites for remote push. This design
  follows that list.

---

## 2. Proposed LED state table

### Principles

1. **Colour = class**, so it can be read at a glance in an engine bay:
   - red: the device cannot measure;
   - magenta: the measurement is suspect;
   - yellow: the battery or vehicle needs attention;
   - blue: a phone or link is active;
   - cyan: maintenance in progress;
   - green: OK.
2. **Blink count = which one.** Use the existing cue mechanism as a repeating code:
   N flashes, a 1.5 s gap, repeat. One flash = 1, so the codes are countable without
   a manual.
3. **Priority:** the highest row wins. A fault outranks "connected", so a phone
   connection never hides a broken ADC (today's rule, kept).
4. **TempSense never reaches the LED.** Chris's exception, 2026-10-27: the device
   shows green; the app notifies.
5. **It does not touch the wire.** The LED reads only `Fault` and device state.

### The table

| Prio | Condition (source) | Class | LED pattern | Device-visible? | App notification |
|---|---|---|---|---|---|
| 1 | `FaultId::Adc`: ADC offline or stale frames (`AdcSense`) | cannot measure | **red, 1 flash**, repeating | yes | "BatteryBuddy can't read voltage/current (ADC fault)": critical |
| 2 | **NEW `FaultId::Store`**: LittleFS failed to mount, or a crank save refused for space (`Store`; `kRawStoreHealth` / `savesRefused` already exist) | cannot record | **red, 2 flashes** | yes | "Crank recording is failing (storage)": warn |
| 3 | `FaultId::Ble`: BLE stack failed to start | cannot talk | **red, 3 flashes** | yes | wifi16 only (the uplink can say so); a BLE-only board cannot report it, so the LED is the only signal |
| 4 | `FaultId::CurrentSign`: 3 cranks in a row read as charge > 300 A | measurement suspect | **magenta, 1 flash** | yes | "Current sensor may be wired backwards": warn |
| 5 | **NEW `FaultId::ZeroUnverified`**: ZERO_FORCED set (`zero force` or BLE 0x1A / 0x1B), Config byte 28 bit 4 | measurement suspect | **magenta, 2 flashes** | yes | "Current zero was forced; charge figures may drift": info. The app already decodes the bit |
| 6 | **NEW `FaultId::CrashLoop`**: the last reset was PANIC / TASK_WDT / INT_WDT / BROWNOUT and N >= 3 such resets in 6 h (`CrashReport`; the app's `device_unstable` uses `UNSTABLE_BOOTS = 3`, 6 h) | device unstable | **magenta, 3 flashes** | yes | the existing `device_unstable` alert |
| 7 | Battery low while parked: rested V < 11.8 V, the threshold the uplink already uses (`WifiPolicy`) | battery attention | **yellow, 1 flash** | yes | the existing `soc_low` / `soc_critical` |
| 8 | Charging-system fault: ENGINE_RUNNING with no charge current (`CarState`'s dead-alternator case) | vehicle attention | **yellow, 2 flashes** | yes | the existing `alternator_low` / `alternator_fault` |
| 9 | OTA in progress (`Ota` state) | maintenance | **cyan, fast blink** (120 ms) | yes | none: the app is driving it |
| 10 | Phone connected (`BLE.isConnected()`) | link | **blue, slow blink** (500 ms): today's | yes | none |
| 11 | wifi16 uplink attempt in flight (`WifiLink`) | link | **blue, 2 quick flashes** per attempt | yes | none |
| 12 | `FaultId::TempSense`: offline or stuck | **suppressed** | **GREEN, solid: no device-visible error** | **no** (Chris's exception) | "Temperature sensor fault: health readings paused": warn (the existing `temp_sensor_fault`) |
| 13 | Nominal | OK | solid green | n/a | none |

**Notes on the rows:**

- **Rows 7-8 are battery and vehicle conditions, not device faults.** They should not
  enter `FaultRegistry` (whose meaning is "this module is broken"). The LED policy
  reads them from the same state the estimators publish. If Chris prefers the LED
  to show only *device* health, drop rows 7-8; the rest stands alone.
- **Row 12's consequence is invisible on the device.** A stuck or absent temperature
  makes the board refuse to zero (`calpol::zeroTempVerdict`) and withholds
  TEMP_VALID on cranks, so cranks get no SOH. That silence is why the app
  notification is mandatory for this row.
- **Lit time:** the LED is lit most of the time in every non-fault state, as today.
  Repeating flash codes are dark most of the time, so they slightly *reduce* LED
  current against solid green. It is a few mA either way, and only while
  something is wrong.

### Firmware changes (sketch, ~150 lines, no wire change for the LED itself)

```text
Fault.h         + FaultId::Store, ZeroUnverified, CrashLoop  (before Count; mask stays <= 16 bits)
                + constexpr uint32_t kLedSuppressed = bitOf(TempSense)   // Chris's exception
StatusLed.h/.cpp  State { Nominal, Connected, Uplink, Ota, BatteryLow, ChargeFault,
                         Suspect(n), Fault(n) }
                read(): picks the highest row; Fault.mask() & ~kLedSuppressed
                update(): a repeating code = blinkTimes(colour, n) then a 1.5 s Off gap,
                          re-armed when !LED.busy()   (LEDInterface needs an off-gap
                          primitive, or StatusLed times the gap itself)
Store.cpp       Fault.set(FaultId::Store, !mounted || savesRefused_ > 0)
Calib.cpp       Fault.set(FaultId::ZeroUnverified, zeroForced())
CrashReport     Fault.set(FaultId::CrashLoop, ...) at boot from the RTC-held reset history
```

- **A host-test hook:** keep the row-selection pure (`ledpolicy::pick(mask, connected,
  ota, ...) -> {colour, count, period}`) in a new pure header, so it is
  host-tested and gnu++11-checked like the rest. Add it to
  `scripts/run_host_tests.sh`'s pure-header list.
- **Flash:** a few hundred bytes. **The 4 MB build is 52 B under the C24 ceiling at
  0.39.0**, so this needs bytes found first on the 4 MB build. On wifi16 (63.8 %)
  there is no concern.

---

## 3. Making each fault visible to the app (wire)

The LED change needs no wire change. **Naming the specific error in a phone
notification does**, for `CurrentSign`, `Store`, `ZeroUnverified`, `CrashLoop` and (for
wifi16) `Ble`.

- **The proposal:** append `faultMask u16` (`Fault.mask()`, bit per `FaultId`) to
  **RawState**, growing it from 124 to 128 B.
  - Bytes 122-123 hold the CRC today. The fault mask would go at 122-123, two
    reserved bytes at 124-125, and the CRC moves to 126-127.
  - Spare bytes are exhausted, so this is the one case where the packet grows:
    - Status: bytes 0-39 all assigned.
    - Telemetry: flags full.
    - Config: last spare used by B3.6.
    - DeviceInfo: 16-29 hold the crash report.
    - RawState: 0-121 assigned.
- **The contract rules from CLAUDE.md:**
  - The app's `decodeRawState` already accepts several lengths. Add 128 and read the
    mask only when `len >= 128`, so an older board is "fault mask not reported", never
    "no faults".
  - Update `contract.ts`, `__tests__/contractVectors.test.ts` (new golden hex for
    128 B; the 124 B vector must stay byte-identical for older boards) and
    `test/wire_vectors.cpp`.
  - `UplinkPayload.h`'s `kRawBytes = 124` moves too, so the wifi16 uplink carries the
    mask to `device-ingest`. Update the edge function's length check in the same PR
    pair.
  - Pin the FaultId bit numbers in a test, as `commandOpcodes.test.ts` pins opcodes.
    A renumbered FaultId would rename every notification.
  - Bump `src/Version.h`: app-observable.

---

## 4. Push notifications: what would actually have to be built

The steps are listed in dependency order. The estimates are engineering days for one
developer who knows the codebase, and do not count review or Chris's flashing.

### Stage 1: local notifications from the phone (~2-3 days + a native build)

What it gives: when the app syncs over BLE (foreground, or background BLE where iOS
allows), an alert the phone raises becomes an OS notification.

1. Use the already-installed `expo-notifications`:
   - permission prompt UX;
   - an iOS notification category per severity;
   - an Android channel per severity.
2. In `runAlertPass`, for each **newly raised** alert (not re-raised):
   - schedule an immediate local notification;
   - call the existing `markAlertNotified`, which finally gets a caller;
   - dedupe on `(device_id, kind)` with `alerts.notified_at`, plus a per-kind cooldown
     (e.g. 12 h), so a flapping fault does not spam.
3. Notification text per kind, naming the specific error. `temp_sensor_fault`'s body
   says the device LED will stay green.
4. A settings screen: per-kind on/off, quiet hours.
5. A **native build**: `expo-notifications` moves the EAS fingerprint, so it cannot
   ride an OTA update (`OPEN_WORK.md`, native-build hygiene list). It needs a
   TestFlight build, which is bb-testflight's job and only on Chris's request.

**The limit:** this notifies only when the phone syncs. "Your battery is dying in the
garage while you are at work" is **not** delivered. That is what stage 2 is for.

### Stage 2: remote push (~1.5-3 weeks, plus Apple / Google account setup)

What it gives: a notification when the phone is not near the car. This is **only
meaningful for wifi16 boards.** A 4 MB board's data reaches the cloud only through a
phone that has just synced, and that phone already ran stage 1.

1. **Accounts and credentials (Chris):**
   - the paid Apple Developer Program (APNs key);
   - FCM for Android;
   - both stored in EAS and the Supabase secret store.
   - `OPEN_WORK.md` lists this as prerequisite 1.
2. **Token registration (app):** `getExpoPushTokenAsync` at sign-in, upserted into the
   existing `push_tokens` table, with RLS owner-scoped as in the init migration.
   Handle rotation and revocation.
3. **The server-side evaluator (Supabase):**
   - The evaluation today is TypeScript in `src/domain/alerts.ts`, running on the
     phone with the phone's own context.
   - Either **port a subset** to the `device-ingest` edge function (Deno):
     device faults from the new RawState fault mask, low SOC, `device_silent`; or
   - **share the module** between the app and the edge function, a bigger
     refactor that keeps one source of truth.
   - **Recommendation:** port only device-fault and low-battery kinds first, and pin
     them with the same fixtures the app's alert tests use.
4. **Delivery bookkeeping (Supabase migration):**
   - an `alert_deliveries` table, which **does not exist yet**:
     `(alert_id, token, channel, sent_at, receipt_id, status)`;
   - dedupe and cooldown rules shared with stage 1, so a phone that synced does not
     get the same alert twice (local + remote);
   - a **live migration: Chris's approval.**
5. **The sender:**
   - call the Expo push API from the edge function;
   - poll receipts, through a `pg_cron` job or a second function, and drop dead
     tokens (`DeviceNotRegistered`).
   - `ARCHITECTURE.md` decision A.2 (pg_cron, Expo push) "was never built"; this is
     building it.
6. **`device_silent` server-side:** a wifi16 board that stops posting for N x its
   interval is detectable **only** server-side (a scheduled check). It is the most
   valuable remote push and the one stage 1 can never give.
7. **Testing:** the push path needs a physical iOS device. The Simulator can't
   receive remote push from APNs in a way that proves delivery. Plan for Chris's
   phone plus a sandbox APNs environment.

### What this design deliberately does not do

- **No notification is sent directly from the ESP32.** It would mean APNs credentials
  on an unauthenticated device: the GATT server is open, and OTA can dump NVS.
- **No BLE-only background polling** to fake remote push. iOS background BLE is
  best-effort, as the research doc covers.

---

## 5. Order of work and what only Chris can verify

| # | Item | Repo | Size | Blocked on |
|---|---|---|---|---|
| 1 | LED policy (`ledpolicy::pick`, StatusLed) + TempSense suppression | firmware | 1-2 days | 4 MB flash bytes (52 B headroom at 0.39.0) |
| 2 | New FaultIds Store / ZeroUnverified / CrashLoop | firmware | 1 day | (1) |
| 3 | RawState 128 B with the fault mask + contract tests both sides + uplink length | firmware + app + edge fn | 2 days | wire review |
| 4 | Stage 1 local notifications | app | 2-3 days | native build (TestFlight, Chris) |
| 5 | Stage 2 remote push | app + Supabase | 1.5-3 weeks | Apple Developer Program, APNs / FCM keys, live migration approval (Chris) |

**Hardware verification (Chris):**

- Each LED code on the bench:
  - pull the P3T1755 off I2C: it must stay **green**;
  - hold the ADC in reset: red x1;
  - fill LittleFS on a bench board: red x2.
- A phone notification for each over a real sync.
