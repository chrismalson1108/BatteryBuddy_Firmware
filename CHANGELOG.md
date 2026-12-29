# Changelog

What changed in each firmware version, in plain words, from 0.48.0 on. The engineering detail of
every version back to 0.28 is in `CLAUDE.md` under "Current version".

**The notes a phone shows before an update are not read from this file.** The release workflow
publishes the message of the commit that lands on `main`, at most 2,000 characters of it
(`NOTES` in `.github/workflows/firmware-release.yml`), and the app prints that text on its
Firmware screen. When merging, put the version's "For the merge message" block into the merge
commit's message.

## 0.50.0 (with 0.49.0 and 0.48.0), 2026-12-28

On branch `feat/diagnostics`. **Not merged, not flashed, not measured on a board.** The three
versions were never released separately; they reach a board together as 0.50.0.

### For the merge message

```
0.50.0: deep sleep, automatic current zero, starter and charging diagnostics

Three changes in one update (0.48.0, 0.49.0 and 0.50.0).

Deep sleep, on by default. After 48 hours with no phone and the car unused, the monitor
sleeps and wakes for 5 seconds every minute. It wakes fully for a phone, a door, the key or a
10 mV change in battery voltage, and sleeps again after one quiet hour. Connecting to a
sleeping monitor can take up to a minute. A start during a sleep is not recorded.

Automatic current zero, on by default. After 6 hours of rest the monitor takes its current
zero, and its drift with temperature, from the car's own rest. It cannot tell the car's
standing draw from offset, so the parked reading becomes the draw above the car's usual. A
rest that draws about 60 mA more than that is reported, never absorbed.

Starter and charging diagnostics. Every start is checked for a solenoid that closes twice,
for dropouts in the cranking current and for cranking speed. Every drive reports charging
voltage (low under 13.4 V, high from 14.8 V, both adjusted for temperature), ripple
(250 mV), sag under load and how fast the charging current tapers. The limits are
provisional: they were set from four healthy starts and no faulty one.

The app's sleep changes must be released before this update.
```

### 0.50.0: starter, engine and charging diagnostics

- **Every start is analysed on the board** before it is saved (`src/CrankDiag.h`). It counts how
  often the solenoid closed: a second closure after more than 0.3 s is another turn of the key,
  one after less is a restrike. It counts dropouts, where the cranking current falls under 60 %
  of its surroundings and is back within 5 ms, and flags three or more. It measures cranking
  speed from the compression strokes, in strokes a minute.
- **Compression balance is judged only on a long crank.** It needs 8 strokes; a normal start has
  2 to 4 and is not judged.
- **Every drive is summarised** (`src/Ripple.h`, `src/ChargeDiag.h`): mean and highest charging
  voltage, the seconds under 13.4 V and at 14.8 V and 15.0 V or more, the median ripple in volts
  and amps, the current into the battery 10, 60 and 300 s after charging began, and sag (under
  13.0 V with more than 10 A leaving the battery for 10 s or more).
- **The verdicts follow the app's own field rules.** Low is 13.4 V less 18 mV per degC above 25,
  held for ten minutes. High is 14.8 V plus 18 mV per degC below 25, for one minute at a
  stretch. Ripple is flagged at a 250 mV median.
- **New for the app:** a read-only characteristic `b0a70010`, 110 bytes: the newest start, the
  drive in progress and the last finished one. Console command `diag`.
- **Nothing here writes flash.** The start's result uses 8 spare bytes of the crank record (the
  record stays 96 bytes and the capture revision stays 4); the last drive is kept through a
  reset in RTC memory.
- **Every limit is provisional**: set from four healthy starts on two cars and no faulty one.
  The faults in the tests are injected by hand.

### 0.49.0: the current zero from the car's own rest

- **On by default.** After 6 hours of calm rest the monitor takes its current zero from each
  10-minute window, stamped with the temperature (`src/AutoZero.h`).
- **One-sided on purpose.** A rest that reads higher than the zero is taken. One that reads
  lower by more than about 60 mA is a load: it is reported (`REST_LOAD`) and never absorbed.
- **The drift with temperature is fitted** inside each quiet run and applied once it is
  trusted.
- **The charge count is corrected**: what was counted during a known rest is taken back, and
  the car's standing draw is counted instead.
- **The standing draw is not known** until someone types it in: `zero auto draw <mA>`, from a
  clamp meter. Until then the count reads high by it (1.9 % a day of 50 Ah at 40 mA), and the
  parked reading means "draw above the car's usual".
- Console `zero auto [on|off|tempco on|off|draw <mA>|restore|forget]`. Four Config bits that
  were spare: `ZERO_AUTO`, `ITC_AUTO`, `AUTO_ZERO_ON`, `REST_LOAD`. No size change.

### 0.48.0: deep sleep

- **On by default.** After 48 hours with no phone and no change in the car's state, the monitor
  deep-sleeps and wakes every 60 s for 5 s in all: it averages the battery voltage for half a
  second, then advertises.
- **It stays awake** for a phone, a 10 mV change since the last wake (up or down), 0.5 A,
  13.2 V, or no reading. After a wake it sleeps again after one quiet hour. A phone or a door
  starts that hour again. Using the car (key, start, engine, charger) brings back the 48 hours.
- **Every wake is timed; nothing wakes it early.** A phone or a change is seen up to 60 s late,
  and a start between two wakes is not recorded.
- **New for the app:** characteristic `b0a7000f` (26 bytes, read), commands SetSleepConfig
  `0x1D` and SleepNow `0x1E`, and 8 bytes in the scan response during a timed wake. Console
  `sleep ...`.
- **The app has to change first.** Today's app gives up connecting after 12 s and reads each
  wake as a restart: `docs/APP_SLEEP_INTEGRATION.md`.

### Also on the branch, with no change to what the firmware does

- **Guides for the app:** `docs/APP_HANDOFF.md` is the index of `APP_SLEEP_INTEGRATION.md`,
  `AUTO_ZERO.md` and `APP_DIAGNOSTICS_INTEGRATION.md`. A first part is on the app repository's
  branch `feat/monitor-0.50`.
- **Flash measured:** the image is 1,500,080 B, 95.4 % of the 1.5 MiB slot, with 72,784 B left;
  static RAM 93,508 B. Bluetooth is 52 % of the image, and 288 KB of that is Classic Bluetooth
  and BLE Mesh code nothing calls. Built with WiFi the image is 2,093,568 B. `CLAUDE.md`, flash
  budget.
- **A partition table planned for when WiFi comes back** (two 4 MiB app slots, 2 MiB of
  storage): written down, not built.
- **`platformio.ini` reads `~/.pio-batterybuddy.ini` when it exists**, so a computer that builds
  other PlatformIO projects can give this one its own packages folder. Without the file nothing
  changes.

### Checked, and not checked

- Passed: 51 host suites, 48 gnu++11 header checks, 7 script tests, the storage harness
  (2,311 checks), the reboot harness (70 power cuts) and the ESP32 build.
- Simulated only: the sleep rules, the zero on board 733a's measured law, and the diagnostics
  on four real stored starts with faults injected by hand.
- Not done: anything on a board or a phone. The bench checks are `docs/SLEEP_BACKBONE.md`
  section 2, `docs/AUTO_ZERO.md` section 7 and `docs/DIAGNOSTICS.md` section 4.
