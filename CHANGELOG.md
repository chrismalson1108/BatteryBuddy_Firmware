# Changelog

What changed in each firmware version, in plain words, from 0.48.0 on. The engineering detail of
every version back to 0.28 is in `CLAUDE.md` under "Current version".

**The notes a phone shows before an update are not read from this file.** The release workflow
publishes the message of the commit that lands on `main`, at most 2,000 characters of it
(`NOTES` in `.github/workflows/firmware-release.yml`), and the app prints that text on its
Firmware screen. When merging, put the version's "For the merge message" block into the merge
commit's message.

## 0.50.0 (with 0.49.0 and 0.48.0), 2026-12-28, reviewed 2026-12-30

Pushed to `main` on 2027-01-01 from branch `feat/diagnostics`, on Luke's instruction, with no pull request. **It had not been flashed or measured on a board**: the bench checks in the three guides were not done first, and the app's sleep and automatic-zero handling was not released first. The three
versions were never released separately; they reach a board together as 0.50.0.

Six reviews on 2026-12-30 and 31 found twenty-four faults in the branch, one of which
meant automatic zero could not have worked on a board at all, and ten more in the fixes
themselves. They are fixed, and listed under "Found in review" below. ⚠️ The sixth review
still found five things, so there are very likely more: this is not ready for a car
without time on a bench board.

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
rest that draws about 60 mA more than that is reported, never absorbed. A battery on a
charger is not taken for a rest.

Starter and charging diagnostics. Every start is checked for a solenoid that closes twice,
for dropouts in the cranking current and for cranking speed. Every drive reports charging
voltage (low under 13.4 V, high from 14.8 V, both adjusted for temperature), ripple
(250 mV), sag under load and how fast the charging current tapers. Charging with no engine
start seen, such as a battery charger, is measured and not judged. The limits are
provisional: they were set from four healthy starts and no faulty one.

The app's sleep and automatic-zero changes must be released before this update.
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

### Found in review before merging, and fixed (2026-12-30)

None of these had run on a board. Each has tests now.

| what was wrong | what it would have done | now |
|---|---|---|
| **Automatic zero asked for a positive current scale.** On every board built it is negative: the sense leads are the other way round and the sign is turned over in code. | No reading was ever usable, so no zero was ever taken. The feature did nothing, while reporting that it was on. Its tests used a positive scale. | The rules take either sign. Every scenario is tested with both. |
| **A rest that read higher than the zero was always taken.** | A battery maintainer holding the battery under 13.2 V was taken into the zero. Unplugged, the rest read low and was called a load for good. | At 13.0 V or more there is no first zero and no step up. |
| **An automatic zero re-dated the calibration.** | The app already released reads that date as the latest the voltage calibration can have changed, so every resting reading would have been treated as uncalibrated. On an unsynced clock it wrote "never" over the date of a calibration done by hand. | The date is the last calibration by hand. Automatic changes do not touch it. |
| **The parked-drain warning lived in memory only.** | It was lost at the first sleep wake and never set again in that park. | Kept through a reset and a sleep. |
| **A battery charger counted as a drive.** | An hour on a maintainer at 13.3 V raised "charging voltage low", a weak-alternator warning for a car that was never started. | Charging with no start seen is measured and never judged. |
| **A sleep that the car's use ended lost the state of charge.** | Parked three days, door opened: the board had no state of charge for the whole drive after. 0.47.0 showed one. | The figure goes down with the board and comes back at the next wake. |
| **Each wake forgot that the clock had been set.** | A start after a long park, the best-rested there is, was never marked as rested 8 hours; anchors and readings went unstamped. | The last sync is carried through a deep sleep. Drift is never learned from one. |
| **The sleep check read flash on every loop pass.** | About 40 flash reads a second beside the sampler, the kind of stall that loses conversions during a start. | Answered from memory. |
| **The clock's floor was saved on every wake.** | 1,440 flash writes a day while asleep, ten times an awake board's. | Every 10 minutes, as when awake. |
| **The wake's current reading ignored temperature.** | With a tempco in use and the board 40 degC from its zero's temperature, the reading sat at the 0.5 A that ends a sleep: an hour awake for every minute asleep. | Corrected for the temperature before it is judged. |
| **A charger's windows fed the tempco fit.** | A maintainer's current, which follows temperature too, could pass for the board's drift. | No fit point from a battery held at 13.0 V or more. |
| **Changing the typed-in standing draw read as current.** | `zero auto draw 440` corrected to `40` was 400 mA of "drain" at every rest from then on: reported, never cleared, and counted. | A rest is judged with the draw its zero was stored with. The new figure is written in at the next known rest. |
| **A drive that the next start closed was not kept.** | After a reset or a sleep, "the last drive" could be the one before it. | Kept, as a drive that ends by itself is. |
| **`zero auto restore` ignored a later `cal temp`.** | The restored zero's temperature stamp was on the old offset, so its drift correction was off by the tempco times the change. | The stamp is moved by the change, as the live one is. |
| **A phone's time correction was undone at the next wake.** | While asleep the board keeps time on a less accurate oscillator. If it ran fast, the saved "floor" time was ahead; the phone set the clock back; the next wake stepped it forward again, stamped its rows in the future and called the clock never set. | A saved time that the last sync overtook is not used again until real time has passed it. |
| **Log rows written during a sleep had no state of charge.** | A board asleep for days left a hole in the app's charge history. | The first row of every boot carries the figure. |
| **At known rest, everything the count had counted was taken back.** | A module that wakes and draws 3 A for 20 s every ten minutes was erased from the count: 2.4 Ah a day the battery lost and the count never saw. | Only the steady baseline is taken back. A real load stays counted. |
| **...including charge the count never held.** | A never-zeroed board reading +0.2 A at rest, anchored at 100 %: pinned at 100 for six hours, then 97.8 % at the first known rest, with nothing having left the battery. | What the 0-100 % limit had already discarded is not taken back. |
| **The parked-draw sums started again at every wake.** | A phone that woke a board six days into a park read "parked 5 seconds" and the mean of those seconds as the car's parked draw. | The sums go down with the board and come back, so they stay the whole park's. |
| **A start that browned the board out did not restart the 48 hours.** | The key resets the "nothing has happened" clock, but that reset is written to flash only after the crank. A weak battery that reset the board on the crank left the old 72 hours in place: back up, one quiet hour, asleep, and the jump start missed. | The reset is kept through that restart, and any loss of power counts as the car being used. |
| **A parked car's saved state of charge went stale.** | With the automatic zero the count stands still at rest, and a figure that has not moved was not saved again. After 12 hours any restart - this board restarts at about every sync on some phones - threw the state of charge away. | An unchanged figure is stamped again every 3 hours. |
| **A start's analysis sat on the sampler's small stack through the save.** | About 100 bytes less headroom at the deepest point of a 4 KB stack; an overrun there is a crash at every start. Never measured. | The result is static. |
| **The quiet hour ended five minutes before the 65-minute resting reading.** | A door or a voltage step ends a sleep and begins the car's rest again. The reading is measured over minutes 5 to 65 of a rest, in memory, so it was never taken after such a wake; the next reading was the 12-hour one. | While the rest is younger than 67 minutes the board waits for the reading: at most 7 minutes more. A phone visit still gets the plain hour. |
| **A charger's session replaced the last drive.** | There is one slot for the last finished drive, and a phone usually reads it at its next visit. A night on a maintainer, a sunny day on a solar panel or a start the board slept through finished in between, and the drive with the verdict was gone unread. | A drive the board could judge is kept until the next one it can judge. |

**The fixes were reviewed too, and ten of them were wrong or incomplete the first time**
(the ten rows above this were found only on the third, fourth and sixth passes):

- The carried clock sync could apply the drift correction twice after the clock was stepped
  to its saved floor. The sync is now taken back before that comparison, so nothing is
  stepped; a simulation of six hours of wakes shows the clock moving 60 s a wake.
- A refused time-set after a wake let the next good one learn the sleep's clock error as
  drift. Only an accepted sync clears the mark now.
- The carried state of charge started its 12-hour limit again in every sleep cycle, so a
  board that could not re-anchor would have shown an old figure for days. It now ages by
  its total time asleep.
- With the charger rule, a restart in the middle of a drive left the rest of the drive
  with no start, and so never judged. This board restarts, on some phones at about every
  sync. The open drive's start is now kept through a restart.
- The carried state of charge could be refused for age and the same figure still come back
  from flash, because a full wake saves it afresh. On a sleep wake the carried figure now
  decides alone.
- A board parked over 30 days since its last phone sync dropped that sync at the next wake.
  It is kept: at that age the drift correction is off, so nothing can be applied twice.
- Keeping the phone's time correction meant the saved state of charge could be stamped in
  the future: saved on a clock that had run fast, seconds before the phone set it back. A
  restart in the next minutes (an update's own, or the reset some phones cause at a sync)
  threw the figure away. The figure is now stamped again as soon as the clock steps.
- The same with a clock that had run slow: the step forward read as hours of age. Found
  one pass later, in the fix for the line above. A step either way is now seen.
- A state of charge that a sleep cycle had refused as too old came back after an ordinary
  restart, because its time asleep was kept in memory only. That time now stays with the
  figure: the charge tracker holds it and it is saved with the figure.
- A drive resumed after a restart was reported as the whole drive. Its charge acceptance
  counted from the restart (4 A "after 10 s" for a battery that took 40 A twenty minutes
  earlier), and "not charging" could not see the charging before the restart. Such a
  drive is now marked partial, gives no acceptance figures and is never called "not
  charging".

**Two rules the reviews questioned are kept, and now written down:**

- **A zero by hand with no temperature stamp is replaced, not followed.** The guide said a
  hand zero is the starting point. That holds only for one stored with a temperature.
  Without it the board cannot tell that zero's drift from a load, so it treats the board
  as never zeroed, and a drain inside the offset band at the first known rest becomes
  zero. The board logs it and keeps the hand zero for `zero auto restore`. ⚠️ This is a
  choice with a cost either way: `docs/AUTO_ZERO.md`, section 3.
- **With no board temperature a drive is judged on the bare 13.4 V and 14.8 V lines**, as
  the app's own rule does. A hot drive at 13.35 V is then called low while the sensor is
  stuck.

**Also new, as an accepted risk:** a time set by any phone in range now lasts through a
sleep, where before the next wake undid it. `CLAUDE.md`, "Known, accepted risk".

**What the app must do changed with them:** `docs/APP_HANDOFF.md` lists the seven points.
The largest: the app released today takes an automatic zero for one made by hand, so it
needs its automatic-zero handling released before this firmware, not only its sleep
handling. New on the wire from the reviews: drive flags bit 5, PARTIAL.

### Also on the branch, with no change to what the firmware does

- **Guides for the app:** `docs/APP_HANDOFF.md` is the index of `APP_SLEEP_INTEGRATION.md`,
  `AUTO_ZERO.md` and `APP_DIAGNOSTICS_INTEGRATION.md`. A first part is on the app repository's
  branch `feat/monitor-0.50`.
- **Flash measured:** with the reviews' fixes the image is 1,508,048 B, 95.9 % of the 1.5 MiB
  slot, with 64,816 B left; static RAM 94,028 B (8,112 B and 520 B more than before them, built
  from the same folder). Bluetooth is 52 % of the image, and 288 KB of that is Classic
  Bluetooth and BLE Mesh code nothing calls. Built with WiFi the image was 2,093,568 B before
  the fixes. `CLAUDE.md`, flash budget.
- **A partition table planned for when WiFi comes back** (two 4 MiB app slots, 2 MiB of
  storage): written down, not built.
- **`platformio.ini` reads `~/.pio-batterybuddy.ini` when it exists**, so a computer that builds
  other PlatformIO projects can give this one its own packages folder. Without the file nothing
  changes.

### Checked, and not checked

- Passed, after all six rounds of fixes: 51 host suites, 48 gnu++11 header checks, 7 script
  tests, the storage harness (2,311 checks), the reboot harness (70 power cuts) and a clean
  ESP32 build with no warnings.
- ⚠️ The sixth round's fixes have not been reviewed by anyone but their author, and the
  reviews found 10, 7, 5, 5, 4 and 5 things in turn. The fifth looked only at the fixes.
- Simulated only: the sleep rules, the zero on board 733a's measured law with the scale of
  either sign, and the diagnostics on four real stored starts with faults injected by hand.
- The fixes in files that only run on a board (the clock, the zero's store, the sleep probe,
  the OTA counter) are pinned by tests that read their source. That shows they are wired as
  meant, not that they work. The state-of-charge store is the exception: its fixes run
  against the real `SocStore.cpp` in the reboot harness.
- Not done: anything on a board or a phone, and CI (it runs when the pull request is
  opened). The bench checks are `docs/SLEEP_BACKBONE.md` section 2, `docs/AUTO_ZERO.md`
  section 7 and `docs/DIAGNOSTICS.md` section 4; the reviews added steps 10 to 15 to the
  first, 7 and 8 to the second and 7 to the third.
