# App hand-off: what firmware 0.48.0 to 0.50.0 needs from the app

For whoever updates the app (`chrismalson1108/BatteryBuddy`), and for an AI coding
assistant working in that repository. This page is the index. Each change has its own
guide with byte layouts, test bytes and finished TypeScript.

**None of this firmware has run on a monitor yet.** The app code in the guides was
type-checked against app `main` at 0bb5f87 and run against the firmware's own test bytes.

**The firmware was reviewed before merging (2026-12-30 and 31), and the reviews changed seven
things the app must know.** They are in the guides; in short:

1. **An automatic zero does not move the calibration date** (Config bytes 24-27). The app
   released today reads that date as the latest the voltage calibration can have changed,
   and treats a change of zero temperature as a new zero by hand. Both rules need to know
   ZERO_AUTO: `docs/AUTO_ZERO.md`, section 5.
2. **Charging with no engine start seen is never judged** (a drive block whose crank seq is
   0). A battery charger on a parked car looks like an alternator to the monitor:
   `docs/APP_DIAGNOSTICS_INTEGRATION.md`, section 5.2.
3. **The state of charge comes back after a sleep** as a restored figure, also when a door
   or the key ended the sleep: `docs/APP_SLEEP_INTEGRATION.md`, section 7.2.
4. **TIME_SYNCED and the parked-drain bit REST_LOAD survive a sleep:** sleep guide 7.3,
   auto zero guide 5.
5. **The park figures go on through a sleep** (RawState bytes 104-115) and cover only the
   time the monitor was awake, so `parkSeconds` is not the length of the park; and every
   log row carries the state of charge, the one row each timed wake writes included:
   sleep guide 7.3.
6. **A drive the monitor restarted in is marked PARTIAL** (drive flags bit 5, `0x20`). It
   keeps its start and is judged, but its charge acceptance reads as not measured and it
   is never "not charging": diagnostics guide 3.2 and 5.2. The decoder, `drivePartial()`
   and the report on `feat/monitor-0.50` already handle it.
7. **"The last finished drive" is the last one the monitor could judge**, while it has one.
   A battery charger's session that ends afterwards does not replace it, so a verdict
   waits for the phone's next visit: diagnostics guide 5.2. And after a door or a voltage
   step the monitor may take up to 67 minutes, not 60, to sleep again, because it waits for
   its 65-minute resting reading (sleep guide, hold 5); the seconds it reports are right
   either way.

**A first part is already on a branch in the app repository:** `feat/monitor-0.50`. It has
the wire additions, the four finished modules and their tests, and nothing a user can see
yet. Its `docs/firmware-0.50/README.md` lists what is done and what is left. Start from
that branch, not from `main`.

## The three changes

| firmware | what it adds | guide | does an older app break? |
|---|---|---|---|
| 0.48.0 | Deep sleep for a parked monitor. It is unreachable for 55 s of every minute while asleep. | `docs/APP_SLEEP_INTEGRATION.md` | **Yes.** It gives up connecting after 12 s and reports sleep wakes as "keeps restarting". |
| 0.49.0 | The current zero and its temperature drift, taken automatically from 6 hours of rest. | `docs/AUTO_ZERO.md`, section 5 | **It misreads it.** It takes an automatic zero for one made by hand, so it trusts the count after it more than it should (by the car's standing draw), and "parked draw" changes meaning. |
| 0.50.0 | Starter, engine and charging diagnostics. | `docs/APP_DIAGNOSTICS_INTEGRATION.md` | No. An older app ignores it. |

**Release order:** the app's sleep changes and its handling of ZERO_AUTO (auto zero guide,
section 5) should reach phones before any monitor takes 0.48.0 or later, because sleep and
auto zero are both on by default. The diagnostics can follow at any time.

## Everything new on the wire, in one place

| what | where | size | guide section |
|---|---|---|---|
| Sleep state | new characteristic `b0a7000f`, read | 26 bytes | sleep 4.1 |
| SetSleepConfig, SleepNow | commands `0x1D`, `0x1E` on the existing command characteristic | 7 bytes, none | sleep 4.2 |
| "Asleep" mark | manufacturer data in the scan response, during a timed wake only | 8 bytes | sleep 4.3 |
| ZERO_AUTO, ITC_AUTO | Config byte 28, bits 6 and 7 | spare bits | auto zero 5 |
| AUTO_ZERO_ON, REST_LOAD | Config byte 30, bits 3 and 4 | spare bits | auto zero 5 |
| Diagnostics | new characteristic `b0a70010`, read | 110 bytes | diagnostics 3 |

No existing frame changes size, and no existing byte moves. Detect each new characteristic
by its presence, never by the version number.

## Test bytes

| what | bytes |
|---|---|
| Sleep state | `0102010130003c00050a100e0000201c000088000000050074e8` |
| SetSleepConfig, defaults | `1d070130003c00050a2e78` |
| SleepNow | `1e00733d` |
| "Asleep" mark | `ffffb501033c0005` |
| Diagnostics | section 3.3 of the diagnostics guide (two frames of 110 bytes; the second has a PARTIAL drive) |

## New alert kinds

`parasitic_drain` is retired in `alertKinds.ts` and must stay retired. Use new ids.

| kind | from | severity |
|---|---|---|
| `starter_restrike` | a start: the starter circuit opened and closed again | warn |
| `starter_dropout` | a start: the starter's current dropped out | warn |
| `compression_uneven` | a start: one compression stroke was weak | warn |
| `alternator_ripple` | a drive: ripple 250 mV or more | warn |
| `alternator_sag` | a drive: the battery carried the load with the alternator turning | warn |
| `parked_draw_rise` (suggested name) | Config REST_LOAD: the car draws more at rest than it used to | warn |

`alternator_low`, `alternator_high` and `alternator_fault` already exist. The diagnostics
feed them from finished drives; they are not new kinds.

## A prompt to start an AI assistant with

> This app talks to a battery monitor over Bluetooth. The firmware repository has three
> guides for app changes: `docs/APP_SLEEP_INTEGRATION.md`, `docs/AUTO_ZERO.md` (section 5)
> and `docs/APP_DIAGNOSTICS_INTEGRATION.md`, indexed by `docs/APP_HANDOFF.md`. Read the
> index first. Do the sleep guide first, because a monitor with the new firmware is
> unreachable most of the time until the app handles it. For each guide: copy the code in
> its appendix to the path it names, add the tests it lists and make them pass against the
> test bytes it gives, then make the screen changes. Do not change a byte layout, an alert
> kind's id or the wording of an alert without asking. Ask before any database migration.

## What each guide leaves for a person to decide

- **Sleep:** whether 3 to 4 s of advertising is long enough for iOS in the background. It
  has to be timed on real phones.
- **Auto zero:** whether to ask the owner for one clamp-meter reading of the parked draw,
  which the monitor cannot measure by itself.
- **Diagnostics:** every limit. They were set from four healthy starts and no faulty one.
  The first real faulty start or drive should be used to check them.
