# Sleep (0.48.0): the automatic cycle and the bench test

**Status: built and tested on a computer. Not run on a board, and no current measured.**

⚠️ **Automatic sleep is on by default** (`sleepcycle::kEnabledByDefault`), and every merge
to `main` is offered to boards in cars, which cannot be re-flashed. **Do the checks in
section 2 on a bench board before merging.** `sleep auto off` turns it off.

There are two parts:

- **The automatic cycle** (`sleep auto`): a long-parked board deep-sleeps, wakes once a
  minute to check the battery and advertise, and stays awake if something happened.
- **The bench test** (`sleep force`): one measured sleep, for reading the current on a
  meter and timing a wake.

What the phone app has to do is in `docs/APP_SLEEP_INTEGRATION.md`.

| code | what it holds |
|---|---|
| `src/SleepCycle.h` | the cycle's decisions, pure (`test/sleepcycle_vectors.cpp`) |
| `src/SleepAuto.h/.cpp` | the cycle's settings, memory and `sleep auto` command |
| `src/SleepPolicy.h` | when any sleep is allowed, and the bench arithmetic, pure (`test/sleepmode_vectors.cpp`) |
| `src/SleepMode.h/.cpp` | going down, the wake, the voltage probe, `sleep last` |

## 1. The automatic cycle

### When it sleeps

- **The first sleep comes after 48 hours** with no phone connected and no change in the
  car's state: it is Resting throughout. A phone, a door, the key, a start or a charger each
  begin the 48 hours again. So does a load of 0.5 A or more from the car's own electronics.
- **After any wake it goes back to sleep after 1 hour** of the same quiet. A phone or a door
  begins that hour again, not the 48. The hour counts from when the phone disconnects or the
  door light goes out: the board never sleeps with a phone connected or something drawing
  0.5 A or more.
- **One exception, up to 7 minutes more:** a door or a voltage step also begins the car's
  *rest* again, and the 65-minute resting-voltage reading is measured over minutes 5 to 65
  of a rest, in memory. One hour would end five minutes before it, and the reading would
  never be taken. So while the rest is younger than 67 minutes the board waits for that
  instead of the hour (`sleepcycle::kOcvLandsS`). A phone visit to a car that has rested
  for days does not begin the rest again, and gets the plain hour.
- **Using the car brings the 48 hours back:** the key on, a start, the engine running or a
  charger.

The board sees only voltage and current, so it tells a door from the key by the draw
(`src/CarState.h`): 0.5 A to under 2 A is a door or a light, 2 A or more (or a 0.2 V dip) is
the key. **A door whose lights draw 2 A or more counts as the key** and brings the 48 hours
back.

It also waits until the ADC is measuring, Bluetooth advertising has not failed since the
last drive, no update, transfer or crank capture is running, no log rows are held, and an
image installed over the air has confirmed itself (about 90 s).

The 48 hours are kept in flash (saved hourly), so a restart does not begin them again. After
a restart it still waits an hour.

### What each wake does

A wake is on for **5 s in all**, counted from the moment the timer fires: the restart, the
voltage check, Bluetooth and going back down. The other 55 s of the minute are deep sleep.

1. The RTC timer wakes the chip. This is a full restart; `SleepAuto.load()` finds the
   cycle's record in RTC memory and knows it is a timed wake. Bluetooth starts advertising
   part-way through the restart, every 100-150 ms.
2. The analog rail comes on and the battery voltage is averaged for 500 ms, exactly as the
   app's live view does it: about 1,950 conversions, each already oversampled 1024 times
   inside the ADC. The first 4 are dropped while it settles. The current is averaged the
   same way, then corrected for the board's temperature now: the ADC was set up before this
   boot had a temperature, so the conversions used the stored zero as it stood. Without the
   correction a board with a tempco, far from the temperature its zero was taken at, read
   close to the 0.5 A of step 3 on every wake.
3. **Stay awake** if that average moved **10 mV** or more since the previous wake, up or
   down, 0.5 A or more is flowing, the voltage is 13.2 V or more, or there is no usable
   reading. The first wake of a sleep has nothing to compare with, so it only records the
   voltage.
4. Otherwise keep advertising until the 5 s are up. **A phone that connects keeps it
   awake.** So does a change in the car's state, or a line typed on USB.
5. Go back to sleep for the rest of the **60 s**.

The crank detector starts on every wake, straight after the voltage check, so a start is
recorded whenever the board is awake.

Each wake times itself with the RTC, and the time spent going down is taken off the next
wake so the total stays at 5 s. The first wake after a cycle starts has nothing to go on yet
and runs over by that much. `sleep auto` shows the last measured total.

Two things can make a wake longer, because a board nobody can find must not sleep:

- Advertising always gets at least **2 s** (`kMinAdvMs`), counted from when the Bluetooth
  controller confirms it has started. If a restart took over 3 s to get that far, the total
  would pass 5 s.
- If advertising has not started 10 s after the timer fired, the board stays awake.

A connection that lands in the last moment also wins.

### What it cannot do

**There is no instant wake.** In deep sleep the radio is off, so a phone cannot wake the
board. The battery voltage reaches only the ADS131M02, which has no power then. Both are
noticed at the next timed wake, up to 60 s late.

**An engine start that happens between wakes is not captured**, unless an earlier wake had
already noticed a door or the key and kept the board up. If the car is started 20 s after the
door opens, that is about one time in three. `sleep auto every 20` would catch nearly all of
those, but the board is then awake three times as long and the log fills three times as fast.

Fixing either needs a board change: a divider from the battery into an unused RTC input
(GPIO34, 35, 36 or 39) that the low-power core can watch, or a comparator into a wake pin.

### What survives a sleep

RAM is lost. RTC memory keeps the last voltage, the time slept, the clocks for the rest and
the park, and the state of charge; a CRC and a marker say whether to believe it, and it is
used once, so a crash during a wake leads to an ordinary boot and not to another sleep.

| | across a cycle |
|---|---|
| quiet and rested time | carried on, sleep included. After 12 h at rest every wake takes a new 12-hour resting reading in its first second, provided the temperature sensor answers. A voltage change or a load begins the rest again. |
| state of charge | **goes down with the board and comes back at the next wake.** The first sleep carries the figure as it stood. Each wake that takes a 12-hour resting reading replaces it. So a wake by a door or the key, which cannot take a new resting reading, still starts the drive with the figure from the minute before. It is reported as restored, and refused once the board has slept over 12 h in all since that figure was anchored, across sleep cycles. That time asleep stays with the figure through an ordinary restart too: the charge tracker holds it and SocStore saves it with the figure (NVS `unc`), so a restart between two cycles does not start the 12 h again, and a figure the cycle refused does not come back from flash. Current during the sleep is not counted. |
| restart counter | **+1 per cycle**, not per wake. The app breaks its charge band where it rises, which is right: current was not counted. |
| clock | kept by the RTC; it drifts more than when awake, until a phone syncs it. **The last sync is carried too**, so the board still knows how old its time is: after a day it says "stale", not "never set". A start after a long park can then be marked as rested 8 hours. Drift is never learned from a sync that was carried through a sleep. |
| the parked-drain warning (REST_LOAD) | kept. It changes at the next known rest (`docs/AUTO_ZERO.md`). |
| the park's sums (what flowed since the engine stopped, and for how long) | carried on, so they stay the whole park's. Time asleep adds nothing to them. |
| the 48 quiet hours | kept in flash hourly. Using the car puts them back to zero, and that zero is kept in RTC memory until flash has it, because the flash is not written during a start. A power-on or a brownout also puts them to zero: after a start that reset the board, it stays awake for 48 hours, not one. |
| a phone's time correction | kept. If the board's clock ran fast while it slept, the time it saved to flash is ahead of the phone's; that saved time is not used again until real time has passed it. |
| log | one row per wake, the same rate as an awake parked board. Each carries the state of charge. |
| flash writes per wake | that log row. The clock's floor saves every 10 minutes, as on an awake board, not once a wake. The quiet and parked hours save hourly. The state of charge is not written to flash from a timed wake. |

### Commands

| command | what it does |
|---|---|
| `sleep auto` | status: settings, what it is waiting for, how the last sleep ended |
| `sleep auto on` / `off` | automatic sleep, saved in flash; on by default |
| `sleep auto now` | start sleeping now, if the car is parked |
| `sleep auto now force` | the same on a bench board, whatever the car state |
| `sleep auto after <hours>` | quiet hours before the first sleep: 1-720, default 48 |
| `sleep auto every <seconds>` | 20-600, default 60, at least the window + 10 |
| `sleep auto window <seconds>` | time on per wake, restart included: 3-30, default 5 |
| `sleep auto change <mV>` | the voltage change that wakes it, up or down: 5-200, default 10 |

They work on USB and through the app's remote console. The app can also use opcodes `0x1D`
(settings) and `0x1E` (sleep now).

### Where the numbers come from

- **Decided on 2026-12-05 and 06:** 48 h, 60 s, 5 s and the 500 ms average.
- **Decided on 2026-12-28:** on by default; the 5 s is the whole wake, not Bluetooth alone;
  the 1 hour after a wake (`kCalmS`); 10 mV instead of 20.
- **Set in 0.48.0:** the 2 s minimum for advertising. The 0.5 A and 13.2 V limits are the car
  classifier's own.

**10 mV is about ten times normal movement.** At rest, car 733a's voltage moved 1 mV or less
from one reading to the next. Three of its six 12-hour rests also had brief dips of 6-11 mV,
which came with a draw of 0.1-0.2 A: something on the car switching on for a moment
(`docs/OCV_DESPIKE_2026-10-27.md`). A wake that catches one of 10 mV or more keeps the board
up for an hour. If a car's own electronics do that too often, raise the threshold.

## 2. First checks on a board

Do these on the bench before turning it on in a car. Use USB for the console, and leave the
app closed unless a step needs it: an open app reconnects and keeps the board awake.

1. **Flash:** `pio run -e batterybuddy_wifi16 -t upload`. The boot report says 0.48.0.
2. **One sleep:** `sleep force`. It wakes after 60 s. `sleep last` should end with
   `>>> TEST COMPLETED` and all 12 steps ok, with the supply's real voltage on the probe step.
3. **The rail is off:** measure U4's output (+3.3 V analog) during that minute. It should
   read about 0 V for the whole sleep. If not, GPIO27 is not being held low.
4. **The cycle:** `sleep auto now force`. The board should restart about once a minute.
   Leave it for at least 30 minutes, then type `sleep auto`. The measured time on per wake
   should be 5.0 s. More than that means the restart is so slow that advertising is down to
   its 2 s minimum.
5. **Wake on phone:** open the app near the board. It should connect within about a minute
   and the serial log should say `Sleep: awake - a phone connected`.
6. **Wake on voltage:** start the cycle again, let it wake twice, then move the supply by
   50 mV and leave it there. The next wake should say `the battery voltage changed`. Then
   start it once more and leave the supply alone for a few hours: **it should not wake by
   itself.** `sleep last` lists the last 16 readings, which shows how much they wander from
   one minute to the next.
7. **Automatic:** `sleep auto after 1`. After an hour of rest with no phone it should start
   by itself. Put it back with `sleep auto after 48`. This needs a car, or a bench board with
   its shunt and a supply: if `sleep auto` says `the car is not resting`, it will never start
   by itself there.
8. **A door and the key** (in a car, after any wake): open a door until `sleep auto` says
   `the car is not resting`, then close it. The first line should still say `sleeps again
   after a quiet hour`. If it does not, this car's door draws 2 A or more and counts as the
   key. Then turn the key on without starting: those words should go, because the next sleep
   is 48 hours away again.
9. `crash` should report nothing, and stored cranks and settings should be unchanged.
10. **The state of charge comes back** (in a car parked over 12 hours, asleep): open a door
    and connect within a few minutes. `soc` should show a figure and "restored", not "not
    anchored". The boot report of that wake says `resumed at ... % - the figure the board
    went to sleep with`.
11. **The clock keeps its age:** after a night asleep with no phone, the boot report of a
    wake says `the last sync was carried through the sleep - N min old`. Start the car
    before connecting the phone: that start's record should carry REST_8H (`crank list`).
12. **A cold wake does not look like a load** (a board with a tempco in use, `cal`): start
    a forced cycle with the board 20 degC or more from the temperature its zero was taken
    at. `sleep last` should show a probe current near the real one, and the cycle should go
    on. Without the correction it shows about 11 mA per degC of difference.
13. **The phone's time stays:** after several days asleep, connect the phone, note the
    board's time (`clk` in the boot report, or the newest log row), let it sleep again and
    read the rows it wrote: they must not be stamped ahead of the phone's time.
14. **A restart after the phone's sync keeps the state of charge:** after several days
    asleep, connect the phone and, once it has synced, type `reboot`. The boot report must
    say `resumed at ... %`, not `restored without a usable age`. `soc` then shows the
    figure's age in seconds and its time asleep.
15. **The 65-minute reading after a door:** with the board cycling, open and shut a door.
    `sleep auto` should show it waiting about 67 minutes, not 60, and the log should show
    the 65-minute resting reading before it sleeps again.

## 3. The bench test: measuring the current

**The firmware times; it does not measure current.** Every current figure comes from your
meter. `sleep calc` only does the arithmetic with the numbers you type.

| command | what it does |
|---|---|
| `sleep force` | one 60 s sleep on a bench board |
| `sleep 120 force` | the same for 120 s (5-3600) |
| `sleep last` | every step of the last sleep, and the last 16 voltage readings |
| `sleep calc <awake_mA> <sleep_mA> [period_s] [window_s]` | your two readings as Ah/day (a wake every 60 s, on for 5 s, if not given) |

Without `force` it refuses unless the car is parked. A bench board often reads as "key on"
(a floating current input) or "unknown" (no ADC), so it needs `force`. That waives the car
state and held log rows, never an update, a transfer, a crank capture or an unconfirmed
image.

| # | step | part of every wake? |
|---|---|---|
| 1 | reply sent to the phone (1.5 s) | |
| 2 | Bluetooth link dropped, advertising stopped | |
| 3 | sampler stopped | |
| 4 | ADS131M02 to standby | yes |
| 5 | P3T1755 to shutdown | yes |
| 6 | pins parked, buses released, LED dark | yes |
| 7 | analog LDO EN (GPIO27) low and held: rail off | yes |
| 8 | deep sleep, timer wake | |
| 9 | restart: ROM, bootloader, image load | yes |
| 10 | restart: app start to sensors | yes |
| 11 | rail on, both sensors configured | yes |
| 12 | voltage probe | yes |

The "yes" steps have to fit in the 5 s with at least 2 s to spare for Bluetooth. `sleep last`
prints the **on-time per wake** they lead to: 5 s, or those steps plus 2 s if that is longer.
The bench test runs no Bluetooth after its wake, so that figure is planned. `sleep auto`
shows the measured one from the real cycle.

On USB you see every step as it happens. In the app the link drops at step 2, so reconnect
after the wake and send `sleep last`. The record survives restarts and crashes, but not a
power cut or the EN button.

### Procedure

1. **Power from the 12 V input through the meter, with USB unplugged.** USB feeds the
   DevKit's 5 V rail and bypasses the meter. Use a fixed mA range: auto-ranging can brown the
   board out when the current steps.
2. **Awake:** connect the app, let its sync finish, and note the current over about 30 s.
3. **Asleep:** send `sleep force` from the app's developer console. Note the current once it
   settles, after about 5 s.
4. After the wake, reconnect and send `sleep last`. Note the `ON-TIME per wake` line.
5. Repeat at least three times and report the range.
6. `sleep calc <awake_mA> <sleep_mA>` prints the daily use and a sentence for the report.

By hand, with T the period and t the on-time:

```
average mA = (I_awake * t + I_sleep * (T - t)) / T
Ah/day     = average mA * 24 / 1000
```

For example, with made-up figures of 45 mA awake, 0.9 mA asleep and 5 s on per 60 s: 4.6 mA
on average, 0.11 Ah/day against 1.08. **The on-time decides the result, not the sleep
current:** the 5 s awake use over four times as much as the 55 s asleep, so a longer period
saves more than a lower sleep current.

### What the number includes

It is the whole board from the 12 V input, not the ESP32. These also draw current and are
not switched off:

- the 12 V to 5 V supply;
- the DevKit's own 3.3 V regulator (an AMS1117 on most, typically about 5 mA; check yours)
  and its power LED;
- **possible back-feed:** the I2C pull-ups (2.2 kΩ) and the ADC chip-select pull-up (10 kΩ)
  go to "3V3" in `main.cpp`. If that is the DevKit's always-on supply, each pulled-up line
  feeds the unpowered parts, about 1 mA per I2C line. A reading of a volt or more on U4's
  output during the sleep shows it. Firmware cannot avoid it.

So claim "under 1 mA" only if the meter says so.

## 4. Why deep sleep

The first version used light sleep, which keeps RAM and wakes faster. Espressif says
Bluetooth must be shut down before a manual light sleep and that no link survives it
([Sleep Modes, ESP-IDF v4.4.7](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/api-reference/system/sleep_modes.html)),
and people using the Arduino Bluetooth library report that it often does not come back
afterwards ([PlatformIO forum](https://community.platformio.org/t/light-sleep-with-lorawan-and-ble-esp32/17620),
[esp32.com](https://esp32.com/viewtopic.php?p=112061)). A deep-sleep wake is an ordinary
restart, so Bluetooth starts the way it does at every boot. It also draws less. The price is
the restart time on every wake, and keeping what matters in RTC memory.

Holding a phone connection *through* sleep needs automatic light sleep with power management,
which this prebuilt Arduino core has switched off, and either an external 32 kHz crystal,
which this module does not have, or the main crystal left running.
