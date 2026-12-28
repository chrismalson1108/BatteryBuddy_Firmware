# Sleep (0.48.0): the automatic cycle and the bench test

**Status: built and tested on a computer. Not run on a board, and no current measured.**
Automatic sleep is **off by default** (`sleepcycle::kEnabledByDefault`), because every
merge to `main` is offered to boards in cars, which cannot be re-flashed.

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

All of these must hold:

- automatic sleep is on;
- the car has been parked for **48 hours** with no crank, charge or engine run and no phone
  connection. After a wake this shortens to **15 minutes**, until the next drive;
- the car has been Resting, with no phone, for the last 15 minutes;
- the ADC is measuring, and Bluetooth advertising has not failed since the last drive;
- no update, transfer or crank capture is running, no log rows are held, and an image
  installed over the air has confirmed itself (about 90 s).

The parked hours are kept in flash (saved hourly), so a restart does not start them again.

### What each wake does

A wake is on for **5 s in all**, counted from the moment the timer fires: the restart, the
voltage check, Bluetooth and going back down. The other 55 s of the minute are deep sleep.

1. The RTC timer wakes the chip. This is a full restart; `SleepAuto.load()` finds the
   cycle's record in RTC memory and knows it is a timed wake. Bluetooth starts advertising
   part-way through the restart, every 100-150 ms.
2. The analog rail comes on and the battery voltage is averaged for 500 ms, exactly as the
   app's live view does it: about 1,950 conversions, each already oversampled 1024 times
   inside the ADC. The first 4 are dropped while it settles.
3. **Stay awake** if that average moved **20 mV** or more since the previous wake, 0.5 A or
   more is flowing, the voltage is 13.2 V or more, or there is no usable reading.
4. Otherwise keep advertising until the 5 s are up. **A phone that connects keeps it
   awake.** So does a change in the car's state, or a line typed on USB.
5. Go back to sleep for the rest of the **60 s**.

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

**An engine start that happens between wakes is not captured**, unless something at an
earlier wake (a door, the ignition) had already kept the board up.

Fixing either needs a board change: a divider from the battery into an unused RTC input
(GPIO34, 35, 36 or 39) that the low-power core can watch, or a comparator into a wake pin.

### What survives a sleep

RAM is lost. RTC memory keeps the last voltage, the time slept and the clocks for the rest
and the park; a CRC and a marker say whether to believe it, and it is used once, so a crash
during a wake leads to an ordinary boot and not to another sleep.

| | across a cycle |
|---|---|
| parked and rested time | carried on, sleep included. After 12 h parked each wake takes a new 12-hour resting reading. |
| state of charge | restored if it was saved under 12 h ago, else unanchored until that reading. Current during the sleep is not counted. |
| restart counter | **+1 per cycle**, not per wake. The app breaks its charge band where it rises, which is right: current was not counted. |
| clock | kept by the RTC; it drifts more than when awake, until a phone syncs it |
| log | one row per wake, the same rate as an awake parked board |
| flash writes per wake | that log row. Parked and idle hours save hourly. The state of charge is not saved from a timed wake. |

### Commands

| command | what it does |
|---|---|
| `sleep auto` | status: settings, what it is waiting for, how the last sleep ended |
| `sleep auto on` / `off` | automatic sleep, saved in flash |
| `sleep auto now` | start sleeping now, if the car is parked |
| `sleep auto now force` | the same on a bench board, whatever the car state |
| `sleep auto after <hours>` | 1-720, default 48 |
| `sleep auto every <seconds>` | 20-600, default 60, at least the window + 10 |
| `sleep auto window <seconds>` | time on per wake, restart included: 3-30, default 5 |
| `sleep auto change <mV>` | 5-200, default 20 |

They work on USB and through the app's remote console. The app can also use opcodes `0x1D`
(settings) and `0x1E` (sleep now).

### Where the numbers come from

48 h, 60 s, 5 s, 20 mV and the 500 ms average were decided on 2026-12-05 and 06 (10 mV was
the other candidate for the threshold). That the 5 s is the whole wake, not Bluetooth alone,
was decided on 2026-12-28. The 2 s minimum for advertising, the 15 minutes (`kCalmS`) and the 0.5 A and 13.2 V
limits were set in 0.48.0; the last two are the car classifier's own.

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
6. **Wake on voltage:** start the cycle again and move the supply by 50 mV. The next wake
   should say `the battery voltage changed`. Then leave the supply alone for an hour: **it
   should not wake by itself.** `sleep last` lists the last 16 readings, which shows how
   much they wander from one minute to the next.
7. **Automatic:** `sleep auto on`, then `sleep auto after 1`. After an hour of rest with no
   phone it should start by itself. Put it back with `sleep auto after 48`. This needs a car,
   or a bench board with its shunt and a supply: if `sleep auto` says `the car is not
   resting`, it will never start by itself there.
8. `crash` should report nothing, and stored cranks and settings should be unchanged.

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
