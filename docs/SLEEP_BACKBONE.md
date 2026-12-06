# Sleep backbone (0.47.0): measuring quiescent current

A bench tool, not the parked-car sleep. `sleep` puts the board into ESP32 light
sleep with the analog rail off for a fixed time, then it wakes by its own timer
and carries on. It exists so the board's current can be measured in its
lowest-power state for the design verification test, and so the on-time of a
wake-probe-sleep cycle can be timed. The automatic sleep and wake on a voltage
change are not built (see "Not built" below).

Code: `src/SleepPolicy.h` (pure, host-tested by `test/sleepmode_vectors.cpp`),
`src/SleepMode.h/.cpp` (the sequence), `Ble::dropLinkForSleep()`, the `sleep`
console command.

**The firmware times; it does not measure current.** Every current figure comes
from your meter. `sleep calc` only does the arithmetic with the numbers you type.

## Commands (console or the app's developer-mode monitor)

| command | what it does |
|---|---|
| `sleep force` | sleep 60 s now (the `force` is for a bench board, see below) |
| `sleep 120 force` | the same for 120 s (5..3600) |
| `sleep last` | every step of the last sleep: result, duration, the probe's voltage |
| `sleep calc <awake_mA> <sleep_mA> [period_s] [window_s]` | your two meter readings → Ah/day and the report's bullet (one wake per 60 s and a 5 s BLE window by default) |

Plain `sleep` refuses unless the car is parked (Resting or ParkedActive) and no
OTA, BLE transfer, crank capture or flash hold is in progress. **On a bench
board use `sleep force`.** A bench board's classifier can sit in KeyOn (a
floating current channel reads hundreds of amps) or Unknown (ADC not
answering), and either refuses the plain command. `force` waives only the car
state and the flash hold, never an OTA, a transfer or a crank capture.

## The steps

| # | step | probe? |
|---|---|---|
| 1 | reply sent to the phone (1.5 s flush wait) | |
| 2 | BLE link dropped, advertising stopped | |
| 3 | sampler stopped | |
| 4 | ADS131M02 STANDBY over SPI | * |
| 5 | P3T1755 shutdown (SD=1) over I2C | * |
| 6 | pins parked (MOSI/SCLK/CLKIN low, MISO/DRDY pulled down), SPI/I2C released, LED dark | * |
| 7 | analog LDO EN low (GPIO27): ADS131M02, P3T1755, MAX40056 unpowered | * |
| 8 | light sleep, timer wake | |
| 9 | analog LDO EN high + 10 ms settle | * |
| 10 | ADS131M02 RESET + configure over SPI | * |
| 11 | probe: 4 frames dropped, then the mean of every conversion over the app's live-view window (500 ms, ~1950 conversions), exactly as Telemetry averages | * |
| 12 | LED restored | |
| 13 | P3T1755 resume over I2C: SD cleared, the expected Conf re-synced | |
| 14 | sampler restarted; advertising restarts on the next loop pass | |

`*` marks the steps a real wake-probe-sleep cycle would also do. Their sum is
the **probe cycle**, the on-time per probe. The rest belong to this test.

**It is dormant until you command it.** Nothing but the `sleep` command starts
it: no timer, no state machine, no automatic entry. One command queues one test,
and the test then runs on its own: down, sleep, wake, report.

**The milestones** print as `sleep: >>> ...` lines, so they stand out from the
steps:

| marker | when |
|---|---|
| `>>> TEST QUEUED` | the reply to your command, with the plan |
| `>>> TEST STARTED` | 1.5 s later, as the sequence begins |
| `>>> SLEEPING for 60 s` | the rail is off and the chip is about to sleep |
| `>>> AWAKE after 60012 ms ... woken by the timer` | the first line after the wake |
| `>>> TEST COMPLETED - all 14 steps ok` (or `n of 14 steps FAILED`) | the end |
| `>>> TEST ABORTED` | the ADC did not come back; the board restarts |
| `>>> TEST DID NOT FINISH` | only in `sleep last`: the board reset part-way (a crash or a watchdog), and says which |

**Where you see them.** The app's monitor runs over BLE, and the link is down
from step 2 until after step 14. So:

- in the app, `>>> TEST QUEUED` and the plan arrive before the link drops; then
  the monitor goes quiet;
- on USB serial, every line prints as it happens. Steps 4–6 and 9–11 print as a
  group straight after the group, because printing between them would add UART
  time to the step being timed;
- after the wake, reconnect the app and send `sleep last`. It replays the whole
  test, markers included. The report is saved to RTC memory at every step, so
  it survives a software restart, a crash and a watchdog reset (including the
  TEST ABORTED restart and the safety net below). **A power-on erases it: the
  EN button, a power cut, unplugging the supply.** It also gives way to the
  next test.

**If the app cannot reconnect after the wake, wait. Do not press EN.** Expect
this. No BLE link survives light sleep: the radio is powered down, so the link
is dropped before the sleep. Espressif's guide says to disable Bluetooth before
a manual light sleep, which this test does not (see "Bluetooth and light sleep"
below), and forum reports with this exact setup say BLE often does not
reconnect after it. So 90 s after the test completes, a board that no app has
connected to restarts itself. Bluetooth then comes up as at any boot, and
`sleep last` still has the report. Its last line says which happened: "an app
reconnected with no reboot" means BLE restarted on its own after the wake;
"the board restarted itself" means it needed the reboot (or no app tried).
That result is worth a line in your report too.

Example (`sleep last`):

```
sleep last: >>> TEST STARTED - sleep #1, 60 s asked (forced) - * = part of a real wake-probe-sleep cycle
sleep:   1 reply sent to the phone (flush wait)        ok        1503.112 ms
sleep:   2 BLE link dropped, advertising stopped       ok          41.020 ms
 ...
sleep: * 7 analog LDO EN low (GPIO27): rail OFF        ok           0.004 ms
sleep: >>> SLEEPING for 60 s - analog rail OFF, BLE off; serial is silent until the wake
sleep: >>> AWAKE after 60011 ms by millis() - woken by the timer (wake cause 4)
sleep:   8 light sleep, timer wake                     ok       60011.208 ms
 ...
sleep: * 11 probe: live-view mean (4 frames dropped)   ok         501.402 ms  12.613 V
 ...
sleep: probe reading = mean of 1953 conversions over 500 ms, as the app's live view: 12.613 V, -0.021 A
sleep: >>> ON-TIME per wake = 5.522 s  (probe 521.877 ms, measured: the * steps; + BLE window 5.0 s, planned)
sleep: on 9.20 % of the time waking every 60 s; 1.84 % every 300 s
sleep: `sleep calc <awake_mA> <sleep_mA>` turns your two meter readings into Ah/day and the bullet
sleep: >>> TEST COMPLETED - sleep # 1 - all 14 steps ok
sleep: after the wake an app reconnected with no reboot - BLE restarted advertising on its own (the link itself was dropped for the sleep)
```

(The numbers above are illustrative, not measured.)

If the ADC answered before the sleep and does not answer after it (two
tries), the board restarts rather than carry on measuring nothing; serial says
`>>> TEST ABORTED` first. `AdcSense::configure()` now marks the part awake after an
acknowledged RESET. Before 0.47.0 a reconfigure after a STANDBY left it marked
asleep, and the sampler would have dropped every conversion after the wake.

## Procedure

1. **Flash this branch by USB** from the worktree folder:
   `pio run -e batterybuddy_wifi16 -t upload`. The upload guard reads the chip
   and prints the version (0.47.0). A WROOM-32E N16 is 16 MB, so the guard
   passes.
2. **Power from the 12 V input through the meter, with USB unplugged.** USB
   powers the DevKit's 5 V rail and its USB-UART chip and bypasses the meter.
   Put the meter on a fixed mA range. Auto-ranging can brown the board out
   when the current steps down at the start of the sleep.
3. **Awake, BLE on:** connect the app and note the current range (min to max)
   over about 30 s. This is the always-on figure. Let the app's sync finish:
   `sleep` is refused during a BLE transfer.
4. **Sleep:** in the developer-mode monitor send `sleep force`. `>>> TEST
   QUEUED` and the plan come back, then the link drops about 1.5 s later.
5. **Note the sleep current** once it has settled, after about 5 s. If you can,
   also measure U4's output (+3.3 V analog) during the sleep: it should read
   about 0 V. A reading of several volts means the rail is being back-fed (see
   below).
6. **Wake:** about 60 s later the current rises and the board advertises again.
   Reconnect and send `sleep last` (if the app cannot connect, wait for the
   90 s safety net: do not press EN). It should end `>>> TEST COMPLETED - all 14
   steps ok`. Note the `>>> ON-TIME per wake` line, and check that the
   voltage on step 11 is the battery's.
7. Repeat steps 4–6 at least three times and report the range.
8. **The bullet:** `sleep calc <awake_mA> <sleep_mA>` with your step 3 and
   step 5 readings. It prints the figures and a sentence like:

   ```
   sleep calc: bullet -> Sleep mode draws 0.90 mA idle; waking for 5.5 s every 1 min it uses 11.0 % of the always-on charge (0.119 vs 1.080 Ah/day)
   ```

   (That example used 45 mA, 0.9 mA and a 5.522 s on-time: a 522 ms probe
   plus the 5 s window. Your numbers decide yours.) For 5 minutes:
   `sleep calc 45 0.9 300`. For another window: `sleep calc 45 0.9 60 3`.

**The on-time per wake** is what the battery-drain arithmetic needs, and the
summary prints it as `>>> ON-TIME per wake`. It has two parts:

- **the probe, measured:** the `*` steps, timed on this board (about 0.5 s,
  mostly the 500 ms averaging window);
- **the BLE window, planned:** 5 s for a phone to find and connect to the
  board. This test drops the link before it sleeps and runs no window, so the
  5 s is the design figure, not a measurement.

The arithmetic, if you would rather do it by hand (T = 60 s, t = on-time =
probe + 5 s):

```
average mA     = (I_awake * t + I_sleep * (T - t)) / T
Ah/day         = average mA * 24 / 1000
% of always-on = average mA / I_awake * 100
```

The BLE-on current is applied to the whole on-time. That is right for the
window. For the probe it overstates, because the probe runs with the radio
off. So the result is conservative.

**What the probe time includes and leaves out.** Most of it is the averaging
window: 500 ms, the app's live-view interval. Averaging that long keeps the
reading at live-view noise, which a 10-20 mV wake threshold needs. The rest is
the 10 ms rail settle (a conservative margin, not a datasheet figure), the
ADC's RESET and configure, the four settle frames, and formatting the ADC
status block `AdcSense::configure()` prints. That block costs formatting time,
not UART time: Log's 2 KB TX buffer takes it and the UART drains it in the
background. It leaves out the chip's own wake-up latency, which software
cannot time. If the app's stream rate is changed, the window follows it,
clamped to 100-2000 ms (0, streaming stopped, means 500 ms): the window is
most of the on-time, so an odd app setting must not decide it.

`slept ... ms by millis()` in the summary tells whether the ESP32's clock kept
time through the sleep, which the real cycle's wake timer will rely on. About
60000 for a 60 s sleep means it did. A few milliseconds means it did not, and
the timer would need the RTC instead. The wake timer runs from the ESP32's
internal RC oscillator (this core's `CONFIG_ESP32_RTC_CLK_SRC_INT_RC`),
calibrated just before the sleep. So a reading a few percent off 60000 is that
oscillator, not a fault. `wake cause` should say the timer.

**If the board does not come back at all** (no advertising after the 90 s
safety net either), power-cycle it and send `crash`: it says whether and why
the board reset. The power cycle erases the step report, but the sleep-current
reading you took during the minute is still valid.

## What the number includes

The measurement is the whole board from the 12 V input, not the ESP32 chip.
ESP32 light sleep alone is about 0.8 mA (datasheet typical). These also draw
current and are not switched by U4:

- the 12 V to 5 V front end's quiescent current;
- the DevKit's 3.3 V regulator ground current (an AMS1117 on most DevKitC boards,
  about 5 mA typical: check which part your DevKit carries) and its power LED;
- **possible back-feed:** the I2C pull-ups (2.2 kΩ) and the ADC CS pull-up
  (10 kΩ) are described in `main.cpp` as going to "3V3". If that is the
  DevKit's always-on 3.3 V and not U4's output, each pulled-up line feeds the
  unpowered parts through their input clamps, roughly 1 mA per I2C line. No
  firmware pin setting avoids that: driving the line low instead draws the
  same current through the pull-up. The U4-output check in step 5 shows
  whether it is happening.

So "under 1 mA" is only claimable if the meter says so. If it doesn't, the
honest bullet is the measured figure, with a note that the DevKit regulator and
supply chain set the floor. A module-on-board design would remove the DevKit
regulator and LED.

## Bluetooth and light sleep

What Espressif documents:

- In light sleep the radio is powered down. Before a manual light sleep
  (`esp_light_sleep_start()`), the application must disable Bluetooth
  (`esp_bluedroid_disable()`, `esp_bt_controller_disable()`). No Bluetooth
  connection is kept through light sleep, whether or not those are called.
  ([Sleep Modes, ESP-IDF v4.4.7](https://docs.espressif.com/projects/esp-idf/en/v4.4.7/esp32/api-reference/system/sleep_modes.html),
  the IDF under Arduino-ESP32 2.0.17; the
  [current page](https://docs.espressif.com/projects/esp-idf/en/latest/esp32/api-reference/system/sleep_modes.html)
  states the second part outright.)
- The supported way to keep a BLE link through sleep is BT modem sleep with
  *automatic* light sleep (power management): the controller wakes the chip
  when it needs to. On the ESP32 the controller then needs a low-power clock:
  either the main crystal, which stays powered during light sleep and raises
  the sleep current, or an external 32 kHz crystal.
  ([BLE low-power guide, ESP-IDF v5.2](https://docs.espressif.com/projects/esp-idf/en/v5.2.8/esp32/api-guides/ble/ble-low-power-mode.html))

What that means here:

- This test leaves the controller initialised, with the link dropped and
  advertising stopped, then calls `esp_light_sleep_start()`. That is the
  combination Espressif says not to use. Forum reports with Arduino BLE and a
  manual light sleep describe BLE failing to reconnect after the wake, both
  when only advertising was restarted and when the controller was disabled and
  re-enabled ([PlatformIO forum](https://community.platformio.org/t/light-sleep-with-lorawan-and-ble-esp32/17620),
  [esp32.com](https://esp32.com/viewtopic.php?p=112061)). Hence the 90 s
  safety net: expect it.
- This core (prebuilt Arduino-ESP32 2.0.17) is built with power management
  off (`CONFIG_PM_ENABLE` not set) and the main crystal as the controller's
  clock (`CONFIG_BTDM_CTRL_LPCLK_SEL_MAIN_XTAL`). So the "keep the link" path
  needs a custom core build. On this module it would also keep the crystal
  running through the sleep: no external 32 kHz crystal is fitted.
- The sleep current measured here is the floor with Bluetooth off the air. It
  is the right figure for the planned cycle, where BLE is on only for a 5 s
  window per wake. It is not the figure for a design that holds a link through
  the sleep.

For the real cycle, that leaves two ways: disable and re-enable Bluetooth
around each sleep, which Espressif supports but which the forum reports call
fragile with the Arduino BLE library; or automatic light sleep, which needs a
custom core build and costs sleep current on this module. Tomorrow's last line
("reconnected with no reboot" or "restarted itself") is the first data point.

## Not built yet

- **The real cycle:** sleep, wake every 5 min, probe the voltage, keep it in
  RAM, sleep again; plus the two-day rule for when to start. The probe cycle
  timed here is that cycle's on-time. `SleepPolicy.h` is where its decisions
  belong.
- **Wake on a voltage change.** The battery voltage reaches only the
  ADS131M02, which is unpowered in this sleep, so neither the main CPU nor the
  ULP can see it. Waking on a voltage change needs a hardware path into an RTC
  GPIO: a divider into an RTC ADC1 channel the ULP can poll (GPIO34/35/36/39
  are unused on this pin map), or a comparator into an `ext0`/`ext1` wake pin.
  That is a board change, not firmware alone.
- **Bluetooth off during sleep.** The controller stays initialised, with its
  link dropped and advertising stopped. Fully disabling it would lower the
  floor further, but the Arduino BLE library does not re-initialise its GATT
  server cleanly afterwards. See "Bluetooth and light sleep" above.
