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
| `sleep calc <awake_mA> <sleep_mA> [period_s]` | your two meter readings → the report's numbers and bullet |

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
| 11 | first settled voltage (4 frames dropped, then one read) | * |
| 12 | LED restored | |
| 13 | P3T1755 configure over I2C (includes its status print) | |
| 14 | sampler restarted; advertising restarts on the next loop pass | |

`*` marks the steps a real wake-probe-sleep cycle would also do. Their sum is
the **probe cycle**, the on-time per probe. The rest belong to this test.

**Where you see the steps.** The app's monitor runs over BLE, and the link is
down from step 2 until after step 14. So:

- before the link drops, the `sleep` reply lists the plan in the app;
- on USB serial, each step prints as it happens. Steps 4–6 and 9–11 print as a
  group straight after the group, because printing between them would add UART
  time to the step being timed;
- after the wake, reconnect the app and send `sleep last`. Every step, its
  result and its duration are kept in RAM until the next sleep or a reboot.

Example (`sleep last`):

```
sleep last: sleep # 1 this boot, 60 s asked (forced) - * = part of a real wake-probe-sleep cycle
sleep:   1 reply sent to the phone (flush wait)        ok        1503.112 ms
sleep:   2 BLE link dropped, advertising stopped       ok          41.020 ms
 ...
sleep: * 11 first settled voltage (4 frames dropped)   ok           1.402 ms  12.613 V
 ...
sleep: probe cycle (the * steps) = 21.877 ms awake; at one probe every 300 s that is 0.0073 % of the time
```

(The numbers above are illustrative, not measured.)

If the ADC answered before the sleep and does not answer after it (two
tries), the board restarts rather than carry on measuring nothing; serial says
so first. `AdcSense::configure()` now marks the part awake after an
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
4. **Sleep:** in the developer-mode monitor send `sleep force`. The plan comes
   back, then the link drops about 1.5 s later.
5. **Note the sleep current** once it has settled, after about 5 s. If you can,
   also measure U4's output (+3.3 V analog) during the sleep: it should read
   about 0 V. A reading of several volts means the rail is being back-fed (see
   below).
6. **Wake:** about 60 s later the current rises and the board advertises again.
   Reconnect and send `sleep last`. Note the probe cycle (ms) and check that
   every step says `ok` and that the voltage on step 11 is the battery's.
7. Repeat steps 4–6 at least three times and report the range.
8. **The bullet:** `sleep calc <awake_mA> <sleep_mA>` with your step 3 and
   step 5 readings. It prints the figures and a sentence like:

   ```
   sleep calc: bullet -> Sleep mode draws 0.90 mA idle; probing every 5 min it uses 2.0 % of the always-on charge (0.022 vs 1.080 Ah/day)
   ```

   (That example used 45 mA and 0.9 mA and a 25 ms probe. Your numbers decide yours.)

The arithmetic, if you would rather do it by hand (T = 300 s, t = probe cycle):

```
average mA     = (I_awake * t + I_sleep * (T - t)) / T
Ah/day         = average mA * 24 / 1000
% of always-on = average mA / I_awake * 100
```

Using the BLE-on current for the probe's few milliseconds overstates the
probe's share, because the probe runs with the radio off. So the result is
conservative.

**What the probe time includes and leaves out.** It includes the 10 ms rail
settle, which is a conservative margin and not a datasheet figure. It also
includes the four settle frames, and the one or two lines `AdcSense::configure()`
prints (the UART FIFO absorbs most of that). It leaves out the chip's own
wake-up latency, which software cannot time. A real probe could be shorter once
the rail settle is checked on a scope.

`slept ... ms by millis()` in the summary tells whether the ESP32's clock kept
time through the sleep, which the 5-minute timer will rely on. About 60000 for
a 60 s sleep means it did. A few milliseconds means it did not, and the timer
would need the RTC instead. `wake cause` should say the timer.

**If the board does not advertise within about 10 s of the expected wake,**
press EN or power-cycle it, then send `crash`: it says whether and why the
board reset. The sleep-current reading taken during the minute is still valid.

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
  server cleanly afterwards.
