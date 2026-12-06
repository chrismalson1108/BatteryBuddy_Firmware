# Sleep backbone (0.47.0): measuring quiescent current

A bench tool, not the parked-car sleep. `sleep` puts the board into ESP32 light
sleep with the analog rail off for a fixed time, then it wakes by its own timer
and carries on. It exists so the board's current can be measured in its
lowest-power state for the design verification test. The automatic two-day
sleep and wake on a voltage change are not built (see "Not built" below).

Code: `src/SleepPolicy.h` (pure, host-tested by `test/sleepmode_vectors.cpp`),
`src/SleepMode.h/.cpp` (the sequence), `Ble::dropLinkForSleep()`, the `sleep`
console command.

## What `sleep` does

| step | what | why |
|---|---|---|
| 0 | reply printed, then a 1.5 s wait | so the reply reaches the phone before the radio stops |
| 1 | BLE link dropped, advertising stopped | a link cannot survive light sleep |
| 2 | sampler stopped; ADS131M02 `STANDBY` over SPI; P3T1755 `SD=1` over I2C | each part asleep before it loses power |
| 3 | SPI, I2C, CLKIN (LEDC) released; MOSI/SCLK/CLKIN driven low; MISO/DRDY pulled down; LED off | no output held high into an unpowered part |
| 4 | GPIO27 low: U4 (TPS78433B) EN off | ADS131M02, P3T1755, MAX40056 lose power |
| 5 | `esp_light_sleep_start()`, timer wake after N s | the measurement window |
| 6 | EN high, 10 ms; LED restored; TempSense and AdcSense reconfigured; sampler restarted; advertising restarts | the parts lost their registers with their power |

If the ADC answered before the sleep and does not answer after it (two
tries), the board restarts rather than carry on measuring nothing; the console
says so first. `AdcSense::configure()` now marks the part awake after an
acknowledged RESET. Before 0.47.0 a reconfigure after a STANDBY left it marked
asleep, and the sampler would have dropped every conversion after the wake.

The command is refused unless the car is parked (Resting or ParkedActive) and
no OTA, BLE transfer, crank capture or flash hold is in progress. **On a bench
board use `sleep force`.** A bench board's classifier can sit in KeyOn (a
floating current channel reads hundreds of amps) or Unknown (ADC not
answering), and either would refuse the plain command. `force` waives only the
car state and the flash hold, never an OTA, a transfer or a crank capture. The
refusal message prints the car state and suggests `force` when it would help.

## Procedure

1. **Flash this branch by USB**: `pio run -e batterybuddy_wifi16 -t upload`.
   The upload guard reads the chip and prints the version (0.47.0). A
   WROOM-32E N16 is 16 MB, so the guard passes.
2. **Power from the 12 V input through the meter, with USB unplugged.** USB
   powers the DevKit's 5 V rail and its USB-UART chip and bypasses the meter.
   Put the meter on a fixed mA range. Auto-ranging can brown the board out
   when the current steps down at the start of the sleep.
3. **Normal operation, advertising, no phone:** wait about 30 s after boot and
   note the current range (min to max). The sampler and the 1 Hz work make it
   move.
4. **Connected:** connect the app and note the range again. This is "BT on".
   Let the app's sync finish first: `sleep` is refused during a BLE transfer.
5. **Sleep:** in the app's developer-mode console send `sleep force` (60 s),
   or `sleep 120 force` for a longer window. The reply comes back, then the
   link drops about 1.5 s later.
6. **Note the sleep current** once it has settled, after about 5 s. If you can,
   also measure U4's output (+3.3 V analog) during the sleep: it should read
   about 0 V. A reading of several volts means the rail is being back-fed (see
   below).
7. **Wake:** about 60 s after the link drops, the current rises back to the
   step 3 range and the board advertises again; the app can reconnect.
8. Repeat steps 5-7 at least three times and report the range.

If a serial monitor is attached in a separate run (USB in, for the log, not for
the measurement), the wake prints:

```
sleep: woke after 60012 ms, asked 60000 ms; esp_err 0 wake cause 4 (timer is 4)
sleep: ADC answering - P3T1755 configured - sampler running
```

`woke after` comes from `millis()`. If it reads about 60000 for a 60 s sleep,
the ESP32's own clock kept time through the sleep, which the two-day timer will
rely on. If it reads only a few milliseconds, it did not, and the two-day timer
would need the RTC instead. That is a useful result either way. The `woke
after` line also shows whether the timer, and not something else, woke the
board: `wake cause 4` is the timer.

**If the board does not advertise within about 10 s of the expected wake,**
press EN or power-cycle it, then send `crash` from the console: it says whether
and why the board reset. The sleep-current reading taken during the minute is
still valid; only the wake path would need work.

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
  same current through the pull-up. The U4-output check in step 6 shows
  whether it is happening.

For the report it is fair to say the light-sleep figure is an upper bound set
by the DevKit and the supply chain. A module-on-board design would remove the
DevKit regulator and LED.

## Not built yet

- **The two-day FSM** (sleep after 48 h with no start, no drive and no BLE
  connection). The `millis()` result above tells whether the ESP32's clock can
  time it across sleeps. `SleepPolicy.h` is where its decision belongs.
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
