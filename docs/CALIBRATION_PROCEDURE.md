# Per-board calibration procedure (V2)

What each calibration fixes, how to do it, and when to accept the result. Written from
the 2026-11-17 chamber run (`docs/CALIBRATION_2026-11-17.md`). Run every step on EVERY
board; no value is copied between boards.

Commands are typed in the serial console or in the app's Developer Mode terminal (same
console). `cal` with no argument prints the board's current calibration: do that
first and last, and keep both printouts with the results.

## 0. Before you start

- Record: board device id, firmware version, DevKit flash size (Developer Mode shows it),
  which physical shunt is fitted (part number, tolerance), and every reference
  instrument with its accuracy on the range you use.
- Run `cal` and write down: volts trims, shunt, zero counts and zero temperature, itc,
  and **temp offset**. Do not run `cal reset` unless you mean to redo every step, since it
  clears all of them.
- Keep the board powered and connected to the phone the way it runs in the car. Its
  self-heating, and so its temperature reading, depends on that.

## 1. Voltage (minutes; usually nothing to do)

1. Power the board from a bench supply. Put a 4.5-digit or better meter directly on the
   board's battery terminals.
2. Step 11.0 to 14.5 V in 0.5 V steps. At each step record the meter reading and the board's reading.
   Compute the error against the **meter**, not against the supply's setpoint.
3. Accept if every error is within +-2 mV over 11-14.5 V. The V2 board measured 0 to +1 mV
   uncalibrated.
4. Only if not: at about 12.6 V, `cal volts <meter reading>`. Then repeat step 2.

## 2. Current zero (minutes)

1. No current through the shunt. On a car, take the vehicle cable **off the busbar**;
   engine-off is not zero current. On the bench, disconnect the load.
2. `zero`, or Developer Mode "Zero". Do **not** use the bench override or `zero force` on a
   board with a shunt fitted. Those exist for a bench board with H1/H2 unpopulated, and they
   accept a zero that contains real current.
3. Record the zero counts and the temperature it was stamped with.

## 3. Current zero temperature coefficient, `cal itc` (one to three hours)

Each board's offset drifts its own way with temperature. Measured so far: chamber board
+2.97 mA/C, Camry about -1.1, Corolla about 0, old V1 board +11. Uncorrected, 10 C away
from the zero temperature is worth 10-110 mA.

1. Still no current through the shunt, after step 2.
2. Bring the board to at least three temperatures spanning at least 40 C, for example
   about 0, 25 and 55 C board temperature. Soak each for at least 20 minutes: the board
   settles in 3-4 minutes, but the shunt and wiring are slower.
3. At each temperature: `zero measure 4096`. It stores nothing. It prints the offset and,
   when you are at least 10 C from the zero temperature, the **implied itc with the correct
   sign**.
4. Fit a straight line to the offset in counts against board temperature. Its slope is
   the itc in counts/C. A hand calculation from apparent current has the opposite sign:
   itc = -(apparent mA/C) / 0.143.
5. Accept if the line leaves at most 70 counts (10 mA) at every point across -10 to 60 C.
   Then `cal itc <slope>`.
6. Check it: one more `zero measure` at a fourth temperature should read within 10 mA of
   zero.
7. The app narrows its current band only for an itc measured on that board. Record that it
   was measured this way.

## 4. Current gain, `cal shunt` (needs a better reference than the 2026-11-17 run)

1. Reference: a 0.1 %-class shunt and meter, or a DC current meter specified to 0.2 % or
   better on the range used.
2. Pass 10, 25 and 50 A through the board's shunt and the reference in series. Record
   both readings at each point. The 0-9 A points of the 2026-11-17 run are only 0.9 mV
   across 100 uOhm, where the offset and the 5 mA rms noise still matter.
3. Crank range: on a real start, compare the board's peak current with a reference DC clamp
   or a reference shunt on an oscilloscope. This is the workbook's empty "Oscilloscope" sheet.
4. If the gain is within +-0.3 %, leave the shunt alone.
5. Otherwise: R_true = R_set x (I_board / I_reference). For example, a board reading 1.2 % low on
   100 uOhm means 98.8 uOhm. Run `cal shunt 0.0000988 --ref`. Write the exact value into a
   calibration annotation, because Config reports the shunt in whole micro-ohms.
6. Any change to the shunt steps every r_int and CCA from that moment. Annotate the date
   so the resistance history can be read across it.

## 5. Temperature, `cal temp` (team policy, one rule for every board)

The sensor is accurate (+-0.5 C). The board heats itself by about 6-7 C when powered and
connected (chamber +6.2 to +7.1 C; Camry +8 C at starts before its trim). The consumers
(R25, OCV, coulomb capacity) want **battery** temperature.

1. Pick ONE policy for all boards and write it down. The recommended policy is to trim every
   board by its own measured self-heating, so it reads ambient at rest.
2. To measure a board's self-heating: tape a thermocouple or probe next to the board, not
   the chamber setpoint, in still air, powered and connected as in the car, for at least 30
   minutes. Then `cal temp <reference reading>`. The offset applied is the reference minus
   the raw reading.
3. Before trimming, read the board's current temp offset with `cal`. Do not stack a second
   trim on one already applied. As of 2026-11-20 the Camry board (`1c8f5733cfae`) carries
   about -7 C; the Corolla and chamber boards carry none. From firmware 0.47.0 the trim is
   reported over BLE and shown in Diagnostics.
4. Validate in the car: in the app's Diagnostics, log at least 20 battery-case temperatures
   per car with an IR thermometer or a taped probe, including at least 5 cold-soak mornings and
   at least 5 restarts. Note garage or outdoors with each reading. This is the only way to learn
   the battery's own temperature. It also decides the resistance temperature curve below 25 C
   (`OPEN_WORK.md` E44).

## 6. Record

One row per board per run: date, board id, firmware, the `cal` printouts before and after,
voltage errors, zero counts and temperature, itc fit (points, slope, residuals), gain points,
temperature reference and offset, and each instrument's accuracy. Without the instrument
accuracies a calibration cannot be defended.
