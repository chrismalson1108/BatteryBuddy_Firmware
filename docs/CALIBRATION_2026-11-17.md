# Bench and chamber calibration, 2026-11-17 - what it measured and what to do

Source: `BatteryBuddy_Calibration_Data.xlsx` (Chris and Luke), cross-checked against
the chamber board's own cloud log (board `1c8f5733ce6a`, 2026-11-17 17:45-20:22Z) and
two weeks of in-car data from `1c8f5733cfae` (Luke's Camry) and `1c8f5733ce4a`
(the Corolla). Analysis and adversarial verification: app repo `OPEN_WORK.md` E44.
The per-board procedure that follows from it is `docs/CALIBRATION_PROCEDURE.md`.

Every figure below is a least-squares fit of the board's reading against the
workbook's reference column. Signs are the firmware's: + current reads as charging.

## 1. Voltage - no calibration needed on V2

| Board | Gain | Offset | Error vs meter, 5-16 V | Error vs meter, 11-14.5 V |
|---|---|---|---|---|
| V2, uncalibrated (`v_gain_ppm` 0) | +0.049 % | -6.1 mV | -4 to +2 mV | 0 to +1 mV |
| V1 | +0.106 % | -12.6 mV | -9 to +3 mV | 0 to +3 mV |

- 1 mV is about 0.1 % state of charge. The V2 divider and reference need no trim
  for the charge figure.
- Temperature drift with no load, chamber log: under 6 mV between -10 and +60 C
  board temperature; -12 to -15 mV at -33 and +92 C. Quadratic, peaking near 30 C.
  At most about 0.5 % charge in a car.
- ⚠️ The workbook's "Max error (mV)" column is `|Vbuddy - setpoint|`, not
  `|Vbuddy - Vsupply|`. It reports 11 mV where the real worst case is 4 mV. Fix the
  formula before the sheet is quoted.

## 2. Current gain - about 1.2 % low, not applied yet

Fit above 1 A (offset-insensitive), against the workbook's "Iload":

| Test | Gain | Reads low by |
|---|---|---|
| V1 board, room 26.8 C | 0.989 | 1.1 % |
| V2 board, room 26.8 C, two runs | 0.987-0.989 | 1.1-1.3 % |
| V2 board, chamber 0 C | 0.985 | 1.5 % |
| V2 board, chamber -40 C | 0.980 | 2.0 % |
| V2 board, chamber +85 C | 0.992 | 0.8 % |

- Both board versions read about 1.2 % low. That points at something they share:
  the shunt, or the "Iload" reference itself.
- The gain rises about +100 ppm/C. The MAX40056 is specified under 0.5 % gain error
  over its whole range, so the drift most likely comes from the shunt or copper in
  the Kelvin path. Whether the shunt was inside the chamber is not recorded.
- Effect if real: every r_int reads 1.2 % high and every CCA estimate 1.2 % low,
  about 1-2 health points. Coulomb counts move 1.2 % of throughput.
- **Not applied (`cal shunt`), deliberately.** The reference is probably a 0.5-1.5 %
  class instrument on a 10 A range, the same size as the error. Only 0-9 A was
  tested (0-0.9 mV across the shunt), while starts run at 750-960 A. The
  workbook's oscilloscope/crank section, the only crank-range check, is empty.
- `cal shunt` stores a float, but Config reports it as whole micro-ohms
  (`lroundf(shunt*1e6)`), so 98.8 uOhm reads back as 99. Record the exact value in
  a calibration annotation when it is set.

## 3. Current zero - drifts with temperature, differently on every board

Chamber board `1c8f5733ce6a`, re-zeroed at 14 C board temperature before the runs:

| Chamber air | Board reading | Apparent current at 0 A |
|---|---|---|
| -40 C | -32.9 C | -111 mA |
| 0 C | 6.2 C | -13 mA |
| (two zeros 7 days apart) | 28 C vs 14 C | +44 mA |
| +85 C | 91.8 C | +245 mA |

Idle log over the whole day: +2.97 +- 0.06 mA/C across -33 to +92 C board temperature.
The two cars, parked at least 3 h after engine-off:

| Board | Slope | Range |
|---|---|---|
| `1c8f5733cfae` (Camry) | -1.08 mA/C (95 % CI -1.34 to -0.84; method-sensitive) | 8-32 C |
| `1c8f5733ce4a` (Corolla) | -0.08 mA/C (CI -0.53 to +0.39) | 24-47 C |
| `441d644f733a` (old V1, for reference) | +11 mA/C | |

- **Sign and size are per part.** Never copy an itc between boards: the chamber
  board's would make both cars worse.
- A linear `cal itc` is enough. Fitted 15-35 C on the chamber board, it leaves
  3-11 mA at 0 to -10 C and 7-14 mA at 60 C, against 70-130 mA uncorrected.
- Every board still has itc 0 (`device_calibration.itc_counts_per_c`).
- Sign: `amps = (raw - zeroNow) * k * kCurrentSign` with `kCurrentSign = -1`, and
  `zeroNow = z + (T - T0) * itc`. So **itc = -(apparent mA/C) / 0.143**. `zero
  measure` reports the implied itc with the correct sign. (The console help before
  firmware 0.47.0 gave the opposite sign.)
- The Camry's current zero (2026-11-08, -347 counts @ 16 C) was taken in the car,
  17.8 h into a park, through the bench override, so it contains some of the car's
  own draw. Re-zero it with the vehicle cable off the busbar.

## 4. Temperature - the sensor is right, the board heats itself

| Chamber air | Board plateau | Offset |
|---|---|---|
| -40 C | -32.86 C (sd 0.04, n=73) | +7.1 C |
| 0 C | 6.21 C (sd 0.04, n=38) | +6.2 C |
| +85 C | 91.77 C (sd 0.06, n=31) | +6.8 C |

- The P3T1755 is specified to +-0.5 C from -20 to 85 C. The offset has the same sign
  at -40 and +85 C, so it is heat from the board, not sensor error: about 0.5-0.7 W
  at 10-13 C/W. This supersedes the 2026-09-27 note in `HARDWARE_FINDINGS.md` section 5
  that the self-heating was overstated.
- The board follows a step in air with a first-order time constant of about 3-4 min.
- **The car shows the same heating.** Before 2026-11-08 the Camry board read about
  +8 C above outdoor air at starts and +10 C at night.
- **Boards now carry different trims.** At 2026-11-08 18:36Z the Camry board's
  reading stepped 23.19 -> 16.06 C in 27 s with no reboot: a `cal temp` of about
  -7 C. Since then it reads within 0.1 C of air at cold-soak starts. The Corolla and
  chamber boards show no such step. Firmware 0.47.0 reports the trim over BLE; before
  that, read it with `cal` in the Developer Mode terminal.
- The Corolla board reads 11-21 C above outdoor air even after long parks and held
  24-26 C for 30 h while the air swung 6-19 C: about 7 C of untrimmed self-heating
  plus a temperature-buffered space (a garage is the likely explanation, unconfirmed).
- No car board has been below 8 C yet, so the firmware's <= 0 C health cut-off has
  not run in the field.

## 5. Still unknown (answer these before the next calibration run)

- Was the shunt inside the chamber? Which instrument gave "Iload", and what is its
  accuracy on each range?
- Was the chamber's "actual temp" measured at the board, or is it the setpoint? Was
  the board in its enclosure, and streaming over BLE (its power, hence its
  self-heating, depends on that)?
- Which V2 board was used for the voltage sweep?
- Is the same physical shunt fitted to the V1 and V2 bench rigs? Part number and
  tolerance?
