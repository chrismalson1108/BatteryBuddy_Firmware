# V1 board — what the firmware needs to know

Reviewed 2026-09-23 against the board JLCPCB actually manufactured
(`V1 PCB.kicad_pcb`, 2026-09-13, 68 footprints), read straight out of the copper.

⚠️ **The full electrical review lives with the PCB, not here:**
`BatteryBuddy-Hardware/docs/V2-CHANGES.md` (repo `chrismalson1108/BatteryBuddy-Hardware`).
This file is only the part that changes firmware behaviour.

⚠️ **Do not review this board against the schematics in `~/Documents/Senior
Design/`.** The newest one there is dated 2026-08-20 and has 57 components; the
manufactured board has 68. No schematic on this Mac matches it — it is on Luke's
Windows machine. See `docs/RESOLVED_schematic-was-missing.md` in the hardware
repo for how that was resolved.

## 1. The 5 V rail is stuck at 12 V, and it is a PCB defect

On the manufactured board three LM65625-Q1 pins share one net:

```
VCC_NODE : C11.2, U1.2 (PG), U1.3 (FB), U1.4 (VCC)
```

PG is an open-drain output that the datasheet says needs a 100 kΩ pull-up. Here
it has none, and it sits on the node that is both the chip's internal LDO supply
and its output-voltage configuration strap — so on every power-up, before the
output is in regulation, PG pulls that node down, collapsing VCC and
re-decoding FB off its 5 V strap. The part then falls through to adjustable mode
against a 0.8 V reference, sees FB far below it, and runs at maximum duty, so
VOUT ≈ VIN.

**FB → VCC is correct** — that is how you select fixed 5 V on this part. Don't
change it. The fault is PG alone. This is designed copper, not a solder bridge.

⚠️ **Consequence for bring-up:** `+5V_ANALOG_IN` feeds **J1.19, the DevKit's
5V/VIN pin**. Probe `+5v1` and confirm ~5.0 V before powering the ESP32 from the
board. U4 (LM1117, 15 V max in) still produces a correct 3.3 V from 12 V, so the
ADC, the current amp and the temp sensor are all properly supplied — you can
develop and test `AdcSense` on the present hardware.

## 2. Scale factors

**Battery divider = 1/15.** R4 14 kΩ from the battery, R5 1 kΩ to GND. R6 931 Ω
holds AIN1N at AGND through an impedance matching the divider's 14k‖1k = 933 Ω;
it is an impedance match, not part of the division.

The abandoned ESP-IDF prototype (removed from the app repo in `24488c9`,
2026-09-28) used `DIVIDER_RATIO 0.061125`, derived from R4 and R6. That reads
**9 % low** — 1.1 V on a 12.6 V battery. `AdcSense.cpp` uses 15.0.

**MAX40056 gain = 10 V/V.** Confirmed from the datasheet's Electrical
Characteristics table: nominal gain by suffix is GU = 10, GT = 20, GF = 50, and
IC1 is a `MAX40056UAUA+`. The abandoned ESP-IDF prototype used 20 with a comment
claiming that is the U gain — it is the T, so that firmware read every current 2×
high.

**Shunt resistance is ASSUMED, not measured: 100 µΩ, unverified.** It is
external (H1/H2 terminals), so it is in neither the BOM nor the schematic. The
firmware's default is `kDefaultShuntOhms = 0.000100f` in `src/Calib.h`, chosen
2026-09-24; it can be changed in the field with `cal shunt` without a rebuild.
Check it against a clamp meter with a known steady load before believing any
current. Every amp and amp-hour figure carries this uncertainty, **and** the
uncertainty of the amplifier offset, until `zero` has been run with the vehicle
cable off the busbar. The bench board was documented as zeroed on 2026-10-01;
Luke's installed board remains unverified. Use the safe physical isolation
and verification procedure in [the field checklist](DATA_REVIEW_2026-10-07.md);
engine-off is not zero current, and zero does not verify the shunt gain.

**Measured 2026-11-17** (`docs/CALIBRATION_2026-11-17.md`): at 0-9 A both a V1 and a V2 board
read about 1.2 % low against the workbook's reference, with a +100 ppm/C gain drift, and each
board's zero drifts with temperature in its own sign and size. Not applied: the reference is
about as uncertain as the error, and no crank-range check exists yet. The procedure is
`docs/CALIBRATION_PROCEDURE.md`.

## 3. The analog front end is sound

The ADC measures `AIN0P − AIN0N` = `OUT − REF`, and the MAX40056 outputs
`REF + gain × Vshunt`, so the reference cancels out of the reading. REF is the
part's own internal 1.5 V reference — intended for exactly this 3.3 V supply —
correctly bypassed with C15 10 nF + C16 1 µF as the datasheet specifies, and
driving AIN0N as the datasheet recommends. Input common-mode range is −0.1 V to
+65 V, so the shunt may sit anywhere on a 12 V system.

⚠️ **That is the amplifier's tolerance, not an installation rule.** Where the
shunt sits and where the sense leads and the board's own GND lead (H4) land
decide whether the ground-cable drop of a crank (about 0.1-0.25 V) leaks into
the voltage channel and into the amplifier's common-mode range. The topology
is written down once, in the **Installation topology** section of the
`BatteryBuddy-Hardware` README: shunt on the battery negative post, sense leads
**and** the GND lead to the shunt's battery-side lug, never a body or engine
ground. A crank's `R = dV/dI` is only the battery's if that is how it was wired.

CH0 is current, CH1 is voltage.

## 4. Things the firmware assumes that are true

- P3T1755 A0/A1/A2 to GND → address **0x48** ✓
- I²C pull-ups R18/R19 **2.2 kΩ** to +3.3V ✓ (they exist on the ordered board)
- ADC_CS pull-up R17 10 kΩ ✓ — GPIO5 is a boot strap that must be high at reset
- CLKIN and all three SPI lines through 33 Ω ✓
- RGB LED1 common cathode, 270 Ω ballast, anodes on **GPIO26 / GPIO13 / GPIO16**
  as nets R / G / B — **but `main.cpp` drives R = 16, G = 26, B = 13**, rotated by
  one, because driving them as named produced the wrong colours (see the comment
  above `PIN_LED_R` in `src/main.cpp`; search for the symbol, line numbers drift). `PIN_LED_R/G/B` do
  **not** match the schematic's net names; that is deliberate, not a bug to fix
  without the board in hand ⚠️
- SYNC/RESET pulled high through R12 10 kΩ, so reset is the SPI command ✓
- ADS131M02 CAP pin 220 nF ✓, AVDD/DVDD 1 µF each ✓

## 5. Why the temperature reading looks wrong

⚠️ **MEASURED 2026-11-17, SUPERSEDING THE 2026-09-27 CORRECTION BELOW:** in a chamber at
-40, 0 and +85 C a V2 board read +7.1, +6.2 and +6.8 C above the air, the same sign at both
ends, so it is the board's own heat, not sensor error (P3T1755 is +-0.5 C). The Camry board
read about +8 C above outdoor air at starts until it was trimmed with `cal temp` (about -7 C,
2026-11-08). Boards now carry different trims; one policy for every board is in
`docs/CALIBRATION_PROCEDURE.md` section 5, and the data in `docs/CALIBRATION_2026-11-17.md` section 4.

⚠️ **CORRECTED 2026-09-27 BY CHRIS, WHO BUILT THE BOARD: the sensor is placed
as far from the regulators and the ESP32 as the layout allows**, so the
paragraph below overstates the self-heating. Treat the reading as usable. It
was tested rather than assumed: temperature-correcting the OCV relaxation to
25 C with it took the out-of-sample prediction error from +4.6 mV to -0.1 mV
over a 137-minute rest, which a sensor dominated by regulator self-heating
could not have done. It is still not ELECTROLYTE temperature - it tracks the
engine bay with roughly a 40-minute time constant, and a battery cannot - so it
remains the wrong thermal mass for anything that depends on the battery's own
temperature.

The original note, kept because its reasoning about self-heating is still the
right reasoning, just not the right placement:

It is probably correct, and measuring the wrong thing. The P3T1755 is on the
PCB, a few millimetres from the LM1117, the buck and the ESP32, so it reports
**board** temperature. Battery state-of-charge and CCA depend on **electrolyte**
temperature. Expect a reading that is several degrees high and that climbs after
power-up as the regulators warm.

Do not "calibrate" that away with an offset — it is not an offset, it is
self-heating that varies with load. Either state plainly that the figure is
board temperature, or V2 brings out a header for an external sensor on a lead.
See §6 of `V2-CHANGES.md`.

### What the firmware does with it (known limitation, not a defect to patch)

⚠️ **The temperature is the BOARD's. The electrolyte temperature is unknown.**
`g_temp_c` is the P3T1755's PCB temperature, cached at about 1 Hz, and it is the
input to every temperature compensation in the firmware: the coulomb counter's
capacity factor (`soc::capacityFactor`), the crank resistance normalisation
(`est::normaliseR0` via `est::tempFactor`) and the OCV temperature correction.
Nothing in the firmware measures the battery's own temperature, so those
compensations are **unvalidated**, not "known to be wrong by N degrees": on the
one board with data the sensor read 30-67 °C in the engine bay, and what the
electrolyte did is not recorded anywhere.

What that does today: the resistance normalisation divides a crank's measured
resistance by a factor that is about 0.95 at the hottest recorded crank (63 °C
board temperature), i.e. it raises R by roughly 5 % and so lowers SOH. If the
electrolyte was cooler than the board that is an over-correction; if it was not,
it is right. No SOH error caused by this has been demonstrated, and none can be
until the battery's own temperature is measured. The wire field is board
temperature, and the app has to label it that way. Do not fix this with an
offset; the fix is V2's external sensor, or carrying board and battery
temperature as separate fields and dropping the qualifier a tier while only the
former exists.

## 6. A power saving that was tried and switched OFF

⚠️ **STANDBY duty-cycling is disabled in the firmware.** Putting the ADC into
STANDBY while parked made it come back converting zeros: the board then read
0.0000 V and 0 A, intermittently, with frames and CRC still passing, until a
reboot. Three wrong diagnoses (dead ADC, bad resistor, heat damage) were shipped
before that was found (commit `20df30b`, 2026-09-25). `car::dutyFor()` in
`src/CarState.h` now returns "continuous" for every state; the intended policy is
kept as `dutyForWhenProven()` and must be proven on hardware across many park
cycles before it is switched back. The numbers below are the datasheet's, which
is exactly why they were not enough.

The ADS131M02 draws 1.8 mA AVDD + 0.27 mA DVDD in high-resolution mode and
**0.3 µA + 1 µA in standby**. The `STANDBY` (0x0022) and `WAKEUP` (0x0033)
commands are already in `AdcSense.cpp`'s command table. On a parked car the
whole board is about 13 mA off the battery — 9.4 Ah over a 30-day park — so
every milliamp is real. The MAX40056 is the bigger load at 6 mA typical and has
no shutdown pin; V2 addresses that with a switchable LDO.

## 7. Things the firmware assumes that are NOT true

- `main.cpp`'s pin table had **L14/L15 swapped** (GND and GPIO13). The pin
  *constants* were right and the board is right; only the comment was wrong.
  Fixed 2026-09-23 — it mattered because anyone wiring V2 from that table would
  have put a driven output onto GND.
- The **P3T1755 ALERT pin is genuinely unconnected**, as `TempSense.h` says, so
  all temperature limits must be done in firmware.
- **MAX40056 COP (pin 2) is unconnected**, so the overcurrent comparator can
  never be read. Its threshold divider is correct; only the output is missing.
  Nothing to write in firmware until V2 routes it to a GPIO.

## 8. Current sign is compensated in firmware (V1 install)

⚠️ **`kCurrentSign = -1.0f` (`src/AdcSense.cpp`, next to `ampsPerVolt()`) inverts
every current reading in software.** The wire contract is "amps, signed: + =
current INTO the battery (charging)". On the as-built V1 vehicle install the
shunt's two Kelvin sense leads land on H1/H2 the other way round, so the raw
channel reads discharge as positive. That was confirmed on a car on 2026-09-24:
with the alternator running the app reported -16.5 A "discharging", and the
crank, the largest discharge a battery sees, drew an upward spike. The owner's
call, made with the board already installed, was to flip it in code rather than
swap the leads.

What follows from that:

- **The constant is tied to the lead order, not to the board revision.** It must
  flip to `+1.0f` **in the same change** as any lead swap or copper change that
  reverses H1/H2 (the V2 board is meant to fix it in copper). Change one without
  the other and every charge reads as discharge and the coulomb counter runs
  backwards with a plausible magnitude. Equally, do not "clean up" the `-1` on a
  V1 board.
- **Records taken before the fix** carry `kCflagPreSignFix` (`src/Sampler.h`,
  set by the ring migration in `src/Store.cpp`). Their `i_peak` measured the
  alternator, not the starter, so `r_int` and `cca_est` were withheld rather than
  shown wrong. Negating them does not repair them.
- **`tripChg`/`tripDsg` and everything derived from them** (the SOC learning
  step, the trip accumulators) are only meaningful under the corrected sign.
- **The bench gain check can read a NEGATIVE millivolt figure.** Step 3.4 of
  `BENCH-TEST-V1.md` (hardware repo) pushes about 10 mA through 1 Ω across H1/H2
  and reads `shunt: X mV`; `shuntMillivolts()` applies `kCurrentSign` as well, so
  depending on which way the current is pushed the figure reads about -10 mV, not
  +10 mV. It is the **magnitude** that settles the gain, not the sign: about 10 mV
  confirms 10 V/V, about 20 mV would mean the fitted part is a 20 V/V (GT)
  variant. `shuntMillivolts()` divides by the firmware's assumed gain of 10
  (`kCsaGainVperV`), so a 20 V/V part reads double, not half.
