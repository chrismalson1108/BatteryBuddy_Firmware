# V1 board — what the firmware needs to know

Reviewed 2026-09-23 against the board JLCPCB actually manufactured
(`V1 PCB.kicad_pcb`, 2026-09-13, 68 footprints), read straight out of the copper.

⚠️ **The full electrical review lives with the PCB, not here:**
`~/Documents/Senior Design PCB/v2.0-working/V2-CHANGES.md`. This file is only
the part that changes firmware behaviour.

⚠️ **Do not review this board against the schematics in `~/Documents/Senior
Design/`.** The newest one there is dated 2026-08-20 and has 57 components; the
manufactured board has 68. No schematic on this Mac matches it — it is on Luke's
Windows machine. See `SCHEMATIC-MISSING.md` in the folder above.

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

The ESP-IDF firmware in the app repo uses `DIVIDER_RATIO 0.061125`, derived from
R4 and R6. That reads **9 % low** — 1.1 V on a 12.6 V battery. `AdcSense.cpp`
uses 15.0.

**MAX40056 gain = 10 V/V.** Confirmed from the datasheet's Electrical
Characteristics table: nominal gain by suffix is GU = 10, GT = 20, GF = 50, and
IC1 is a `MAX40056UAUA+`. The ESP-IDF firmware uses 20 with a comment claiming
that is the U gain — it is the T, so that firmware reads every current 2× high.

**Shunt resistance is still unknown.** It is external (H1/H2 terminals), so it
is in neither the BOM nor the schematic. Set `kShuntOhms` in `AdcSense.cpp` to
whatever is bolted on, then check against a clamp meter.

## 3. The analog front end is sound

The ADC measures `AIN0P − AIN0N` = `OUT − REF`, and the MAX40056 outputs
`REF + gain × Vshunt`, so the reference cancels out of the reading. REF is the
part's own internal 1.5 V reference — intended for exactly this 3.3 V supply —
correctly bypassed with C15 10 nF + C16 1 µF as the datasheet specifies, and
driving AIN0N as the datasheet recommends. Input common-mode range is −0.1 V to
+65 V, so the shunt may sit anywhere on a 12 V system.

CH0 is current, CH1 is voltage.

## 4. Things the firmware assumes that are true

- P3T1755 A0/A1/A2 to GND → address **0x48** ✓
- I²C pull-ups R18/R19 **2.2 kΩ** to +3.3V ✓ (they exist on the ordered board)
- ADC_CS pull-up R17 10 kΩ ✓ — GPIO5 is a boot strap that must be high at reset
- CLKIN and all three SPI lines through 33 Ω ✓
- RGB LED1 common cathode, 270 Ω ballast, anodes on **GPIO26 / GPIO13 / GPIO16**
  ✓ matching `PIN_LED_R/G/B`
- SYNC/RESET pulled high through R12 10 kΩ, so reset is the SPI command ✓
- ADS131M02 CAP pin 220 nF ✓, AVDD/DVDD 1 µF each ✓

## 5. Why the temperature reading looks wrong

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

## 6. A cheap power win available today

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
