# V1 PCB — hardware findings

Traced from the KiCad netlists on 2026-09-23, not from the PDF plots. Reproduce with:

```bash
kicad-cli sch export netlist --format kicadsexpr -o /tmp/v1.net "V1 PCB.kicad_sch"
```

## 1. PG is shorted to FB and VCC on the built board  (blocks the 5 V rail)

`~/Documents/Senior Design/V1 PCB/V1 PCB/` holds **two** schematics. Only one has
a `.kicad_pcb` beside it, and KiCad pairs a project by basename, so the board
that was fabricated came from **`V1 PCB.kicad_sch`**. `BatteryBuddyV1.kicad_sch`
is an older, unannotated copy.

They disagree about exactly one net, and it is the one that matters:

| | `BatteryBuddyV1.kicad_sch` (not built) | `V1 PCB.kicad_sch` (**built**) |
|---|---|---|
| PG (U1.2) | `Net-(U1-PGOOD)` = PG + **R1 100 k** → VCC_NODE | on `VCC_NODE` **directly** |
| VCC_NODE | C11, R1, FB, VCC | C11, **PG**, FB, VCC |

So on the fabricated board `VCC_NODE` carries **three** LM65625-Q1 pins at once:
PG (2), FB (3) and VCC (4). R1, the 100 k pull-up, exists only in the schematic
that was never built. That is precisely the discrepancy the team remembered.

**Why it stops the converter.** From the LM65625-Q1 datasheet (SNVSCH2A) Table 5-1:

- **PG (2)** — "Open drain output that goes low if VOUT is outside of the
  specified regulation window. **Use a 100 kΩ pull-up resistor on this pin.**"
- **FB (3)** — "Connect to GND to configure 3.3 V fixed output voltage. Connect
  **to VCC to configure 5 V fixed output voltage.** … The regulation threshold
  is 0.8 V."
- **VCC (4)** — "Internal LDO output. Used as supply to internal control
  circuits. **Do not connect this pin to any external loads.** … Connect a high
  quality 1 µF capacitor from this pin to GND."

FB → VCC is therefore **correct and deliberate**: it is how you ask this part
for a fixed 5 V, and BIAS (20) → the VOUT node closes that loop. Nothing is
wrong with the feedback design.

The fault is PG. It is an open-drain output with no pull-up, wired straight onto
the node that is simultaneously the chip's own supply and its output-voltage
configuration strap. Before the output is in regulation — which is every
power-up — PG pulls that node down, which drags VCC toward ground and
re-decodes FB away from its "5 V fixed" strap at the same time. The converter
cannot bring the output into the window while the pin that reports "not in the
window" is holding its own supply down.

The observed **12 V on the 5 V rail** is consistent with the follow-on state: with
FB no longer reading as the VCC strap (pulled down, or lifted by rework), the
decoder falls through to *adjustable* mode against a 0.8 V reference, sees a FB
node far below it, and commands maximum duty — so VOUT ≈ VIN.

### The fix

**Nothing on this board reads PG.** `VCC_NODE`'s only members are C11, the three
U1 pins and the VCC test point; PG is not routed to the ESP32. So the repair is
to **isolate U1 pad 2 and leave it open** — an unconnected open-drain output is
harmless. No 100 k is needed on V1.

Geometry, for planning the cut: U1 is at (167.44, 84.93) rotated 90°, and pads
2/3/4 land in a row at y ≈ 86.13, x ≈ 166.44 / 166.94 / 167.44 (0.5 mm pitch).
There are **no track segments** on VCC_NODE — the three pads are joined by a
small F.Cu zone spanning x 166.3–167.6, y 85.80–86.50, with a leg running down
to C11 at (166.60, 87.47).

⚠️ A straight cut between pads 2 and 3 also strands **C11 on the PG side**,
because C11's pad sits at x = 166.60, left of the midpoint. C11 is the required
1 µF VCC decoupling capacitor, so after the cut run a fine wire from C11's
VCC_NODE pad to the VCC test point or pad 4. Confirm the exact geometry in
pcbnew before cutting — RZT0020A is a WQFN, so there are no leads to lift.

### For V2

Either restore R1 (100 k, PG → VCC) as `BatteryBuddyV1.kicad_sch` had it, or —
better — route PG to a spare ESP32 GPIO through the 100 k so the firmware can
actually tell whether the rail is good. Leaving it unconnected is also valid.

Note that `BatteryBuddyV1.kicad_sch` is **not** simply the correct version: in
that copy `EN_NODE` (EN + all the input bulk caps) and `VIN_NODE` (VIN1/VIN2)
are separate nets, so the input pins are neither bypassed nor connected to the
12 V connector. Each schematic has one defect the other does not. V2 wants
`V1 PCB`'s power wiring **plus** `BatteryBuddyV1`'s R1.

## 2. Do not power the ESP32 from that rail until it measures 5 V

`+5V_ANALOG_IN` feeds **J1.19 — the DevKit's 5V/VIN pin** — and U4's input
(LM1117-3.3, TO-252). While the rail sits at 12 V, the DevKit's onboard
regulator and U4 are both dropping 12 V instead of 5 V. U4 still produces a
correct 3.3 V (the LM1117 is rated to 15 V in), so the ADC and temp sensor are
properly supplied — but both regulators are dissipating roughly three times
what they were designed for. Probe **TP2 (`5V_TEST`)** and confirm ~5.0 V before
trusting the rail.

## 3. The battery divider ratio is 1/15, not 0.0611

`BATT_DIVIDER_AIN1P` = R4 (14 k) from VBAT_IN, R5 (1 k) to GND → the node sees
**R5/(R4+R5) = 1/15 = 0.0667** of the battery. `AIN1N` sits at AGND through
R6 (931 R), which is there to **match the divider's 14k‖1k = 933 R source
impedance** — a balanced pseudo-differential input — and is not part of the
division.

The ESP-IDF firmware in the app repo uses `DIVIDER_RATIO 0.061125`, derived from
R4 and R6. That pairs the top of the divider with the other input's balancing
resistor and reads **9 % low** — 1.1 V on a 12.6 V battery. `src/AdcSense.cpp`
here uses 1/15.

## 4. Two current-scale numbers still need a bench measurement

- **MAX40056 gain.** IC1 is a `MAX40056UAUA+`. The family splits F = 50 V/V,
  T = 20 V/V, U = 10 V/V, so this should be **10**. The ESP-IDF firmware uses 20
  with a comment claiming that is the U gain — 20 is the T. One of them is
  wrong by exactly 2×; `AdcSense.cpp` assumes 10 and says so.
- **Shunt resistance.** The shunt is **not on this PCB** — H1/H2 (`Shunt+` /
  `Shunt-`) are terminals for an external one, so its value is not in the
  schematic and cannot be inferred from it.

Settle both at once: pass a known steady current and compare `amps()` with a
clamp meter. A ratio of exactly 2 means the gain constant is wrong; any other
constant ratio means the shunt value is.

The current channel itself is soundly designed: the ADC measures
`AIN0P − AIN0N` = `OUT − REF`, and the MAX40056 outputs `REF + gain × Vshunt`,
so wherever REF sits cancels out of the differential reading.
