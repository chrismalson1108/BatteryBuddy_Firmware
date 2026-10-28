# Chemistry-aware OCV table: what is in `kOcvTable` today, and how to populate it properly

> **STATUS: scoped/designed, not implemented.** No table value was changed. Written
> 2026-10-27 (overnight job 20261027-231714-ed7a) against firmware `main` 97143b7
> (0.39.0) and app `origin/main` 10e0ad8. Chris's request #10.

## TL;DR

- **Fleet today:** all 6 commissioned batteries are Flooded (`batteries.chemistry = 0`,
  bb-read 2026-10-27). That is the one row that is sourced data, so no live SOC is
  running on a placeholder curve yet.

- **The plumbing is fully chemistry-aware and has been since D1 (2026-10-01).**
  - The wire `Chemistry` byte (Flooded 0, AGM 1, EFB 2, Gel 3) is commissioned by the
    app.
  - `kOcvTable[4][5]` (`src/Estimate.h:104-109`) is indexed by that byte.
  - `socFromOcv` / `ocvFromSoc` use it.
  - The app's `OCV_TABLE` (`src/domain/chemistry.ts:57-62`) is byte-for-byte the same,
    and both are pinned by `test/ocvsoc_vectors.cpp` against the app's
    `ocvSocVectors.json`.
- **The four rows are NOT duplicates. They are four different curves.**
- **Only one of the four is sourced data.** The other three are labelled `[ROT]`
  (rule of thumb) in the code itself:
  - **Flooded:** the BCI table. Five real points.
  - **AGM:** a **straight line** from 11.80 to 12.85 V. The 25/50/75 % points are pure
    interpolation (12.0625, 12.325, 12.5875). It is not a measured curve.
  - **EFB:** **Flooded + 0.03 V** at every point. The research doc calls it "the
    weakest number in section 1". **No published EFB-specific curve could be found to
    support it** (section 3).
  - **Gel:** a **straight line** from 11.77 to 12.85 V. **No source found supports
    11.77 V at 0 %.**
- So the honest summary is: **structurally chemistry-aware, populated with one sourced
  curve and three placeholders that differ from it.**
  - That is better than duplicates, because AGM and Gel are at least shifted in the
    right direction at the top.
  - It is worse than it looks, because the mid-range (where most rested readings land)
    is a linear guess for three chemistries.

---

## 1. Exactly what is in the table today

From `src/Estimate.h:104-109`, in volts at 25 C, rested. The firmware comment cites
`docs/research/soc-soh-science.md` Appendix A/C in the app repo.

| Wire byte | Chemistry | 0 % | 25 % | 50 % | 75 % | 100 % | Provenance (the code's own words) |
|---|---|---|---|---|---|---|---|
| 0 | Flooded | 11.89 | 12.06 | 12.24 | 12.45 | 12.65 | "BCI table, verified" |
| 1 | AGM | 11.80 | 12.0625 | 12.325 | 12.5875 | 12.85 | "[ROT] 12.85 = midpoint of 12.8-12.9, 10.5 mV/%" |
| 2 | EFB | 11.92 | 12.09 | 12.27 | 12.48 | 12.68 | "Flooded + 0.03 V [ROT], weakest number in section 1" |
| 3 | Gel | 11.77 | 12.04 | 12.31 | 12.58 | 12.85 | "[ROT] 12.85 anchor, 10.8 mV/% (D1 option a)" |

- **Temperature:** one OCV tempco for every chemistry, `kOcvTempcoVPerC = +0.0013 V/C`
  per 12 V block. The sign is the defensible part; the magnitude is not chemistry-
  specific.
- **Unknown byte:** it falls back to Flooded, with a console line
  (`commissionedChemistry()` in `main.cpp`). The app refuses outright.
- **Consumers:**
  - `socFromOcv` drives every OCV anchor of the coulomb counter
    (`est::ocvAnchorDecision`).
  - `sohGate`'s `LowSoc` (SOC > 70 % before a crank counts for SOH) uses it.
  - So the chemistry row changes **both SOC and which cranks feed SOH**.

### How much the placeholders matter (computed from the table)

| A rested reading of 12.40 V at 25 C | SOC from the table |
|---|---|
| Flooded | 69 % |
| AGM | 57 % |
| EFB | 66 % |
| Gel | 58 % |

That is a 12-point spread from the chemistry byte alone, and three of the four rows
producing it are guesses. The same 12.40 V is just under the SOH gate's 70 % on every
row, so one bad row can admit or refuse a crank for SOH.

---

## 2. Why the curves really do differ (physics)

- **The relation:** a cell's rested OCV tracks electrolyte specific gravity,
  approximately **OCV/cell ~= SG + 0.84 to 0.845 V** (Engineers Edge; US 2005/0270033).
- **What sets the top of the curve:** the full-charge acid SG.
  - Flooded SLI: ~1.265-1.285.
  - AGM: ~1.280-1.300, per Cellpower's VRLA introduction. A 1.30-1.32 figure is often
    repeated, but no manufacturer source for it was found.
  - Gel: ~1.28 +/- 0.01, per an Exide GEL datasheet.
- **What sets the bottom:** the SG at full discharge, a design choice of acid volume
  against plate.
- **What sets the shape:** acid starvation (AGM and Gel are acid-limited, flooded is
  plate-limited) and **stratification**. Stratification is EFB's documented weakness:
  Midtronics notes that a poorly charged EFB "may [show an] OCV increase even though
  the Specific Gravity does not increase".
- **The consequence:** the per-chemistry differences are real, but **they vary by
  design and by age as much as by chemistry**. Lifeline's manual says its table is
  "applicable for aged batteries", and that a new AGM rests near 2.17 V/cell (13.0 V)
  at full charge.
  - A single "AGM" curve is therefore an average over designs, not a constant.
  - That argues for a per-battery correction (section 5, step 4) on top of whatever
    table ships.

---

## 3. What credible published data exists (research 2026-10-27)

All figures are quoted as published, 12 V block. "n/a" means not stated.

### Flooded

| Source | 0 | 25 | 50 | 75 | 100 | Conditions |
|---|---|---|---|---|---|---|
| BCI table, via Battery University BU-903 and other reproductions | 11.89 | 12.06 | 12.24 | 12.45 | 12.65 | rested 4 h min / 24 h recommended; SG ref 80 F |
| Trojan T-1275 flooded deep-cycle datasheet (2016-08-26) | n/a | n/a | 12.10 | n/a | 12.73 (SG 1.277) | no temperature stated |

**Current row = BCI. Keep it.**

### AGM

| Source | 0 | 25 | 50 | 75 | 100 | Conditions |
|---|---|---|---|---|---|---|
| Trojan 31-AGM datasheet | 11.64 | 11.94 | 12.24 | 12.54 | 12.84 | no rest time stated |
| Lifeline (Concorde) Technical Manual 6-0101 Rev F (2019-05-06) p.32 | < 11.58 | 11.9 | 12.18 | 12.48 | > 12.78 | >= 4 h rest, 25 C, "aged batteries"; new ~13.0 V |
| East Penn / Deka Commercial VRLA Tech Guide (2007), one VRLA column for AGM **and** Gel | 11.80 | 12.00 | 12.30 | 12.60 | >= 12.8 | warns OCV is skewed by recent charge/discharge |
| Discover Battery web table, AGM | < 11.80 | > 12.00 | > 12.30 | > 12.60 | > 12.80 | 24 h rest |
| Optima (maintenance page / blog 2020) | | | | | RedTop > 12.8; YellowTop > 13.0 | |

### EFB

**No manufacturer OCV-SOC table specific to EFB was found** (Varta, Exide, Clarios,
Bosch, Stryten and Midtronics were searched).

- The only EFB-specific technical statement found is Midtronics' warning that
  stratification decouples OCV from SG.
- That argues for **lower confidence** in an EFB OCV reading, not for a different
  curve.
- **The +0.03 V offset has no source.**

### Gel

| Source | 0 | 25 | 50 | 75 | 100 |
|---|---|---|---|---|---|
| Discover Battery web table, Gel | < 11.80 | > 12.00 | > 12.35 | > 12.65 | > 12.85 |
| Deka 2007 VRLA column (same as AGM) | 11.80 | 12.00 | 12.30 | 12.60 | >= 12.8 |
| Sonnenschein Gel handbook (storage) | | | | | recharge below 12.42 |
| FIAMM Gel Engineering Manual | plot only, ~1.95-2.15 V/cell, 24 h rest, no numbers in text | | | | |

### Where the sources disagree

1. **AGM 100 %:** 12.78 (Lifeline, aged), 12.8 (Deka, Discover, Optima RedTop),
   12.84 (Trojan) and 13.0 (Lifeline new, Optima YellowTop). That is a ~0.2 V spread
   by design and age.
2. **AGM's shape:** Trojan's AGM is linear at 0.30 V per 25 %, with 0 % at 11.64.
   Deka and Discover are not linear and are equal to flooded at the bottom (11.80 /
   12.00).
   - **No two AGM sources agree on the 0-25 % end.** The table's AGM 0 % (11.80) sits
     between them.
   - Most real readings are above 50 %, where the sources agree within ~0.06 V.
3. **Gel against AGM:** Discover puts Gel 0.05 V above AGM at 50-100 %. Deka uses one
   column for both.
4. **Rest time** varies from 4 h (Lifeline) to 24 h (Discover, FIAMM). The board's
   65-minute OCV extrapolation is its own method, and its result is compared against
   all of these.
5. One Exide "charging and storage" table found online lost its column headers in
   extraction. **It was not used.**

**No peer-reviewed per-chemistry OCV-SOC table was found.** Every source above is a
manufacturer document or a reproduction of the BCI table.

---

## 4. What the table should become (proposed; not committed)

The principle is the one the codebase already follows: **sourced rows only, every
point cited, placeholders labelled as such, and the uncertainty carried into the SOC
range rather than hidden.**

| Row | Proposal | Basis | Confidence |
|---|---|---|---|
| Flooded | **Unchanged** (BCI) | BCI | defend |
| AGM | **Replace the straight line with the Deka/Discover VRLA points: 11.80 / 12.00 / 12.30 / 12.60 / 12.80**. Carry the Trojan and Lifeline spread (about +/-0.06 V mid-range, up to ~0.2 V at 0 % and 100 %) into the qualifier's OCV-band term | two independent manufacturer tables that agree; the current line was interpolated, not sourced | moderate |
| EFB | **Make it identical to Flooded** (remove the unsourced +0.03 V) **and widen the OCV-band term for EFB** for stratification | no EFB curve exists in the literature found; Midtronics' stratification note | low (labelled) |
| Gel | **Discover Gel points: 11.80 / 12.00 / 12.35 / 12.65 / 12.85**, with Deka's VRLA column as the alternative. Same band treatment as AGM | two sources, 0.05 V apart | moderate-low |

These values are **candidates for Chris's decision, not a change.** For example, the
AGM row moves 12.40 V only from 57 % to 58 %, but 12.00 V from 19 % to 25 % (computed):
the change is concentrated at the low end, which is where a low-charge alert fires. That
is a visible change for every AGM owner, and it needs the same release-note treatment D1 got.

---

## 5. Plan for populating the table correctly

### Step 1: one decision, recorded

Chris picks the rows. The default is the section 4 table, recorded as a new D-number
in the app repo's `OPEN_WORK.md`, as D1 was.

### Step 2: change both sides in one release

The table is part of the cross-repo contract, even though it is not a wire field:

- `src/Estimate.h` `kOcvTable` and its comment block, one source per row.
- The app's `src/domain/chemistry.ts` `OCV_TABLE`, the same commit pair.
- The golden vectors on both sides: `test/ocvsoc_vectors.cpp` and the app's
  `__tests__/fixtures/ocvSocVectors.json`. These change deliberately, with the old
  and new SOC for a few representative voltages per chemistry written into the PR.
- `test/shared_vectors.h` is generated from the app's fixtures
  (`scripts/backtest/emit-firmware-vectors.mjs`). Regenerate it, never hand-edit it,
  and run `python3 -I scripts/check_shared_vectors.py --app <app>`.
- `sohGate`'s `LowSoc` uses the same table. Re-run the SOH replay (`crankgate` /
  `soh` shared vectors) over the 105 stored cranks and report how many change
  admission. **Fleet check (bb-read, 2026-10-27): all 6 rows in `batteries` are chemistry 0,
  Flooded.** So an AGM / EFB / Gel row change moves **no live battery's SOC today**. It
  matters from the first non-Flooded commissioning, such as the AGM reference battery
  in req #9.
- **Bump `src/Version.h`**: SOC is app-observable.

### Step 3: carry the uncertainty, don't hide it

- The app's qualifier already has an `ocv-band` term (QualifiedFigure's constituents
  "resting-voltage terms").
- Add a per-chemistry **table-uncertainty** volts term:
  - Flooded: small (BCI).
  - AGM / Gel: the source spread.
  - EFB: the widest.
- An EFB SOC then reads as a wider range, rather than the same precision as Flooded
  on a guessed curve.

### Step 4: per-battery learning (the long-term answer)

A table is an average over designs. The board already has the two measurements that
fix an individual battery's curve:

- a **known-full point**: the end of an absorption charge (charge current tapering
  below ~2 % C at > 14.2 V) followed by a 65-minute OCV reading;
- **coulomb-counted Ah** between two rested OCV readings.

**Proposed:**

- A per-battery **top offset**: measured full OCV minus the table's 100 % point.
  - It is learnt only from qualified full-charge events.
  - It is bounded to +/-0.25 V.
  - It applies proportionally (full at 100 %, zero at 0 %).
  - It is stored with the battery's commissioning, so a swap resets it, as the Rin
    baseline does.
- **Mid-curve learning is out of scope** until the capacity / `learn()` work (D8,
  `kLearnEnabled = false`) is revisited. Both need trustworthy Ah, which needs a
  verified zero and shunt gain (`DATA_REVIEW_2026-10-07.md`).

### Step 5: validation (needs hardware Chris does not have yet)

- An **AGM reference battery**, the same one req #9 needs, on the bench:
  1. Full charge.
  2. 24 h rest.
  3. OCV, then a measured discharge in 10 % steps with 24 h rests. That takes about
     10-12 days.
  4. Repeat at one other temperature if possible.
- That produces a measured AGM row against which the section 4 candidate is checked.
  **It cannot be faked**: until it exists, AGM / Gel / EFB stay labelled
  rule-of-thumb in both code comments and the app's provenance sheet.

---

## Sources

- **Firmware:** `src/Estimate.h:80-160` (kOcvTable, kOcvTempcoVPerC, socFromOcv,
  ocvFromSoc), `src/main.cpp:391-410` (commissionedChemistry).
- **App:** `src/domain/chemistry.ts:30-62`, `docs/research/soc-soh-science.md`
  Appendix A/C.
- Trojan 31-AGM datasheet: https://www.battery.co.za/wp-content/uploads/2024/04/31AGM_Trojan_Data_Sheets.pdf
- Trojan T-1275 datasheet (2016): https://cdn.autosolar.es/pdf/TROJAN-T1275.pdf
- Lifeline Technical Manual 6-0101 Rev F: https://cdn2.olivertraveltrailers.com/wp-content/uploads/2024/05/30122645/Lifeline-AGM-Batteries.pdf
- Deka Commercial VRLA Tech Guide 2007: https://www.dekabatteries.com/assets/base/2007CommercialVRLATechGuide.pdf
- East Penn VRLA guide: https://www.eastpennmanufacturing.com/wp-content/uploads/Guide-to-VRLA-Batteries-1927.pdf
- Discover Battery OCV table: https://discoverbattery.com/support/learning-center/battery-101/how-can-you-tell-if-a-battery-is-fully-charged
  (reported intermittently unavailable during research)
- Battery University BU-903: https://batteryuniversity.com/article/bu-903-how-to-measure-state-of-charge
- Optima UK maintenance page: https://uk.optimabatteries.com/en-gb/support/battery-care/maintenance-and-storage
- FIAMM Gel Engineering Manual: https://www.fiamm.com/fileadmin//user_upload/Engineering_Manual_GEL_EN.pdf
- Exide GEL ES1600 datasheet (reseller copy): https://www.zajadacz.de/documents/assets_85583968-0d19-457d-94a4-d0c7e7643365_97715156-060f-463e-b161-1762bfb3bbc8.pdf
- Cellpower VRLA introduction V1.0: https://intercel.eu/app/uploads/sites/3/2025/01/Cellpower-VRLA-Introduction-V1.0.pdf
- Midtronics on EFB: https://www.midtronics.com/blog/everything-you-need-to-know-about-efb/
- SG/OCV relation: US 2005/0270033 (https://patents.justia.com/patent/20050270033);
  https://engineersedge.com/battery/specific_gravity_battery.htm

**None of these PDFs is saved in a repo yet.** Per the hardware repo's datasheet
convention (`docs/datasheets/README.md`: file, revision, source URL, SHA-256), save
the Trojan, Lifeline and Deka PDFs before any table change cites them.
