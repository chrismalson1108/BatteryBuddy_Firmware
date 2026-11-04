# Algorithm overhaul, 2026-10: design and feasibility docs

**STATUS: scoped/designed, not implemented.** These are design documents only. No
runtime code changed with them. Chris approved leaving these four items scoped but not
built on the night of 2026-10-27.

| Doc | Request | Headline |
|---|---|---|
| [01-crank-sampling-resolution.md](01-crank-sampling-resolution.md) | #5 | 64 us (OSR 256) is achievable with CLKIN unchanged. Exactly 50 us needs CLKIN 5.12 MHz at twice the noise. The binding limit is ESP32 RAM and core-1 CPU, not ADC, flash or power. No partition change is needed unless the stored trace grows. |
| [02-chemistry-aware-ocv-table.md](02-chemistry-aware-ocv-table.md) | #10 | The four rows differ, but only Flooded (BCI) is sourced. AGM and Gel are straight lines and EFB is Flooded + 0.03 V, all `[ROT]`. Sourced candidate rows and a two-repo plan are inside. All 6 live batteries are Flooded. |
| [03-led-states-and-push-notifications.md](03-led-states-and-push-notifications.md) | #12 | A colour-class plus blink-count LED table, with TempSense kept GREEN. The fault mask goes on the wire as RawState 128 B. Push does not exist: local notifications are ~2-3 days; remote push is ~1.5-3 weeks and useful only for wifi16. |
| [04-failed-start-prediction.md](04-failed-start-prediction.md) | #7, #8, #9 | A per-battery temperature-bin table of raw Rin, starter-circuit R and Imax, with 60-day half-life recency. It predicts V_min = V_rest x R_ext / (R_batt + R_ext) against a learnt per-car floor. tempFactor is used only as a labelled fallback. Validation is blocked on a reference AGM battery. |
| [05-pipeline-flowchart.md](05-pipeline-flowchart.md) | all (presentation) | The end-to-end pipeline as it stands on 2026-10-27, as one mermaid chart for the report and one slide version. Every box is tagged: EXISTING (`main`, 0.39.0), PR #42 / #43 (unmerged, not flashed), BUILT NOT LIVE, DESIGN ONLY, ON HOLD. The two open decisions sit on the chart: D1, the fate of `tempFactor()`, and D2, which "OCV" Chris meant to drop. It ends with eight inconsistencies across PRs #41-#43, among them both firmware PRs claiming 0.40.0 and their combined flash. |
