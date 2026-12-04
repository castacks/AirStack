# M11-SIL-T35 temporal information limit for plume-conditioned forecasting

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP04 and WP06 · predecessor `0c2516513` · branch `ore-ms-orb-development`.

**NO QUALIFIED FORECAST HORIZON.** The far station had supported fixed-world temporal correlation at nominal 12.5 and 25 ms. At those lags, the two frozen models produced small forecast differences, temporal-kernel uncertainty exceeded the effect of width on the forecast mean coefficient, and the directional skill criterion was unresolved. Close the frozen common-time-scale, width-conditioned D12 forecast route and retain T34's **INCONCLUSIVE** joint hypothesis and **HOLD** on preparing the Isaac replay. [Prospective protocol](PROTOCOL.md) · [T34 decision](../d12-width-forecast/README.md)

## Input and analysis lock

T35 used only T34's sealed `development.npz` and `model.json`, bound to the D12 PALM scalar archive by T34's source receipts. The 256 retained frames span eight consecutive development members in one history, from native time 180.0008225–181.5993085 s. Both input hashes matched the committed seal. Fixed stations were at x = 0.322265625/3.198046875 m and z = 0.15234375 m, with flanks 6.25 mm apart around the y = 0.39921875 m center. Near/far widths of 8.803/82.127 mm, common width of 26.888 mm, shared time scale of 25.707 ms and all probe marginals came from the sealed model. Only issue-time flank values enter either conditional forecast. No held-out scalar, labels or scores entered the T35 calculation or horizon protocol. The protocol and scoring implementation were committed before the screen at `3ec8d802a` and `26b67db4c`. An argument-order error stopped the initial invocation before output. The correction aligned the function signature with its caller and left the protocol and formulas intact. [T34 input seal](../d12-width-forecast/model-seal.json) · [Source provenance](../d12-width-forecast/member-provenance.json) · [Analysis](screen.py)

## Fixed-world temporal information

Retained timestamps were strictly increasing, with within-member separation of 6.072–6.710 ms (median 6.345 ms) and member spans of about 198 ms. The screen used nearest future frames within ±3 ms of each target, never crossing a member boundary. Pair count equaled distinct future-label count at every lag. Endpoint overlap and serial dependence remain. Disjoint and decimated counts describe support within members. Confidence intervals resample eight singleton members or four adjacent two-member blocks using 10,000 paired PCG64 draws per scheme. These intervals describe within-history uncertainty under the two limited blocking assumptions. Four larger blocks give limited tail resolution and cannot establish the independence of adjacent blocks or quantify between-history variability.

| Nominal lag (ms) | Realized range, median (ms) | Pairs per station | Endpoint-disjoint pairs | Pairs per parity | Pearson near / far |
|---:|---:|---:|---:|---:|---:|
| 6.25 | 6.072–6.710, 6.345 | 248 | 128 | 0 | +0.541 / +0.864 |
| 12.5 | 12.453–13.122, 12.791 | 240 | 128 | 120 | +0.270 / +0.661 |
| 25 | 25.249–25.951, 25.584 | 224 | 128 | 112 | +0.140 / +0.328 |
| 37.5 | 38.071–38.703, 38.420 | 208 | 112 | 104 | +0.029 / +0.196 |
| 50 | 50.865–51.538, 51.181 | 192 | 128 | 96 | +0.141 / +0.172 |
| 75 | 76.449–77.138, 76.774 | 160 | 96 | 80 | +0.079 / −0.119 |
| 100 | 102.094–102.735, 102.386 | 128 | 128 | 64 | +0.013 / −0.266 |
| 150 | 147.002–147.553, 147.200 | 67 | 67 | 0 | +0.117 / −0.357 |

The 6.25 ms association was positive under both interval schemes and in the disjoint calculation. Both parity checks lack support because decimation removes the single retained-frame stride. At 150 ms, only 23-stride pairs fell within the window, and both parities again yielded zero pairs. Far 12.5 and 25 ms were the only station/lag combinations with positive simultaneous interval lower bounds and positive disjoint and parity estimates. At 12.5 ms, the near singleton interval reached −0.003. At 37.5 ms, far Pearson dropped from +0.196 across all pairs to −0.056 on disjoint pairs. All Pearson intervals at 50 ms and longer included zero under both simultaneous schemes. For every estimate, the complete pointwise and simultaneous intervals and per-member and cadence support are in the result ledger. [Numerical results](results.json)

## Forecast leverage and interpretation

At the two supported lags, the observed far correlation and the frozen scalar forecasts gave the following results. RMS and Gaussian CRPS differences are in standardized anomaly units. CRPS change is width conditioned minus common width, with negative values favoring width conditioning. Intervals below are the prespecified family-adjusted percentile intervals, with singleton blocks listed first.

| Nominal lag (ms) | Pearson and simultaneous intervals | RMS change in mean / SD | Development CRPS change and simultaneous intervals |
|---:|---|---:|---|
| 12.5 | +0.6609 [0.4778, 0.7532] / [0.5723, 0.7105] | 0.003660 / 0.000021 | +0.000123 [−0.000189, +0.000515] / [−0.000242, +0.000515] |
| 25 | +0.3279 [0.0135, 0.5038] / [0.1256, 0.4534] | 0.002133 / 0.000007 | −0.000040 [−0.000262, +0.000253] / [−0.000303, +0.000263] |

The changes in the shared temporal multiplier that would yield the same shift in the far mean coefficient were 0.00360 at 12.5 ms and 0.00219 at 25 ms. The measured correlation residuals relative to the frozen multiplier were +0.0531 and −0.0416. Their simultaneous intervals ranged from [−0.1301, +0.1454] and [−0.0356, +0.1028] at 12.5 ms to [−0.3560, +0.1344] and [−0.2439, +0.0840] at 25 ms. Neither station had an interval narrow enough to resolve the width effect at any lag. The strongest mean movement was 0.03132 anomaly SDs near at 6.25 ms, where the temporal cadence check was unavailable and the observed-minus-frozen correlation was −0.2388 for a width-equivalent temporal shift of 0.03869. The near 12.5 ms development CRPS increased under both interval schemes. These scores reuse the development window and establish no held-out skill verdict. [Complete forecast and temporal-kernel diagnostics](results.json)

These are fixed-world correlations of a passive scalar. The sealed local mean streamwise speeds, about 3.94 m/s near and 3.92 m/s far, give illustrative advection distances of about 50 and 100 mm over the two supported realized lags. The records cannot separate advection through the probes from plume deformation, mixing or persistence following the air. Native scalar output was retained every eighth LES frame, and short lags largely coincide with specific retained strides. The parity and endpoint checks probe sensitivity to that sampling pattern. They do not recover sub-stride dynamics or remove possible LES discretization effects. The shared exponential model attenuates the conditional mean's spatial contribution at longer lags. The temporal-residual test evaluates that kernel's implied center correlation on these probes, and does not estimate a physical decay constant. No alternative temporal kernel was selected or fitted. [Frozen Gaussian conditioning](../d12-width-forecast/experiment.py) · [Retained flow context](../d12-width-forecast/model.json)

## Reproduction

The analysis opens exactly two inputs. Use the existing sealed development packet, CPython 3.12.3, NumPy 2.5.5 and a fresh output path. The replay reproduced the aggregate results byte for byte (SHA-256 `f81493d2058bc82446bf8bec641e259c0b35daf71786dd336369f0bc5793bc75`). A separate calculation passed 152 comparisons covering the pair rosters, realized lags, direct Pearson, a matrix solve for the conditional Gaussian, observation-level CRPS and both bootstrap schemes at 12.5 and 25 ms. Raw arrays remain outside Git.

```sh
# From this report's directory
python3 -B screen.py /root/ore-ms-artifacts/t35/development-only /tmp/t35-replay.json
cmp results.json /tmp/t35-replay.json
```

## Director recommendation and exact traceability

Close this D12 width-conditioned forecast configuration. No station and lag passed the locked combined rule, so no prospective holdout test is selected. Preserve T34's held-out spatial improvement as evidence about spatial structure within D12, and preserve the +50 ms forecast and joint verdicts. This analysis leaves cross-realization transfer, co-moving persistence, optical calibration, production M08 performance and causal M10 benefit unmeasured. T29's D6 spatial **DISCREPANCY** and temporal **INCONCLUSIVE**, T31's **NOT READY — INDEPENDENT REPLICATION**, and T32's synthetic robustness findings retain their scope. [T29](../les-stochastic-discrepancy/README.md) · [T31](../palm-replication-qualification/README.md) · [T32](../spatial-covariance-forecast/README.md) · [T34](../d12-width-forecast/README.md)

T35 measures Eulerian structure under WP04 and screens conditional forecast skill and uncertainty under WP06. The canonical WBS and dependencies below retain T34's exact crosswalk, including the WP05 and Isaac boundaries.

| Scope | Originating requirements and canonical WBS |
|---|---|
| WP04 / M11 V02/V06 | M05-R01 → MATH-11 ← MATH-09 and MATH-13 ← MATH-11. M05-R02 → MATH-12 ← MATH-06. M05-R03 → MATH-14 ← MATH-13. M05-R04 → MATH-09/MATH-13. M08-R01 → MATH-21 ← MATH-18, MATH-20 and ML-10 ← MATH-17, ML-09. Proposed structural and forecast checks leave T05 exact OU, discretization and latent-burden gates in their original scope. |
| WP05 / M11 V02/V07 boundary | M05-R05 → MATH-09 ← MATH-06, PHY-13. M06-R01 → INT-09/INT-10/INT-11/INT-12. M06-R02 → PHY-22 ← PHY-13, PHY-17 and INT-09 ← INT-08, PHY-10. M06-R03 → PHY-22/PHY-27 and M06-R04 → PHY-22/PHY-27/ML-07. Ingestion qualifies scalar/time/coordinate binding, while the spectral coefficient and coupled detector requirements remain subject to their independent evidence. |
| WP06 / M11 V02/V08/V10 | M07-R01 → MATH-15 ← MATH-10, MATH-14. M07-R03 → MATH-16 ← MATH-15 and INT-13 ← INT-12, MATH-16. M07-R04 → MATH-15/INT-13. M08-R02 → MATH-21 and INT-14 ← INT-13, MATH-21. M08-R03 → ML-08/ML-09/ML-10. M08-R04 → MATH-21/ML-12, R05 → ML-12/ML-13, R06 → ML-11/ML-13 and R07 → INT-14/INT-15. M05-R06 and MATH-23 ← MATH-22 govern realization and uncertainty accounting. The proposed scalar forecast uses proper-score methodology within its own scope. |
| Isaac readiness and downstream scope | M11 IS02/IS03/IS04 concern clock/framing, provenance and model limits. IS05/IS06 retain their replay and capacity scope. INT-17 ← INT-16, ML-23 remains **OPEN/HOLD**. No downstream execution or trace changes. |

[M05 requirements](../../m05/REQUIREMENTS_TRACEABILITY.csv) · [M06 requirements](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [M07 requirements](../../m07/REQUIREMENTS_TRACEABILITY.csv) · [M08 requirements](../../m08/REQUIREMENTS_TRACEABILITY.csv) · [M11 crosswalk](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

M11-R1 conditional acceptance, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL**, INT-17 **OPEN/HOLD** and all existing acceptance conditions retain their dispositions. T35 used retained offline data and made no frozen model or acceptance changes. [M11 scientific status](../../M11_SCIENTIFIC_STATUS.md) · [Acceptance register](../../ACCEPTANCE_CONDITIONS_REGISTER.md)
