# M11-SIL-T34 held-out D12 width-conditioned covariance and scalar forecasting

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP04, WP05 and WP06 · predecessor `ca84fdd39` · branch `ore-ms-orb-development`.

**INCONCLUSIVE joint hypothesis. HOLD on preparation of the bounded Isaac independent-field replay.** Width conditioning improved the held-out 6.25 mm crosswind contrast prediction. The +50 ms CRPS benefit was unresolved under both locked block choices. These results come from one D12 history and leave cross-realization transfer open. [T33 prospective hypothesis](../atmospheric-flow-evidence/README.md#one-prioritized-hypothesis-and-scoring-approach) · [T34 execution lock](LOCK.md) · [Numerical results](results.json)

## Held-out results

All effects are width-conditioned minus common-width. Negative values favor the width-conditioned arm. Intervals use 2,000 common paired resamples per block choice, PCG64 seed 260033, and the frozen 97.5% primary percentile levels.

| Prespecified endpoint | Common width | Width conditioned | Change | Single-member interval | Two-member interval |
|---|---:|---:|---:|---:|---:|
| Absolute error in 6.25 mm near-minus-far spatial correlation | 0.66435 | 0.44445 | −0.21990 | [−0.21990, −0.21990] | [−0.21990, −0.21990] |
| Mean +50 ms standardized anomaly CRPS | 0.524503 | 0.524550 | +0.0000473 | [−0.0001993, +0.0002862] | [−0.0001586, +0.0002673] |

**Spatial structure.** Observed Pearson correlations were 0.2960 near and 0.9604 far over 512 pairs per station. Their difference was −0.66435, with descriptive 95% intervals [−0.78289, −0.55043] and [−0.80651, −0.54390]. The common-width predictions were 0.97335 at both stations. The width-conditioned predictions were 0.77721 near and 0.99711 far, giving −0.21990. They moved the predicted contrast in the observed direction while substantially underpredicting its magnitude. Every bootstrap contrast lay below both sealed predictions. On that side of both absolute-error functions the difference is constant, which explains the degenerate error-difference intervals. The observed contrast itself retains the quoted sampling uncertainty.

**Forecast skill.** The paired CRPS estimate is slightly worse with width conditioning and both intervals span zero. The first and last eight members gave changes of +0.0001142 and −0.0000197. At the realized median lag the frozen temporal multiplier was about 0.1364. The common conditional coefficient on each flank was 0.06868 and the varying coefficients were 0.07209 near and 0.06827 far. Thus the spatial-kernel change had little influence on these forecasts with the common time scale and symmetric observations. The held-out data establish no +50 ms skill gain or loss under T33. That endpoint fails the joint support requirement and does not meet the contradiction criterion.

## Forecast diagnostics and dependence

There were **400 within-member future pairs per station**, 25 per member. The realized lag ranged from 44.527 to 51.567 ms, with median 51.206 ms and interquartile range 51.083–51.304 ms. The held-out fixed-world center autocorrelation was 0.0795 near and 0.0831 far at the nominal lag. This is an Eulerian scope check.

| Arm and station | Nominal 95% coverage | Mean interval width | Mean signed bias | CRPS |
|---|---:|---:|---:|---:|
| Common, pooled | 97.875% | 3.88231 | +0.04849 | 0.524503 |
| Width conditioned, pooled | 97.750% | 3.88246 | +0.04858 | 0.524550 |
| Common, near | 97.50% | 3.88231 | −0.10287 | 0.622347 |
| Width conditioned, near | 97.25% | 3.88261 | −0.10277 | 0.622453 |
| Common, far | 98.25% | 3.88231 | +0.19986 | 0.426659 |
| Width conditioned, far | 98.25% | 3.88231 | +0.19993 | 0.426647 |

Anomaly units are defined by the same development-only means and SDs in both arms. The shared issue anomaly bins contain 54 low, 644 middle and 102 high observations. Pooled biases for common/width-conditioned were −0.0819/−0.0894, +0.0336/+0.0335 and +0.2114/+0.2170, respectively. Far had no low-bin observations. Both arms' intervals covered more than 95% in this window, with almost identical widths. No separate calibration acceptance claim was scored. [Complete station and conditional results](results.json)

The development/holdout gap was 1.600887 s. Development 50 ms center correlations were 0.1359 and 0.1501, with 200 pairs per station. At 150 ms they were +0.0697 and −0.3722, with 72 pairs each. The fitted exponential implies negligible residual correlation over the gap, which is a property of that model. The missing interval and short development support cannot establish independence across the gap. In holdout, the spatial contrast was negative in both halves (−0.7358, −0.5802). Its delete-one influence autocorrelation was +0.531 at lag two members, and the longer-block contrast interval widened. CRPS influence correlations at lags 1–4 were −0.327, +0.224, −0.046 and −0.217. The 16 single-member or eight longer blocks give limited information about longer dependence. The spatial improvement describes the selected history, and these diagnostics provide no reason to overturn the inconclusive joint verdict. [Dependence ledger](results.json)

## Development seal and archive evidence

- All 24 NetCDF members point to `higres_fnl_12mm_yz.6` in the D12 180–195 s series. PALM titles and NCO time selections bind the original geometry and member indices. Native axes agree with T33, including staggered velocity grids. The fixed scalar positions were x = 0.322265625/3.198046875 m and z = 0.15234375 m. Flanks bracket y = 0.39921875 m at 6.25 mm total separation. Crosswind development bandwidth used the full native y grid. [Member and source provenance](member-provenance.json)
- Original native times were strictly increasing with ordinary within-window joins, spanning 0.696–0.747 ms in development and 0.729–1.170 ms in holdout. Selected times span 180.0008225–181.5993085 s and 183.2009235–186.3992135 s respectively. Development supplied 256 profiles per station and holdout supplied 512 times. All selected values were finite and had no fill values. The metadata and original scalar/velocity range reads totaled **23,523,270 bytes (22.43 MiB)** of the 32 MiB cap. Validated ranges and ETags bind the subset to the public archive. Whole-object checksums were recorded from the publisher manifest and remained outside the bounded verification. [Archive DOI](https://doi.org/10.11582/2024.00142) · [Acquisition code](fetch.py)
- Background-subtracted development widths were **8.803 mm near and 82.127 mm far**, passing the locked edge/peak check (less than 0.0003% at both stations). The common width was **26.888 mm**. The shared Eulerian time scale was **25.707 ms**. Delete-one-member ranges were 8.281–9.091 mm, 79.549–84.200 mm and 22.663–27.197 ms. Development staggered u means were 3.944/3.916 m/s, v fluctuation SD/u 0.0643/0.0477 and w fluctuation SD/u 0.0592/0.0512. These are brief development diagnostics. The parameters, common marginal standardization, exact sample and archive metadata hashes were sealed locally in `9d9000d06` before opening held-out scalar ranges. [Development model](model.json) · [Development seal](model-seal.json)
- The blind issue process read the fixed marginal transforms, time schedule and observed flanks, and sealed the forecasts. Center labels were opened by scoring. Replaying issuance in a directory without the labels reproduced forecast bytes, and an offline scoring replay reproduced results and the prediction ledger. An independent calculation checked HDF5 selection overlap with the T33 sample, the nearest-time pairing, Pearson coefficients, the general Gaussian conditional solve and observation-level CRPS. [Held-out packet hashes](heldout-seal.json) · [Forecast seal](forecast-seal.json) · [Evidence hashes](EVIDENCE_SHA256SUMS.txt) · [Analysis code](experiment.py)

Retained measurements and per-observation predictions are under `/root/ore-ms-artifacts/t34/`. Reproduce from this directory using CPython 3.12, NumPy 2.5.5, h5py 3.16.0, requests 2.34.2 and the pinned T28 manifest. Use a fresh output path.

```sh
export OPENBLAS_NUM_THREADS=1
destination=/tmp/t34-fresh
python3 -B fetch.py preflight "$destination" --manifest /root/ore-ms-artifacts/t28/sigma-toc.csv &&
python3 -B fetch.py development "$destination" &&
python3 -B experiment.py develop "$destination" &&
python3 -B fetch.py holdout "$destination" &&
python3 -B experiment.py stage_issues "$destination" &&
python3 -B experiment.py issue "$destination" &&
python3 -B experiment.py score "$destination" &&
cmp results.json "$destination/results.json"
```

## Director decision and exact traceability

**HOLD.** Retain the spatial improvement as evidence that development plume width carries information about normalized crosswind structure in this D12 window. The locked +50 ms forecast comparison leaves the joint hypothesis inconclusive, so T33's qualification condition for preparing the Isaac replay was not met. D12 uses a larger source than D6 and has one archived history. T29 remains a scoped D6 **DISCREPANCY** with **INCONCLUSIVE** temporal contrast. T31's independent D6 replication limitation and T32's synthetic robustness findings remain in force. Optical calibration, RGB/LWIR accuracy, M08 production improvement and causal M10 benefit remain unmeasured. [T29](../les-stochastic-discrepancy/README.md) · [T31](../palm-replication-qualification/README.md) · [T32](../spatial-covariance-forecast/README.md)

| Scope | Originating requirements and canonical WBS |
|---|---|
| WP04 / M11 V02/V06 | M05-R01 → MATH-11 ← MATH-09 and MATH-13 ← MATH-11. M05-R02 → MATH-12 ← MATH-06. M05-R03 → MATH-14 ← MATH-13. M05-R04 → MATH-09/MATH-13. M08-R01 → MATH-21 ← MATH-18, MATH-20 and ML-10 ← MATH-17, ML-09. Proposed structural and forecast checks leave T05 exact OU, discretization and latent-burden gates in their original scope. |
| WP05 / M11 V02/V07 boundary | M05-R05 → MATH-09 ← MATH-06, PHY-13. M06-R01 → INT-09/INT-10/INT-11/INT-12. M06-R02 → PHY-22 ← PHY-13, PHY-17 and INT-09 ← INT-08, PHY-10. M06-R03 → PHY-22/PHY-27 and M06-R04 → PHY-22/PHY-27/ML-07. Ingestion qualifies scalar/time/coordinate binding, while the spectral coefficient and coupled detector requirements remain subject to their independent evidence. |
| WP06 / M11 V02/V08/V10 | M07-R01 → MATH-15 ← MATH-10, MATH-14. M07-R03 → MATH-16 ← MATH-15 and INT-13 ← INT-12, MATH-16. M07-R04 → MATH-15/INT-13. M08-R02 → MATH-21 and INT-14 ← INT-13, MATH-21. M08-R03 → ML-08/ML-09/ML-10. M08-R04 → MATH-21/ML-12, R05 → ML-12/ML-13, R06 → ML-11/ML-13 and R07 → INT-14/INT-15. M05-R06 and MATH-23 ← MATH-22 govern realization and uncertainty accounting. The proposed scalar forecast uses proper-score methodology within its own scope. |
| Isaac readiness and downstream scope | M11 IS02/IS03/IS04 concern clock/framing, provenance and model limits. IS05/IS06 retain their replay and capacity scope. INT-17 ← INT-16, ML-23 remains **OPEN/HOLD**. No downstream execution or trace changes. |

[M05 requirements](../../m05/REQUIREMENTS_TRACEABILITY.csv) · [M06 requirements](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [M07 requirements](../../m07/REQUIREMENTS_TRACEABILITY.csv) · [M08 requirements](../../m08/REQUIREMENTS_TRACEABILITY.csv) · [M11 crosswalk](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

The T33 crosswalk distinguishes the scalar experiment from frozen acceptance. M11-R1 conditional acceptance, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL**, INT-17 **OPEN/HOLD** and all existing acceptance conditions retain their dispositions. No Isaac or PALM simulation, M12/M13 work or frozen model change occurred. [M11 scientific status](../../M11_SCIENTIFIC_STATUS.md) · [Acceptance register](../../ACCEPTANCE_CONDITIONS_REGISTER.md)
