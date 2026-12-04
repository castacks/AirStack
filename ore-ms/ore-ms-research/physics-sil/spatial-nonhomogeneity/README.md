# M11-SIL-T30 implications of spatially nonhomogeneous environmental dynamics

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11 · WP04 and WP05, with downstream interface review · predecessor M11-SIL-T29 `1743ee34f`.

**Treat homogeneous spatial correlation as a scoped M05 prior. Prioritize independent replication before selecting a spatially conditioned model.** T29 found a strong near/far spatial discrepancy in one PALM plume. T30 shows that changing spatial covariance alone can change an issue-conditioned optical forecast in a synthetic calculation. The observed LES contrast does not identify the correction needed for that forecast. [T29 results](../les-stochastic-discrepancy/README.md) · [T30 sensitivities](results.json)

## What the retained plume shows

The analysis uses the same 512 frames and two stations. Center values are at y index 255. Crosswind statistics use y indices 253 and 257, separated by 6.25 mm at the same time and height. Concentration statistics are in stored header units or their square. The archive's label is kg/m³, with absolute concentration scaling unqualified.

| Station x (m) | Center mean | Center variance | Crosswind pair covariance | Crosswind Pearson r | First / last half r |
|---|---:|---:|---:|---:|---:|
| Near, 0.3223 | 689.39 | 1,257,349.48 | 36,289.71 | 0.0258 | 0.0793 / −0.0202 |
| Far, 3.1980 | 4.064 | 39.503 | 37.725 | 0.9628 | 0.9721 / 0.9578 |

Concentration level and variance fall between the two sampled stations, while normalized crosswind correlation rises. Near has greater raw covariance but much larger endpoint variances. Normalization exposes the weak near-field co-fluctuation. A difference in constant offsets or fixed positive gains alone could not produce the Pearson contrast. The near/far contrast persists in both halves despite changes in center means and variances. The profiles compare two downwind locations separated by about 2.876 m. They provide no continuous distance law and cannot separate distance from changes in plume width, intermittency or turbulence. [T29 profiles and uncertainty](../les-stochastic-discrepancy/README.md) · [T30 descriptive moments](results.json)

One plausible explanation is that the same separation spans more of the narrow near-source plume, while the downstream plume has spread and both probes often sample the same meander. Local gradients, turbulent mixing, numerical diffusion and finite grid resolution could also contribute. The selected scalar series cannot attribute the difference among these mechanisms. T29 retains **DISCREPANCY** at 6.25 mm and **INCONCLUSIVE** at 50 ms. Within-run drift and fixed-world lag correlations supply no co-moving time constant or test of population stationarity. [T28 archive physics and data limits](../passive-scalar-qualification/README.md) · [T29 diagnostics](../les-stochastic-discrepancy/results.json)

## Assumptions and evidence

| M05 assumption or property | Scope of evidence |
|---|---|
| Location-invariant normalized equal-time correlation at fixed separation in a stationary regime | Challenged as a surrogate for this plume. Two equal, transverse separations have materially different correlations at different downwind locations. M05 is a one-dimensional periodic model. T29 challenges transfer of its homogeneity assumption and does not directly test the longitudinal kernel parameters. |
| Spatially uniform mean and point variance in the prescribed zero-mean, equal-coefficient regime | The stored plume has large spatial differences in these quantities. This limits use of a homogeneous regime as a whole-plume field. The source-dependent concentration field cannot be equated to the normalized M05 latent or bounded burden. |
| Kernel period, two Fourier modes, weights, sign changes and advection | M11/T05 verified matched numerical covariance, wrapping and transport in the prescribed model. The two-station crosswind comparison does not resolve period, spectrum, a comparable longitudinal kernel, or advective velocity. |
| Stationary Gaussian marginals, OU decay and innovations, exact step composition and prescribed switches | M05/T05 supported numerical moments, transition and replay under their declared synthetic settings. The two halves are dependent samples. T29 supplies no independent realization ensemble, co-moving pairs, switch experiment or forecast coverage. |
| Logistic bounds and spectral/temperature mappings | The synthetic map, units and scoped adapter checks retain their numerical evidence. The plume lacks a calibrated concentration-to-optical burden map, temperature field for the modeled thermal channel, and matched detector response. |

[M05 scientific model](../../m05/SCIENTIFIC_MODEL.md) · [T05 evidence](../stochastic/README.md) · [M11 stochastic comparison](../../m11/STOCHASTIC_COMPARISON.md)

## One bounded optical-path sensitivity

The prospective fixture compares the unchanged homogeneous field against a fixed, PSD blend of two independently evolving components with different correlation lengths. It reuses M08's 10 m path, 16 midpoint projections, nominal OU time constant and advection, original logistic map, identical T09 synthetic issue codes, unchanged issue likelihood, and frozen RGB/LWIR transmission maps and event thresholds. Both arms have unit pointwise stationary latent variance at issue and target. The stress scale and blend are illustrative. T29 concentrations and correlation estimates enter no synthetic input. [Prospective protocol](PROTOCOL.md) · [Frozen T09 issue](../receipt-replay/README.md) · [Reproducible analysis](analyze.py)

Even with point marginals held fixed, the variance of a linearized path mean is the average of **all** point-pair covariances. Its issue-to-future covariance depends on the corresponding cross-time pairs. In the nonlinear projection, averaging the logistic of the field still leaves both quantities sensitive to spatial dependence. At equal 2.5 m separations the illustrative latent correlations change from 0.950/0.950 to 0.874/0.749 at the early/late path pairs. Analytic latent path-mean variance changes from 0.877 to 0.661. Analytic issue-to-future latent path-mean correlation changes from 0.279 to 0.216. Both effects arise with the same component OU coefficient law. The different spatial kernels also change the fixed-world cross-time covariance seen by the path.

| Quantity on the synthetic path | Homogeneous | Spatially varying |
|---|---:|---:|
| Prior burden SD, issue / +6 s | 0.1944 / 0.1948 | 0.1690 / 0.1697 |
| Prior burden issue-to-+6 s correlation | 0.2710 | 0.2105 |
| Issue posterior burden mean / SD | 0.2971 / 0.0315 | 0.2993 / 0.0313 |
| +6 s posterior burden mean / SD | 0.4536 / 0.1872 | 0.4607 / 0.1659 |
| +6 s central 95% burden interval | [0.1275, 0.8150] | [0.1608, 0.7839] |
| +6 s RGB transmission below the frozen threshold | 0.5496 | 0.5776 |
| +6 s LWIR transmission below the frozen threshold | 0.4929 | 0.5143 |

The +6 s posterior SD decreased by 0.0214, about 11%. Across eight paired draw batches the change ranged from −0.0259 to −0.0145. RGB and LWIR event probabilities changed by +2.80 and +2.14 percentage points overall. The batch ranges were +0.18 to +6.62 and −0.07 to +7.44 percentage points, respectively. These ranges are Monte Carlo stability diagnostics. They do not estimate empirical forecast uncertainty, and the LWIR event shift was sensitive to the draw batch. The homogeneous projection agreed with the M08 scalar helper to 1.11 × 10⁻¹⁶ on the control draws. The calculation has no future truth and tests no coverage, skill, per-case correction magnitude or operational effect. [Result ledger](results.json)

## Consequences for M05–M10

| Interface | Mathematical sensitivity and measured boundary |
|---|---|
| **M05 → M06** | Different dependence changes the distribution of integrated burden and potentially simultaneous sensor degradation across paths. In the admitted synthetic constant-source/known-air matched path, fixed path-average burden leaves the checked transfer law unchanged. T30 estimates no change to RGB/LWIR radiance accuracy, detector availability, thermal self-emission under unknown air, or sensor cross-calibration. |
| **M07** | The deployed framewise inverse uses admissible current codes, known range/material and a uniform scalar-burden prior. With the fixed T09 row, the unchanged M07 issue mean/SD were 0.2940/0.0318. No spatial covariance enters this estimator. A stochastic change can alter the population of burdens and detector codes, but one admitted path mean cannot identify the spatial phase, kernel or joint range/extinction. An alternative field prior in the M08 update is a separate operation. |
| **M08** | The issue likelihood reweights priors over complete latent trajectories. A different spatial covariance can change the issue path prior, the information shared with the future path, interval width and attenuation event probabilities even at fixed codes. The diagnostic used the frozen likelihood and projections in a separate calculation. The production forecast has a fixed covariance family and no runtime field-covariance input. |
| **M09** | The physics-informed teacher uses M08 moments during training. Training data and teacher misspecification could affect learned location/scale and calibration. The frozen checkpoint consumes issue codes and availability at inference. No train, checkpoint substitution, or changed prediction was measured. |
| **M10** | Changed current RGB/LWIR observations can affect the current-evidence candidate policy. The frozen M10 A01 route does not consume M08/M09 predictive uncertainty. T07 observed identical decisions under its future-only paired control. T08–T10 have no admitted genuine dual-modality receipt binding forecast arrival, exposures and rays. Any forecast-driven task effect requires that causal input, a validated task-reliability mapping and a controlled decision comparison. This sensitivity supplies no M10 benefit or harm estimate. |

[M06 transfer](../../m06/SCIENTIFIC_MODEL.md) · [M07 likelihood](../../m07/SCIENTIFIC_MODEL.md) · [M08 state sufficiency](../../m08/STATE_SUFFICIENCY.md) · [M09 formulation](../../m09/SCIENTIFIC_MODEL.md) · [M10 runtime audit](../fusion-propagation/README.md) · [Causal receipt evidence](../causal-receipt-acquisition/README.md)

## Next Director decision

**Prioritize independent replication at matched source geometry.** The falsifiable hypothesis is that the 6.25 mm near-minus-far normalized correlation contrast is negative in independent D6-like plume realizations at matched resolution and dimensionless source-relative locations. Prespecify two independently forced source-on LES histories at the published D6 geometry, identical near/far and crosswind placement, and the T29 matched-lag diagnostics, paired time-block analysis and direction rule. Keep the seed/history identity as the independent unit. Use the temporal contrast as a reported scope check. A qualified negative contrast in both supports a repeatable spatial dependency worth modeling. A qualified positive contrast in either contradicts the proposed directional transfer. Inconclusive intervals, unverified independent forcing or mismatched geometry leave the replication unresolved. The existing single history and illustrative sensitivity do not select a correction or justify parameter fitting. This is a research decision for separate authorization.

## Exact traceability

| Verified or reviewed boundary | Originating requirements and WBS |
|---|---|
| WP04 / M11 V02/V06 | M05-R01 → MATH-11 ← MATH-09 and MATH-13 ← MATH-11. M05-R02 → MATH-12 ← MATH-06. M05-R03 → MATH-14 ← MATH-13. M05-R04 → MATH-09 and MATH-13. M08-R01 → MATH-21 ← MATH-18, MATH-20 and ML-10 ← MATH-17, ML-09. M05 transition/discretization and T05 criteria keep their frozen scope. |
| WP05 / M11 V02/V07 boundary | M05-R05 → MATH-09 ← MATH-06, PHY-13. M06-R02 → PHY-22 ← PHY-13, PHY-17 and INT-09 ← INT-08, PHY-10. M06-R03 → PHY-22/PHY-27 and M06-R04 → PHY-22/PHY-27/ML-07 retain their separate synthetic degradation and paired-coverage gates. |
| WP06 / M11 V02/V08/V10 | M07-R01/R03/R04 → MATH-15, MATH-16, INT-13. MATH-15 ← MATH-10, MATH-14. MATH-16 ← MATH-15. INT-13 ← INT-12, MATH-16. M08-R02 → MATH-21 and INT-14 ← INT-13, MATH-21. M08-R04 → MATH-21/ML-12, R05 → ML-12/ML-13, R06 → ML-11/ML-13. M09-R01/R02/R03/R04/R05/R06 map to PHY-26/ML-14, MATH-22, ML-14/ML-15/ML-16, PHY-26/ML-15, MATH-22/ML-19 and ML-17/ML-18, respectively. M05-R06 and MATH-23 ← MATH-22 provide uncertainty and realization accounting. |
| WP07 / M11 V05/V09/V10 interface review | ML-20 ← ML-19, ML-21 ← ML-20, ML-22 ← ML-21, ML-23 ← ML-22, and INT-16 ← INT-15, ML-22. INT-17 ← INT-16, ML-23 stays held. The review qualifies no new task or runtime claim. |

[M05 requirements](../../m05/REQUIREMENTS_TRACEABILITY.csv) · [M06 requirements](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [M07 requirements](../../m07/REQUIREMENTS_TRACEABILITY.csv) · [M08 requirements](../../m08/REQUIREMENTS_TRACEABILITY.csv) · [M09 requirements](../../m09/REQUIREMENTS_TRACEABILITY.csv) · [M11 crosswalk](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependency register](../../17_TASK_DEPENDENCIES.csv)

## Replay and preservation

Use CPython 3.12 and NumPy 2.5.5 with the retained T29 array. The script verifies the T29 scalar hash and geometry before summarizing. Two replays produced identical JSON. An independent direct kernel calculation verified the analytic path covariance and the frozen adapter reproduced the synthetic issue row. From this directory, write to a fresh output path.

```sh
OPENBLAS_NUM_THREADS=1 python3 -B analyze.py /root/ore-ms-artifacts/t29/subset.npz /tmp/t30-replay.json
cmp results.json /tmp/t30-replay.json
```

All M11 dispositions remain in force, including M11-R1 conditional acceptance, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL** and INT-17 **OPEN/HOLD**. AC02, AC10, AC11, AC15, AC17, AC19 and AC21 remain in their existing scopes. T30 changes no frozen model, threshold, production interface or WBS row. [M11 scientific status](../../M11_SCIENTIFIC_STATUS.md) · [Acceptance conditions](../../ACCEPTANCE_CONDITIONS_REGISTER.md)
