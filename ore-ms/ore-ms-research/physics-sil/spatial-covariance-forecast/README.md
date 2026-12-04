# M11-SIL-T32 forecast calibration under spatial covariance misspecification

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP04 and WP06, with WP05 boundaries · branch `ore-ms-orb-development` · predecessor `8c5f9aedf` · prospective lock `8e2199ca6`.

**The synthetic mismatch degraded +6 s coverage calibration and reduced the joint forecast's advantage over climatology.** Joint burden CRPS still fell in absolute terms as the truth distribution became narrower. The three findings coexist and answer different questions. [Protocol](PROTOCOL.md) · [Numerical ledger](results.json)

## Primary predictive consequences at +6 s

All estimates use 4,096 independent realization pairs. The cutoffs and forecast code are frozen M08. Primary effect intervals are simultaneous 95% across the three specified paired contrasts.

| Joint burden endpoint | Matched | Misspecified | Misspecified − matched [simultaneous 95% interval] |
|---|---:|---:|---:|
| Coverage of nominal 95% interval | 94.85% | 97.80% | +2.95 pp [+2.09, +3.82] |
| CRPS | 0.10787 | 0.09447 | −0.01339 [−0.01564, −0.01114] |
| CRPS minus unchanged climatology | −0.00423 | −0.00204 | +0.00219 [+0.00117, +0.00321] |

**Calibration.** Simultaneous Wilson bounds for the two absolute coverages were 94.02–95.57% and 97.23–98.26%. The matched arm's absolute error from nominal was bounded at 0–0.98 percentage points and the misspecified arm's at 2.23–3.26. This satisfies the prespecified degradation rule by overcoverage. Lower/upper misses fell from 112/99 to 46/44. The mean forecast SD barely changed (0.18843 to 0.18904), while the realized cross-case truth SD fell from 0.19514 to 0.16681. The latter is a descriptive marginal statistic. Mean interval width moved from 0.68838 to 0.69135. The paired mean bias change was +0.00033 [−0.00378, +0.00444], pointwise 95%. The calibration shift is visible despite little change in predicted spread or aggregate bias.

**Skill.** The joint forecast beat climatology within each condition at +6 s. Its pointwise 95% joint-minus-climatology intervals were [−0.00515, −0.00331] and [−0.00274, −0.00134]. The gain shrank by about 52%. The same climatology scored 0.11209 on matched truth and 0.09651 on misspecified truth. The lower absolute joint CRPS cannot establish greater gain from conditioning across these different truth populations. The perturbation changes the predictand distribution and its association with the observed issue path. [Scores and contrasts](results.json)

## Horizon and burden diagnostics

| Horizon (s) | Joint coverage matched / misspecified (%) | Joint CRPS matched / misspecified | Joint − climatology CRPS matched / misspecified |
|---|---:|---:|---:|
| 0 (issue) | 94.51 / 94.95 | 0.02377 / 0.02323 | −0.08804 / −0.07398 |
| 2 | 93.51 / 96.66 | 0.08289 / 0.07479 | −0.02961 / −0.02231 |
| 6 | 94.85 / 97.80 | 0.10787 / 0.09447 | −0.00423 / −0.00204 |
| 18 | 95.09 / 97.92 | 0.11183 / 0.09739 | +0.00042 / +0.00013 |
| 48 | 94.48 / 97.97 | 0.11133 / 0.09693 | +0.00048 / +0.00040 |

The +2 s relative gain also eroded in the pointwise diagnostic. The +18/+48 s results show little useful gain from conditioning. The issue row checks estimation, and the designated calibration decision is at +6 s. The JSON ledger retains pointwise intervals for coverage, bias, SD, width, CRPS, and event Brier scores at all horizons for both spectral targets and the burden target where applicable. At +6 s the RGB/LWIR Brier differences were −0.00334 [−0.00828, +0.00161] and +0.00192 [−0.00241, +0.00625], respectively. Neither resolved a directional event-scoring change. CRPS on both transmission distributions fell and both lost some gain over their own frozen climatology. Transmissions use the same synthetic burden and distinct fixed spectral maps.

| Matched-truth issue burden | Pairs | +6 s joint coverage matched / misspecified (%) | Coverage shift pp [pointwise 95%] | Skill erosion [pointwise 95%] |
|---|---:|---:|---:|---:|
| Low | 989 | 94.94 / 97.88 | +2.93 [+1.50, +4.36] | +0.00556 [+0.00326, +0.00786] |
| Middle | 2,092 | 94.98 / 97.71 | +2.72 [+1.73, +3.72] | −0.00035 [−0.00106, +0.00036] |
| High | 1,015 | 94.48 / 97.93 | +3.45 [+2.03, +4.87] | +0.00413 [+0.00210, +0.00616] |

Overcoverage appeared across the three burden strata. In these descriptive comparisons, the erosion of forecast advantage appears in the low/high strata, with the middle result unresolved. The pointwise high-stratum bias change was +0.00968 [+0.00119, +0.01816]. The script also retains widths, scores and signed biases for each of the five horizons and all three strata. Stratum membership comes from matched truth at issue and is held fixed in the pair. Under misspecified issue truth, 1,443 pairs would be assigned to a different bin. These samples support conditional diagnostics and no formal interaction or operational regime-selector inference. [Conditional results and support](results.json)

## Controls, admission and reproducibility

- The narrow control reduced +6 s matched coverage to **58.54%**, a −36.30 pp change [−37.78, −34.83]. Adding and clipping +0.25 burden raised CRPS by **0.08728** [0.08340, 0.09116] and increased signed bias by **0.24178** [0.24166, 0.24191]. Both negative controls met their prospective direction tests. The 48 direct empirical and frozen scalar CRPS checks agreed within 1.11 × 10⁻¹⁶. [Control ledger](results.json)
- The paired generators use the matched M08 field and the T30-style synthetic stress, respectively. Both use the original observation physics and unchanged M08 inference. The arms share F64 and detector random streams. Each point's latent marginal is unit Gaussian, with original OU component law and the same advection speed. The check at equal 2.5 m separations shows the matched correlation 0.950 at both positions and the world-blended correlations 0.874/0.749. The imposed spatial covariance also changes the path's cross-time dependence. Pointwise Gaussian marginals do not imply equal variability of path averages. No PALM data enter the generator. [Generator checks](generator-checks.json) · [Source pins](FROZEN_SHA256SUMS.txt)
- M08 issued all 81,920 rows against 40,960 separately generated truth rows. Matched joint outputs used 4,087 conditioned issues and 9 prior fallbacks; misspecified used 4,094 conditioned and 2 prior fallbacks. All fallbacks were for insufficient latent particles, and their predictions remain in the scores. Median ESS was 451.48 and 470.01, respectively. All seven equal-code pairs produced identical forecasts. [Support ledger](results.json)
- The independent issue stage received only native columns with `case=matched`. Forecasts and issues were sealed before creating truth. Replay after truth existed reproduced the forecast bytes. Scoring and per-realization contributions replayed byte for byte. The first evaluation reached a NumPy-boolean JSON serialization error. The partial output was retained and Boolean serialization was corrected before rerunning the same sealed measurements and statistic definitions. [Forecast seal](forecast-lock.json) · [Evidence hashes](EVIDENCE_SHA256SUMS.txt)

The issue rows, 128-draw forecasts, truth labels and per-realization score contributions are retained at `/root/ore-ms-artifacts/t32/`. The local evidence seal covers the original and replay outputs. To reproduce with CPython 3.12 and NumPy 2.5.5, run from this directory with a fresh output path.

```sh
export OPENBLAS_NUM_THREADS=1
destination=/tmp/t32-fresh
for stage in issues infer truth replay; do
    python3 -B study.py "$stage" "$destination" || exit
done
python3 -B evaluate.py "$destination"
cmp results.json "$destination/results.json"
```

## Director recommendation

Retain this fixture as a synthetic forecast-robustness control and record the +6 s overcoverage and reduced advantage over climatology as scoped evidence under AC19. Keep the frozen M08 production path. The sign and magnitude depend on the chosen covariance and path integration. A later prospective comparison of a covariance-aware alternative should be contingent on independent, task-relevant covariance evidence and a matched control, with the same coverage and proper-score endpoints. The T29 spatial discrepancy and T31 independent-replication limitation remain. These results supply no PALM-calibrated correction, independent M05 validation, physical sensor calibration, or causal M10 decision result. [T29 evidence](../les-stochastic-discrepancy/README.md) · [T31 limitation](../palm-replication-qualification/README.md) · [Causal interface record](../fusion-propagation/README.md)

## Exact requirements and WBS traceability

| Scope | Requirement and WBS linkage |
|---|---|
| WP04 / M11 V02/V06 | M05-R01 → MATH-11 ← MATH-09 and MATH-13 ← MATH-11. M05-R02 → MATH-12 ← MATH-06. M05-R03 → MATH-14 ← MATH-13 and M05-R04 → MATH-09/MATH-13 retain their numerical transition and dimensional bounds. M08-R01 → MATH-21 ← MATH-18, MATH-20 and ML-10 ← MATH-17, ML-09. The alternative is a synthetic departure from the prescribed spatial law. |
| WP05 / M11 V02/V07 boundary | M05-R05 → MATH-09 ← MATH-06, PHY-13. M06-R02 → PHY-22 ← PHY-13, PHY-17 and INT-09 ← INT-08, PHY-10. M06-R01 → INT-09/INT-10/INT-11/INT-12. M06-R03 → PHY-22/PHY-27 and M06-R04 → PHY-22/PHY-27/ML-07. The existing common synthetic path and band maps are used. Paired physical detector or independent radiometry verification stays outside the comparison. |
| WP06 / M11 V02/V08 | M07-R01 → MATH-15 ← MATH-10, MATH-14. M07-R03 → MATH-16 ← MATH-15 and INT-13 ← INT-12, MATH-16. M07-R04 → MATH-15/INT-13. M08-R02 → MATH-21 and INT-14 ← INT-13, MATH-21. M08-R03 → ML-08/ML-09/ML-10. M08-R04 → MATH-21 and ML-12 ← MATH-21, ML-11. M08-R05 → ML-12 and ML-13 ← ML-12. M08-R06 → ML-11 ← MATH-18, ML-10 and ML-13. M08-R07 → INT-14 and INT-15 ← INT-14, ML-13. These cover the admitted likelihood, frozen forecast and baseline, target mapping, scoring, mismatch and data separation. |
| M11 V10 | M05-R06 and MATH-23 ← MATH-22 account for independent realizations, assumed process discrepancy and sampling uncertainty. This experiment changes no WBS disposition. |

[M05 requirements](../../m05/REQUIREMENTS_TRACEABILITY.csv) · [M06 requirements](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [M07 requirements](../../m07/REQUIREMENTS_TRACEABILITY.csv) · [M08 requirements](../../m08/REQUIREMENTS_TRACEABILITY.csv) · [M11 crosswalk](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

M11-R1 conditional acceptance, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL**, INT-17 **OPEN/HOLD** and AC19's wider obligation remain in force. No PALM, Isaac, M12 or M13 work was executed. [M11 status](../../M11_SCIENTIFIC_STATUS.md) · [Acceptance conditions](../../ACCEPTANCE_CONDITIONS_REGISTER.md)
