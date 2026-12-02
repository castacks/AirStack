# M11-SIL-T06 six-second forecast calibration under model mismatch

2 December 2026 UTC. **Frozen M08 did not detect or represent the latent persistence shift. The shift produced opposing conditional biases. A mismatch-specific coverage failure is inconclusive.** Pooled coverage rose from 89.04% at the nominal time constant to 91.06% at the severe time constant. The moderate regime met the predeclared pooled calibration gate. Nominal and severe coverage intervals overlapped a gate boundary, and no population met the prespecified undercoverage criterion. [Prospective protocol](PROTOCOL.md) · [Locked design](plan.json)

## Design and exact traceability

ORE-MS-EXP-PER-001, Phase IV, M11, on `ore-ms-orb-development`. Predecessor T05 commits `95fc56040` and `3c7d045e3`. The protocol, executable analysis and thresholds were committed as `0b7b8e6e6` before generation. **WP04/V02/V06** is the primary assignment. **WP06/V02/V08/V10** supplies the forecast comparison and discrepancy-accounting scope.

| Requirements | Official linkage and scoped evidence |
|---|---|
| M05-R01–R04 | M05-R01 maps to `MATH-11 ← MATH-09` and `MATH-13 ← MATH-11`. M05-R02 maps to `MATH-12 ← MATH-06`. M05-R03 maps to `MATH-14 ← MATH-13`. M05-R04 maps to MATH-09/MATH-13. T06 uses the exact stationary OU transition, fixed spatial transport and bounded burden projection. |
| M06-R02 | `PHY-22 ← PHY-13, PHY-17` and `INT-09 ← INT-08, PHY-10`. The unchanged M06 optical path code supports the matched M07 detector generator. T06 scores burden only. |
| M07-R01, R03–R05 | `MATH-15 ← MATH-10, MATH-14`, `MATH-16 ← MATH-15` and `INT-13 ← INT-12, MATH-16`. The current admissible RGB and LWIR codes use the frozen matched likelihood. The target path and detector nuisances are specified. |
| M08-R01/R02/R04 | `MATH-21 ← MATH-18, MATH-20`, `ML-10 ← MATH-17, ML-09`, `INT-14 ← INT-13, MATH-21` and `ML-12 ← MATH-21, ML-11`. The comparison uses the full native joint bank with M07 conditioning and the six-second 10 m path burden. |
| M08-R05/R06/R07 | `ML-13 ← ML-12`, `ML-11 ← MATH-18, ML-10`, and `INT-15 ← INT-14, ML-13` in addition to ML-12 and INT-14. Coverage, CRPS, guards and the issue/future separation are checked. |
| M11 discrepancy accounting | `MATH-23 ← MATH-22` for the WP06/V10 scope. The test holds parameters fixed within each regime and distinguishes a change in conditional process uncertainty from the predictor's fixed dynamical assumption. It does not average over parameter uncertainty. |

[M05 traceability](../../m05/REQUIREMENTS_TRACEABILITY.csv) · [M06 traceability](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [M07 traceability](../../m07/REQUIREMENTS_TRACEABILITY.csv) · [M08 traceability](../../m08/REQUIREMENTS_TRACEABILITY.csv) · [M11 plan](../../m11/VERIFICATION_PLAN.md) · [M11 traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

Each of 4,096 independent held-out realizations had one M07 matched issue-code vector and one frozen M08 joint forecast. The same issue and standardized future innovation were shared across that realization's C0/C1/C2 labels. The independently implemented future projection varied only `τ=6/10/14 s`. All arms retained stationary coefficient SD 1 and 1 m/s advection. Conditional six-second coefficient variance fell from 0.8647 to 0.6988 and 0.5756. The predictor always used τ=6 s and received no regime tag. Forecast bytes were sealed before labels were generated. Central 90% intervals were extracted from the 128 unchanged predictive samples. [Generator and native forecast wrapper](study.py) · [Independent scorer](evaluate.py)

## Pooled six-second results

Coverage brackets are simultaneous 95% Wilson intervals across all 12 regime/population claims. Bias is forecast mean minus truth. Brackets on bias, RMSE, and CRPS are pointwise 95% intervals. Width is in dimensionless burden units and is identical per realization across regimes, with pooled mean 0.60640 [0.60586, 0.60693].

| Truth regime | Coverage [interval] | Coverage error | Gate | Bias [interval] | RMSE [interval] | CRPS [interval] |
|---|---:|---:|---|---:|---:|---:|
| C0, nominal 6 s | 89.04% [87.56%, 90.36%] | −0.96 pp | INCONCLUSIVE | 0.0030 [−0.0028, 0.0088] | 0.1897 [0.1865, 0.1929] | 0.1089 [0.1070, 0.1108] |
| C1, moderate 10 s | 90.50% [89.11%, 91.74%] | +0.50 pp | CALIBRATED | 0.0036 [−0.0020, 0.0092] | 0.1827 [0.1796, 0.1857] | 0.1047 [0.1029, 0.1065] |
| C2, severe 14 s | 91.06% [89.70%, 92.26%] | +1.06 pp | INCONCLUSIVE | 0.0039 [−0.0015, 0.0094] | 0.1783 [0.1753, 0.1812] | 0.1021 [0.1004, 0.1038] |

Paired coverage differences were C1−C0 **+1.46 pp [0.85, 2.08]**, C2−C0 **+2.03 pp [1.25, 2.80]** and C2−C1 **+0.56 pp [0.08, 1.05]**, using pointwise 95% intervals. For C2−C0, RMSE fell **0.01143 [0.00981, 0.01305]** and CRPS fell **0.00679 [0.00582, 0.00776]** while width was identical. Lower scores compare different outcome distributions with reduced conditional innovation variance. The fixed predictor did not adapt, and these contrasts alone do not estimate skill against a regime-aware forecast.

## Conditional bias and mismatch detection

| Issue burden stratum | Realizations | C0 / C1 / C2 coverage | C0 / C1 / C2 bias | C2−C0 bias [95% paired interval] |
|---|---:|---:|---:|---:|
| Low, <0.35 | 1,016 | 89.96% / 90.35% / 89.37% | +0.0035 / +0.0375 / +0.0572 | **+0.0537 [0.0503, 0.0570]** |
| Middle, [0.35, 0.65) | 2,077 | 89.02% / 90.90% / 92.06% | +0.0067 / +0.0069 / +0.0070 | +0.0003 [−0.0019, 0.0026] |
| High, ≥0.65 | 1,003 | 88.14% / 89.83% / 90.73% | −0.0050 / −0.0378 / −0.0565 | **−0.0514 [−0.0547, −0.0482]** |

All nine stratum coverage verdicts were inconclusive at the prespecified equivalence tolerance. Severe mismatch shifted misses toward the lower bound for low-burden starts (92 below, 16 above) and toward the upper bound for high-burden starts (17 below, 76 above). Those signed effects are consistent with the frozen forecast regressing too far toward the stationary mean when truth is more persistent. The opposite biases largely cancel in the pooled mean.

All forecasts issued, with 4,089 conditioned and seven prior fallbacks flagged for insufficient latent particles. The hidden regime change produced no distinct flags, spread or ESS because it occurred after identical issue inputs. All 16 declared `process_unknown` controls abstained with `dynamics_unconstrained`. The malformed future-label column was rejected. Halving the C0 interval width gave 51.44% coverage [49.20%, 53.67%], satisfying the negative-control gate. The scientific result supports conditional bias and an undetected shift under this fixture. A shift-induced coverage failure and overconfidence were not established by the locked criteria.

## Evidence, checks and limits

A full fresh-process reproduction regenerated and byte-matched all nine primary files, including detector codes, subject forecast, lock, labels, states, guards and scores. Each run also issued a byte-identical forecast after labels existed. The independent audit reconstructed the 12 group summaries and agreed with direct pairwise and frozen-M08 CRPS, quantiles, and target projections on the first 32 cases per arm to at most `1.11e-16`. Five focused tests passed. Four historical M11 tests passed and fusion accounting skipped because its regenerated decision CSV was unavailable. Frozen M05–M08 package and experiment-plan hashes verified. [Independent audit](audit.py) · [CRPS definition](https://sites.stat.washington.edu/raftery/Research/PDF/Gneiting2007jasa.pdf#page=9)

Raw records and logs are in `/root/ore-ms-artifacts/m11-sil-t06.SgguhGxA`. The evidence seal `SHA256SUMS.txt` has SHA-256 `526976df358230ccd928241dee57ad7f46f57618bdd07e9c6fb849d7cc8b7b5d`. The study covers one six-second burden endpoint, three synthetic time constants, and matched sensor and path nuisances. AC10, AC17 and AC19 remain open for the wider claims. Real environmental and Isaac Sim calibration remain unverified. M11-R1 remains conditionally accepted, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL**, and INT-17 **OPEN / HOLD**. [Acceptance conditions](../../ACCEPTANCE_CONDITIONS_REGISTER.md) · [Director disposition](../../18_RESEARCH_ROADMAP.md)

Reproduce from the AirStack root with Python 3.12.3 and the [M11 pins](../../m11/requirements.txt). Use an unused output directory.

```sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
t06=ore-ms/ore-ms-research/physics-sil/forecast-mismatch
evidence=/path/to/new-evidence
python3 -m unittest discover -s "$t06" -v
for stage in issues issue truth guard replay; do
  python3 "$t06/study.py" "$stage" "$evidence" || exit
done
python3 "$t06/evaluate.py" "$evidence"
python3 "$t06/audit.py" "$evidence"
```
