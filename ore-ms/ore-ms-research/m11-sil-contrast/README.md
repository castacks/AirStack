# M11 WP07 registered LWIR contrast challenge

1 December 2026 UTC. Bounded offline SIL study from `335964e67`. This supplements WP07's frozen comparison of adaptive fusion with fixed fusion and single-modality controls. It exercises ML-20–ML-23 and INT-16 evidence under V05, V09 and V10 to the extent of the declared raster, reliability decisions and paired uncertainty. Timing and resource qualification are outside this study. The historical V09 and V11 dispositions and INT-17 hold remain in force. [Prospective M11 plan](../m11/VERIFICATION_PLAN.md) · [Requirements traceability](../m11/REQUIREMENTS_TRACEABILITY.csv) · [Independent R1 review](../m11-review/README.md)

## Prospective design

**Hypothesis.** Over the three attenuated strata, adaptive A01 retains supported target localization and reduces target-absent issuance relative to fixed equal B03. Check both signed A01 minus B03 effects and their 95% paired scene intervals. A negative supported-localization effect or positive false-support effect contradicts the corresponding direction. Intervals spanning zero leave that directional claim unresolved. There is no new acceptance threshold or noninferiority margin. Report the clear anchor, all four strata, all baseline arms and calibration denominators regardless of outcome.

**Independent fixture.** Draw 48 scenes from seed `111271` with 4 or 6 pixel square targets and common per-scene detector contrast and code jitter. The target center, square support, and target absence come from the renderer's geometric coordinates. Both modalities are co-registered, timely, and valid. LWIR alone changes across nominal optical depths 0, ln 2, ln 4 and ln 8 by scaling the source-to-background contrast by 1, 1/2, 1/4 and 1/8 before rounding to detector codes. RGB, background jitter, materials as represented by the fixed metadata, and geometry remain fixed for each counterfactual. The target-absent negative replaces the target with a co-registered, same-size decoy six pixels to the right, at the same contrast. It tests whether the frozen detector and policy confuse a coherent bright component with the intended target. This is an attenuation-of-contrast proxy with a fixed background. There is no independently measured atmospheric, radiometric or physical reference. [Frozen study parameters](plan.json)

Each of the 48 scenes contributes one target and one decoy at each contrast level. Keep all 384 opportunities and all 1,920 decisions. B01 RGB, B02 LWIR, B03 equal, B04 constant and A01 adaptive use the frozen M10 frontend, deployment and qualification. Neither fixture labels nor attenuation values are model inputs. Freeze source paths, seed, levels, negative and primary estimand before running. Fit and tune nothing on the new scenes. The scene is the paired bootstrap unit, with 2,000 resamples and seed `111272`. Primary denominators are 144 target and 144 decoy opportunities per arm across the three attenuated strata. [Frozen M10 contract](../m10/experiment/INFERENCE_CONTRACT.md)

**Endpoints.** A supported localization is an issued proposal within the inherited one-pixel rule on a target-present trial. False support is any issuance on a target-absent trial. Report issuance, abstention, selective error and localization error where issued. Audit candidate probability with Brier and reliability on its explicit available population, plus Brier on identical rows where all five arms have a probability. Report wrong issuances at probability ≥0.9 as a descriptive diagnostic. This is current-frame localization with a task probability. Forecast interval coverage and probabilistic state estimation are outside WP07's scope in this study.

## Scientific result

**The combined hypothesis was contradicted in this fixture.** Across the three attenuated strata A01 supported 72/144 targets and issued on 72/144 decoys. B03 supported 144/144 targets and issued on 144/144 decoys. Both signed paired effects were **−50.0 percentage points**, with **95% scene-cluster intervals of −64.6 to −35.4 points**. A01 reduced issuance on target and decoy opportunities in the same scenes. Selective error among issued decisions was 50.0% for both arms.

| LWIR contrast retained | B01 RGB | B02 LWIR | B03 equal | B04 constant | A01 adaptive |
| --- | ---: | ---: | ---: | ---: | ---: |
| 1, clear anchor | 48 / 48 | 48 / 48 | 48 / 48 | 48 / 48 | 24 / 24 |
| 1/2 | 48 / 48 | 48 / 48 | 48 / 48 | 48 / 48 | 24 / 24 |
| 1/4 | 48 / 48 | 48 / 48 | 48 / 48 | 48 / 48 | 24 / 24 |
| 1/8 | 48 / 48 | 9 / 10 | 48 / 48 | 48 / 48 | 24 / 24 |

Cells show **supported targets / false issues on decoys**. Each numerator has its own denominator of 48. At 1/8 contrast, B02 issued 19/96 opportunities, comprising nine supported targets and ten decoys. A01 switched its proposal route to RGB fallback on 77/96 opportunities, with 41 of those fallbacks issued. Its 24 supported targets and 24 false issues came from exactly the same 24 scenes at each depth, including the clear anchor. A01 withheld all 192 four-pixel opportunities for `unqualified_score_bin` and issued all 192 six-pixel opportunities. The reduction in decoy issuance was associated with score-bin qualification by target size in this fixture. The issue set and selective error stayed constant across the contrast sweep despite the changed proposal route.

| Arm | Issued / 288 | Abstained / 288 | Selective error | Mean issued target error, px | Available-probability Brier (n) | Common-population Brier (n=103) | Wrong issuances at probability ≥0.9 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| B01 RGB | 288 | 0 | 50.0% | 0.000 | 0.4314 (288) | 0.4264 | 126 |
| B02 LWIR | 211 | 77 | 50.2% | 0.017 | 0.2907 (211) | 0.2948 | 8 |
| B03 equal | 288 | 0 | 50.0% | 0.000 | 0.4414 (288) | 0.4393 | 126 |
| B04 constant | 288 | 0 | 50.0% | 0.006 | 0.3631 (288) | 0.3664 | 0 |
| A01 adaptive | 144 | 144 | 50.0% | 0.005 | 0.4384 (144) | 0.4426 | 72 |

The table is restricted to the three attenuated strata. A01 assigned mean correctness probability **0.9341** to the 144 attenuated issuances, of which **72 were correct**. The clear anchor also had 24 of 48 correct at the same probability. A01 showed overconfidence on this deliberately balanced target/decoy population even before contrast was reduced. These probabilities and Brier scores are conditional on the fixture and its selection masks. The paired intervals address scene variability at the prespecified contrast levels, with no claim about calibration in a different negative prevalence. Against B02, A01's supported rate changed by −22.9 points (−37.5 to −7.6), and false support by −23.6 points (−38.2 to −9.0). Against B01 and B04 the signed rate effects equal those against B03. Full strata, reasons, routes, reliability bins and interval draws' seeds are retained in the audited evidence.

## Verification and retained evidence

The plan, analysis code and prospective design were hashed before the first run. Two fresh runs reproduced all ten deterministic files byte-for-byte using CPython 3.12.3 and NumPy 2.2.6 with one OpenBLAS thread. Separate standard-library scoring opened only the reference and frozen decision rows after their hashes were checked. A second calculation rebuilt the 48 scene vectors directly from raw decisions using squared distances and recomputed both paired intervals with NumPy. Seven tests passed, covering the one-pixel boundary, target-absent issuance, malformed or missing decisions, an analytic bootstrap case, label alteration with identical inference bytes, spatial and contrast binding on all frames, and independent recomputation and digest failures. This is procedural independence under the declared synthetic scene equations. [Run harness](run.py) · [Scoring audit](audit.py) · [Verification tests](test_verification.py)

The raw evidence is at `/root/ore-ms-artifacts/m11-wp07-contrast.lOIbd8u6/primary/`. It contains `reference.csv` (384 labeled opportunities), `fusion_decisions.csv` (1,920 complete arm decisions), `scene_counts.csv` (960 scene × contrast × arm rows), raw observations, the frozen input/output manifest, and `metrics.json`. The parent directory holds the byte-identical replay and prospectively sealed design. The checksum manifest below pins all ten deterministic files. [SHA-256 manifest](EVIDENCE_SHA256SUMS.txt)

## Relation to M11-R1 and live SIL

M11-R1's pooled A01−B03 localization effect was −0.57 points (−3.08 to +1.62), with recovery at large registration offsets and 397 A01 false issues on 2,736 negatives. The new registered contrast test isolates a different factor and reveals a size-dependent qualification trade-off even when the RGB observations and relative geometry are held fixed. Its decisions and scene counts belong to this study, so they cannot recompute the historical R1 interval. **V09 and V11 remain INCONCLUSIVE.** M11-R1 conditional acceptance, R4 Option A, exact cadence **FAIL**, sealed geometry **NOT EXECUTED**, **INT-17 OPEN / HOLD**, and all acceptance conditions remain in force. [M11-R1 fusion evidence](../m11/FUSION_GENERALIZATION.md) · [Discrepancy register](../m11/DISCREPANCY_REGISTER.md) · [Director disposition](../18_RESEARCH_ROADMAP.md) · [Conditions register](../ACCEPTANCE_CONDITIONS_REGISTER.md)

The next scientific experiment, if separately authorized, is one registered target/decoy contrast sweep through a qualified native acquisition path. Keep the frozen arms, predeclare a target/decoy cue and mask, and independently witness target identity, pixel geometry, relative registration, exposure timing and the applied contrast changes. Report issued coverage and false support together so loss of target issuance remains visible. Entry requires a qualified LWIR path or independently qualified LWIR injection, a separate reference for scene labels and contrast, and verified clock/provenance under the selected live protocol. The present evidence demonstrates no native sensor response, clock, renderer throughput or physical fidelity. [AC02 and related conditions](../ACCEPTANCE_CONDITIONS_REGISTER.md) · [Source assessment](../m11/ISAAC_SIM_READINESS.md)

## Reproduce offline

Run from the AirStack root with the recorded Python and NumPy environment. All generated evidence goes outside Git.

```sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
wp07_code="$PWD/ore-ms/ore-ms-research/m11-sil-contrast"
wp07_output="$(mktemp -d)/result"
python3 "$wp07_code/run.py" "$wp07_output"
python3 "$wp07_code/audit.py" "$wp07_output"
WP07_EVIDENCE="$wp07_output" python3 -m unittest discover -s "$wp07_code" -v
(cd "$wp07_output" && sha256sum -c "$wp07_code/EVIDENCE_SHA256SUMS.txt")
```
