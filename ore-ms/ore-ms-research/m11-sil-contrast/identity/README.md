# WP07 controlled target-identity cue result

1 December 2026 UTC. **SUPPORTED in the declared synthetic fixture.** A visible RGB checker cue rejected **208/256** false decoy issuances made by frozen A01, while retaining **256/256** correct target issuances. Covering the cue restored the frozen result on every trial. Copied and weak markers remained failure cases. [Prospective design](DESIGN.md) · [Locked parameters](plan.json)

## Cue and controls

A four-pixel-wide red/blue checker is a fixed, known marker placed on the target in the renderer. The decoder reads four local `R − B` quadrant means around the current A01 proposal and checks chroma strength and agreement with the predeclared pattern. Its inputs are the RGB observation, valid-pixel mask and proposal position. Camera channel codes carry the pattern through a specified chroma blur and jitter. Separate evaluation files hold target identity, copied-marker assignment, and ground truth geometry. The rule withholds a would-be A01 issuance only on a detectable pattern mismatch. Weak, occluded or invalid cues pass through, including any existing A01 abstention. [Observation-only decoder](experiment.py) · [Measurement boundaries](DESIGN.md#cue-measurement-and-limits)

Sixteen development scenes from seed `111431` exercised match, mismatch and unavailable behavior. The 256 development opportunities returned 135 matches, 104 mismatches and 17 unavailable cues in C1, with all 256 C2 cues unavailable. Those checks were completed before the rule lock. The holdout used 64 new scene clusters from seed `111432`, with both footprints, all four LWIR contrasts, and a target and decoy in every scene and condition. Both visibility states retained identical RGB channel averages, LWIR codes and masks. The complete frozen decision tables were byte-identical across visibility, including proposals, scores, probabilities, and original decisions. [Frozen A01 path](../run.py)

## Held-out results

Each arm has 512 target and 512 decoy opportunities. Coverage is all issuances divided by 1,024 opportunities. Selective error is incorrect issuances divided by all issuances. Correct localization uses the existing one-pixel criterion.

| Arm | Correct localization / 512 | False support / 512 | Issued / abstained | Coverage | Selective error | C0-correct targets retained | C0 false issues rejected |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| C0, frozen A01 | 256 | 256 | 512 / 512 | 50.0% | 50.0% | 256/256 | 0/256 |
| C1, visible cue | 256 | 48 | 304 / 720 | 29.7% | 15.8% | 256/256 | 208/256 |
| C2, cue covered | 256 | 256 | 512 / 512 | 50.0% | 50.0% | 256/256 | 0/256 |

C1 reduced the absolute false-support rate by **40.6 percentage points** with a paired 95% scene-bootstrap interval of **35.9 to 45.3 points**. The paired change in correct target issuance was 0.0 points, with the percentile interval [0.0, 0.0] on these observed scene-level pairs. Zero of 64 eligible independent scene clusters lost any C0-correct target issue. The predeclared one-sided 95% upper bound on scene loss was **4.57%**, below the **5%** limit. This bound, together with the positive decoy-reduction interval, satisfies the prospective criterion. The zero-width paired target interval describes the observed pairs and cannot by itself bound loss on a new population. C2 produced zero differences from C0 on both endpoints. [Decision criteria](DESIGN.md#prospective-decision-rule) · [Independent evaluator](evaluate.py)

| Footprint and contrast | Target and decoy denominator per condition | Correct target issues C0 / C1 / C2 | False issues C0 / C1 / C2 |
| --- | ---: | ---: | ---: |
| 4 px, each of 1, 1/2, 1/4, 1/8 | 64 each | 0 / 0 / 0 | 0 / 0 / 0 |
| 6 px, each of 1, 1/2, 1/4, 1/8 | 64 each | 64 / 64 / 64 | 64 / 12 / 64 |

In every footprint/contrast cell, C1 measured the cue in 120/128 opportunities, with 68 matches and 52 mismatches. Across the whole holdout, there were zero target mismatches and 64 decoys that matched because they carried a copied marker. Of the 48 remaining false issues, 32 were copied-marker decoys and 16 came from weak cues that passed through. C2 was unavailable on all 1,024 trials. The unanimous four-pixel abstention leaves four-pixel target retention unassessable even though the decoder observed the cue on many withheld proposals.

The original A01 stated probability averaged 93.4% among issuances in all three arms. Observed correctness among issues was 50.0% for C0 and C2 and 84.2% for C1. Brier scores against those **original** probabilities were 0.4384 for C0/C2 and 0.1414 for C1. The improvement reflects which issues survive the filter. The experiment produced no new calibrated probabilities. Detector rendering, pose and marker alignment are synthetic and controlled, with no measured physical optics or uncontrolled decoy population. The verdict applies to the declared fixture and its marker prevalence.

## Evidence and verification

The locked holdout is at `/root/ore-ms-artifacts/m11-wp07-identity.t8in6xOW/primary/`. It includes 3,072 paired arm decisions, 192 scene/arm count rows, reference and raw observations, both original decision tables, the copied rule lock, and the full per-footprint/contrast metrics. The parent directory contains the development inputs, pre-run hashes and byte-identical replay. Lock SHA-256 is `b34cef12e5e4957a041a0ba351f425840125770dc8fb10a9015e15ba33133f57`. All 18 held-out files matched across the two runs. Seven tests passed. They check label-swap and future-input controls, neutral-cover pass-through, frozen field identity, frame invariants, independent metric and interval recomputation, and rejection of missing or altered evidence. [Tests](test_identity.py) · [Held-out SHA-256 manifest](EVIDENCE_SHA256SUMS.txt)

**Next scientific step.** Separately authorize one offline optical-resolution challenge with the same frozen decoder and independently generated subpixel pose and chroma blur. Preserve the copied-marker and covered controls, and predeclare the same retention and rejection endpoints. This would test how much of the measured benefit survives departures from the current fixed four-pixel crop and optical assumptions.

All M05–M11 source and historical evidence remain frozen. M11-R1 retains conditional acceptance, V09/V11 remain **INCONCLUSIVE**, R4 cadence remains **FAIL**, sealed geometry remains **NOT EXECUTED**, and INT-17 remains **OPEN / HOLD**. [Director disposition](../../18_RESEARCH_ROADMAP.md) · [Acceptance conditions](../../ACCEPTANCE_CONDITIONS_REGISTER.md)

## Reproduce offline

Use CPython 3.12.3 and NumPy 2.2.6 with one OpenBLAS thread. Run from the AirStack root with outputs outside Git.

```sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
identity_code="$PWD/ore-ms/ore-ms-research/m11-sil-contrast/identity"
identity_output="$(mktemp -d)"
python3 "$identity_code/experiment.py" develop "$identity_output/lock"
python3 "$identity_code/experiment.py" holdout "$identity_output/primary" --lock "$identity_output/lock/rule_lock.json"
python3 "$identity_code/evaluate.py" "$identity_output/primary"
IDENTITY_LOCK="$identity_output/lock/rule_lock.json" IDENTITY_EVIDENCE="$identity_output/primary" \
  python3 -m unittest discover -s "$identity_code" -v
(cd "$identity_output/primary" && sha256sum -c "$identity_code/EVIDENCE_SHA256SUMS.txt")
```
