# Causal isolation of the A01 contrast-loss failure

1 December 2026 UTC. Isolated WP07 diagnostic at base `06cabdc00`. **The frozen score-bin gate caused all size-dependent withholding in this fixture.** The input supplied no target identity cue that separated co-registered decoys from true targets. The gate selected both members of each retained target/decoy pair together, and the frozen bin probability substantially overstated correctness on the resulting population. Lower thermal scores also caused higher estimated LWIR reliability in a feature-isolation test. That reversal did not account for the original issuance pattern. [Prospective design](DESIGN.md) · [Parent study](../README.md)

## Reconstructed decision path

The trace retains all **384 A01 rows**, from 48 scenes crossed with four attenuations and target/decoy. The frame ID links the original timed metadata, detector code and mask arrays, and sealed candidate records. Frozen features supply modality eligibility, candidate centers, support, scores and valid/rail fractions. The replay evaluates modality logits and reliabilities from the frozen feature function and coefficients, then records proposal route, position, RGB weight, score, bin, cutoff, mapped probability, warning and final decision. Each original decision field matched its sealed value. The independent scorer joins true geometry or target absence and writes per-row proposal correctness, correct issuance, false support and target error. Missing candidate reliability and withheld probabilities are blank. [Frozen model](../../m10/experiment/model.py) · [Trace code](trace.py) · [Independent scorer](summarize.py)

The frozen cutoff was `0.4`. All original scores exceeded it. Every 4-pixel row entered bin 7 with scores `0.7804–0.7979`. That bin had no calibration entry. Every 6-pixel row entered bin 9 with scores `0.9134–0.9202`; the table assigned all of them probability `0.9340827798`. The only alternative bin entered by the score-only LWIR perturbation was bin 8, which is already qualified. No entries in the mapping or cutoff were changed. [Frozen deployment](../../m10/experiment/evidence/deployment.json)

## Mechanism verdicts

| Mechanism | Verdict | Evidence and scope |
| --- | --- | --- |
| H1 proposal failure | **CONTRADICTED** as the cause of the original localization/issuance pattern | Varying only LWIR contrast removed the LWIR candidate in 77/96 trials at 1/8 contrast, changing A01 to RGB fallback. Fifteen fused proposal positions moved, by at most 0.5671 px relative to clear. All 192 original target proposals remained within 1 px, and no contrast level changed one-pixel correctness or issuance. LWIR contrast causally changed the proposal path. It did not cause the headline error or the coverage split. |
| H2 reliability failure | **SUPPORTED** for the score response | With clear candidate location, support, masks and RGB fixed, replacing only the LWIR score with a lower observed attenuated score increased its estimated reliability and decreased RGB weight in **191/191** such pairs. Another 20 retained attenuated candidates had unchanged scores. The other 77 had no LWIR candidate and no measured reliability to substitute. The frozen negative LWIR score coefficient independently predicts the direction. One of 211 score transplants crossed bin 7→8 and issued a decoy (frame 199, scene 24) when its original clear support was retained. That crossing was absent in the actual attenuated trial, which had only four LWIR support pixels. No conclusion about an optimal fusion weight follows from these data. |
| H3 qualification failure | **SUPPORTED** as the cause of size-dependent withholding | Swapping 4↔6 pixel footprints with centroid, contrast, masks and jitter held fixed flipped issuance in **384/384** trials, with **0/384** changes in proposal correctness. Substituting only the donor score on the original proposal reproduced every flip, without moving the proposal. Restoring the original score on the edited proposal restored all decisions. This demonstrates a footprint→score→bin qualification path and separates withholding from geometric correctness. |
| H4 decision failure | **CONTRADICTED** as an explanation based on ignored conflict in the original trials | No original row carried a conflict warning. The largest observed RGB–LWIR candidate separation was 1.458 px, below the frozen 2 px conflict threshold. Each target and decoy in a scene had the same bin, stated probability or missing probability, and issuance. Injecting LWIR position conflict on the 307 dual-candidate rows produced genuine warnings. The frozen policy issued 41/153 targets and 42/154 decoys under that intervention, after conflict resolution to RGB. It filtered other conflicts upstream or through qualification. Changing only the warning marker changed 0/384 decisions. The final gate can issue a warning-bearing resolved proposal, but no such warning was available in the original failure. |
| H5 calibration failure | **SUPPORTED** on the declared population | Every issued 6-pixel case reported 93.4% correctness, against 50% realized accuracy at each depth. Adaptive and RGB fallback routes both showed overconfidence at 1/8 contrast. The label prevalence is fixed by the paired design. There is no probability to audit in the withheld 4-pixel bin, and this experiment cannot estimate a deployment calibration curve. |

All 192 target/decoy pairs shared the same bin and decision. Both issued in 96 and both abstained in 96. The paired design changed what counted as the actual target, while keeping scene background, size and per-modality contrast common. The decoy is a translated coherent component in both bands. These findings show the feature and gate cannot separate this constructed decoy from true support. They do not imply all real decoys lack a measurable distinguishing cue. [Design and falsifiers](DESIGN.md)

## Calibration and coverage

| Size, retained LWIR contrast and route | Opportunities | Issued | Correct issued | False support | Mean stated probability |
| --- | ---: | ---: | ---: | ---: | ---: |
| 4 px, all levels and routes | 192 | 0 | 0 | 0 | Unobserved |
| 6 px, full contrast, adaptive | 48 | 48 | 24 | 24 | 93.4% |
| 6 px, 1/2, adaptive | 48 | 48 | 24 | 24 | 93.4% |
| 6 px, 1/4, adaptive | 48 | 48 | 24 | 24 | 93.4% |
| 6 px, 1/8, adaptive | 7 | 7 | 3 | 4 | 93.4% |
| 6 px, 1/8, RGB fallback | 41 | 41 | 21 | 20 | 93.4% |

The attenuated subset contains 144 target and 144 decoy opportunities. There were **72 correct localizations, 72 false issues, and 144 withholds**. Coverage and selective error were each 50%. Mean stated probability was 43.4 points above observed correctness, with Brier score 0.4384 on the 144 issuances. At the deepest contrast level the two issued routes had 3/7 and 21/41 correct outcomes. Those small, route-selected strata cannot establish a calibration difference between routes. Raw `mechanism_metrics.json` retains the size, contrast, route and truth-group counts and their denominators. [Parent scoring audit](../audit.py)

## Interpretation and one corrective experiment

1. **Primary cause of withholding.** Footprint altered the score enough to determine whether a calibrated bin existed. The score mediated issuance even with the proposal held fixed.
2. **Primary cause of false support in this fixture.** The current features encode the quality and relative location of a bright component. They provided no independent identity evidence distinguishing a coherent two-band decoy. That left the retained target and decoy decisions symmetric.
3. **Downstream symptom.** The bin-9 calibration lookup returned the same high probability for both outcomes on a shifted population. A lower score threshold would leave the missing bin in place, and qualifying more such proposals alone provides no identity information.
4. **Secondary mechanism.** The reversed LWIR score response can move a proposal into an issuing bin with support held fixed, as the isolated decoy case shows. It did not explain the observed size split under the actual attenuation sweep.

**Proposed experiment for separate authorization.** On fresh paired scenes, cross footprint and contrast while holding geometry, detector noise and decoy prevalence fixed. Compare the frozen A01 baseline with one prospectively specified, camera-observable identity check using a known target pattern that a matched decoy lacks. Keep A01's proposals and qualification untouched and apply the check only as a separately logged diagnostic decision on would-be issues. Test whether paired decoy issuance decreases without loss of correct target issuance. Include a cue-occluded control and count it on the declared population. Similar decoy issuance or a decrease achieved through equal loss of correct target issuance would falsify the corrective hypothesis. No cue or gate was implemented or evaluated in this diagnostic.

These are causal interventions inside one deterministic detector-code fixture. They provide no physical contrast calibration, organizationally independent validation or live SIL qualification. M11-R1 remains conditionally accepted. V09 and V11 remain **INCONCLUSIVE**, R4 cadence remains **FAIL**, sealed geometry remains **NOT EXECUTED**, and INT-17 remains **OPEN / HOLD**. [Director disposition](../../18_RESEARCH_ROADMAP.md) · [Acceptance conditions](../../ACCEPTANCE_CONDITIONS_REGISTER.md)

## Evidence and reproduction

The diagnostic output is at `/root/ore-ms-artifacts/m11-wp07-causal.KQA8PwGe/primary/`. The five deterministic files are `decision_trace.csv`, `counterfactuals.csv`, `outcomes.csv`, `trace_manifest.json`, and `mechanism_metrics.json`. The parent directory contains the pre-run hashes and a byte-identical replay. The opaque-ID negative control recoded all 384 join IDs without changing features or any decisions. Eight tests passed, including independent logit-response calculation, boundary and negative controls, original raw decision and outcome comparisons, and rejection of a modified trace digest. [Output checksums](EVIDENCE_SHA256SUMS.txt) · [Executable checks](test_diagnostic.py)

From the AirStack root, use CPython 3.12.3 and NumPy 2.2.6 with one OpenBLAS thread. The input is the sealed parent WP07 evidence. It can also be reproduced from the parent study's commands and manifest.

```sh
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1
causal_code="$PWD/ore-ms/ore-ms-research/m11-sil-contrast/causal"
causal_source=/root/ore-ms-artifacts/m11-wp07-contrast.lOIbd8u6/primary
causal_output="$(mktemp -d)/result"
python3 "$causal_code/trace.py" "$causal_source" "$causal_output"
python3 "$causal_code/summarize.py" "$causal_output"
CAUSAL_SOURCE="$causal_source" CAUSAL_RESULT="$causal_output" \
  python3 -m unittest discover -s "$causal_code" -v
(cd "$causal_output" && sha256sum -c "$causal_code/EVIDENCE_SHA256SUMS.txt")
```
