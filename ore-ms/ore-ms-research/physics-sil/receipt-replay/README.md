# M11-SIL-T09 dual-modality forecast receipt replay

2 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11 Independent Simulator Verification · `ore-ms-orb-development` · T08 predecessor `3145dec99`.

**BLOCKED.** The existing 10 m fixture reproduced one conditioned joint M08 forecast at +2 s and both numeric spectral projections. The fixture has a scheduled target and a synthetic transmission label. It lacks the target detector events and independent clock, update, ray association and arrival records needed for authentic RGB and LWIR receipt admission. **0/2** genuine modality receipts matched. Neither could be submitted. [T08 contract](../predictive-interface/README.md) · [Existing analytic fixture](../../OFFLINE_GEOMETRY_M08_ADAPTER_R1.md)

## Replay and provenance

The case was fixed to the first declared realization, `ray10-001`. The producer reused the frozen analytic ray from `[0,0,0]` to `[10,0,0]` metres in the receiver frame, the original seeds for issue observations, and ticks 0 and 20 at the declared 100,000,000 ns period. The existing issue projection returned non-rail 12-bit codes `876, 991, 750, 2062`. A fresh process took only that single issue CSV through the frozen M08 input schema and issued the nominal joint +2 s row. It was unflagged and conditioned, with ESS 319.6155 and 128 draws. The frozen map yielded 550 nm RGB and 11 µm LWIR direct-transmission marginals. An independent verifier recomputed both projections from the pinned optical coefficients. [Fixture](../../offline-geometry-m08/fixture.json) · [Frozen issue generator](../../offline-geometry-m08/adapter.py) · [Frozen M08 predictor](../../m08/predict.py) · [Source pins](SOURCE_SHA256SUMS.txt)

| Required receipt evidence | Finding for the existing fixture |
| --- | --- |
| Same realization and update identity | The schedule, codes and forecast share the key `ray10-001`. There is no independent state-reset/update record joining an issued exposure to a decision exposure. |
| Modality and optical path | The declared analytic endpoints establish a 10 m forward ray and the model has both sensor responses. There are no witnessed per-modality optical frames, exposure-to-ray bindings or target candidate associations. |
| Forecast origin and timestamps | The schedule provides issue 0 ns and target 2,000,000,000 ns. It records no exposure intervals or delivery times, target observation event, decision cutoff or independently witnessed receipt before the target exposure. |
| Payload integrity and information boundary | The replay seals the raw issue and forecast rows. There are no target detector bytes or an arrival receipt for the forecast envelope. The predictor received only the issue CSV. The public issue record excludes the future seed. The adapter's target routine creates analytic burden and transmission labels, and the replay leaves it uncalled. An added `future_state` column was rejected by the frozen issue reader. |

The preflight preserved the missing fields as a blocker. It did not translate schedule ticks, labels or file hashes into exposure, association or arrival receipts. The historical qualification's artifact roster is `schedule.csv`, `issues.csv`, `forecasts.csv`, `truth.csv` and `evaluation.csv`. The retained R4 record is scoped to native depth and instance ID at a single observation, with exact cadence **FAIL** and the sealed paired geometry receipt **NOT EXECUTED**. PF1 likewise has no eligible issue at t=0. These records cannot supply the missing receipt for this realization. [Historical qualification](../../offline-geometry-m08/qualification.json) · [R4 disposition](../../18_RESEARCH_ROADMAP.md) · [PF1 admission](../../m10/experiment/INFERENCE_CONTRACT.md)

## Receipt controls

The two authored T08 baselines exercised the unmodified validator separately from the analytic replay. An independent checker read the raw control inputs, recalculated the binding and payload digests, applied the predeclared control conditions and compared the full verdict and exit status.

| Authored case | RGB | LWIR |
| --- | --- | --- |
| Matched parser control | ADMITTED | ADMITTED |
| Wrong issue path | REJECTED | REJECTED |
| Wrong issue realization | REJECTED | REJECTED |
| Stale decision observation | UNAVAILABLE | UNAVAILABLE |
| Missing forecast arrival receipt | UNAVAILABLE | UNAVAILABLE |
| Issue input delivered after issue | REJECTED | REJECTED |
| Altered payload bytes | REJECTED | REJECTED |
| Changed observation ID with the original association receipt | REJECTED | REJECTED |

All **14/14** invalid controls yielded no eligible forecast. Frozen T08 marks 10 inconsistent cases `REJECTED` and the 4 stale or missing cases `UNAVAILABLE`. The positive controls establish parser behavior on authored inputs. The changed-observation control checks the binding to a claimed exposure identity. Independent update provenance remains missing.

All four T09 tests and all 11 T08 tests passed. A second fresh-process replay reproduced the evidence and audit byte for byte. The independent verifier detected an altered verdict. T08 and the fixture are byte-identical to the predecessor, and the frozen M05–M11 package manifests passed, including both M10 packages. The raw evidence and source hashes are retained under `/root/ore-ms-artifacts/m11-sil-t09.vFQwZGPY`. Its 179-entry `SHA256SUMS.txt` has SHA-256 `931050de3052f95dadf34ee774b0deaf052610629f876a71116249e55dffd5c7`. [Replay](replay.py) · [Independent audit](audit.py) · [Focused tests](test_replay.py)

## Exact T08 traceability

| M11 assignment | Originating requirements and official WBS |
| --- | --- |
| **WP04 · V02, V06** | M05-R01 → MATH-11/MATH-13, M05-R02 → MATH-12, M05-R03 → MATH-14, M05-R04 → MATH-09/MATH-13, M08-R01 → MATH-21/ML-10. |
| **WP06 · V02, V08, V10** | M07-R01 → MATH-15, M07-R03 → MATH-16/INT-13, M07-R04 → MATH-15/INT-13. M08-R01 → MATH-21/ML-10, M08-R02 → MATH-21/INT-14, M08-R04 → MATH-21/ML-12, M08-R05 → ML-12/ML-13, M08-R06 → ML-11/ML-13, M08-R07 → INT-14/INT-15. M09-R01 → PHY-26/ML-14, M09-R02 → MATH-22, M09-R04 → PHY-26/ML-15, M09-R05 → MATH-22/ML-19, M09-R06 → ML-17/ML-18. MATH-23 governs discrepancy and uncertainty. |
| **WP07 · V05, V09, V10** | `ML-20 ← ML-19`, `ML-21 ← ML-20`, `ML-22 ← ML-21`, `ML-23 ← ML-22`, `INT-16 ← INT-15, ML-22`. Only the proposed input boundary for INT-16 is exercised here. |
| **Supporting WP05 · V02, V07** | M01 R05, M05-R05 → MATH-09, M06-R01 → INT-09/INT-10/INT-11/INT-12, M06-R02 → PHY-22/INT-09, M06-R03 → PHY-22/PHY-27, M06-R04 → PHY-22/PHY-27/ML-07. |

The interface dependency chain remains `INT-13 ← INT-12, MATH-16`, `INT-14 ← INT-13, MATH-21`, `INT-15 ← INT-14, ML-13`, `MATH-23 ← MATH-22`, and `INT-17 ← INT-16, ML-23`. T08's AC02, AC03–AC06, AC10, AC11, AC15, AC17, AC19 and AC21 dispositions remain in force. These results apply to offline interface mechanics. [T08 traceability](../predictive-interface/README.md#official-traceability) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv) · [Acceptance conditions](../../ACCEPTANCE_CONDITIONS_REGISTER.md)

## Reproduce

Run from this directory with CPython 3.12.3 and the Python standard library. The replay creates a new evidence directory. The independent audit reports the scientific verdict separately from command success.

```sh
export PYTHONDONTWRITEBYTECODE=1
out="$(mktemp -d)"
python3 replay.py "$out/run"
python3 audit.py "$out/run"
python3 -m unittest discover -s . -v
python3 -m unittest discover -s ../predictive-interface -v
```

**Recommended next gate.** Separately authorize one prospective offline acquisition on the same analytic ray with an independent event recorder. Require actual RGB and LWIR issue and target detector outputs, per-modality ray bindings, emitted exposure intervals and delivery events, one reset/update identity across the pair, and a witnessed forecast-byte receipt before either +2 s exposure. Feed those records through frozen T08 and require both positives and all refusal controls. Stop at receipt admission before any fusion or performance test.

M11-R1 remains conditionally accepted. V09/V11 remain **INCONCLUSIVE**, R4 cadence **FAIL**, and INT-17 **OPEN / HOLD**.
