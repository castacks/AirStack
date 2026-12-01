# PHY-28 offline forecast interface verification

1 December 2026 UTC. Base `77c9d8b9e` on `ore-ms-orb-development`. **Numerical interface and baseline comparison PASS on matched synthetic inputs. Physical binding remains unqualified.** Four existing analytic issues exercise the frozen M08 code. A separate constructed roster of 24 episodes exercises the M12 scoring and decision logic. The roster tests representability of the rules and provide no estimates of forecast efficacy, physical calibration or power. The bench verdict remains **NO QUALIFIED CANDIDATE**. [Stationary protocol](../M12_STATIONARY_FORECAST_PROTOCOL.md) · [Bench readiness](../M12_BENCH_READINESS_R1.md)

## Interface mapping

| Required record | Available to predictor | Frozen M08 mapping and evaluation use |
| --- | --- | --- |
| Episode and session identity | Opaque, preassigned episode ID. Session membership stays in the roster. | `realization` carries the episode key and `split` is an output key during prediction. M08 has no session field. Preserve the three preassigned sessions and whole-episode allocation for paired scoring. |
| Issue time and RGB/LWIR exposures | Only the selected RGB/LWIR codes, admitted using the bound clock, exposure and delivery records. The physical adapter would use separately qualified public response settings. | Exact CSV order `case,realization,split,R_code,G_code,B_code,lwir_code`. No timestamp, raw frame, calibration or path column. Record absolute issue time, source exposure IDs and intervals, device/clock mapping, delivery time, path/ROI, and sensor mode in a companion issue manifest. |
| Predictor state and initialization | One prospectively fixed supported case and public model parameters. No realized latent coefficients, controller seed, or future-derived case assignment. | `case` selects the inverse response/model and guards. `predict.bank` initializes the stationary field and innovations from the frozen configuration. Record versions and hashes for the model, initialization, case policy and response mapping. |
| Horizon, issue/target association and units | Fixed public horizon of 2 s. The probe admits one normalized integer-nanosecond clock per paired issue. | M08 returns relative `horizon_s`. Bind the 2 s row to the declared external `target_ns = issue_ns + 2,000,000,000`. Match the independent reference to that target within 20 ms after validating episode, clock, path and endpoint. |
| Forecast and both baseline outputs | Write distribution, method, status, flags and ESS once the issue row is admitted. | `joint` and `RGB` share the default dynamics and bank. `persistence` carries the joint issue marginal to 2 s. M08 emits 128 equally weighted burden values per issued horizon. The synthetic comparison maps all three through `dynamics.targets` to dimensionless `rgb_t550` on the frozen 10 m path. Store the exact target and arm, distribution, availability and an explicit native joint disposition before scoring. |
| Independent labels, uncertainty and provenance | Evaluation only. | After the forecast lock, join one qualified reference per episode at the declared target. Retain the observed epoch, the band/path and reference identity, nominal/low/high transmission, expanded uncertainty, calibration receipt, eligibility and digests. Future exposures, controller schedules, held-out nuisance metadata, label-side calibration and scoring records stay in evaluation custody. Pre-issue calibration used to form predictor inputs is a separate, locked dependency. |

[M08 CSV contract](../m08/contract.py) · [Inference and guards](../m08/predict.py) · [State and spectral mapping](../m08/dynamics.py) · [Baseline specification](../m08/SCIENTIFIC_MODEL.md)

## Test results

| Executable test | Result | Observation |
| --- | --- | --- |
| `test_three_arms_share_frozen_bank_and_rgb_mask` | PASS | On all four analytic issues, RGB was unchanged with LWIR blank or at a rail. Masked joint matched RGB draws and ESS at every horizon and recorded `lwir_code_missing`. Joint persistence at +2 s exactly matched the joint issue marginal. |
| `test_one_target_horizon_and_independent_crps` | PASS | The frozen CLI supplied all 12 requested +2 s arm rows. Each used the common analytic optical-depth label for its episode and the same `T550` transform. Direct pairwise CRPS agreed with M08’s sorted-gap implementation to 14 decimal places. |
| `test_evaluation_sidecars_do_not_change_issued_or_replayed_bytes` | PASS | The frozen CLI reran in a fresh process after separate changes to future labels, future RGB, future LWIR, controller schedules/seeds, held-out metadata and evaluation calibration/scoring. Forecast CSV bytes stayed identical for all six counterfactuals. |
| `test_strict_csv_schema_and_policy_metadata` | PASS | The frozen CLI rejected an appended future-reference column. `realization` and `split` did not affect forecast values. Changing `case` could trigger abstention, confirming it is active policy metadata that must be assigned without evaluation information. |
| `test_frozen_status_cannot_define_native_joint_count` | PASS | Missing LWIR still yielded 128 draws with `conditioned` status. With all codes missing, `prior_fallback` also returned 128 draws. A joint method label and nonempty distribution cannot by themselves establish native joint eligibility. |
| `test_issue_alignment_and_cutoff` | PASS | Accepted availability at the issue cutoff and a 20 ms camera separation. Rejected 1 ns late delivery, straddling exposure, separation beyond 20 ms, wrong path or clock, missing/ambiguous issue exposures, fractional-nanosecond timestamps, target-horizon mismatch and a physical endpoint in the synthetic probe. |
| `test_reference_alignment_boundaries_and_invalid_labels` | PASS | Accepted both signed 20 ms reference edges. Rejected a 1 ns overrun, wrong target/clock/session/endpoint, ambiguous or missing labels and unqualified reference uncertainty. |
| `test_paired_crps_target_response_and_sensitivity` | PASS | The constructed 24-episode roster reproduced known signed paired CRPS gains and label-sensitivity values over three sessions. Altering a label changed scores without changing the locked forecast digest. |
| `test_bootstrap_keeps_pairs_and_session_sizes` | PASS | Within-session resampling kept eight episodes per session. Coupled contrast checks preserved pairing in the seeded 10,000 draws and reproduced the 97.5% intervals. |
| `test_qualified_negative_and_each_score_gate` | PASS | Qualified synthetic inputs returned FAIL when either comparator missed the ≥10% gain, sensitivity reversed the sign, or there was no point gain. |
| `test_positive_point_gain_with_interval_crossing_zero_fails` | PASS | Both observed gains exceeded 10% and passed reference sensitivity, with FAIL from a paired interval crossing zero. |
| `test_native_count_and_scored_fallback` | PASS | Acknowledged unavailable outputs received the fixed fixture climatology and stayed in the denominator. With other gates met, 22 native joint outputs passed and 21 failed. Unresolved native status made the result inconclusive. |
| `test_invalid_provenance_or_incomplete_roster_is_inconclusive` | PASS | Missing or mismatched locks, wrong forecast association, an absent arm record and an incomplete roster produced inconclusive results before scoring. |

The counterfactual tests exercise the schema and the frozen CLI on controlled inputs. The scorer fixture takes a predeclared roster, independently supplied expected hashes and explicit reference/native dispositions. Its fallback is a fixture constant. The tests do not establish physical file custody, reference independence, provenance authentication, timing or fallback training. [Executable tests](test_contract_probe.py) · [Fixture-only contract and evaluator](contract_probe.py)

## Decisions before physical binding

- **Native output and fallback.** Before acquisition, record which physical statuses count toward the existing 22-of-24 native joint gate and which trigger development-only climatology. Resolve partial-modality conditioning, prior fallback, and which acquisition gaps invalidate preflight. M08’s status cannot resolve these policy choices. The fixture requires explicit dispositions and leaves an unresolved count inconclusive.
- **Measurement and model binding.** Authorize a separate physical issue adapter only after rig selection. Bind serial/mode-specific RGB/LWIR response, geometry, causal exposure selection and timing to a supported model. Qualify the physical band-weighted endpoint or a fixed transfer, and constrain the nuisance and dynamics settings on development only. `rgb_t550` on a synthetic 10 m ray does not establish that transfer.
- **Independent scoring and custody.** Keep the per-episode CRPS calculation. Use a separately reviewed M12 scorer with a presealed roster, label and forecast manifests, shared low/high label sensitivity, fallback provenance, and paired session-stratified intervals. M08’s frozen evaluator scores its synthetic targets and emits a different paired summary with 95% intervals; it also filters blank distributions for scoring. Its full evaluator cannot be used unchanged for M12. Preserve signed diagnostics and the distinction between an observed negative and an invalid study. [M08 evaluation](../m08/scores.py) · [M12 scoring and decisions](../M12_STATIONARY_FORECAST_PROTOCOL.md#scoring-and-decisions)

AC03–AC06, AC11 and AC15 still require physical evidence, with AC17 and AC19 governing wider uncertainty and forecast claims. M11 conditional acceptance, R4 Option A and INT-17 **OPEN / HOLD** retain their scope. The offline probe exercises the existing 24 episodes, three sessions, paired comparisons, 10% gain, 97.5% intervals and 22-output minimum without modifying the protocol. [Acceptance conditions](../ACCEPTANCE_CONDITIONS_REGISTER.md) · [Roadmap](../18_RESEARCH_ROADMAP.md)

## Reproduce

From the AirStack repository root, use the Python standard library and the existing frozen packages. Test outputs are temporary.

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover \
  -s ore-ms/ore-ms-research/offline-phy28 -v
```
