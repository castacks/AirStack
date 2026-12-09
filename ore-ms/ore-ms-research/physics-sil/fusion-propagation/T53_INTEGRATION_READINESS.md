# M11-SIL-T53 forecast-to-perception integration readiness

9 December 2026 UTC · ORE-MS-EXP-PER-001 · baseline `5e18e5f8f` on
`ore-ms-orb-development`.

**IMPLEMENTATION GAP.** The M08 forecast reaches a sealed offline product
and a tested receipt validator. No M10 decision consumes the admitted
distribution. The first missing software interface is a candidate-level
M08 context input that can affect an M10 decision. The available evidence
also lacks a qualified end-to-end task cohort, so adding the input alone
would qualify the wiring only.

## Implemented path

| Boundary | Implemented schema, time and uncertainty | Evidence and limit |
|---|---|---|
| Observations → M07 | Strict CSV keys `corpus,case,realization,split,time_s` and `R_code,G_code,B_code,lwir_code`. Time is elapsed fixture time. Frozen public nuisance inputs supply association, range, detector response and eligible material, scattering or thermal constraints. The effective-burden output carries mode, status, used/excluded channels, posterior point estimate, lower/upper 95% limits, SD, local information and residual diagnostics. | Tested on constrained synthetic detector projections and an independent posterior calculation. M06 can supply qualified RGB detector codes under its fixed fixture; unknown M06 path air excludes ordinary LWIR. General field recovery and a sequential state-estimator interface are absent. [M07 contract](../../m07/DATA_CONTRACT.md) · [Independent comparison](../../m11/ESTIMATION_FORECAST_COMPARISON.md) |
| M07 likelihood → M08 | M08 reads `case,realization,split,R_code,G_code,B_code,lwir_code` from issue-only CSV. It invokes M07 estimation and likelihood on those codes within the process to condition its fixed latent trajectory bank. The M07 result CSV is not a runtime input. M08 writes IDs, method, relative horizon, status, flags, ESS and 128 equal-weight burden samples per horizon. The supported 10 m path map produces 550 nm and 11 µm direct-transmission marginals. | Producer and guards tested offline. Samples describe conditional state/process uncertainty under fixed parameters. The exported marginals carry no shared-clock or arrival receipt, joint dependence across horizons/bands, parameter uncertainty or task correctness probability. [Schema](../../m08/contract.py) · [Predictor](../../m08/predict.py) · [Geometry adapter](../../OFFLINE_GEOMETRY_M08_ADAPTER_R1.md) |
| Issue codes → M09 | The same strict issue-code schema feeds a pinned checkpoint with code validity masks. Output carries case/realization/split, model, size, seed, mode, status, flags, novelty and location/scale arrays on configured issue-relative horizons. | Implemented and tested on synthetic detector data, including an independent M11 transfer check for one checkpoint. M09 processes multispectral detector codes into atmospheric forecasts. Current-image candidate extraction lives in PF1 B01/B02. M08 teacher moments enter M09 preparation/training, and comparative M08 outputs enter scoring. Deployable M09 inference passes neither a live M08 input nor a forecast to M10. [M09 contract](../../m09/DATA_CONTRACT.md) · [Inference](../../m09/infer.py) |
| M08 product → T08 receipt | One JSON policy, decision receipt and optional spectral envelope per candidate/modality. Binds the clock epoch, reset/realization, exposure and delivery nanoseconds, candidate and path association, model/config and exact payload digests. Target exposure end equals issue +2 s, and witnessed forecast arrival precedes exposure start. Admits an unflagged nominal conditioned joint row with ESS ≥24 and 128 bounded transmission samples for the relevant modality. | Author-written positive and refusal controls pass. T09/T10 admitted zero genuine dual-modality receipts. T10 observed raw forecast-byte delivery on the host clock with no target exposure mapping. Admission returns a digest or current-evidence fallback. It performs no task weighting. [T08](../predictive-interface/README.md) · [T09](../receipt-replay/README.md) · [T10](../causal-receipt-acquisition/README.md) |
| Current RGB/LWIR → M10 | The isolated loader requires PF1 `frames.csv`, detector `masks.npy` and B01/B02 `candidates.csv`, plus frozen model/calibration state. It joins by opportunity ID and checks sensor ages against the 2,000 ms fixture decision, registration and masks. A01 consumes contrast, support, valid/rail fractions and centroid association. It emits location, route/abstention, and qualified-bin `p_correct` on the declared task population. Associated-candidate scoring uses a fitted paired-failure residual bounded by the marginal failure probabilities. | Current-data fusion is implemented and tested. E05/E06 each admitted 0/6,912 forecast contexts. A05/A06 inherit A01 proposals and issued decisions. There is no option to consume the T08 payload or mapping from predictive transmission to task reliability. [M10 model](../../m10/experiment/model.py) · [Isolation](../../m10/experiment/isolate.py) · [T07 runtime trace](README.md) |
| M11 Isaac acquisition and replay | Recorded interfaces include ROS header stamps, simulation `/clock`, RGB stereo/CameraInfo, depth, LiDAR and TF diagnostics. Native geometry probes retain depth/instance IDs with render-product and native time references. T46 binds PALM revisions and test-consumer bytes to witnessed Kit update brackets. | Live field transport passed. The recipient was a field test consumer. The recorded ROS and native geometry checks cover transport/geometry scope and include clock/TF limitations. No retained qualified registered native LWIR decision stream with same-path issue/target receipts and independent task labels was identified. [Nominal perception](../../isaac-readiness/nominal-perception/README.md) · [Native product provenance](../dual-product/README.md) · [T46](../palm-replay-live/T46_SINGLE_GPU_REPLAY.md) |

The implemented runtime paths are **issue codes → M07 likelihood → M08
forecast → receipt admission** and **current sensor data → B01/B02 → A01
→ decision**. Receipt admission and the field test consumer are separate
from A01. There is no runtime edge between the two paths. The inputs and
provenance differ between the historical forecast and perception holdouts.

## Sensor and reference inventory

| Existing source | Observations and labels | Use in the minimum study |
|---|---|---|
| M10 PF1 and M11 independent renderer/contrast fixtures | Registered synthetic RGB/LWIR codes and separately held renderer-defined target centers, feasibility and negatives. PF1 holdout has 256 independent groups and 6,912 decision opportunities. M11 exercised the unchanged A01 policy on an independently generated scene raster. | Reuse frontend/label schema and independent scorer. PF1 lacks qualified t=0 issue observations, and the M11 raster has no time-indexed M08 realization. Neither historical cohort can be joined to the analytic forecast by timestamp alone. [PF1 manifest](../../m10/preflight/CORPUS_MANIFEST.md) · [M11 fusion](../../m11/FUSION_GENERALIZATION.md) · [Independent renderer](../../m11-sil-contrast/render-transfer/README.md) |
| Analytic 10 m adapter and T09 | Seeded RGB/LWIR issue detector codes, forecast and separately computed optical labels. | Reuse producer and candidate-ray contract for an offline wiring check. The +2 s labels are transmission. The adapter emits no target-frame detector packet or task label. [Adapter](../../OFFLINE_GEOMETRY_M08_ADAPTER_R1.md) · [T09 receipts](../receipt-replay/README.md) |
| Native Isaac R4 and T46 | R4 depth and instance label for a scoped geometry observation. T46 PALM trace and ROS stream summaries. | Geometry and clock provenance controls only. Neither supplies the qualified RGB/LWIR and task-label join needed here. [Retained SIL inventory](../retained-evidence.json) · [T46](../palm-replay-live/T46_SINGLE_GPU_REPLAY.md) |
| Prior physical RGB/thermal studies and acquired ETH PLIF | Earlier RGB/thermal studies have paired imagery and, for some recordings, scoped pose references. They supply no task reference matched to an M08 support ray and issue history. Local ETH PLIF has tracer ROI observations. | No qualified task cohort from these sources. Pose labels and PLIF tracer values cannot substitute for target centers and presence. [Physical recording index](../../../docs/research/INDEX.md) · [T52 inventory](../plif-observation-qualification/T52_EVIDENCE_AND_CALIBRATION.md) |

The artifact root, OSMO input/output, and local dataset/result paths were
checked. A read-only Box research-tree listing located historical packages
and geometry qualification archives. This pass did not recover raw PF1,
M11 decision CSVs, or a matched causal task packet. Archived run reports
support their published scope. They do not establish local raw availability.

## Minimum paired experiment

- **Cohort.** Start with one qualified modality-paired recording format
  and the supported 10 m, +2 s contract. Prefer existing real or independently
  generated detector observations. Require independent target presence,
  feasible support and pixel centers from calibrated annotation or a separate
  geometric renderer/reference. Include clear, attenuated, and target-absent
  opportunities with declared eligibility. Freeze episode identities, masks
  and labels before either arm runs. A genuine qualified episode suffices
  for integration; multiple independent episodes are required for an effect
  estimate.
- **Arms.** C0 runs frozen A01 with forecast context disabled. C1 runs the
  same current-evidence path with one frozen candidate-level decision
  override driven by admitted M08 transmission distributions. The smallest
  candidate policy is a conservative retain-or-withhold gate on an existing
  proposal, using a path-matched transmission lower-tail probability.
  Its physical-to-task operating rule must be pinned using separate
  development evidence before holdout use. No new model fitting or change
  to frozen A01 thresholds is assumed. Absent, late or rejected context
  must return exactly C0. Preserve the original task probability as a
  baseline diagnostic and withhold any post-gate calibrated-confidence
  claim until it has independent evidence. A gate of this form can reduce
  false issues at the cost of correct issues and cannot recover a proposal
  A01 withheld.
- **Primary endpoint.** Freeze the paired difference in correct-decision
  rate on the fixed labeled cohort. A feasible target is correct only if
  issued within the existing one-pixel localization rule. A target-absent
  negative is correct only if the arm abstains. Freeze the cohort mix and
  any non-feasible strata before inference. Report correct target issuance,
  negative false support, coverage, selective error and fallback rate as
  separate diagnostics so a change in abstention remains visible.
- **Timing and leakage.** Input sensor bytes, decision timestamps, masks,
  registration, frontends, candidates and model pins must match across
  arms. Seal issue sources and the frozen M08 row, and require exact payload
  receipt before target exposure start in the same clock epoch and reset.
  Bind both spectral paths to the actual target exposure and candidate.
  Open a separate read-only label store only after both decision files
  are sealed. Preserve all scheduled pairs, including fallbacks. Refuse
  a changed path, wrong reset, late receipt and altered payload. A
  labels-only mutation must leave decision bytes identical.
- **Uncertainty.** Keep forecast marginal uncertainty distinct from
  task correctness. Do not multiply RGB/LWIR success probabilities or
  count correlated samples, frames or repeated conditions as independent.
  Compute a paired 95% interval by resampling independent recording
  episodes or scene realizations, retaining all within-episode pairs.
  Preserve spectral and regime limitations and publish disagreement
  counts and both endpoint denominators. Fix the holdout and cluster
  count before evaluation, with no performance claim from one receipt.

## Bounded checks and next action

CPython 3.12.3 ran **11/11** T08 receipt tests and **13/13** offline PHY-28
tests. The checks exercised admission, cutoff, identity, fallback,
spectral distributions and future-label independence on frozen controls.
M07, M08, M09, both M10 packages and M11 package hashes passed, along with
the M11 imported-input pins and M10 protocol hash. All ten available M11
science JSON hashes matched. The separate `fusion_decisions.csv` listed in
the M11 output manifest is absent from this checkout. A source check
confirmed both M10 runtime paths call `propose(pair, model)` and that the
forecast-labeled arms inherit the primary path. System Python has no
NumPy, so the NumPy-dependent historical M09/M10/M11 benchmarks were
not rerun. No scientific benchmark or live acquisition ran.

```sh
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s ore-ms/ore-ms-research/physics-sil/predictive-interface -v
PYTHONDONTWRITEBYTECODE=1 python3 -m unittest discover -s ore-ms/ore-ms-research/offline-phy28 -v
```

There is no paired experiment command yet. The next executable step
after authorization to implement is one offline consumer contract test.
Wrap frozen A01 with an optional T08-admitted, digest-verified context
and exercise a decision-relevant case using the existing authored
receipt controls and a fixed candidate. Check unchanged C0 decisions
when the context is disabled, absent, malformed or late, and a traced
decision branch that changes only with valid context. The fixture
demonstrates software influence. A separately qualified recording and
scoring lock are required before measuring a perceptual benefit.

Traceability follows WP05/V02/V07 (INT-09–INT-12 sensor/path),
WP06/V02/V08/V10 (INT-13–INT-15 and MATH-23 state/forecast/uncertainty),
and WP07/V05/V09/V10 (ML-20–ML-23 and INT-16 candidate decisions).
INT-17 remains OPEN/HOLD and V09/V11 remain INCONCLUSIVE. T47/T34 remain
HOLD, T35 remains closed, T50 remains INCONCLUSIVE, and the T51/T52 PLIF
observation-operator limitations remain. [M11 requirements](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [Scientific status](../../M11_SCIENTIFIC_STATUS.md)
