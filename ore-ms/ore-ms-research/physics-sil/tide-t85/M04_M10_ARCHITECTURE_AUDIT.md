# Implemented M04–M11 data flow

Solid arrows describe implemented paths in their named fixture scope.
Dotted arrows mark an optional prototype or a missing physical transfer.

```mermaid
flowchart LR
  A["M04 camera ray and opaque first hit"] --> C["M06 first-hit spectrum, RGB/LWIR code pair"]
  B["M05 stochastic latent field and optical coefficients"] --> C
  C --> D["M07 admitted code likelihood on effective burden"]
  D --> E["M08 fixed-ray forecast marginals"]
  E -->|Teacher during training| F["M09 learned environmental forecast"]
  C -.->|Synthetic detector-domain correspondence| G["PF1 current code planes and validity masks"]
  G --> H["B01/B02 current center proposals"]
  H --> I["M10 A01 reliability, fusion and issue/abstain"]
  E -.->|Replay envelope with trusted bindings| J["T08 admission and optional T54 test veto"]
  I -.->|Already-issued decision| J
  J -.->|Missing calibrated transmission-to-task relationship| K["Independent task evaluation"]
```

PF1 is a dedicated synthetic image corpus with its own generation and
scorer custody. The dotted correspondence does not imply that the frozen
M06 dataset is the PF1 input or that M09 probabilities are fed to A01.

| Stage | Actual source boundary | Verification and limits |
| --- | --- | --- |
| M04 geometric occlusion | `Camera.ray` normalizes a pinhole ray. `intersect` accepts positive in-bounds intersections of world-aligned rectangles. `hits` returns separate target-only and nearest eligible ranges, using foreground-first depth ties. `run_case` separates target support, first-hit visibility and axial depth. [Geometry](../../m04/geometry.py) · [Rendering loop](../../m04/experiment.py) | M04 V02–V07 cover depth order, label/range invariance and first-hit radiometry. Zero geometry-label/mask mismatches over 5,610 rays. Declared opaque planar surfaces, sampled rays and fixed numeric tolerances. [M04 requirements](../../m04/REQUIREMENTS_TRACEABILITY.csv) · [Verification](../../m04/VERIFICATION_REPORT.md) |
| M05 environmental evolution | `transition`, `advance`, `Field.basis`, `physical_sample` implement exact declared OU updates, longitudinal advection, logistic burden, separate bounded air temperature and prescribed optical coefficients. [Source](../../m05/environment.py) | M05 V01–V06 check moments, evolution, transport and bounds. Physical scalar-to-optical calibration remains open. [Requirements](../../m05/REQUIREMENTS_TRACEABILITY.csv) · [Verification](../../m05/VERIFICATION_REPORT.md) |
| M06 shared synthetic observations | `Dataset.capture` calls M04 `hits`, terminates at first-hit slant range, writes surface/path truth, and generates codes through `segments`, `radiance` and `detect`. Both modalities share the same pinhole, pixel ray, and synthetic time key. [Capture](../../m06/experiment.py) · [Adapters](../../m06/adapters.py) | M06 V01–V08 verify parity, path convergence, opaque foreground replacement, crossover and dataset integrity. Shared coordinates and timestamps are fixture design assumptions for the sensor pair. [Requirements](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [Verification](../../m06/VERIFICATION_REPORT.md) |
| M07 issue likelihood | `forward.bands` uses an effective uniform segment, configured material, range and air. `observation` filters association, constraints, flat channels, missing/invalid/rail codes and thermal nuisance availability. `estimate` evaluates a bounded grid and information/mismatch guards. [Forward](../../m07/forward.py) · [Estimator](../../m07/estimate.py) | M07 matched 95% burden coverage is 94.92%, 96.48%, 94.53% in the declared modes. Wrong-air undercoverage and complete-occlusion/thermal-crossover information loss remain material. The likelihood conditions on shared burden and supplied nuisance settings, with a diagonal channel-error approximation. [Requirements](../../m07/REQUIREMENTS_TRACEABILITY.csv) · [Verification](../../m07/VERIFICATION_REPORT.md) · [Observability](../../m07/OBSERVABILITY.md) |
| M08 environment forecasting | `dynamics.burden` averages nonlinear midpoint values. `predict.bank`, `log_likelihood`, `weights`, `forecast` propagate and reweight coherent paths, returning compressed marginal burden. `targets` maps to two fixed-wavelength direct transmissions. [Dynamics](../../m08/dynamics.py) · [Policy](../../m08/predict.py) | Frozen fixed-ray benchmark with path and nuisance assumptions. It predicts neither geometry nor a detector outcome. [Requirements](../../m08/REQUIREMENTS_TRACEABILITY.csv) · [Verification](../../m08/VERIFICATION_REPORT.md) |
| M09 environmental learning | `prepare.py` supplies training-only teacher moments. `infer.issue` takes codes and validity features, emits per-horizon location/scale and input novelty. Physics-coupled head shares the burden-to-transmission map. Status and flags depend on guard/availability. [Preparation](../../m09/prepare.py) · [Inference](../../m09/infer.py) · [Mapping](../../m09/common.py) | Environmental forecast surrogate. Matched synthetic coverage and replay verified, shifted coverage and blind dynamics novelty unqualified. No task-confidence output or runtime M10 relay. [Requirements](../../m09/REQUIREMENTS_TRACEABILITY.csv) · [Verification](../../m09/VERIFICATION_REPORT.md) |
| M10 current task | `predict_frame` forms B01/B02 current-code contrast-component centers. `features`, `propose`, `qualified`, and isolated `issue` join masks/metadata, select/fuse centers and issue or abstain. [Proposals](../../m10/preflight/baseline.py) · [Policy](../../m10/experiment/model.py) · [Isolation](../../m10/experiment/isolate.py) | A01 is task-calibrated on the synthetic PF1 development split. A01 − B03 correct per feasible +5.49 points (paired 95% interval +5.31 to +5.68), with no forecast input. All 512 tested distractor opportunities issued, despite rejection in the easier absent and fully hidden controls. [M10 requirements](../../m10/readiness/M10_EXPERIMENT_REQUIREMENTS.md) · [Results](../../m10/experiment/RESULTS.md) |
| M11 integration | T08 validates bounded causal and semantic bindings. T54 optionally wraps one existing A01 decision. Sensor admission before A01 remains required. [T08](../predictive-interface/contract.py) · [T54](../../m10/forecast-consumer/consume.py) · [M11 traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv) | The task-level bridge has a software veto fixture and no qualified physical efficacy result. INT-17 remains open/hold. V09/V11 remain inconclusive in this integration scope. [M11 status](../../M11_SCIENTIFIC_STATUS.md) |

## Integration sequence and retained findings

- **T53** traced M08/M09 products and the absence of a qualified runtime
  input. E05 and E06 each admitted zero of 6,912 PF1 opportunities. PF1
  lacks the eligible issue pair and independent path/arrival join.
  [T53](../fusion-propagation/T53_INTEGRATION_READINESS.md)
- **T54** passed all 25 contract cases. One authored forecast withheld an
  existing A01 proposal. The genuine frozen M08 replay remained synthetic
  and retained that decision. [T54 controls](../../m10/forecast-consumer/evidence/controls.json)
- **T55–T56** retained incomplete physical evidence. T55 found zero
  qualifying joined task opportunities among inspected records. T56
  recovered original RGB/LWIR samples, native timestamp lists and published
  calibration. The record does not bind exposure semantics and an independent
  target/absence label to an A01 opportunity. [T55](../fusion-propagation/T55_COHORT_QUALIFICATION.md) · [T56](../fusion-propagation/T56_SMOKEROOM_EPISODE_RECOVERY.md)
- **T57–T58** froze a staged acquisition and parity design and verified
  Isaac target-present and target-absent geometry against independent USD
  projection. T58's RGB RGBA, axial depth and instance ID shared a renderer
  reference. The sensor-only check refused LWIR, registration and detector
  transfer, before A01/T54. [T57](../fusion-propagation/t57-design/README.md) · [T58 independent verification](../target-scene-validation/evidence/verification.json)
- **T79–T84** add controlled covariance, spectral sampling, C00 frozen
  equivalence and illustrative parameter marginalization. Those verified
  products remain latent or synthetic environmental quantities. The
  T08 v1 payload covers fixed-parameter conditionals and has no qualified
  T83 parameter-mixture admission. [T84 disposition](../tide-t84/MODEL_DISPOSITION.md)
