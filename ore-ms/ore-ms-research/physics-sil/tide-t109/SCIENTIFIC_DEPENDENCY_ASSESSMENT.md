# Scientific dependency assessment

This assessment adds to the [T104 evidence baseline](../tide-t104/M11_CONSOLIDATED_EVIDENCE_REVIEW.md).
Recorded simulator data, independent numerical references, semi-synthetic
predictions and physical measurements occupy different evidentiary scopes.

| Dependency | Formulation and verified implementation | Numerical and independent evidence | Predictive benefit and boundary |
| --- | --- | --- | --- |
| Physics and mathematics | Spectral radiance, first-hit geometry, optical paths and detector models. | Matched independent numerical references for prescribed controls. Whole-simulator and physical agreement are open. [M11 verification](../../m11/VERIFICATION_REPORT.md) | Physical response, regime validity and metrology remain open. |
| Stochastic environmental modeling | Exact OU controls and spectral/spatial conditional structure. | Bounded numerical agreement and independent TIDE development evidence, with stationarity and transfer failures retained. [T84 synthesis](../tide-t84/README.md) | Independent physical dynamics and regime generalization remain unverified. |
| Measurement-conditioned forecasting | Range-constrained burden recovery and encoded synthetic likelihood conditioning of M08. | T90 direct bank comparison and synthetic controls support conditional implementation. Independent physical forecasts are absent. [T90](../tide-t90/README.md) · [M08 acceptance](../../m08/ACCEPTANCE_REPORT.md) | Matched forecast gains coexist with wrong-air and future-only limitations. |
| Optical observation prediction | T87 path operator, declared L1 encoding and spatially varying slant-path augmentation. | T100/T101 recorded-image interventions with synthetic atmosphere and issue measurement. No independent physical response binding. [T104 transfer synthesis](../tide-t104/PREDICTIVE_INFORMATION_TRANSFER_SYNTHESIS.md) | Material RGB gradient prediction at selected horizons; this endpoint cannot establish correspondence survival. |
| Geometric observation support | Clean calibrated geometry, patch-to-pose information and realized RGB-D factors. | T105 recorded simulator ray checks; T98-R bounded empirical stereo geometry with nominal clocks and references; T108 support audit. [T105–T108 closure](T105_T108_CLOSURE.md) | No qualified action-specific support prediction, rank or failure calibration. |
| Perception and estimation decisions | Synthetic fusion, budgeted selection, RGB-D graph and Schur marginalization. | T95 failed reliability transfer; T103 changed selections without material benefit; T106 verified graph and repeated historical factors. [T103](../tide-t103/PROSPECTIVE_DECISION_EVALUATION.md) · [T106](../tide-t106/TRAJECTORY_ESTIMATION_EVALUATION.md) | No material prospective selection or retention benefit. Earlier fixture-specific recovery retains its narrow scope. |
| Navigation decisions | Causal route/tick split, fixed stride actions and exact shared checkpoint scoring. | T107 simulated paired replay and T108 analytical dominance across the quality domain. Independent action-conditioned outcome data are absent. [T108 sensitivity](../tide-t108/DECISION_SENSITIVITY_DERIVATION.md) | No incremental mission benefit. Live navigation, dynamics and physical transfer remain unqualified. |

## Missing action-conditioned support relationship

A defensible prospective claim needs a conditional distribution or
conservative bound for **future admitted correspondence support,
conditioning and availability**, indexed by action and horizon.
The evidence must bind causal issue information, action and actual
future pose/visibility to the same exposure, independently measured
atmospheric path and calibrated sensor response. Current recorded
images cover realized actions under one route rather than comparable
action alternatives at matched episodes. The atmospheric proxy is
upstream of correspondence survival and qualified pose information.

Minimum independent evidence consists of matched feasible action
alternatives at the same issue state with logged assignment and
causal availability, surveyed metric camera geometry and time-bound
exposure and pose reference, characterized radiometry and independent
path/atmosphere measurements, and realized match, inlier, conditioning,
failure and pose records under the same frozen estimator. Include
clear controls, all unsupported or missing observations, independent
episodes and a locked scoring population. Any bound would need
validation on held-out alternatives with denominator and timing audits.
This specifies the evidence gap. It changes no estimator threshold and
introduces no fitted failure probability.
