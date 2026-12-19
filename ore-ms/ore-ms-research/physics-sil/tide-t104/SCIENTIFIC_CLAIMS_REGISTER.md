# Scientific claims register

Evidence classes describe the basis of each claim. Independent numerical
evidence uses separate references or solver fields within declared assumptions.
It does not certify organizational independence (AC01). A semi-synthetic
image study applies modeled effects to recorded content. Physical experimental
validation needs independently measured conditions, sensor response, timing
and reference quantities appropriate to the claim.

| Claim | Evidence class and disposition | Boundary and source |
| --- | --- | --- |
| Deterministic radiance and visibility equations have correct stated limiting behavior | Analytical derivation and numerical verification, supported | Prescribed slab, opaque surfaces and first-hit model. [Foundations](../../04_MATHEMATICAL_FOUNDATIONS.md) |
| Matched optical bands, geometric controls, and OU transitions agree with qualified references | Independent numerical evidence, supported on matched subsets | Shared assumptions limit model-form validity. [Verification](../../m11/VERIFICATION_REPORT.md) |
| Spectral OU propagation and conditional covariance are executable and consistent | Analytical derivation and numerical verification, supported | Parameter-aware forecast materiality did not pass T83. [T79](../tide-t79/README.md) · [T83](../tide-t83/README.md) |
| Band-dependent relaxation is plausible for passive-scalar transfer | Independent numerical evidence, development support only | Single-history structure and stationarity failures prevent independent transfer qualification. [T73](../tide-t73/README.md) · [T74](../tide-t74/README.md) |
| Range-constrained effective burden and matched M08 forecast distributions are recoverable | Synthetic controlled evaluation and independent numerical evidence, supported in tested domains | Joint range/extinction, unseen shifts and physical calibrated inference remain open. [M11 WP06](../../m11/VERIFICATION_REPORT.md) |
| Learned physics-informed forecast is robust to unseen mechanisms | Synthetic controlled evaluation, unresolved | Matched comparison executed; wrong-air/future-only and sensor-domain limits remain. [M09 scope](../../m09/ACCEPTANCE_REPORT.md) · [T91](../tide-t91/README.md) |
| Current-evidence fusion can improve supported target localization in the fixed M10 corpus | Synthetic controlled evaluation, supported in the original design | Fixed hidden offset drove most gains; broad transfer and false-support gates remain. [M10 acceptance](../../m10/experiment/ACCEPTANCE_REPORT.md) |
| Better optical forecasts improve calibrated candidate reliability/localization | Synthetic controlled evaluation, unsupported by T94–T95 comparison | New synthetic histories improve optical scores while calibration fails and Brier changes stay small. [T95](../tide-t95/README.md) |
| Native timing and sealed geometry can drive live M08 at the exact R4 cadence | Numerical and live simulator verification, failed cadence and gated receipt | Single-bracket writer binding passed. Full live paired receipt and throughput remain open. [R4 disposition](../../18_RESEARCH_ROADMAP.md#m11-phase-iv-r4-int-17-decision-for-the-program-director) |
| Original MS² frames support bounded metric two-view estimates | Recorded empirical geometric evidence, supported | Different per-modality cohorts, supplied calibration, nominal reference, no verified physical environment labels. [T98-R](../tide-t98/EMPIRICAL_VO_BASELINE.md) |
| M08 can improve forecasts of directional image proxies under augmentation | Semi-synthetic image-domain evaluation, supported for specified conditions | T100/T101 used simulated atmosphere and the T101 measurement was simulated. Material RGB claims primarily concern gradient energy. [T100](../tide-t100/PREDICTIVE_GEOMETRIC_EVALUATION.md) · [T101](../tide-t101/MEASUREMENT_CONDITIONED_EVALUATION.md) |
| Patch information propagates to normalized pose information | Analytical derivation and numerical verification, supported | Local assumptions, correspondence correctness and empirical covariance remain distinct. [T102 derivation](../tide-t102/GEOMETRIC_INFORMATION_DERIVATION.md) |
| Small aggregate predictive gains materially improve prospective landmark decisions and actual pose | Semi-synthetic image-domain evaluation, material benefit unresolved | T103 shows changed sets and short RGB PnP, with mixed utility and nominal pose results. The pilot mechanism is closed. [T103](../tide-t103/PROSPECTIVE_DECISION_EVALUATION.md) |
| Physical forecast and sensor transfer support predictive fusion or VO deployment | Physical experimental validation, open | No qualified physical outcome in this review establishes these claims; the named bench and metrology remain pending. [M12 readiness](../../M12_BENCH_READINESS_R1.md) |

The [information-transfer synthesis](PREDICTIVE_INFORMATION_TRANSFER_SYNTHESIS.md)
records the first unsupported links. The [requirements matrix](REQUIREMENTS_TRACEABILITY_MATRIX.md)
retains the governing acceptance boundaries.
