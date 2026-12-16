# Capability and gap matrix

Verification below is scoped to the cited fixtures. Evidence for one
row does not qualify neighboring layers.

| Capability | Classification | Evidence or gap |
| --- | --- | --- |
| Pinhole ray, nearest opaque planar hit, target support, slant and axial ranges | Implemented and verified | [M04 geometry](../../m04/geometry.py) · [V02–V07](../../m04/VERIFICATION_REPORT.md) |
| Coupled first-hit heterogeneous midpoint path and foreground replacement | Implemented and verified | [M06 capture](../../m06/experiment.py) · [V01–V05](../../m06/VERIFICATION_REPORT.md) |
| Subpixel boundary mixing, arbitrary materials and general scene radiometry | Missing in the frozen coupled operator | T58 supplies independent geometry on two static scenes. General calibrated radiometry and dual-camera path support remain outside that check. [T58](../target-scene-validation/README.md) |
| RGB in-scatter, spectral extinction, thermal emission/reflection and detector response | Assumed or heuristically approximated for physical use | Lambertian, prescribed illumination/source, wavelength maps and absorbing slabs with independent synthetic noise. Numerical transfer verified under the reduced model. [M06](../../m06/SCIENTIFIC_MODEL.md) |
| Physical RGB/LWIR radiometric response, registration, timing and shared-error covariance | Blocked by empirical calibration or validation | T56 sources partial. T58 sensor gate refused. Co-indexing in M06/PF1 supplies synthetic alignment only. [T56](../fusion-propagation/T56_SMOKEROOM_EPISODE_RECOVERY.md) · [T58](../target-scene-validation/README.md) |
| M07 effective burden posterior and M08 fixed-ray marginals | Implemented and verified | Matched synthetic scope. M07 nuisance, association and channel guards matter under mismatch. [M07](../../m07/VERIFICATION_REPORT.md) · [M08](../../m08/VERIFICATION_REPORT.md) |
| T79–T83 spectral transition, joint path covariance and parameter-aware forecasting | Implemented and verified | Research capability on signed latent or synthetic transformed burden. Parameter effects remain unresolved at materiality scope. [T84](../tide-t84/FORECASTING_CAPABILITY_MATRIX.md) |
| Learned M09 environmental uncertainty and novelty transfer | Implemented but incompletely verified for shifted or physical populations | Matched replay and controls with wrong-air undercoverage and a blind dynamics novelty limitation. No M10 task bridge. [M09 robustness](../../m09/ROBUSTNESS.md) |
| A01 current-evidence modality scores, weighted center, binned confidence and rejection | Implemented and verified | Frozen PF1 synthetic task. Dependence estimate and coordinate weighting are fixture-calibrated heuristics. [M10](../../m10/experiment/VERIFICATION_REPORT.md) |
| Causal forecast receipt validator and optional post-decision gate | Implemented and verified | T08/T54 authored controls and M08 synthetic replay. Exact pass-through exercised. [T54](../../m10/forecast-consumer/README.md) |
| Actual exposure/path/candidate custody, detector-domain mapping and same-realization wrapper | Implemented but incompletely verified overall | Existing pieces prove schema, offline join and fixture replay. Physical producer and end-to-end admission are missing. [T53](../fusion-propagation/T53_INTEGRATION_READINESS.md) · [T57](../fusion-propagation/t57-design/README.md) |
| Forecast-dependent calibrated task risk under qualified geometry and nuisance | Mathematically specified but unimplemented at the T85 design scope | Minimum conditional relationship and fallback proposed. Independent calibration data have priority over adding model complexity. [T85 interface](FORECAST_FUSION_INTERFACE.md) |
| Forecast-updated modality reliability, fusion weights or navigation output | Missing | Frozen A01 uses current observations. T54 only withholds. [T54 source](../../m10/forecast-consumer/consume.py) |
| Independent forecast benefit for RGB–thermal task | Blocked by empirical calibration or validation | No joined admitted physical evaluation population or calibrated task probability. [T55](../fusion-propagation/T55_COHORT_QUALIFICATION.md) · [Evaluation design](CALIBRATED_EVALUATION_DESIGN.md) |

**Gap class E.** The remaining gap combines calibration, a trusted physical
interface and an independent evaluation population. A task-risk
relationship is needed at the boundary. Basic observation and decision
mathematics already supply a defensible form, so an additional turbulence
closure or generic fusion model is not the first dependency.
