# Predictive information transfer, T94–T103

The first unsupported transition is listed for each tested chain. A supported
upstream link does not fill an untested or failed downstream link.

| Chain and evidence | Supported links | First unsupported transition |
| --- | --- | --- |
| T94–T95 synthetic modality reliability | T94 qualified separate RGB/LWIR correctness reliability in the declared controlled contrast design. In T95's 192 fresh synthetic histories, M08 dynamics improved burden CRPS 28.9% and RGB/LWIR contrast CRPS 25.0%/23.1% versus persistence. | Better environmental/contrast predictions did not establish incremental calibrated candidate correctness or localization. Both frozen maps failed the T95 calibration gate and Brier differences stayed within ±0.005. The oracle gap describes complementarity, not an operational gain. [T94](../tide-t94/PREDICTIVE_RELIABILITY_EVALUATION.md) · [T95](../tide-t95/INFORMATION_TRANSFER_AND_COMPLEMENTARITY.md) |
| T96–T97 synthetic atmosphere to geometry | Independently constructed references and forecast diagnostics exercised the classical geometric pipeline. T96 reduced burden CRPS 35.9%. The nonperiodic T97 fixture recovered correct matches. | T96 clear and fog-only matches failed the independent 2 px check. T97 restored correspondence support but only 6/8 clear pairs per modality met pose requirements due to signed translation errors. Forecast-to-pose testing stayed gated. [T96](../tide-t96/README.md) · [T97](../tide-t97/README.md) |
| T98–T99 recorded stereo and observation feasibility | Initial T98 access stop is retained. T98-R recovered a 20-frame pilot with 19/19 RGB and 6/19 LWIR adjacent estimates on their own timing populations. T99 verified paths, depths and controlled optical composition numerically. | Stereo geometry alone cannot qualify exposure timing, reference direction/time binding or recorded sensor radiometric transfer. Three jointly admitted stems preclude a joint decision comparison. [T98-R](../tide-t98/EMPIRICAL_VO_BASELINE.md) · [T99](../tide-t99/SEMI_SYNTHETIC_FEASIBILITY.md) |
| T100 supplied-state image information | With true simulated state at issue, both RGB encodings met short/long gradient-information gates in the upper optical scenario. The same pilot provided recorded imagery for controlled image interventions. | Image-information forecast skill did not establish improved geometric estimation. Re-estimation under augmentation is a stress observation, not a forecast-driven pose comparison. [T100](../tide-t100/PREDICTIVE_GEOMETRIC_EVALUATION.md) |
| T101 measurement-conditioned image information | A separate synthetic T90 issue measurement preserved material short/intermediate RGB gains in both encodings and noise arms. Long-horizon materiality remained unresolved; LWIR material improvement was short only. | Transfer from simulated measurement/assumed sensor response to physical optical forecasts remains untested. Retained image gains also cannot establish material pose-information benefit. [T101](../tide-t101/MEASUREMENT_CONDITIONED_EVALUATION.md) |
| T102 image information to pose information | Conditional directional information and normalized SE(3) propagation verified. Across 792 rows, RGB weakest-mode CRPS fell 0.51–2.81% versus G0 and 0.51–1.99% versus G1. | Every RGB comparison missed the 5% forecast criterion. Covariance calibration and pilot pose improvement remained unverified. The frozen top-16 choices were saved; the T102 decision gate withheld scoring. [T102](../tide-t102/PREDICTIVE_INFORMATION_EVALUATION.md) |
| T103 information to prospective choice to PnP | All 792 choices verified. G2 membership changed in 490/576 RGB rows vs G0 and 404/576 vs G1. The same classical solver returned 142/144/139 short RGB estimates in G0/G1/G2. | Changed selection did not establish material realized benefit. Weakest-mode information changed +5.45% vs G0 (95% interval −4.56% to +19.51%) and −4.07% vs G1 (−15.27% to +11.95%). Neither nominal pose superiority nor trajectory performance was established. [T103](../tide-t103/PROSPECTIVE_DECISION_EVALUATION.md) |

## Interpretation and closure

T103 directly observed small changes in full-roster matrices and frequent
changes of selected membership. Intermediate RGB and LWIR had sparse
supported outcomes. In successful short RGB comparisons, smaller fitted
residuals sometimes coexisted with worse nominal rotation discrepancy.
These are observed distinctions between matrix scores, decision identity,
availability and reference discrepancy. Depth weighting, weak greedy
decision margins and track survival are plausible contributors. The
recorded comparisons do not isolate their causal effects.

The 792 rows reuse a single recorded 20-frame pilot under repeated
semi-synthetic atmospheric histories, encodings and noise conditions.
They are not independent physical environments. The recorded T98-R
PnP and the T103 PnP on augmented inputs belong to different evidence
classes. Close this fixed-budget landmark-selection mechanism **at the
evaluated pilot scope**. T103 remains exploratory B, T102 remains B
with its original gate failure, and predictive VO remains an open
research objective.
