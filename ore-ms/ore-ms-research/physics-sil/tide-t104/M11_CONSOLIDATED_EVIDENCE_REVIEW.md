# M11 consolidated scientific evidence review

**T104 disposition B.** Substantial mathematical, software and controlled
scientific objectives are supported. M11-R1 retains the Director's conditional
acceptance for its submitted scope. Full M11 acceptance and physical
qualification remain unresolved. T104 is an evidence review of baseline
`0210107b9a40e5a775ff8a83a528645061339825`. It adds no experimental evidence.
[Original mandate](../../RESEARCH_ROADMAP_MANDATE.md) · [Director dispositions](../../18_RESEARCH_ROADMAP.md#m11-r1-director-conditional-acceptance)

| Scientific domain | Supported scope and decisive limit |
| --- | --- |
| 1. Deterministic atmospheric and optical physics | Verified visible slab transfer, Planck integration, thermal emissivity/reflection, atmospheric emission and numerical detector laws. The independent comparisons share constitutive assumptions. Multiple scattering, detector response and physical spectral coefficients still require qualification. [RGB and LWIR verification](../../m11/VERIFICATION_REPORT.md) |
| 2. Solid occlusion and geometric observation | Independent planar ray, first-hit and registration fixtures verified supported geometry, including prescribed motion and foreground replacement. Pixel-center support leaves partial-pixel, nonplanar and real-rig effects outside the verified scope. [Geometry comparison](../../m11/GEOMETRY_COMPARISON.md) |
| 3. Stochastic dynamics | Exact OU moments, prescribed switching, one-dimensional transport and spectral covariance verified. A band-dependent relaxation candidate and joint parameter/state formulation were exercised; the latter missed its forecast materiality rule. Physical weather dynamics and nuisance identifiability remain open. [T79](../tide-t79/README.md) · [T83](../tide-t83/README.md) · [T84 disposition](../tide-t84/README.md) |
| 4. Independent turbulence and passive scalar | Independent numerical fields support mismatches to a single relaxation rate in specific development histories. T71 failed stationarity; its T73–T74 diagnostics do not qualify independent forecast validation. T69 failed and T78 stopped after a verified prefix without an eligible scientific tier. No physical atmosphere was measured. [T71](../tide-t71/README.md) · [T74](../tide-t74/README.md) · [T78](../tide-t78/OUTCOME.md) |
| 5. Atmospheric state inference | M07 recovered range-constrained effective burden under matched synthetic assumptions. T90 verified a separate T87-native encoded likelihood against direct bank weighting. Joint unknown range/extinction, latent drivers, physical likelihood and calibration under mismatch remain open. [M07](../../m07/ACCEPTANCE_REPORT.md) · [T90](../tide-t90/README.md) |
| 6. Probabilistic forecasting | M08 demonstrated issue-only bounded marginals and proper-score comparisons under matched inputs. Wrong-air and future-only shifts exposed coverage and guard limits. Model-state or synthetic sensor conditioning supplies no physical forecast validation. [M08](../../m08/ACCEPTANCE_REPORT.md) · [M11 discrepancies](../../m11/DISCREPANCY_REGISTER.md) |
| 7. Physics-informed learning | M09 supplied frozen data-driven and physics-loss comparisons against unchanged M08 with bounded outputs, footprint and shift diagnostics. Unseen mechanism/nuisance robustness remains open. The frozen checkpoint abstained on the T87 domain and has no spatial candidate output. [M09](../../m09/ACCEPTANCE_REPORT.md) · [T91](../tide-t91/README.md) |
| 8. Multispectral perception and reliability | M10's fixture-specific adaptive recovery and T54's optional forecast hook establish distinct scopes. Aggregate transfer and false support remain unresolved. T94 synthetic modality reliability qualified in its original design; T95 failed calibration on a new synthetic cohort despite better environmental scores. [M10 results](../../m10/experiment/RESULTS.md) · [T54 contract](../../m10/forecast-consumer/README.md) · [T94–T95](PREDICTIVE_INFORMATION_TRANSFER_SYNTHESIS.md) |
| 9. Numerical and simulation verification | Independent references agree on matched numerical subsets. Source readiness, deterministic CPU outputs and bounded live transport/writer evidence are retained. R4 exact cadence failed; its sealed geometry receipt was gated. Whole-simulator agreement, full throughput/replay and organizational assurance remain open. [M11 verification](../../m11/VERIFICATION_REPORT.md) · [R4](../../18_RESEARCH_ROADMAP.md#m11-phase-iv-r4-int-17-decision-for-the-program-director) |
| 10. Recorded multispectral geometry | Verified archive, stereo depth and short classical PnP on the MS² pilot. Recorded modality populations differ and pose labels remain nominal. Exposure synchronization, metric reference provenance and radiometric transfer are unresolved. [T98-R](../tide-t98/EMPIRICAL_VO_BASELINE.md) · [T99](../tide-t99/README.md) |
| 11. Predictive image information | T100 supplied-state and T101 simulated-measurement conditioning improved selected RGB image-gradient forecast scores under controlled augmentation. Horizon, encoding, noise and support bounds apply. Physical optical field and detector transfer were assumed. [T100](../tide-t100/PREDICTIVE_GEOMETRIC_EVALUATION.md) · [T101](../tide-t101/MEASUREMENT_CONDITIONED_EVALUATION.md) |
| 12. Predictive pose information | T102 verified directional patch information and normalized pose propagation under conditional assumptions. RGB predictive CRPS changes stayed below 5%. Local information and future track availability do not supply empirically calibrated covariance. [T102](../tide-t102/PREDICTIVE_INFORMATION_EVALUATION.md) |
| 13. Prospective geometric decisions | T103 reused frozen subsets; membership changed, material realized benefit remained unresolved, and RGB PnP returns fell slightly. Short nominal pose comparisons do not establish trajectory or learned-VO improvement. The particular pilot mechanism is closed. [T103](../tide-t103/PROSPECTIVE_DECISION_EVALUATION.md) |

## Contribution assessment

- **Mathematics.** Defensible contributions include a common formulation of
  spectral transport, first-hit geometry and conditional stochastic inference,
  plus explicit separation of directional information, covariance, rank and
  normalized SE(3) observability. These are derivations and integrations
  within the project. Priority or algorithmic novelty is unassessed.
- **Computation and software.** The program delivered frozen executable
  optical, geometric and probabilistic baselines, independent numerical
  comparisons, replay receipts and causal issue/label boundaries. Bounded
  adapters demonstrate interface behavior. Complete simulator and deployment
  qualification require further evidence.
- **Positive findings.** Matched numerical agreement, conditional synthetic
  burden/forecast skill, fixture-specific fusion recovery, recorded adjacent
  metric PnP, and controlled RGB image-information gains are publishable when
  stated with their populations and comparators.
- **Negative and inconclusive findings.** The evidence retains calibration
  and shift failures, a failed independent stationarity screen, cadence
  failure, synthetic correspondence gate misses, sub-material pose-information
  gains and no demonstrated material decision benefit. Physical timescales,
  independently characterized atmospheric/sensor response, transferable
  correctness calibration and actual VO benefit remain open.

**Original objectives.** Predictive multispectral perception is supported
**in part** at physics, software, synthetic and semi-synthetic forecast
levels. The VO objective is supported **in part** at bounded recorded
two-view estimation and analytic measurement-information levels. Predictive
pose superiority, trajectory VO, physically validated adaptive fusion and
world-model deployment remain unestablished. [Claims and evidence classes](SCIENTIFIC_CLAIMS_REGISTER.md)

**Decisions.** Research contributions are established in the bounded scopes
above. Full M11 acceptance remains open, including AC02, AC05, AC10, AC17,
AC19, AC21 and the affected INT-17 gate. M12 has an offline design with
a no-qualified-candidate finding and physical execution deferred. M13
remains pending. [Requirements reconciliation](REQUIREMENTS_TRACEABILITY_MATRIX.md) · [Convergence decision](RESEARCH_CONVERGENCE_DECISION.md)
