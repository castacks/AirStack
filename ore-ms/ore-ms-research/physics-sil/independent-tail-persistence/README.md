# M11-SIL-T47 independent stochastic world-model validation design

8 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11 ·
predecessor `22783f81e` · branch `ore-ms-orb-development`.

**DATA REQUIRED — SPECIFIC VALIDATION GAP.** The frozen Gaussian world
model predicts symmetric persistence of high and low excursions at a fixed
point. The selected test measures whether this symmetry transfers to a
neutral, elevated D12 tracer plume. It needs six fresh, matched, independently
evolved source-on probe histories. The inspected archive supplies a D12
history for design context and zero unexposed qualifying histories for this
test. No new reference values were acquired or scored. [Preregistered protocol](PROTOCOL.md)

## Independent-evidence inventory

| Evidence | Realization and observation support | Admissible use |
|---|---|---|
| **Sigma2 PALM D6**, `higres_fnl_6mm` | Neutral, pressure-driven rough-wall half-channel, steady 6.25 mm elevated source. Source-height native scalar slices, with metre axes and simulation seconds. Five consecutive sections `.04–.08` at about 123–273 s with ordinary native joins. The 16 T29 members and their cells/frames are subsamples of one history. | Scoped near/far spatial discrepancy and fixed-world temporal limits. T31 found zero additional geometry-matched, independently forced D6 histories. [T28 qualification](../passive-scalar-qualification/README.md) · [T29 analysis](../les-stochastic-discrepancy/README.md) · [T31 provenance](../palm-replication-qualification/README.md) |
| **Sigma2 PALM D12**, `higres_fnl_12mm` | Same neutral flow class with a 12.5 mm source at the D6 elevation. T33 verified original scalar and staggered velocity ranges. T34 development and holdout are time windows from one D12 history. T35 reused its development window. Distinct source geometry does not establish independent turbulence or another atmospheric stratification regime. | Independent-of-ORE-MS within-history evidence. Prior data establish the endpoint's design context. T46 replayed three archived revisions through Isaac and added no independently evolved histories. [T33 provenance](../atmospheric-flow-evidence/README.md#measured-d12-inspection) · [T34 design and holdout](../d12-width-forecast/README.md) · [T46 transport](../palm-replay-live/T46_SINGLE_GPU_REPLAY.md) |
| **Other PALM and laboratory evidence** | PALM includes alternative source heights/diameters, convergence grids and ancillary averages. They vary geometry or resolution or lack matched realization lineage. Published tunnel moments and intermittency motivate the question, with no admissible matched raw record in the repository. RED:VAPOR is physical PID voltage from another tunnel setup. The verified fixed probe is sampled near 101 ms and raster products are sequential. TURB-Smoke access and member provenance remain blocked. | Regime and instrument context. None supplies six D12-matched scalar histories at 25 ms, calibrated optical targets, or independent RGB/LWIR labels. [T31 inventory](../palm-replication-qualification/README.md) · [T33 candidate comparison](../atmospheric-flow-evidence/README.md#archive-comparison-and-verified-access) · [T27 access result](../turb-smoke-qualification/README.md) |

The PALM scalar is stored as `s_yz`, labeled kg/m³ in the inspected file
header. The file scaling is unqualified for absolute concentration and band
extinction. The LES is independent of the ORE-MS model, with a different
solver and forcing. Its turbulent field reflects filtering, advection
numerics and subgrid mixing. The reference supports a structural LES test
at the retained support. Laboratory or field agreement requires measurements
with a documented observation operator. [Cassiani et al., §2, §4.5 and Appendix C](https://www.cambridge.org/core/journals/journal-of-fluid-mechanics/article/dynamics-of-concentration-fluctuations-within-passive-scalar-plumes-in-a-turbulent-neutral-boundary-layer/97A549E39AD0A9EC711296DBBF7B2E4B)

## Claim-by-claim validation gap

| Frozen requirement and observable | Established | Independent reference, comparison support and remaining gap |
|---|---|---|
| **M05-R01/R03, M08-R01** · Conditional OU innovations, persistence and integration | T05 independent equations and independent RNGs verify the *prescribed* Gaussian model, exact step composition, moments and known-state coverage. Forcing switches and long-run numerical stress are synthetic. | At actual lags in seconds, Eulerian PALM Pearson correlation is dimensionless. Frozen latent prediction is `exp(-abs(lag)/tau) K(h-u*lag)`, with `h` and `u*lag` in metres. T29 50 ms contrast is inconclusive. T35 showed far D12 fixed-world support at 12.5/25 ms. Co-moving `tau` requires simultaneous scalar and velocity along independently resolved transport paths with aligned time and controlled trajectory error. An Eulerian crossing cannot identify it. |
| **M05-R02/R06** · Spatial covariance, homogeneous correlation, realization handling | The periodic 64 m kernel, prescribed transport and independently seeded model realizations passed synthetic checks. | Native simultaneous scalar pairs at locked separations have covariance in header units squared (nominal kg²/m⁶) and unitless correlation. The frozen equal-time `K(h)` is a prediction on the longitudinal transect. The crosswind cases test its homogeneity assumption as a surrogate and leave a calibrated crosswind kernel unqualified. T29 found D6 near-minus-far normalized correlation `−0.9370` at 6.25 mm. T34's width proxy improved contrast error by 0.21990 within D12 but underpredicted its magnitude. A comparable independent realization ensemble, matched filter/support and absolute calibration are needed for transfer or absolute covariance. |
| **M05-R01/R04/R08** · Variance, intermittency, drift and physical forcing | The stationary Gaussian latent has dimensionless point variance `sigma²`. Bounded logistic burden is dimensionless and heat is in K. Nonstationary means come from prescribed forcing and synthetic controls. | At a fixed native cell, reference variance is in stored scalar units squared. Rank-tail persistence is a probability difference in percentage points. T29's half-window drift is descriptive. T47 tests the model's exact rank-tail symmetry at 25 ms. Absolute burden variance, temperature co-variation, switch behavior and sensor faults require physical calibration and logged external forcing. |
| **M05-R05, M06-R01–R07** · Shared geometry, band-specific transfer, paired statistics and provenance | Matched numerical ray/timebase and synthetic RGB/LWIR transfer, split isolation and covariation passed in scope. Detector noises are separate conditional terms, with shared environmental variation by construction. T10–T25 clock, render-product and geometry evidence concerns acquisition and timing. T26 found no qualified independently evolved Isaac scalar with a calibrated burden mapping. | Independent co-timed calibrated direct-beam/incident radiance by band (same units, ratio dimensionless), path length in m and spectral extinction in m⁻¹ on a surveyed common ray. LES concentration, even with T46 transport, supplies neither these measurements nor the wavelength-specific forward operator. AC02/AC15 retain scope. |
| **M07-R01–R04** · Constrained optical-burden recovery and interval coverage | Scoped inverse identifiability, Fisher/Jacobian checks, matched synthetic recovery and modality comparison. Range and extinction can remain confounded. | Simultaneous observations on independently known range and declared reference rays with independently measured extinction. Use dimensionless burden error and interval coverage in percent, conditioned on range, source level and thermal nuisance state. PALM has no such observation or ground truth. AC10/AC17 remain open. |
| **M07-R05–R07, M08-R02/R07** · Framewise replay, conditional full state, issuance before targets | Verified scoped replay and split guards. The M07 scalar estimate alone is insufficient for the future M08 path. T08–T10 concern causal interface/receipt evidence and synthetic projections. T07 preserves the separation from the frozen fusion path. | Issue-time observations, geometry and nuisance data with independently clocked labels, path support and source/realization IDs. Sequential hidden-driver estimation and authentic labeled admission do not follow from a PALM stage readback. |
| **M08-R03–R06** · Horizon calibration, conditioned error and coverage | Matched synthetic proper scores, interval coverage and baselines. T06 measured conditional bias under synthetic persistence mismatch. T30 used synthetic optical-path sensitivity to show one consequence of changing spatial covariance. T32 covariance mismatch worsened coverage calibration and eroded skill relative to climatology even when absolute CRPS fell. | At each frozen issue/horizon on the declared 10 m ray, compare dimensionless burden and 550 nm/11 µm transmission against independent co-timed ray-integral targets. Report CRPS and signed error in target units and coverage in percent by prespecified location, horizon and regime, with realization-level uncertainty. T34's +50 ms result was inconclusive and T35 closed its short-lag width-forecast route. Those scores were for a local scalar proxy. Independent optical forecasts and AC19 remain open. |

[M05 requirements](../../m05/REQUIREMENTS_TRACEABILITY.csv) · [M06 requirements](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [M07 requirements](../../m07/REQUIREMENTS_TRACEABILITY.csv) · [M08 requirements](../../m08/REQUIREMENTS_TRACEABILITY.csv) · [Acceptance register](../../ACCEPTANCE_CONDITIONS_REGISTER.md) · [T05](../stochastic/README.md) · [T06](../forecast-mismatch/README.md) · [T07](../fusion-propagation/README.md) · [T08](../predictive-interface/README.md) · [T09](../receipt-replay/README.md) · [T25 reconciliation](../../M11_SCIENTIFIC_STATUS.md) · [T26](../stochastic-qualification/README.md) · [T30](../spatial-nonhomogeneity/README.md) · [T32](../spatial-covariance-forecast/README.md) · [T35](../d12-temporal-information/README.md)

## Execution decision and traceability

Protocol SHA-256 is `521aaac3b1f289267d93938ae223b827b128f6d597260d15f5039e93411f1446`.

Seek a compact native-time point export from existing, independently
initialized or forced D12-equivalent histories, with the original run
ledger. The gate calls for one scalar probe per run, 600 s of valid
steady-source observation, and six eligible runs. T47 ranks archival
acquisition first. Generating new LES histories or acquiring laboratory
measurements requires separate authorization. Until the packet is
qualified, hold scoring. If the packet arrives, use bounded offline CPU
analysis. The statistic needs a native scalar pair and its timestamps.
T46's Isaac capability can witness transport if a later study needs an
independent consumer receipt. It does not measure the statistic or
supply replicate histories.

| Scope | Traceability |
|---|---|
| Direct test, WP04 / V02/V06 | M05-R01 → MATH-11/MATH-13 and M05-R02 → MATH-12. M05-R06 governs realization provenance. M08-R01 → MATH-21/ML-10 shares the latent dynamics. The T47 endpoint covers one pointwise structural implication and does not score exact integration or the M08 forecast outputs. |
| Boundary, WP05 / V02/V07 | M05-R05 → MATH-09. M06-R01/R02 → INT-09–INT-12 and PHY-22. The existing scalar/time/coordinate transport evidence leaves the band and physical-response gaps open. |
| Boundary, WP06 / V02/V08/V10 | M07-R01/R03/R04 → MATH-15/MATH-16/INT-13. M08-R02/R04–R07 → MATH-21/ML-11–ML-13/INT-14/INT-15. MATH-23 governs discrepancy and uncertainty accounting. The selected test does not close observability, forecast calibration or downstream causal gates. |

[M11 crosswalk](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependency register](../../17_TASK_DEPENDENCIES.csv) · [Scientific status](../../M11_SCIENTIFIC_STATUS.md)

T34 stays **HOLD**, the T35 forecast route remains closed, M11-R1 retains
conditional acceptance, V09/V11 remain **INCONCLUSIVE**, R4 cadence
remains **FAIL**, and INT-17 remains **OPEN/HOLD**. M05-R07 and the milestone regression and governance requirements retain
their archived dispositions. T47 updates the evidence map and supplies
prospective research criteria. The frozen model and
acceptance packages retain their existing dispositions.
