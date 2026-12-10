# M11-SIL-T63 temporal dependence, flow conditioning and forecast identification

10 December 2026 UTC · ORE-MS-EXP-PER-001 · [T62 predecessor](../forecast-observability/README.md) · prospective lock `aed735023`.

**TEMPORAL DISCRIMINATION RESOLVED.** Five pre-issue scalar readings along a nominal flow-following track distinguished all three temporal-law pairs on independent synthetic histories with uncertain flow, noisy independent velocity and clock uncertainty. The uniform-prior information was **0.1099 bits [0.0974, 0.1224]**, above the 0.04-bit gate. All three pairwise total-variation lower bounds exceeded 0.10. **Forecast materiality did not resolve.** The +2 s model-uncertain burden CRPS gain was **0.00061 [−0.00057, 0.00179]** against the locked minimum 0.004. Eight augmented forecast histories also fell below the minimum particle support. Both findings concern the stipulated synthetic laws.

## Prior evidence and observation design

Both predecessor audits replayed byte for byte from pinned evidence. T61 retains its unresolved +6 s sensitivity decision and identical issue evidence for all four laws. T62's four simultaneous scalar observations remain a spatial reference. The three temporal laws in T63 share exactly the same joint distribution on that simultaneous geometry. Its spatial discriminator cannot determine temporal behavior. The T61 spatial alternative is therefore not part of this temporal comparison. [T61 report](../dependence-sensitivity/README.md) · [T62 report](../forecast-observability/README.md)

Readings are dimensionless standardized scalar anomalies with independent additive Gaussian error, nominal SD 0.20 anomaly units. The fixed-world sensor is at `(x,y) = (5,0) m`. The nominal flow-following track is `x(t) = 5 m + (1 m/s)t`, `y=0`, with a surveyed common height. Nominal issue-relative times are −8.5, −6.5, −4.5, −2.5 and −0.5 s. All packets are bound to ordered pre-issue events, surveyed coordinates and a declared issue clock. A separate model uses a constant true flow of 1 m/s with exact times. In the uncertain case, latent constant flow is drawn uniformly from `{0.75,1,1.25} m/s`. The independently acquired velocity readout is the true flow plus Gaussian noise of SD 0.12 m/s. It is available before the forecast in both the issue-only and scalar-augmented arms. Actual reading times are the nominal times plus one of two calibrated alternating offset patterns of amplitude 0.08 s. Locations are the surveyed positions of the nominal track at those exposures. The uncertain-flow track approximates a material trajectory. Trajectory and clock uncertainty are represented by finite mixtures with those explicit supports.

For a latent scalar pair at times `t,t′`, the field uses the T61 coefficients and material separation `Δξ = (x′−x)−u(t′−t)`. The frozen covariance is `K(Δξ) exp(−|t′−t|/6 s)`. A fixed sensor folds advection into its Eulerian correlation. At constant material coordinate the spatial factor is one and the Lagrangian correlation equals the intrinsic temporal law. The switching law places a global random sign on a 12 s Gaussian OU carrier. Its Poisson rate of 1/24 s⁻¹ makes its two-time covariance exactly the frozen one. Finite-dimensional likelihoods are mixtures over the parity of each observed interval. The multiscale law is the sum of independent Gaussian OU fields with equal variance fractions and 2 s and 18 s relaxation scales. Its covariance is a sum of exponentials. None of these scalar readings is substituted for an optical burden integral or detector code.

## Model discrimination

The observation likelihood integrates the declared velocity and clock uncertainty. Mutual information is the mean base-2 log likelihood ratio to the prior mixture. Pairwise total variation estimates use the equal mixture of the two candidate reading laws. Design sweeps use 3,072 histories per law. Confirmation uses a distinct 6,144 histories per law for each of the four locked designs. Intervals are stratified 3.5-SE Monte Carlo intervals. The second prior assigns weights (0.70, 0.15, 0.15) to frozen, switching and multiscale. [Locked design and decision criteria](protocol.json)

| Confirmed design | Information, uniform prior (bits) | Information, frozen-heavy prior (bits) | TV frozen/switching | TV frozen/multiscale | TV switching/multiscale |
|---|---:|---:|---:|---:|---:|
| Fixed, known flow | 0.0955 | 0.0544 | 0.2059 | 0.1310 | 0.2987 |
| Track, known flow | 0.1118 | 0.0640 | 0.2331 | 0.1411 | 0.3236 |
| Fixed, uncertain flow | 0.0937 | 0.0536 | 0.2064 | 0.1308 | 0.2983 |
| **Track, uncertain flow** | **0.1099** | **0.0632** | **0.2328** | **0.1404** | **0.3233** |

For the primary track, the frozen-heavy information interval was [0.0557, 0.0707]. The three TV intervals were [0.2263, 0.2392], [0.1367, 0.1441] and [0.3159, 0.3306], respectively. The fixed sensor also carried discriminating information in this model family. Tracking improved information by preserving intrinsic temporal dependence within the chosen support. The separate velocity reading supplied little incremental model information over the narrow tested true-flow prior. It still records the physical transport needed to interpret a scalar series. The velocity readout alone has the same law under all three models.

### Covariance and transition shape

The first three chronological readings of the known-flow schedules support lag 2 and lag 4 s. The table reports the estimate of the noise-corrected semigroup residual `ρ(4)−ρ(2)²` and the excess mixed fourth moment `E[Y₀²Y₁²]−Var(Y₀)Var(Y₁)−2 Cov(Y₀,Y₁)²` at lag 2 s. Latent means are zero. Nonzero fourth residual tests the covariance-matched Gaussian transition. Independent Gaussian reading noise is accounted for by the observed covariance and variances; mixed fourth cumulants from that independent noise are zero.

| Known flow | Law | Semigroup residual analytic / estimated [interval] | Mixed fourth residual analytic / estimated [interval] |
|---|---|---|---|
| Fixed | Frozen | −0.0319 / −0.0302 [−0.0750, 0.0147] | 0 / −0.0200 [−0.1736, 0.1336] |
| Fixed | Switching | −0.0319 / −0.0331 [−0.0842, 0.0181] | 0.3803 / 0.3158 [0.0914, 0.5402] |
| Fixed | Multiscale | +0.0359 / +0.0137 [−0.0341, 0.0615] | 0 / 0.0418 [−0.1137, 0.1974] |
| Track | Frozen | 0 / +0.0018 [−0.0428, 0.0463] | 0 / −0.0187 [−0.1781, 0.1407] |
| Track | Switching | 0 / −0.0048 [−0.0562, 0.0467] | 0.4062 / 0.3453 [0.1189, 0.5717] |
| Track | Multiscale | +0.0694 / +0.0420 [−0.0056, 0.0897] | 0 / 0.0449 [−0.1100, 0.1998] |

For example, the tracked analytical `ρ(2),ρ(4)` values are (0.7165, 0.5134) for both frozen and switching, and (0.6314, 0.4680) for multiscale. The known-track covariance semigroup test alone did not resolve the multiscale departure. A fixed-world departure can arise from the spatial kernel even for a single exact OU. Switching is distinguished by transition shape under both known-flow designs, despite the exact covariance match. Its Gaussian parity components have opposite correlations with the same magnitude, producing a fourth moment determined by the mean of squared component correlations. The common Gaussian expectation depends on the square of the mean correlation. Unknown velocity or time alignment can also generate a mixture of correlations, so a fourth-residual test for switching needs those nuisance effects accounted for independently.

### Robustness and degeneracy

The following results are descriptive on the design roster. The same nominal track in that roster gave 0.1046 bits and pairwise TVs 0.2347 / 0.1392 / 0.3217 in the order above.

| Change to uncertain-flow track | Uniform-prior information (bits) | Weakest pairwise TV |
|---|---:|---:|
| Scalar noise SD 0.10 / 0.50 / 1.00 | 0.1297 / 0.0390 / 0.0072 | 0.1534 / 0.0866 / 0.0394 |
| Track map speed 0.65 / 1.35 m/s | 0.1018 / 0.1023 | 0.1378 / 0.1378 |
| Velocity readout lost / SD raised to 0.30 m/s | 0.1045 / 0.1045 | 0.1392 / 0.1392 |
| Cadence 0.5 / 4 s | 0.1144 / 0.0586 | 0.1624 / 0.0959 |
| Clock offset amplitude 0.25 / 0.45 s | 0.1010 / 0.0902 | 0.1361 / 0.1295 |
| Missing middle / only last two / only one | 0.0736 / 0.0246 / 0 | 0.1055 / 0.0557 / 0 |

Loss of most of the time series or increased scalar noise can move the design below the locked resolution. One reading and T62's single-time spatial reference are exactly nondiscriminating for temporal identity. The fine cadence is an exploratory comparison and did not replace the locked forecast schedule. Nominal inference on two parameter-shifted truth families gave signed true-label log gains of 0.0903 and 0.1111 bits under the uniform prior, with three-way accuracy 45.1% and 45.3%. The stress families vary the frozen time constant, the switching rate at matched covariance and the multiscale component time constants. The reported log gains for those cases are scores using a misspecified model, rather than exact model information. They do not establish identification over continuous relaxation and forcing parameters.

## Forecast value

The head-to-head forecast used 320 independently seeded, code-conditioned histories per temporal law per design. Future targets are dimensionless means of the logistic scalar field on the unchanged 16-point 10 m ray. The frozen four-code issue likelihood was reused exactly. The issue-only ensemble conditions on those codes and, in uncertain-flow cases, the same independent velocity reading as its temporal counterpart. The augmented ensemble first conditions each Gaussian mixture component's issue-state coefficients on the pre-issue scalar readings, then uses the frozen code likelihood to weight those proposals and the candidate laws. Futures are generated with exact law-specific transitions. Model-aware predictions are oracle diagnostics. Model-uncertain predictions use posterior weights from the readings, velocity and codes. The common issue-only model odds are uniform in the exact law. Small deviations in the reported estimated odds reflect law-specific finite-bank likelihood integration. Neither mode uses the synthetic target as a forecast input.

| Forecast evaluation | Paired model-uncertain CRPS gain +2 s [interval] | Paired model-uncertain CRPS gain +6 s [interval] | Model-aware gain +2 / +6 s | Model-uncertain augmented coverage +2 / +6 s |
|---|---|---|---|---|
| Fixed, known flow | 0.00057 [−0.00050, 0.00165] | 0.00021 [−0.00133, 0.00175] | 0.00111 / 0.00087 | 93.33% / 92.92% |
| Track, known flow | 0.00094 [−0.00026, 0.00215] | 0.00010 [−0.00108, 0.00128] | 0.00098 / 0.00091 | 95.52% / 93.44% |
| Fixed, uncertain flow | 0.00032 [−0.00083, 0.00147] | −0.00018 [−0.00135, 0.00099] | 0.00058 / 0.00008 | 94.17% / 95.10% |
| **Track, uncertain flow** | **0.00061 [−0.00057, 0.00179]** | 0.00009 [−0.00118, 0.00136] | 0.00087 / 0.00005 | 94.48% / 94.27% |

Primary model-uncertain issue-only CRPS was 0.08257 / 0.10887 at +2 / +6 s. Occurrence rates for burden >0.8 were 0.31% / 2.92% on the primary roster (three and 28 positives). Issue-only Brier was 0.00314 / 0.02828, versus 0.00315 / 0.02830 with temporal readings. Primary interval coverage changed from 94.38% / 93.85% to 94.48% / 94.27%. The +2 s gain changed by only 0.00010 between 512 and 1,024 proposals, within the locked refinement limit. At 1,024 proposals, eight of 960 augmented primary histories had a relevant law below Kish ESS 4 (minimum 1.07); issue-only had none. All eight were retained in the interval and explicitly failed the numerical support gate. All four comparison intervals remain below or cross the materiality boundary, and the primary comparison failed the numerical support gate.

At +2 s the primary average posterior probability of the true law rose from 0.334 to 0.386. Variance within a law and a velocity/clock group fell from 0.02132 to 0.02083. The velocity/clock term changed from 0.000179 to 0.000355, and the between-law term from 0.000135 to 0.000199. The within-group term includes state uncertainty left by scalar and detector noise plus subsequent process innovations. As a separate sensitivity holding exact flow, times and switching parity fixed and omitting the code update, changing the scalar noise from zero to 0.20 raised the mean per-coefficient conditional issue variance on the known track from 0.831 to 0.837 for frozen, 0.816 to 0.823 for switching, and 0.905 to 0.909 for multiscale. The temporal series constrains a portion of the issue state and the law, while future forcing and the rest of the ray still determine most of the predictive variance.

## Minimal physical measurement specification

- **Scalar support.** Acquire a native, independently calibrated passive-tracer scalar series in kg/m³, or verify a simulator's original native scalar quantity and its mass-concentration conversion. Keep original values, grid and sensor-volume/optical footprint, calibration, clipping, and uncertainty. Define the anomaly mean and scale from a separate calibration or development record. A proposed setup budget is SD ≤0.20 anomaly units for the complete measurement chain and verified response time ≤0.05 s. If measurements use planar imaging, independently qualify the mapping from intensity into scalar units.
- **Geometry and transport.** Record the station at 5 m and a sampled trajectory over the surveyed 8 m pre-issue track, at common transverse coordinate and height. Record native 3D velocity in m/s at the scalar supports, with an independently verified velocity instrument or original simultaneous grid output and error model. A nominal design target is ≤0.12 m/s velocity SD and ≤0.05 m survey/footprint error. Reconstruct material displacements independently. Shear or trajectory error outside the locked support requires a separately qualified transport model. The fixed station is a simultaneous Eulerian comparator on the same independent history.
- **Timing and cadence.** Record the five locked exposure centers at 2 s separation ending 0.5 s before issue, with a common hardware epoch, timestamp and exposure/response metadata. Proposed verified exposure-center uncertainty ≤0.08 s follows the nominal synthetic tolerance; the binary alternating pattern is a stress model, and physical clock error needs its own characterization. Clock lineage, missing readings and sustained scalar response must be verified before scoring. The native cadence can be finer while the prespecified comparison opportunities stay fixed. This design is separate from T47's locked **25 ms** tail-asymmetry experiment.
- **Independence and planning.** Require independently evolved turbulence histories, distinct initializations and forcing pedigree, and no reused or adjacent time blocks as substitutes. In the synthetic planning calculation with a fixed, design-roster likelihood-contrast midpoint, conservative per-law counts for the pairwise 5% error bound were **839** (frozen/switching), **10,528** (frozen/multiscale) and **300** (switching/multiscale). These large counts bound a particular simple classifier under modeled effects. They are not calibrated physical sample sizes. A finite instrument pilot should establish noise, transport and dependence before power is estimated for a blinded physical confirmatory cohort.
- **Falsification.** Freeze the independently mapped Lagrangian lag comparison and the covariance-matched fourth-moment/transition check using physical support and held-out histories. A nonzero lag-semigroup residual reproduced beyond transport error challenges a single OU covariance. A repeatable mixed fourth residual with unchanged covariance challenges a joint Gaussian transition; its sign and magnitude still need comparison with the specified switching model and other mixtures. A design that confidently excludes the locked departures can falsify the particular alternatives on that support. Actual forecast verification additionally needs calibrated issue detector codes and a physically measured independent future 10 m ray reference.

T61/T62 provide audited synthetic data. The retained PALM and TIDE records do not constitute this co-moving, synchronized, calibration-qualified measurement cohort. T47 remains **BLOCKED**, T50 remains **INCONCLUSIVE**, and the existing T34, T35, T51/T52 and INT-17 dispositions are preserved. [T47 protocol](../independent-tail-persistence/README.md) · [T50 independent audit](../tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md) · [Scientific status](../../M11_SCIENTIFIC_STATUS.md)

## Reproduce and trace

Use Python 3.12.3, NumPy 2.5.5 and single-threaded BLAS. Run from this directory with fresh output directories. The artifact root contains the pinned T61 and T62 inputs and their reverified audits under `t63/`. The independent verifier computes scalar spectral covariances and parity likelihoods, regenerates truth with impulse responses, independently conditions state and regenerates each predictive marginal, and recomputes all scores, intervals, gates and planning estimates. It tests wrong trajectory alignment, clock epoch, temporal order, future observations, duplicated histories and truth-law leakage. The initial execution exposed a row-packing mismatch between five- and ten-coefficient witness shapes. The fix moved individual-witness uniqueness checks outside the cross-law concatenation without changing the locked population or thresholds.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B run_temporal.py /root/ore-ms-artifacts /tmp/t63-first
python3 -B run_temporal.py /root/ore-ms-artifacts /tmp/t63-repeat
python3 -B verify_temporal.py /root/ore-ms-artifacts /tmp/t63-first /tmp/t63-audit.json --repeat /tmp/t63-repeat
cmp independent-audit.json /tmp/t63-audit.json
```

Raw simulations and score arrays are retained under `/root/ore-ms-artifacts/t63/run2/` and `repeat/`. The files are bound by the manifest and remain outside Git. [Evidence hashes](evidence.sha256) · [Frozen source pins](sources.sha256) · [Independent audit](independent-audit.json) · [Requirements traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv)
