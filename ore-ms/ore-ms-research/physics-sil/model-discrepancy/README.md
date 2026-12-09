# M11-SIL-T59 physics, mathematics and forecast discrepancy

9 December 2026 UTC · ORE-MS-EXP-PER-001 · baseline `2135532db` ·
offline protocol lock `061f3bbbc`.

| Assumption or claim | Disposition |
|---|---|
| Transferring homogeneous equal-separation correlation to the sampled PALM plume | **STRUCTURAL DISCREPANCY IDENTIFIED** within the observed numerical plume geometries. The D6 near/far crosswind difference persists under both historical block choices. D12 also shows a within-history location contrast. This evidence does not fit or reject a longitudinal M05 kernel parameter. |
| Finite-basis, exact OU, Gaussian rank and conditional path-moment calculations under the frozen laws | **NO DISCREPANCY RESOLVED** in the checked numerical implications. This verifies a calculation contract only. |
| Gaussian tail transfer, temporal asymmetry, physical observation operators and calibrated forecasts | **INCONCLUSIVE — EVIDENCE LIMITED.** The T50 envelope and dependence failures remain. The six independent T47 histories are unavailable. The PLIF and atmospheric-to-detector operators remain unqualified. |

## Mathematical assumption register

| Stage | Implemented equations and assumptions | Testable consequence and evidence status |
|---|---|---|
| M05 latent state and forcing | Each burden and temperature coefficient follows an exact conditional OU update: `A'=μ+a(A−μ)+σ sqrt(1−a²)Z`, `a=exp(−Δt/τ)`, independent standard normals across coefficients and across fields. Within a constant regime, stationary initialization has variance `σ²`. Prescribed means can switch; state continuity does not imply stationary observations across the switch. Velocity is imposed. There is no stochastic velocity, mass conservation or dynamically solved plume transport. | Exact conditional moments and semigroup checks establish the numerical update. Experiment runs with independently seeded coefficients verify the specified synthetic law. They supply no out-of-regime evidence about real turbulence or forcing. [Specification](../../m05/SCIENTIFIC_MODEL.md) · [Implementation](../../m05/environment.py) |
| M05 spatial and temporal dependence | Bounded effective burden is `logistic(F)`, with `F` a five-coefficient field on one periodic axis. Its stationary centered latent covariance is `σ² exp(−|s|/τ) K(h−us)`, with `K(h)=0.2+0.5 cos(2πh/64)+0.3 cos(4πh/64)`, metre separation `h` and second lag `s`. Centered stationary mean is zero in nominal M08. Temperature uses a separate field followed by its own bounded Kelvin transform. | The normalized dependence repeats at 64 m and can be negative at other offsets. Equal-time longitudinal correlation depends on separation only; fixed-world time correlations also depend on advection. There is no crosswind or vertical coordinate. The logistic map preserves point ranks and Gaussian copulas at nondegenerate pairs. Pearson moments of burden and path means need the nonlinear projection. |
| M05 optical map and M06 observation | Burden maps affinely to RGB extinction at 550 nm (m⁻¹), with declared scattering fraction and wavelength law. LWIR has distinct absorption coefficients at 8/11/14 µm and separate temperature. With 16 slant midpoint segments on shared first-hit rays, `τλ=exp(−Σ κλ,i Δs_i)`. For RGB the adapter adds declared in-scatter under the M02 assumptions. For LWIR each ordered segment transfers `Lout=τi Lin+(1−τi)Bλ(Ti)` from surface to camera, with an emitted and reflected surface boundary. Spectral response, additive detector noise, quantization and rail handling follow separately. | Direct transmission has no radiance unit. Detector codes also depend on path sources, material, optics and visibility. M06 tested first-hit, radiance components and synthetic matched-grid registration. Neither concentration-to-extinction transfer nor a calibrated physical RGB/LWIR detector channel follows from those checks. [Specification](../../m06/SCIENTIFIC_MODEL.md) · [Adapter](../../m06/adapters.py) |
| M07 inverse | Estimates one dimensionless path average on 401 uniform cells. Conditional on known geometry, material, illumination, thermal nuisance and detector settings, independent admitted-code residuals define `p(b | y) ∝ exp(−χ²(b)/2)` with uniform prior. The noise approximation adds LSB/√12 in quadrature. Rail, flat, unknown or mismatched inputs are explicitly screened; omission implements an eligibility rule without modeling a censored likelihood. | Optical depth confounds range with extinction. A stronger posterior about a single burden does not resolve nuisance directions. M11's independent 4,001-point computation agrees within `3.67e−5` in matched arithmetic. Wrong air can retain an informed status while degrading coverage. [Specification](../../m07/SCIENTIFIC_MODEL.md) · [Estimator](../../m07/estimate.py) |
| M08 forecast | Reconstructs the M07 likelihood on admissible issue codes and reweights a fixed 2,048-member stationary field trajectory bank by current path burden; the M07 uniform-grid posterior is not passed as a field state. Nominal `u=1 m/s, τ=6 s, σ=1` and 16 midpoint evaluations on the fixed 10 m longitudinal ray. Forecasts average the logistic field along that ray and map burden to RGB `exp(−Lκ550)` and LWIR `exp(−Lκ11)`. Marginals retain 128 equally weighted samples per horizon. | A scalar path mean cannot uniquely identify the future distribution of the advected field. Matched numerical updates and independent projection can be checked. The compressed samples provide no aligned temporal trajectories or independent band evidence. The model does not predict future sensor codes, scene visibility or dynamic air temperature uncertainty. Fallbacks and abstentions remain explicit. [Specification](../../m08/SCIENTIFIC_MODEL.md) · [State sufficiency](../../m08/STATE_SUFFICIENCY.md) · [Predictor](../../m08/predict.py) |

At a stationary centered point, simultaneous sign reversal preserves
the Gaussian bivariate law and exchanges high and low quantile events.
This predicts exact symmetry of upper/lower persistence even under
common strictly increasing pointwise observations. For `|ρ|<1` the
Gaussian copula also has zero asymptotic same-tail dependence. It can
still have substantial **finite** decile retention. Changing the kernel
within this family changes retention without producing asymmetry.
Nonlinear spatial averages and different measurement operators do not
automatically preserve either implication. Under a common linear
average of complement-symmetric logistic fields the symmetry can survive;
the point-pair Gaussian copula formula generally does not.

## Evidence-to-model discrepancy matrix

| Evidence | Original support and independence | Supported conclusion and boundary |
|---|---|---|
| T28/T29 PALM D6 | Independent-of-ORE-MS rough-wall neutral LES with a 6.25 mm source. Native `s_yz` stored scalar, kg/m³ header with absolute scaling unqualified. At `z=0.15234375 m`, stations `x=0.322265625/3.198046875 m`. Same-time **crosswind** 6.25 mm pairs and fixed-world nominal 50 ms pairs. Sixteen members are adjacent portions of one history. | Crosswind `r=0.0258/0.9628`, near−far **−0.9370**. Frozen 97.5% singleton and adjacent-block intervals are [−1.0164, −0.8294] and [−1.0376, −0.8283]. The 50 ms difference +0.0310 has both intervals spanning zero. Conditional block inference leaves longer dependency and between-history variation unknown. [Acquisition](../passive-scalar-qualification/README.md) · [Primary analysis](../les-stochastic-discrepancy/README.md) |
| T34/T35 PALM D12 | Neutral LES with a **12.5 mm source**, same station geometry and 6.25 mm crosswind support. Development and holdout are time partitions from one D12 history. T35 screens development fixed-world lags; no unexposed temporal holdout was selected. | T34 spatial contrast −0.66435. The fixed width-conditioned arm reduces absolute error by 0.21990 but leaves a large residual. At nominal +50 ms standardized scalar anomaly, ΔCRPS **+0.0000473**, single-block [−0.0001993,+0.0002862], double-block [−0.0001586,+0.0002673]. T34's joint verdict stays INCONCLUSIVE/HOLD. T35's best-supported far-station correlations around 12.5 and 25 ms do not resolve a forecast gain. Its width/common-timescale route stays closed. [T34](../d12-width-forecast/README.md) · [T35](../d12-temporal-information/README.md) |
| T47/T48 planned tail persistence | One D12 far source-height native Eulerian probe at `(3.198046875,0.39921875,0.15234375) m`. Six fresh independent 600 s histories, fully supported 25 ms pairs under frozen native-time tolerance, with within-run stratification and block checks. | T48 found **0/6** qualifying histories; sequential archive sections of roughly 90 s are one exposed history. Forecast or empirical tail-asymmetry conclusions are unavailable. T46 replay added no histories. [T47 protocol](../independent-tail-persistence/PROTOCOL.md) · [T48](../palm-reference-acquisition/README.md) · [T46](../palm-replay-live/T46_SINGLE_GPU_REPLAY.md) |
| T49/T50 TIDE | Eight retained 256³ periodic DNS snapshots, one per independent velocity/forcing history, conditional on common scalar initialization. Dimensionless scalar perturbation with mean-gradient forcing. The +16-cell x displacement is on a `2π` solver grid. Equal-time decile retention at measured Kendall τ-b, separate 32³ and 64³ spatial blocks. | Outer interval **[−5.255,+6.997] pp** crosses both frozen ±5 pp equivalence boundaries; seeds 1 and 2 fail the larger-block residual dependence gate. Point estimates alone are insufficient for equivalence or a resolved departure. This is a rank dependence check in DNS; no metre/residence-time or optical conversion. [T49](../public-data-qualification/T49_PUBLIC_DATA_QUALIFICATION.md) · [T50](../tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md) · [TIDE release](https://zenodo.org/records/21589490) |
| T51/T52 ETH PLIF | Two distinct runs `r56/r59` at nominal center, 10 cm/s, each 5,500 native measured samples at about 20 Hz. Source-normalized acetone fluorescence averaged over finite ROIs after filtering, registration and head-specific corrections. The 1 kHz PCHIP columns are derived. | Hash verification and cadence do not qualify A/B relative response near equal order. Background/flat fields used in correction need an independent common-tracer response and residual/censoring check by head. No physical M05 copula or optical burden endpoint scored. [T51](../plif-observation-qualification/T51_PLIF_OBSERVATION_QUALIFICATION.md) · [T52](../plif-observation-qualification/T52_EVIDENCE_AND_CALIBRATION.md) · [Publisher methods](https://arxiv.org/html/2604.19626v1) |
| M11 and native simulator evidence | Independent numerical implementations/fixtures for covariance, quadrature and projection; separately generated synthetic regimes for stress testing. T46 witnesses PALM field transport. T58 witnesses visible RGB and native depth/instance identity against USD geometry. | Numerical agreement establishes implementation behavior. Field transport does not add atmospheric samples, and the T58 scene has no qualified LWIR or calibrated atmospheric observation. [M11 estimation and forecast](../../m11/ESTIMATION_FORECAST_COMPARISON.md) · [T58](../target-scene-validation/README.md) |

The near/far PALM contrast can arise from metres-downwind changes in
plume width, meander, intermittent filling and transport, from
nonstationarity, or from grid/subgrid filtering. Equal nominal transverse
separation samples different fractions of a narrow and a wider plume.
Neither constant positive rescaling nor adding a constant to each
station explains a change in Pearson correlation. Conditional
within-history evidence rejects a homogeneous normalized-correlation
surrogate at that support. It cannot attribute the discrepancy to
one mechanism or extrapolate it to a distinct direction or to a
10 m optical path. D6 and D12 differ in source geometry and are not
matched replications. [PALM publisher methods](https://www.cambridge.org/core/journals/journal-of-fluid-mechanics/article/dynamics-of-concentration-fluctuations-within-passive-scalar-plumes-in-a-turbulent-neutral-boundary-layer/97A549E39AD0A9EC711296DBBF7B2E4B) ·
[T30 interpretation](../spatial-nonhomogeneity/README.md)

## Locked quantitative diagnostics

[Protocol](PROTOCOL.json) froze the probes, horizons, uncertainty
methods and numerical tolerances before the new comparison outputs.
The retained studies were already exposed and their results are
reconciled without rescoring. No task claim uses a new empirical test.

On the frozen longitudinal model, `K(10 m)=0.36298`,
`K(16 m)=−0.10000`, `K(24 m)=−0.15355` and `K(64 m)=1`.
The 6.25 mm **longitudinal** illustration gives `0.99999968`.
These values characterize an idealized finite periodic field, with
no equality assumption between this axis and the PALM crosswind axis.

| Lag | Fixed-world latent correlation | Co-moving correlation | 5% / 10% same-tail retention |
|---:|---:|---:|---:|
| 25 ms | 0.99584 | 0.99584 | 92.50% / 93.61% |
| 50 ms | 0.99168 | 0.99170 | 89.40% / 90.97% |
| 2 s | 0.69328 | 0.71653 | 38.59% / 46.21% |
| 6 s | 0.26875 | 0.36788 | 13.01% / 20.17% |
| 18 s | −0.00870 | 0.04979 | 4.82% / 9.73% |
| 48 s | −0.000034 | 0.000335 | 5.00% / 10.00% |

Retentions use the fixed-world stationary point law. Upper minus lower
is zero to quadrature precision at all rows. Changing the tail cutoff
changes the amount of retention. Neither cutoff can be applied to PLIF
ROIs or a forecast path-average without an operator matched to it.
T47 can falsify symmetry if its exact eligible support is obtained.
Even symmetric non-Gaussian laws can pass that implication. Six
independent runs are required by the locked median design: the
min/max interval on exact independent run summaries has 96.875%
coverage with six and 93.75% with five. Within-run blocks quantify
measurement error and do not increase the run count.

### Exact-state forecast sensitivity

In the separate diagnostic, the known initial field has latent value
+1 everywhere with no observation likelihood or additional state
uncertainty. Both cases have stationary latent SD 1. The same
conditional distribution applies at each midpoint. Averaging changes
variance through the spatial covariance, with the same mean under
this constant initial field. `Pr(b>0.8)` is a **point** event.

| Horizon | τ (s) | Latent mean / variance | Point and path burden mean | 10 m path burden variance | Point upper event |
|---:|---:|---:|---:|---:|---:|
| 2 s | 6 | 0.717 / 0.487 | 0.65636 | 0.01821 | 16.85% |
| 2 s | 14 | 0.867 / 0.249 | 0.69441 | 0.00901 | 14.87% |
| 6 s | 6 | 0.368 / 0.865 | 0.57707 | 0.03282 | 13.67% |
| 6 s | 14 | 0.651 / 0.576 | 0.64075 | 0.02168 | 16.64% |
| 18 s | 6 | 0.050 / 0.998 | 0.51029 | 0.03783 | 9.04% |
| 18 s | 14 | 0.276 / 0.924 | 0.55757 | 0.03505 | 12.41% |
| 48 s | 6 | 0.00034 / 1.000 | 0.50007 | 0.03792 | 8.29% |
| 48 s | 14 | 0.03243 / 0.999 | 0.50670 | 0.03788 | 8.78% |

Slower relaxation retains conditional mean memory and reduces
innovation variance at short horizons. The upper-tail effect changes
direction between 2 and 6 s, because both center and spread change.
At +6 s with τ=6, point variance is 0.03754 and path variance is
0.03282. Independent spatial segments would have yielded about
0.00235 for the path variance; spatial support cannot be counted as
16 independent observations. These are mathematical sensitivities of
the specified law, without an estimate of empirical forecast coverage.
[Full results](results.json)

### Forecast uncertainty audit

| Source | Frozen treatment and scope |
|---|---|
| Issue state | M07 conditional burden uncertainty and the M08 likelihood-reweighted bank. Unmeasured coefficient directions remain under their modeled prior. ESS/finite-bank checks concern the sampled representation and eligibility. |
| Process | Conditional OU innovation with fixed covariance, transport and regime. M08 averages future burden and returns per-horizon marginals. This gives neither coherent future event-run durations nor a forecast of thermal path emission. |
| Observation | M07/M08 use conditional detector likelihood and approximate quantization at issue; guarded channels/fallbacks remain explicit. Shared calibration, alignment drift, clutter and correlated detector residuals are outside the nominal likelihood. Future sensor noise is outside the burden/monochromatic-transmission target. |
| Parameter | Held fixed in operational M08. T06, T32 and M11 sensitivities are outside that forecast. At initial scalar state 1, M11's particular nine-point sensitivity prior gives between-parameter mean variance 0.00751 at 2 s and 0.01775 at 6 s versus conditional variance averages 0.49567 and 0.86024. These prior-dependent values are diagnostic only. |
| Structural discrepancy | No unknown-regime, covariance discrepancy, crosswind operator or model-family term is fitted or propagated. Residual guards cannot observe a future-only shift on an unchanged issue record. The controlled wrong-air M07 coverage drop and T06/T32 sensitivity scope remain applicable. |

For M07, matched conditional coverage was 96.88% (95% Wilson
93.35–98.56%) versus 47.92% (40.96–54.95%) under a 15 K wrong-air
stress, with 192 observations per arm. That probes observation-model
error under controlled nuisances. M11's independent scalar forecast check sees 94.9% matched versus 60.0% coverage
under its future-only +2 s stress. T06 separately reports opposing
low/high issue-stratum +6 s bias shifts of +0.0537 and −0.0514 under
its severe mismatch, with mismatch-specific coverage failure
inconclusive. These experiments use different assumptions and
populations. In T32's 4,096 paired **synthetic** realizations the
spatial mismatch changes +6 s 95%-interval coverage from 94.85% to
97.80%, **+2.95 pp [2.09,3.82]**. CRPS improves in absolute terms
(0.10787 → 0.09447), while the gain over unchanged climatology
erodes by **0.00219 [0.00117,0.00321]**. The truth became narrower
rather than the model learning a new regime. The +2/+18/+48 s
point coverages under mismatch are 96.66/97.92/97.97% versus
93.51/95.09/94.48% matched. Keep the historical intervals and use
neither synthetic sensitivity nor T34's scalar anomaly as a
calibrated physical M08 forecast. [T06](../forecast-mismatch/README.md) ·
[T32](../spatial-covariance-forecast/README.md) ·
[Independent M11 results](../../m11/ESTIMATION_FORECAST_COMPARISON.md)

## Independent verification and decision

The separate audit rebuilt covariance from frozen basis dot products and
OU transitions, computed the Gaussian tail probability with the
Plackett identity, and recomputed the projected moments using
normal-weighted Simpson quadrature. Maximum differences were
`1.94e−16` (kernel/transition), `6.50e−12` (tails) and
`1.08e−12` (moments, rounded up). It independently checked preserved
T29 intervals and directions, T34 contrast/CRPS arithmetic, the original
T50 interval and residual-screen arithmetic, T32 +6 s paired arithmetic,
and the M11 nine-point scalar variance decomposition.
It did not regenerate historical bootstraps. T29/T34 raw scalar
packets and T50 DNS cubes were unavailable locally. All locally present
T49 ETH dictionaries and CSVs matched the acquisition hashes; tracer
records were hashed only. No detector inference, refit, threshold
change or empirical score was produced. [Independent audit](independent-audit.json)

The initial report parser rejected T50's explicit positive signs, and
the first auditor expected arm keys where T34 stores an ordered list.
Both stopped before successful verification. The corrections changed
only the summary readers. The protocol, inputs, diagnostic definitions
and numerical tolerances remained locked. Fresh computation reproduced
the completed JSON byte-for-byte, with audit parity. [Pins](INPUT_SHA256SUMS.txt) ·
[Evidence hashes](EVIDENCE_SHA256SUMS.txt)

The justified next step is a **prospectively locked repeat of the T29
6.25 mm spatial contrast on one previously unexposed D6-matched
independent history**, starting with its run/forcing pedigree and
native support metadata. One repeat is a falsifier of the observed
direction's transfer and a gate for a wider replicated study. It cannot
establish between-history equivalence or identify a covariance
function. If no eligible history is identified, keep the correction
unfitted. A separate T47 decision still requires all six qualifying
histories. Only after a repeat supports the geometry-specific
discrepancy should a nested alternative be compared and a
matched-path optical transfer experiment be designed. The signed
forecast effect and M10 perceptual benefit remain open.
[Candidate model register](CANDIDATES.md)

Run from this directory with CPython 3.12.3 and NumPy 2.5.5, using
one OpenBLAS thread for the primary diagnostic. The auditor uses the
standard library and frozen model files.

```sh
sha256sum -c INPUT_SHA256SUMS.txt
sha256sum -c EVIDENCE_SHA256SUMS.txt
out="$(mktemp -d)"
OPENBLAS_NUM_THREADS=1 python3 -B diagnose.py /root/ore-ms-artifacts/t49 > "$out/results.json"
python3 -B audit.py "$out/results.json" /root/ore-ms-artifacts/t49 > "$out/audit.json"
cmp "$out/results.json" results.json
cmp "$out/audit.json" independent-audit.json
```

WP04/V02/V06 maps M05-R01–R06 to MATH-09–MATH-13 and realization
accounting. WP05/V02/V07 maps M06-R01–R04 to INT-09–INT-12 and PHY-22.
WP06/V02/V08/V10 maps M07-R01/R03–R05 to MATH-15/MATH-16 and INT-13,
and M08-R01/R02/R04–R07 to MATH-21, ML-10–ML-13 and INT-14/INT-15.
MATH-23 covers model-discrepancy uncertainty. T47/T34 remain HOLD, T35
remains closed, T50 remains INCONCLUSIVE, T51/T52 retain their
observation-operator limit, T54 stays CONTRACT PASS, T58 stays SCENE
VALIDATION PASS — SENSOR GAP, and INT-17 remains OPEN/HOLD. R4 cadence
FAIL and V09/V11 INCONCLUSIVE remain in scope. No M12/M13 step or
Isaac/LWIR implementation was authorized or executed.
[M11 status](../../M11_SCIENTIFIC_STATUS.md) · [M11 register](../../m11/REQUIREMENTS_TRACEABILITY.csv)
