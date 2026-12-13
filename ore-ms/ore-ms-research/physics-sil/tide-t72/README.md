# T72 TIDE scalar stationarity and forecast diagnostics

13 December 2026 UTC · baseline `28e6c2238` · one CPU-only offline pass. **M05–M08 EXPLORATORY ANALYSIS READY.** T71 remains **NUMERICALLY INVALID UNDER THE LOCKED T71 CRITERIA**. T72 does not admit the history for independent evaluation or uniform-cadence forecast scoring.

## Scope and provenance

The inputs are the [verified T71 archive](https://app.box.com/folder/446736911841), the [T71 audit](../tide-t71/README.md) and [T70 protocol](../tide-diagnosis/README.md). The pass reads all 26,760 native diagnostics through t=60, the 91 retained velocity spectra, all 182 frame timestamps and fixed-point/path samples, 12 hash-verified full frames and the terminal OU field. The first native diagnostic follows the first integration step. Full fields and velocity spectra cover the sampling window only. The source archive was previously verified end to end. The 12 FFT analysis frames were also checked directly against its SHA-256 index. [Offline program](analyze.py) · [Derived numerical receipt](results.json)

## Late scalar surge

The native global half-variance built up during early spin-up. Earlier excursions also relaxed. Five-unit means rose to 1.516 at 15–20 and fell to 1.318 at 20–25, rose to 2.100 at 30–35 and fell to 1.778 at 35–40, and fell from 2.183 at 40–45 to 1.644 at 45–50. None of these earlier five-unit means reached the late 3.649. They establish recurrence and partial relaxation, with a larger late excursion and an evolving background level.

| Window | K | Energy input / dissipation | Scalar half-variance | Scalar production / diffusion | Velocity shell energy, shells 1–4 |
|---|---:|---:|---:|---:|---:|
| 40–45 | 0.570 | 0.0745 / 0.0817 | 2.183 | 0.643 / 0.648 | 0.434 |
| 45–50 | 0.531 | 0.0758 / 0.0849 | 1.644 | 0.516 / 0.585 | 0.393 |
| 50–55 | 0.478 | 0.0756 / 0.0728 | 2.045 | 0.797 / 0.546 | 0.358 |
| 55–60 | 0.559 | 0.0809 / 0.0738 | 3.649 | 1.144 / 0.962 | 0.434 |

Native means are integrated in time. Shell values are averages of retained samples, with shell labels rounded by the publisher. Global energy injection increased only modestly from 50–55 to 55–60. It is a velocity–force work term. The OU field is available only at the terminal checkpoint, with mean-square amplitude 0.05528. There is no forcing-energy trajectory to distinguish a forcing excursion from a change in phase alignment or velocity response. In particular, low-shell kinetic energy returned to roughly its 40–45 level as scalar production rose far above its earlier value.

The scalar source is $-G\langle w\theta\rangle$, with $G=1$. The more negative covariance directly supplies the late growth. Between the sampled states at 51.010 and 57.615, vertical variance rose from 0.396 to 0.467, low-band vertical variance from 0.301 to 0.370, and low-band scalar half-variance from 1.079 to 2.723. Spectral scalar production in $0<|k|\le4$ rose from 0.583 to 1.145 and supplied 88–90% of total production on those two snapshots. At 57.615 the low-band diffusion sink was 0.0429. The instantaneous nonlinear transfer into that band was **−0.950**, consistent with export to smaller scales, leaving a positive low-band tendency of about 0.153. At 59.926 the same terms gave about **−0.444**, and sampled low-band half-variance had fallen from its late peak. These budgets use FP32 field snapshots, periodic FFT cross-products and the spatial mean of $\nabla\theta_{\mathrm{low}}\cdot u\theta$ for inward advective transfer. They are instantaneous checks, with no reconstructed continuous spectral budget. Spectral production matched the native covariance-based diagnostic on the sampled frames to rounding precision.

On 55–60, production exceeded diffusion by 0.183 on average, implying about **+0.913** half-variance over five units. The integrated full-window scalar change was **+1.795**, with relative balance error **0.0001244%**. The measured source and transfer distinguish the local mechanism from a numerical imbalance. They cannot establish why the velocity–scalar covariance changed. Early growth supports incomplete equilibration as a plausible contributor. Excursions followed by relaxation support low-frequency variability, including possible stationary variability. Both can contribute, and neither their relative contributions nor a stationary late process is identified by this one history. This pass found no basis for a causal claim about OU forcing.

## What the 10% gate measures

The T71 four-block calculation reproduces maximum deviations **10.50% for K** and **53.30% for scalar half-variance**. Treat the locked statistic as an engineering requirement for a single window. It is sensitive to genuine drift and also to correlated block-mean variation in stationary turbulence. Passing the integrated balance checks establishes budget closure. It permits a large net change and does not establish equilibration. The fitted sampling trends over 40–60 span about −7% of the K mean and +81% of the half-variance mean, with K recovering in the final block. These descriptive slopes have little inferential power at effective counts of about 4.6 and 3.7. Detrending changes the positive-lobe integral times from 2.19 to 2.04 for K and from 2.68 to 2.43 for half-variance. A trend check is useful alongside a history of source, sink and large-scale state.

### Stationary design sensitivity

Use measured sampling coefficients of variation 0.0711 and 0.3404 and positive-lobe integral times 2.19 and 2.68 solver units. Under an assumed stationary exponential autocorrelation, integrate the covariance exactly over pairs of equal blocks. Then draw 60,000 joint block-mean vectors at fixed seed and apply the same max deviation from the realized grand mean. Compare Gaussian block means, positive moment-matched lognormal block means and a variance-matched elliptical t with five degrees of freedom. The latter two are block-level sensitivity models. The t model adds heavy-tailed joint excursions, without specifying a physical intermittent process. Monte Carlo precision is much smaller than uncertainty in the fitted CV, correlation time and model form.

| Observable and assumed law | Pass probability at 20 | Duration for 50% / 80% / 95% pass, solver units |
|---|---:|---:|
| K, Gaussian | 94.35% | Already at 20 / already at 20 / 22.5 |
| K, lognormal | 94.41% | Already at 20 / already at 20 / 22.1 |
| K, elliptical t5 | 92.38% | Already at 20 / already at 20 / 33.7 |
| Scalar half-variance, Gaussian | 5.43% | 311 / 636 / 1,121 |
| Scalar half-variance, lognormal | 5.36% | 309 / 634 / 1,118 |
| Scalar half-variance, elliptical t5 | 10.89% | 211 / 561 / 1,379 |

Durations are long-window crossings where applicable. Very short, highly correlated windows can also look flat, so a short-window pass has no equilibration meaning. These are marginal probabilities for each observable. Joint acceptance depends on joint dynamics and cannot be inferred by treating them as independent. The Gaussian scalar 80% estimate spans **225–712** when the assumed integral time ranges from 0.95 to 3.0. At fixed measured time, two/four/eight blocks change that estimate from **95 / 636 / 2,054**. A separate illustration with an otherwise constant signal shows that one +50% excursion lasting four units, wholly in a single block, yields **27.3%, 14.3%, 7.3%** maximum deviation at total durations 20, 40 and 80. Random pulse frequency and amplitude were not fitted. The t5 sensitivity allows more small deviations and rare extreme deviations than the Gaussian model, explaining the lower median-duration estimate and higher 95% estimate.

These scenario durations are neither required compute budgets nor assurances. In particular, the observed scalar CV includes the surge and need not describe a truly stationary state. For future qualification, prospectively separate an equilibration assessment based on spin-up trends and source/sink behavior from a sampling precision assessment based on declared dependence, independent histories and target-observable uncertainty. Qualify the design on sensitivity to drift and intermittency, and select performance thresholds and power before reviewing a candidate history. Do not replace any T69 or T71 test after the fact. For the research objective, the four-block threshold is a conservative window-admission filter with low power to distinguish a stationary but highly variable scalar from a transient in a 20-unit history.

## Exploratory M05–M08 measurements

The descriptive sample uses 2,048 fixed grid points and 256 fixed, periodic x-directed segments at all 182 native frame times. Each segment averages 16 consecutive cell-center values and has support length $16(2\pi/256)=0.392699$ solver units. The corresponding **nondimensional signed line integral** is that average times 0.392699. This is a surrogate. The DNS does not supply a nonnegative aerosol concentration, a physical length/time mapping or a calibrated extinction coefficient. The same segment is sampled at issue and target, without advection or online sensor observation. Points, paths and times are correlated. Pooled sample sizes do not furnish independent confidence intervals.

| Quantity | Pointwise θ | Segment-averaged θ |
|---|---:|---:|
| Pooled standard deviation | 2.170 | 2.081 |
| Pooled p01 / p99 | −5.232 / 4.840 | −4.923 / 4.688 |
| Pooled excess kurtosis | +0.005 | −0.057 |
| Early / late half-window excess kurtosis | +0.356 / −0.311 | +0.336 / −0.373 |
| Early / late half-window SD | 1.939 / 2.378 | 1.866 / 2.273 |
| Pooled fraction beyond 3 pooled SD | 0.295% | 0.266% |

A short segment reduces variance and slightly softens pooled tails. It leaves substantial dependence, consistent with the high covariance at short distances. On 12 full fields, normalized axial covariance was approximately 0.76–0.86 at eight cells and 0.36–0.57 at 32 cells, across axes and fields. The p10/p90 of within-64³-tile variance at t=57.615 was 1.98/7.15, showing substantial within-frame heterogeneity even though the late pooled tails were lighter after standardization. Pooling can hide the change of scale and regional variance.

| Median actual lag in solver units | Point / segment lag correlation |
|---:|---:|
| 0.110 | 0.942 / 0.967 |
| 0.550 | 0.683 / 0.753 |
| 1.101 | 0.529 / 0.593 |
| 2.202 | 0.364 / 0.396 |
| 4.403 | 0.204 / 0.217 |

The decay slows with lag, suggesting a mixture of scales or a nonstationary pooled mixture. It does not identify multiple physical relaxation constants. At lag ~1.101 the probability of landing in the pooled upper quartile conditional on the lowest versus highest issue quartile was **0.077 vs 0.524** at points and **0.058 vs 0.561** for segment averages. Mean signed point changes in those two issue quartiles were **+1.258 vs −1.210**. These empirical transitions describe regression toward the pooled center with persistence and a dependence on spatial aggregation. They are candidates for exploratory discrepancy tests and cannot establish forecast skill, a stationary Markov law, or physical concentration-conditioned transition probabilities.

For M05, compare covariance, conditional transitions and tails by subwindow, using both point and segment summaries. For M06, keep the ray and radiometric geometry fixed and first establish a physical mapping before relating the signed surrogate to optical depth. For M07–M08, preserve exact native issue and target timestamps and keep trajectory separation at the history level. The data can stress-test the mathematics and timing of the frozen framework. RGB/LWIR calibration, physical validation and independent forecast scoring remain outside scope.

## Prospective continuation costs

Estimates use T71's observed 0.278–0.284 seconds per step, native step counts per solver unit, and the existing immutable schedule. They exclude queue, upload and read-back time. They are planning estimates. No continuation is authorized or executed. A future run would need a separately approved restore of the t=60 checkpoint, the same history identity, unchanged numerical settings, preserved cursors and a newly frozen analysis plan. The T71 disposition remains fixed.

| Option | Extra GPU time | Added heuristic effective observations, K / scalar | Diagnostics-only storage | Full-field storage |
|---|---:|---:|---:|---:|
| Stop at 60 | 0 | 0 / 0 | No incremental storage | No incremental storage |
| Continue to 80 | ~40–50 min diagnostics, ~44–55 min full | ~4.6 / 3.7 | ~1 GB including terminal state. Plan 2 GB. | 182 targets, 61.07 GB frame bytes if all pass. Plan ~72 GB with checkpoint and overhead. |
| Continue to 100 | ~80–100 min diagnostics, ~88–110 min full | ~9.2 / 7.5 | ~1 GB including terminal state. Plan 2 GB. | 364 targets, 122.14 GB frame bytes if all pass. Plan ~134 GB with checkpoint and overhead. |

The effective-count estimates use 40–60 positive-lobe times and assume unchanged stationary dynamics. Continuation adds dependent elapsed time within the same history and supplies no independent replication. The archive already includes 62.57 GB from T71. Full-export byte estimates use the actual 335,546,401-byte serialized frames and stored next target. Do not assume future admission.

**Diagnostics-only** would retain native K, dissipation/injection, scalar half-variance and its two budget terms, OU band energy, vertical velocity variance, low-band velocity and scalar spectra, cross-production and advective transfer. Predeclare a sparse fixed point set and a small set of virtual path summaries at eligible times if they serve the mechanism question. These data could show whether half-variance relaxes and whether large-scale production or transfer changes. They cannot recover unsaved scalar fields, new rays or arbitrary paths, spatial subvolumes, unplanned joint observables or complete future forecast issue/target data. **Full-field** retains those choices and enables recomputation of field-derived quantities, at vastly higher storage and validation cost. Neither mode changes the original scientific disposition.

## Decision

1. **Proceed with exploratory M05 stochastic-model discrepancy analysis on existing T71 fields.** Start with the retained fixed-point and within-box path transition diagnostics and predeclare early/late sensitivity. This is the smallest action that tests whether an OU-style surrogate misses scale-dependent behavior, with zero additional DNS.
2. **Revise the qualification protocol prospectively before generating new histories.** Separate equilibration from stationary sampling variability and size the evaluation window or independent roster on explicit assumptions and declared power. Preserve T69/T71 dispositions and qualification limits.
3. **Consider a separately authorized t=80 diagnostics-only continuation only if resolving relaxation would change that decision.** The additional elapsed time can probe persistence and relaxation. It does not supply an independent trajectory or recover future unsaved fields. A t=100 or full-field extension has no current decision-based justification.

No continuation, new history, frozen M05–M10 change, Isaac restart or physical experiment took place.
