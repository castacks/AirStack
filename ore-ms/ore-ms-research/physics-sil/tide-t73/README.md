# T73 frozen M05 discrepancy test

13 December 2026 UTC · baseline 7f653de39 · **M05 STRUCTURAL DISCREPANCY IDENTIFIED** under the declared nondimensional latent-field comparison. T71 remains **NUMERICALLY INVALID UNDER THE LOCKED T71 CRITERIA**. T72 remains exploratory. This is a single within-history assessment. There is no independent forecast validation.

[Fixed protocol](protocol.md) · [Comparison figure](comparison.png) · [Numerical receipt](results.json) · [Analysis](compare.py) · [Plot renderer](plot.py)

## Exact null and identifiable quantities

The frozen stationary optical coefficients solve $dA=-(A-\mu)\,dt/\tau+\sigma\sqrt{2/\tau}\,dW$, independently for the constant mode and each sine/cosine pair. The exact transition retains $\exp(-s/\tau)$ times the centered issue coefficient and adds independent Gaussian noise of SD $\sigma\sqrt{1-\exp(-2s/\tau)}$. The longitudinal Eulerian covariance is $\sigma^2 e^{-|s|/\tau}K(h-us)$, with $K(h)=0.2+0.5\cos(2\pi h/L)+0.3\cos(4\pi h/L)$. The nominal arm uses $L=64$ m, $u=1$ m/s and $\tau=6$ s. The externally forced mean switches and separate air-temperature field are outside this stationary optical-latent comparison. [M05 model](../../m05/SCIENTIFIC_MODEL.md) · [M08 configuration](../../m08/config.json)

Map one periodic DNS x-length to one unit Fourier phase period. Compare the signed scalar directly to the **latent** field after a common affine normalization. Fit a point mean (−0.319) and SD (2.232) on 40–45 in z cells [0,64). Fit one time conversion for M05, giving $\tau=2.292$ in solver units while preserving the frozen $u\tau/L=0.09375$. No physical seconds or metres are inferred. The local spatial sensitivity instead fits the phase at eight cells, stretching it by **2.229×** without asserting full-box periodic equivalence. The primary longitudinal map uses x. Comparing the same kernel to y/z is a directional reference, since the frozen model specifies one spatial dimension.

For 16 equally weighted phase samples $j/256$, define $H_n=\sum_{j=0}^{15}\exp(2\pi i n j/256)/16$. The segment-to-point variance ratio is $\sum_n w_n|H_n|^2$ because $\sum_n w_n=1$. At actual lag $s$, point correlation is $e^{-s/\tau}\sum_n w_n\cos(2\pi n u s/L)$. Segment correlation uses weights $w_n|H_n|^2$ in the same sum and divides by their sum. Under **strict separability without advective translation**, the normalized correlations of the point and any fixed linear average are identical. Under **actual M05**, filtering the spatial harmonics gives a small nonzero difference. The conditional latent observable has mean $\mu+\rho(s)(Y-\mu)$ and variance $V[1-\rho(s)^2]$ given its directly observed issue value. This two-time conditional does not assume that the observable is a Markov state.

M07 instead estimates a path mean of a logistic-transformed field from accepted RGB/LWIR codes, with constrained nuisance variables and a model likelihood. M08 reweights the five-coefficient Gaussian prior with that likelihood and evolves whole trajectories for forecasts at 0, 2, 6, 18 and 48 seconds on a physical 10 m longitudinal reference ray. Directly conditioning on signed DNS point values or 16-cell periodic segment averages does not recreate that likelihood, geometry, sufficient state or physical clock. Extinction, physical concentration, temperature, optical burden, sensor calibration and independent M08 skill are not identifiable here. [M07 scientific model](../../m07/SCIENTIFIC_MODEL.md) · [M08 state sufficiency](../../m08/STATE_SUFFICIENCY.md)

## Spatial discrepancy

The primary time holdout is 45–60. Assess 40–50 separately with the first half reserved for training and with a held slab using concurrent calibration times. The two slabs are z cells [0,64) and [128,192), separated on the periodic axis by π between centers and π/2 between edges. A same-(x,y) half-period point shift gave correlations about **0.25–0.27** in the two slabs over 45–60. These are dependent strata. Z-shifted pairs can cross slab boundaries and are reported as directional comparisons from slab anchors.

| Time-holdout quantity | DNS | Frozen M05 | DNS minus M05 |
|---|---:|---:|---:|
| x covariance at 8 cells | 0.815 | 0.968 | −0.153 |
| x covariance at 16 cells | 0.643 | 0.874 | −0.231 |
| x covariance at 32 cells | 0.402 | 0.554 | −0.152 |
| x covariance at 64 cells | 0.067 | −0.100 | +0.167 |
| Segment/point variance | 0.916 | 0.979 | −0.063 |
| Longitudinal energy in harmonics n≥3 | 25.4% | 0 | +25.4 percentage points |
| Upper-quartile Gaussian-threshold co-exceedance at x lag 16 | 0.602 | 0.744 | −0.142 |
| Standardized point excess kurtosis | −0.089 | 0 | −0.089 |

Covariances are normalized Pearson estimates. The frozen local-phase sensitivity predicts **0.845, 0.467, −0.170, −0.042** at the same separations and variance ratio **0.900**. Matching one short lag improves the variance ratio and misses the covariance at other distances. At 64 cells the y/z references are **0.293/0.343**. The longitudinal spectral test uses complete periodic x lines. The forbidden energy fraction ranged from **20.4–30.0%** across held-out frames, and pooled to **24.9%** and **26.5%** in the two slabs. This directly contradicts the nominal period-matched two-harmonic spatial support, independently of time conversion or amplitude fitting. An alternative non-period-matched phase can leak Fourier power across a finite box. The zero-energy statement applies to the declared period match.

The homogeneous model predicts the same normalized longitudinal kernel and the same population marginal variance everywhere. The two slabs' point SDs differed (**2.344 vs 2.133**) while their normalized x correlations at 16 and 32 cells nearly matched (**0.638/0.390 vs 0.643/0.386**). Across chronological strata within the held slab, point SD ranged **1.708–2.732** while x lag-16 correlation stayed **0.622–0.665**. At lag 64, covariance did vary across both time and directions and changed sign across strata. This supports realized variance heterogeneity and rejects the fixed spatial kernel as an exact DNS representation. A stable location-dependent *population* covariance is unresolved. Differences in local scales and shape must be treated separately.

Matching the DNS correlation in a bivariate Gaussian predicts upper co-exceedance **0.565**, versus **0.602** observed. This is a much smaller discrepancy than against the frozen kernel. In the held slab by chronological stratum the observed minus correlation-matched Gaussian discrepancies were **+0.021, −0.019, +0.087**. Point excess kurtosis there was **+0.353, +1.101, −0.451**. The normal standardized 3-SD exceedance is 0.270%; the corresponding held-slab values were about 0.7%, 1.1% and 0.04%. Conditional dependence and tails change with the variance regime. Sampling uncertainty for these spatial and tail contrasts is not estimable as a population interval from one history. Frame ranges and slab/time sensitivities are reported in the receipt. No threshold was imposed after observing the outputs.

## Exact time-lag comparison

Pairs use the native difference of target and issue timestamps, with both endpoints within each chosen stratum. All point and segment locations are carried together through deletion of contiguous 2.2-unit time blocks. Ranges are dependence sensitivity checks only. At lag 4.403, the five-unit strata contain just five or six overlapping issue times, and stratum-specific uncertainty is not estimable.

| Lag | Holdout DNS point / segment | Exact M05 point / segment | DNS Δρ | Exact M05 Δρ | Excess Δρ and deleted-block range |
|---:|---:|---:|---:|---:|---:|
| 0.110 | 0.944 / 0.968 | 0.952 / 0.952 | 0.0246 | <0.0001 | +0.0246 [0.0232, 0.0261] |
| 0.550 | 0.690 / 0.757 | 0.773 / 0.773 | 0.0677 | 0.0002 | +0.0675 [0.0635, 0.0739] |
| 1.101 | 0.540 / 0.600 | 0.577 / 0.578 | 0.0604 | 0.0007 | +0.0597 [0.0542, 0.0667] |
| 2.202 | 0.378 / 0.408 | 0.287 / 0.289 | 0.0298 | 0.0017 | +0.0281 [0.0224, 0.0429] |
| 4.403 | 0.223 / 0.245 | 0.032 / 0.034 | 0.0223 | 0.0017 | +0.0206 [0.0003, 0.0320] |

The separable null predicts zero in every row. Exact advected M05 gives at most about **0.0020** absolute Δρ over the dimensionless lag search for the primary map and **0.0099** after the local spatial fit. Changing the time conversion moves the predictions along these curves. Across the time holdout, both nulls underpredict the short-lag aggregation difference. At 0.550 the excess is **+0.0555** in the held slab and remains positive when deleting time blocks. At 1.101 the held slab over 40–50 instead had Δρ **−0.0183**, while mid and late strata had **+0.0583/+0.0481** in that slab. At 2.202 and 4.403 the held slab over 45–60 gave **−0.0022/+0.0060**, with deleted-block ranges overlapping the exact M05 contrast. Thus there is a supported short-lag space-time discrepancy in the mapped history. Advection and averaging in the frozen two-harmonic model explain a small part. Long-lag point-versus-segment differences are unresolved and do not identify multiple relaxation constants.

The signed point/segment discrepancies at 0.550 are **−0.083/−0.016** and at 4.403 **+0.191/+0.211** with the frozen training fit. Halving or doubling the fitted time scale changes the point prediction at 1.101 from the nominal 0.577 to **0.287 or 0.773** and the point prediction at 4.403 to **−0.004 or 0.287**. Matching an isolated correlation cannot identify the time law. Locally recalibrated M05 times were **1.70, 2.54, 2.51** across 45–50, 50–55 and 55–60. Changes in pooled correlations can reflect advected spatial structure, evolving variance or actual mode-dependent temporal dynamics.

### Conditional dynamics and forecasts

At lag 1.101, the entries below are the observed and M05 conditional probability of a target above the training upper quartile, given an issue above that quartile. The difference in parentheses is DNS minus M05. Additional issue quartiles, conditional signed means, exact-lag predictions, and held-slab rows are in the receipt. Thousands of sample pairs share locations and issue times. Conditional probability confidence intervals are not estimable from this history.

| Assessment | Point observed / predicted (difference) | Segment observed / predicted (difference) |
|---|---:|---:|
| 40–50 held slab | 0.571 / 0.530 (+0.041) | 0.509 / 0.519 (−0.010) |
| 45–50 temporal holdout | 0.560 / 0.527 (+0.033) | 0.598 / 0.527 (+0.071) |
| 50–55 | 0.658 / 0.529 (+0.129) | 0.673 / 0.534 (+0.139) |
| 55–60 | 0.684 / 0.609 (+0.075) | 0.697 / 0.612 (+0.085) |
| 55–60 held slab | 0.751 / 0.619 (+0.132) | 0.736 / 0.600 (+0.136) |
| 55–60 in-sample recalibration with local quartiles | 0.571 / 0.494 (+0.076) | 0.591 / 0.505 (+0.086) |

For the late stratum the fixed-calibration standardized conditional residual SD at this lag was **1.256/1.151** for point/segment against the nominal 1. Re-estimation within that stratum reduced it to **1.067/0.975**, consistent with an important variance-regime effect. Higher conditional upper-quartile persistence survived this adjustment, with changed thresholds. That is compatible with residual temporal dependence or conditional shape effects and does not identify a transition-law revision. Over 45–60, a fixed-calibration residual–issue correlation of **0.197/0.218** at lag 4.403 is consistent with M05 decaying too fast there. Adjacent overlapping forecast residuals were strongly correlated (about **0.90/0.94** at 1.101). This prevents treating the scores or conditional counts as independent.

| Lag | Point CRPS, M05 / persistence / single exponential | Segment CRPS, M05 / persistence / single exponential |
|---:|---:|---:|
| 0.110 | 0.1640 / 0.2049 / 0.1661 | 0.1272 / 0.1531 / 0.1271 |
| 0.550 | 0.3882 / 0.5483 / 0.3884 | 0.3351 / 0.4662 / 0.3343 |
| 1.101 | 0.4648 / 0.6945 / 0.4655 | 0.4248 / 0.6187 / 0.4227 |
| 2.202 | 0.5355 / 0.8287 / 0.5334 | 0.5093 / 0.7765 / 0.5026 |
| 4.403 | 0.6036 / 0.9504 / 0.5968 | 0.5798 / 0.9023 / 0.5691 |

Lower CRPS is better. Scores use calibration point-SD units and the same holdout cases. The single exponential fit uses calibration times **1.887/2.021** for point/segment and separate calibration marginals. M05 improves descriptively over a deterministic persistence distribution. Its differences from a calibrated Gaussian single-timescale law are small. At lag 4.403, M05 minus single-exponential CRPS was **+0.0067/+0.0107**, with deleted-block ranges **[+0.0053,+0.0085] / [+0.0088,+0.0120]**. In the late stratum at lag 1.101, M05 CRPS changed from **0.5784/0.5209** to **0.5717/0.5175** after diagnostic local refitting. Single-exponential scores were **0.5792/0.5223** fixed and **0.5722/0.5162** refitted. These differences illustrate variance sensitivity and alternate calibration, with no deployable refit or evidence of generalizable forecast improvement.

## Decision and bounded T74 proposal

1. **Broader longitudinal spatial support is the smallest supported candidate change.** Consider one additional homogeneous spectral band while retaining the low modes and the Gaussian conditional construction. This targets measured covariance loss and the point-versus-path averaging discrepancy, which can materially affect phase-informed path forecasts.
2. **Regime-dependent marginal scale is plausible.** Test variance-sensitive alternatives against temporal holdout and separate histories before adding a location-dependent covariance law. The observed spatial slab differences are largely marginal at short longitudinal lags.
3. **Multiple relaxation scales and non-Gaussian or state-dependent innovations remain unresolved.** Advective averaging, evolving variance and the short dependent window can account for parts of these findings. Do not change frozen M05.

A bounded offline T74 could compare **phase-aligned autocorrelation in the original low Fourier modes versus the additional resolved band**, using identical slab/time splits and fixed calibration. This directly tests whether adding spatial modes with a common co-moving OU relaxation can account for the aggregation effect, or whether different band decay remains necessary after removing translational phase. Freeze the band, phase-alignment rule and uncertainty method prospectively. Retain T71's failed status and stop at exploratory discrepancy. No model revision, DNS run or physical validation is authorized here.

## Reproduction

Use the local directory restored from the [T71 verified archive](https://app.box.com/folder/446736911841) as RUN. Run the following in a NumPy/PyTorch environment and render with Matplotlib.

```bash
CUDA_VISIBLE_DEVICES='' OPENBLAS_NUM_THREADS=1 python3 compare.py RUN results.json
python3 plot.py results.json comparison.png
```

The archive's native ledger hash is recorded in the receipt. The full cohort's point and segment autocorrelations reproduce T72 at all five lags. The plots display descriptive contrasts and time-block sensitivity, with no independent inferential intervals.
