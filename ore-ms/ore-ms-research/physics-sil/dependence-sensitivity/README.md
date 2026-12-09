# M11-SIL-T61 stochastic dependence and forecast sensitivity

9 December 2026 UTC · ORE-MS-EXP-PER-001 · [T60 predecessor](../d6-replication-gate/README.md) · protocol frozen at `3a04f349f`.

**NO MATERIAL SENSITIVITY RESOLVED.** None of the three alternatives cleared the locked materiality test at +6 s. Spatial nonstationarity produced the closest result, narrowing the central 95% burden interval from 0.684 to 0.624. The paired forecast-bank interval for the change was [−0.0714, −0.0470], crossing the locked −0.050 margin. The four laws share exactly the same issue evidence. Shorter-horizon differences show what issue-only observations leave undetermined under these laws. The experiment used one synthetic issue and three parameterizations.

## Controlled laws

Let `x` be distance along the frozen ray in metres, `y` a separate crosswind coordinate in metres, and `ξ = x − ut` with the frozen `u = 1 m/s`. Let `Fτ(ξ,t) = φ(ξ)ᵀAτ(t)`, where `φ` is the frozen 64 m periodic real Fourier basis with variance weights (0.2, 0.5, 0.3). The five coefficients are independent stationary, unit-variance OU processes. The exact step is `A(t+Δ) = ρA(t) + sqrt(1−ρ²)Z`, with `ρ = exp(−Δ/τ)` and independent standard-normal `Z`. The frozen covariance is `K(ξ−ξ′) exp(−|t−t′|/6)`, where `K(s) = Σₖ wₖ cos(2πks/64)`. Its Gaussian field, logistic point transformation, 16 fixed midpoints and 10 m optical mappings are the common baseline.

| Arm | Physical hypothesis and mathematical change | Matched properties and limiting control |
|---|---|---|
| A · Spatial nonstationarity | Material entering the ray may share less longitudinal coherence with parts of the issue-time ray. Use `cos(θ) F6 + sin(θ) G6` with an independent copy `G6` and `θ = (π/2)[1−exp(−max(0,−ξ)/3 m) + tanh(y/2 m)]`. The covariance multiplies the frozen kernel by `cos(θ−θ′)`. As the transition in `θ` moves through the ray, pairs on opposite sides carry less covariance and the path variance can shrink. The 3 m and 2 m scales are illustrative. | The field is Gaussian with the same point variance everywhere. Set the rotation amplitude to zero to recover the frozen field. The illustrative additive angle gives the same correlation at the two equal-longitudinal crosswind probe pairs in this design. A model of downstream variation in transverse width would require an explicit `ξ,y` interaction. |
| B · Non-Gaussian dependence | Coherent intermittency may alter joint extreme transitions at identical one-point marginals and lag covariances. Multiply an independent 12 s Gaussian carrier by a sign switched by Poisson events of rate 1/24 s⁻¹. The odd-flip probability in an interval is `(1−exp(−2λΔ))/2`. For stationarity the initial sign can be fair and absorbed into the symmetric carrier, allowing the implementation to start at relative sign +1. | All single-time spatial laws match exactly. Since `1/12 + 2λ = 1/6`, all latent pair covariances also match. A two-time pair mixes correlations `+r` and `−r`. Its mixed fourth moment is `1+2r²`, greater than the covariance-matched Gaussian value `1+2(E[S]r)²` when both parities have weight and `r≠0`. Zero flip rate and a 6 s carrier recover the baseline. The global jump serves as a controlled dependence stress. |
| C · Multiscale relaxation | Distinct forcing memories may alter the conditional path distribution. Sum independent 2 s and 18 s OU fields with equal variance contributions. The temporal multiplier is `0.5 exp(−|Δ|/2) + 0.5 exp(−|Δ|/18)`. Its +2 s value is 0.631 versus 0.717 frozen, while +6 s is 0.383 versus 0.368. Fixed-world persistence also multiplies the transported spatial kernel. | Each single-time spatial distribution is unchanged. An orthogonal rotation of shared issue coefficients and innovations maintains the issue field. Setting both timescales to 6 s recovers the frozen law. |

These covariance laws are positive semidefinite by construction from independent stochastic features or, for B, by covariance matching. They preserve the exact issue path at `y=0`. For A, the rotation is zero along the issue path. For B, the relative sign is positive at issue. For C, the rotated components sum back to the issue coefficients. All arms therefore use the same four detector codes, likelihood and posterior issue weights. Within each law, the burden is the path average of the bounded pointwise logistic field. Its variance depends on the sum of pairwise burden covariances divided by 16². M08's monotone optical maps apply to that integral and propagate any change into transmission distributions.

## Frozen baseline and numerical comparison

The original M07 joint estimate on fixture `ray10-001` was 0.29405 with interval [0.23369, 0.35826]. Operational M08 reported conditioned ESS 319.615. The independent scalar reconstruction reproduced all 2,048 frozen paths and all 640 marginal draws across 0, 2, 6, 18 and 48 s within 2.78 × 10⁻¹⁶. It reproduced the OU decay and innovation variance within 1.12 × 10⁻¹⁶. Across the first 32 seed-fixed paths and all horizons, the maximum successive midpoint differences were 1.20 × 10⁻⁴ for 16 to 32 and 2.99 × 10⁻⁵ for 32 to 64. The experiment kept the operational 16-point support. [Independent audit](independent-audit.json) · [Frozen M08 scientific model](../../m08/SCIENTIFIC_MODEL.md)

The sensitivity calculations used a separate common 65,536-path PCG64 bank with the same M07 likelihood, giving ESS 9,672.98. Forecast initial coefficients use seed 61001 and future draws use that seed plus 1,000,000. The independently seeded synthetic truth roster accepted 13,722 of 131,072 issue prior proposals by rejection sampling against the maximum interpolated log-likelihood. The first 8,192 accepted issue states and an independent future RNG furnish law-specific truths. Forecast and truth rosters are disjoint. Random numbers and issue evidence are shared between arms within each roster. Coverage and scores use the same 128 mid-quantile draws as frozen M08. Forecast-bank contrasts use 16 equal batches. Scores use paired, IID synthetic history differences at each horizon, conditional on the computed forecast bank. Intervals are estimate ±3.5 Monte Carlo SE. The nested 16,384/32,768/65,536 prefixes document sensitivity to forecast-bank size. For the locked +6 s distributional contrasts, the largest change between the two largest prefixes was 0.00639, within the 0.020 bound. [Prospective lock](protocol.json)

### Forecast consequences

Entries in the first table are conditional mean / variance of dimensionless burden. RGB and LWIR transmission variances and quantiles, burden and optical exceedances, coverage, CRPS and event Brier scores for every horizon are in the retained report.

| Horizon | Frozen | A · Spatial | B · Switching | C · Multiscale |
|---|---|---|---|---|
| 0 s | 0.2975 / 0.00099 | 0.2975 / 0.00099 | 0.2975 / 0.00099 | 0.2975 / 0.00099 |
| +2 s | 0.3671 / 0.02042 | 0.3692 / 0.01976 | 0.3645 / 0.02054 | 0.3843 / 0.02474 |
| +6 s | 0.4489 / 0.03449 | 0.4585 / 0.02744 | 0.4476 / 0.03435 | 0.4483 / 0.03488 |
| +18 s | 0.5033 / 0.03741 | 0.5006 / 0.03796 | 0.5040 / 0.03749 | 0.5057 / 0.03751 |
| +48 s | 0.4994 / 0.03800 | 0.5015 / 0.03744 | 0.4994 / 0.03802 | 0.4998 / 0.03812 |

| +6 s law | Burden q02.5 / q50 / q97.5 | P(burden > 0.8) | P(RGB T < 0.55) / P(LWIR T < 0.88) | Burden coverage, frozen / law-aware | Paired CRPS gain, frozen minus law-aware [interval] |
|---|---|---:|---|---|---|
| Frozen | 0.124 / 0.442 / 0.807 | 2.97% | 54.13% / 48.43% | 94.17% / 94.17% | 0 [0, 0] |
| A · Spatial | 0.158 / 0.453 / 0.782 | 1.64% | 57.11% / 50.85% | 96.94% / 94.32% | +0.000615 [+0.000315, +0.000914] |
| B · Switching | 0.127 / 0.439 / 0.816 | 3.17% | 53.45% / 47.69% | 94.14% / 94.25% | +0.000017 [−0.000048, +0.000082] |
| C · Multiscale | 0.125 / 0.440 / 0.812 | 3.04% | 53.34% / 48.16% | 94.08% / 94.29% | −0.0000003 [−0.000031, +0.000030] |

A reduced prior latent ray-mean variance at +6 s from 0.869 to 0.686 and conditional latent ray-mean variance from 0.788 to 0.633. The effect is concentrated where the transported rotation passes through the ray. Its +6 s burden CRPS gain was positive under its own synthetic truth and below the 0.004 materiality margin. RGB/LWIR event Brier gains were 0.00121/0.00078 under the same law.

B increased +2 s prior point upper-decile persistence from 46.97% to 54.53% at fixed x = 5 m, y = 0, and high-to-low crossings from 0.02% to 4.46%. Paired 3.5-SE intervals for the differences were [+5.95, +9.19] and [+3.56, +5.34] percentage points across 6,607 common issue-high paths. At +2 s the conditional probability of path burden > 0.8 increased from 0.14% to 0.76%. The +2 s aggregate burden variance changed only from 0.02042 to 0.02054. The finite-tail difference persists despite nearly identical path variance.

C decreased +2 s prior point upper-decile persistence from 46.97% to 40.12% (paired difference interval [−8.45, −5.23] percentage points) and increased the +2 s central burden width from 0.544 to 0.593. Its +2 s LWIR event increased by 5.30 percentage points (paired bank interval [+3.96, +6.63] points). The +6 s changes were smaller. All +2 s endpoints here are descriptive under the prospective lock. The probabilities, coverage and scores assess only the specified synthetic laws and common observation model.

### Identifiability and existing evidence

The issue field and detector likelihood are identical in all four arms. The narrow M07 burden estimate is compatible with all of them and supplies no likelihood ratio between them. M08 marginal products encode the assumed future law. They can display different predictions, but cannot arbitrate between laws without independent future outcomes. Within this model family the issue-only indistinguishability is exact. The +6 s material forecast criterion remains unresolved, so the descriptive +2 s differences do not promote the task disposition.

| Existing evidence | Consequence for A, B and C |
|---|---|
| [T29 D6](../les-stochastic-discrepancy/README.md), [T34 D12](../d12-width-forecast/README.md), [T60 D6 gate](../d6-replication-gate/README.md) | The observed fixed-separation crosswind contrast challenges homogeneous transverse surrogates. A is compatible with the broader spatial-nonhomogeneity hypothesis, but this particular A has no equal-longitudinal crosswind contrast between the two probe stations. B and C leave spatial covariances unchanged at equal time, so neither addresses the contrast. The D6 history remains unreplicated and the T34 +50 ms scalar CRPS endpoint inconclusive. No longitudinal coefficient is estimated from either case. |
| [T47 tail design](../independent-tail-persistence/README.md) | The independent 25 ms tail-asymmetry test remains **BLOCKED**. A and C are jointly Gaussian. B is non-Gaussian across time and retains global sign symmetry. All three predict equal high-to-high and low-to-low persistence at mirrored quantile thresholds. A reproducible nonzero asymmetry on qualified support would challenge all three. An unresolved or symmetric result would leave differences in the overall rate and high-to-low crossings open. |
| [T50 TIDE audit](../tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md) | **INCONCLUSIVE** for same-time Gaussian rank-tail concordance. The eight-seed outer interval [−5.255, +6.997] pp crossed ±5 pp; two seeds failed the dependence check. All three same-time fields are Gaussian, so this check cannot distinguish their candidate mechanisms. |

Historical evidence motivated these hypotheses. No physical files were used for fitting, selecting parameters or confirming the alternatives. T34/T47 HOLD, T35 closure, T50 INCONCLUSIVE, T51/T52 calibration limitations and INT-17 HOLD retain their existing dispositions.

## Ranked discriminating experiments

1. **Separate transverse spatial structure from path averaging.** If a lineage-qualified D6 replica arrives, execute the T60 directional station test first. For a forecast discriminator, use independent scalar histories with matched native grid and sensor support, simultaneous transverse and longitudinal pairs, independently measured transport, and a common calibrated ray-integral reference. Freeze the separations and station roster before exposure to outcomes. Compare the stationary and location-dependent predicted covariance contrasts and their predicted ray variance on the same support. A station-dependent transverse contrast would falsify the particular additive transverse law used here if the modeled geometry predicts equal pair correlation. A covariance change with unchanged ray variance would challenge its proposed forecast relevance.
2. **Distinguish covariance from finite-tail transitions.** Obtain independently evolved matched histories with native simultaneous scalar and velocity at locked lags. Keep T47's symmetry endpoint and admission rules intact. A separate prospective endpoint can measure same-tail and opposite-tail transitions at matched measured covariance, with fixed quantiles, preregistered native lag support and history-level uncertainty. A switching law must predict both transition rates and equal-time joint moments. A matched Gaussian transition law within a prespecified equivalence bound would challenge the switching mechanism at those lags.
3. **Distinguish one relaxation scale from several after transport correction.** Obtain independent synchronized scalar and velocity trajectories covering lags shorter and longer than the candidate effective relaxation. Lock a co-moving coordinate map and its error budget, compare the predicted semigroup identity `ρ(Δ₁+Δ₂)=ρ(Δ₁)ρ(Δ₂)` with held-out covariance at resolved lags, and use separate recorded ray outcomes for forecast scoring. A repeated semigroup departure outside transport and measurement uncertainty challenges a single OU. A single-scale prediction within a prospective equivalence margin across supported lags would challenge a material multiscale contribution. The seconds in T61 and the millisecond PALM endpoints have no calibrated conversion.

## Reproduce and trace

From this directory, use Python 3.12.3 and NumPy 2.5.5. Set one BLAS thread for the byte-check environment. Fresh output directories are required.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B run_study.py /tmp/t61-first
python3 -B run_study.py /tmp/t61-repeat
python3 -B audit.py /tmp/t61-first /tmp/t61-repeat /tmp/t61-audit.json
cmp /tmp/t61-audit.json independent-audit.json
```

The full report and raw numerical arrays are in `/root/ore-ms-artifacts/t61/run1/` and the final repeat in `run3/`. With the repository manifest path, run `sha256sum -c` from `/root/ore-ms-artifacts/t61/`. The independent verifier uses scalar frozen reproduction, a separate impulse-response sampler, analytic covariance and Gaussian-mixture tail integrals, sorted prefix-sum and pairwise CRPS, and independent weighted summaries and uncertainty. It refuses asymmetric, nonfinite and indefinite covariance, duplicate rosters, unstable inputs and baseline mutation. All controls passed. Operational scope is limited to the frozen reproduction, while the alternatives run exclusively in this study. [Evidence hashes](evidence.sha256) · [Frozen source pins](sources.sha256) · [Numerical audit](independent-audit.json) · [Scientific status](../../M11_SCIENTIFIC_STATUS.md) · [Requirements traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv)
