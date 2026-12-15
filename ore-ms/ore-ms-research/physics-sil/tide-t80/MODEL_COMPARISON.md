# Controlled candidate comparison

Use angular frequencies $k_n=2\pi n/L$, complex coefficients $A_n$ with
$A_{-n}=\overline{A_n}$, and a real centered $A_0$. Stationary power
$P_n=E|A_n|^2$ contributes $2P_n$ per positive harmonic to point variance.
The original positive powers are $(0.25,0.15)$. The illustrative extension
divides the same $0.4$ budget in the ratios $5:3:4:2$. Both use $P_0=0.2$
and deterministic latent mean zero, giving $P_0+2\sum_{n>0}P_n=1$.
A configurable common variance scales the whole budget by $\sigma^2$.
All identities are exact in real arithmetic and tested to floating-point precision.

| Arm | Stationary spectrum | Relaxation |
| --- | --- | --- |
| C00 | M05 | Constant |
| C10 | M05 | R1 |
| C01 | Extended | Constant |
| C11 | Extended | R1 |

The model uses $a_n=\exp[-(\lambda_n+i k_n U)\Delta]$,
$Q_n=P_n(1-|a_n|^2)$ and $Q_0=P_0(1-e^{-2\lambda_0\Delta})$.
The real and imaginary quadratures each receive innovation variance $Q_n/2$,
as implied by the T79 proper complex Wiener convention. Thus
$|a_n|^2P_n+Q_n=P_n$ for every rate. Equal-time covariance equals
$P_0+2\sum P_n\cos(k_n d)$ and is identical within each matched-spectrum pair.
The ray-length effect follows from integrating that covariance over both path
coordinates. For a length $h$, the variance is
$h^2[P_0+2\sum P_n\operatorname{sinc}^2(k_n h/2)]$, with unnormalized sinc.
At a full period the nonzero modes cancel. As $h\to0$, its average variance
approaches one. Independent quadrature verifies point-to-ray and ray-to-ray terms.

Each mode's covariance at signed lag $s$ is
$P_n e^{-\lambda_n |s|-ik_nUs}$. With geometry translated by $Us$, a point
weights the exponential envelopes by modal power and a ray weights them by
modal power times squared response. The constant-rate persistence is the same
for every co-moving geometry. R1 separates the modal decay rates, and the
spectrum and ray length affect the mixture. See [per-mode results](verification.json).

## Factorial effects

Use a stationary prior in every arm, with common DC and shared base units.
Condition at issue on a point at 3 m and a forward 8 m ray average at 17 m.
The corresponding values are 0.4 and −0.25 with noise variances 0.06 and
0.09 and covariance 0.015. Forecast two 10 m integrals, forward from 3 m
and backward from 20 m, at 0, 2, 6, 18 and 48 s. The stationary priors share
the same mean and point variance. Each arm uses the modal covariance defined
by its factor levels. Ensemble tests reuse seed 8080 across arms.

Effects use C00 as the reference. $T=C10-C00$, $S=C01-C00$, and
$I=C11-C10-C01+C00$. All effects and both forecast rays at every horizon
are supplied in the JSON alongside the arm-level results.

| Metric | C00 | C10 | C01 | C11 | T | S | I |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Point variance | 1 | 1 | 1 | 1 | 0 | 0 | 0 |
| Spatial covariance at 8 m | .55355 | .55355 | .12612 | .12612 | 0 | −.42743 | 0 |
| 10 m integral variance | 87.62948 | 87.62948 | 71.61438 | 71.61438 | 0 | −16.01510 | 0 |
| Co-moving point persistence at 6 s | .36788 | .23301 | .36788 | .20535 | −.13487 | 0 | −.02766 |
| Co-moving 10 m average persistence at 6 s | .36788 | .24027 | .36788 | .23416 | −.12760 | 0 | −.00612 |
| Conditional integral variance at 6 s, ray 1 | 76.65476 | 82.91522 | 63.17514 | 68.46281 | 6.26046 | −13.47961 | −.97279 |
| Conditional integral variance at 6 s, ray 2 | 80.18847 | 83.47006 | 69.39401 | 69.87772 | 3.28159 | −10.79446 | −2.79788 |

Integral variances have units of latent scalar squared times metres squared.
Spatial and integral variance changes reflect the redistribution of energy
across the fixed point-variance budget. Conditional variances also reflect
how each prior propagates the information in the issue measurements. These
are synthetic behavior comparisons. Observed predictive accuracy is outside
their scope.

The state dimensions are 5 and 9. On this machine, the two-observation,
ten-target condition-and-forecast calculation took about 2 ms per call per
arm, using the best of three 80-call batches with one BLAS thread. Timing is
descriptive. Issue innovation condition numbers span 1.29–1.49, and the
smallest predictive covariance eigenvalue across the four arms was about
1.83 in this fixture. The conditioner uses Cholesky solves and Joseph-form
covariance, and forecast blocks propagate the earlier state covariance.
Symmetry, positive semidefiniteness and cross-horizon moments also have
independent checks. Singular noiseless innovation matrices require redundant
rows to be removed or a separate support-aware conditioner.
