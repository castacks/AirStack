# Parameter register and uncertainty

| Quantity | Status in T82 | Evidence needed beyond T82 |
| --- | --- | --- |
| $k_n=2\pi n/L$, conjugate multiplicity, midpoint response | Fixed by declared periodic geometry and Fourier convention | Verify actual sample geometry before transfer |
| $L$, phase velocity $U$, stationarity and DC partition | Prescribed from T80 and frozen M08 for the benchmark | Independent geometric and phase constraints, with stationary interval qualification |
| $\lambda_0$ and $\beta$ | Two rate parameters on known supported scales. Strongly anticorrelated on aggregated observations. | Multi-lag, multi-scale information with independently characterized noise |
| $\alpha$ | Bounded redistribution from original to illustrative extended spectrum. DC and total point variance fixed. | Spatial measurements with distinct transfer functions and empirical spectra |
| Sensor noise and cross-channel dependence | Prescribed SD and same-time correlation scenarios. Log SD nuisance sensitivity reported. | Calibrated spatial and temporal error covariance |
| RGB/LWIR response and extinction | Frozen synthetic forward assumptions | Independent physical calibration |

The T80 parameter register remains the implementation reference. T82 adds
$\alpha$ as an interpolation of the two existing spectra, with no fitted
individual harmonic powers. Under the tested low-dimensional support,
redistribution changes ray variance and affects inferential conditioning,
but the main near-degenerate direction is trading higher $\beta$ against
lower $\lambda_0$. Fixing the spectrum reduces the 10+24 m low-noise
correlated β bound from .583 to .553. For the same pair, the β–α
correlation is −.318 with known noise, and −.056 when noise scale is
estimated. Correlation is conditional on the declared geometry and
nuisance parameters. Unrestricted harmonic uncertainty was not tested.

On the noisily observed Gaussian population grid, the optimum exactly
recovers each matched factorial generating arm. The near-optimum sets are
substantially wider. For C11 under the 10 m ray, the set spans the full
tested β range [0, .8] and α range [.25, 1]. For 10+24 m these narrow to
[.2, .6] and the grid point 1, respectively. For that geometry the
constant-rate KL cost is .048 per block, compared with .0043 per block
for the single ray. The other two paired geometries still admit β=0
for C11 in the declared descriptive set. The exact population optimum
is not a finite-sample recovery guarantee.

The bounded T79 sweeping stress case gives a misspecified R1 grid optimum
at the lower rate boundary and β=0 for all geometries. Residual KL remains
.257–.348 per block. A preferred value on this grid does not identify the
sweeping mechanism. Previously exposed T73 path persistence and T74
band-dependent relaxation are consistent with sensitivity to band weighting,
phase and temporal envelopes. Their same-history evidence does not identify
β or validate T82 noise or geometry. The T74 two-band timescale ratio
combines mode weights and rates. No T78 evidence enters this analysis.

T83 adds two illustrative distributions along the weak rate direction,
with fixed and linked spectral redistribution. In the stationary one-issue
case the rate law conditional on the spectrum stays at its prior. The linked
example can shift marginal rate weights through spectral evidence. Admissible
finite-set envelopes carry no probability measure. [T83 uncertainty
decomposition](../tide-t83/UNCERTAINTY_DECOMPOSITION.md)
