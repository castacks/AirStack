# Nonlinear forecast sensitivity

The calculation uses T81's spectral state, fixed M08 ray midpoints, and the
frozen M05 logistic. M07 channel admission, grid likelihood, normalized
issue weights and the complete M08 forecast policy are retained. Deterministic
Gaussian quadrature integrates an issue state and the exact conditional
future state for each horizon. A column is an issue–future marginal
calculation. There is no coherent multi-horizon trajectory in the quadrature.
The frozen policy independently compresses each marginal to 128 values
using the same weights and ranks. Separate disjoint integration blocks
define the reference distributions used in expected CRPS. Neither block
consists of additional simulated histories.

| Configuration | Matched issue ESS of 4,096 nodes | Mean at 0 s | Mean at 2 s | Mean at 6 s | Variance at 6 s |
| --- | ---: | ---: | ---: | ---: | ---: |
| C00 | 969.4 | .4515 | .4698 | .4904 | .03603 |
| C10 | 969.4 | .4515 | .4760 | .4947 | .03698 |
| C01 | 1082.0 | .4545 | .4666 | .4858 | .03261 |
| C11 | 1082.0 | .4545 | .4706 | .4866 | .03248 |
| C11 with λ₀=.20 | 1082.0 | .4545 | .4720 | .4876 | .03269 |
| C11 with β=.20 | 1082.0 | .4545 | .4688 | .4862 | .03251 |
| C11 with α=.75 | 1061.7 | .4541 | .4720 | .4887 | .03407 |

Temporal-only changes leave issue weights exactly invariant for each
matched spectrum. Changing the extended spectrum changes the distribution
of nonlinear issue burden and shifts ESS and node weights. Weight
total variation of .557 for C00 versus C01 is a paired quadrature-node
diagnostic. It depends on the common-node coupling and is not a
distributional distance between the two latent posteriors.

The clearest β sensitivity is the conditioned mean under the original
spectrum at 2 and 6 s. C10 raises the 2 s mean by .0062 and the 6 s mean
by .0043 relative to C00. Their largest 2,048-versus-4,096-node mean
differences across horizons were .00054 and .00029, respectively. With the
extended spectrum the C11–C01 mean differences are smaller and comparable
to the largest quadrature-prefix differences (.0049–.0056).
The 6 s C10–C00 variance contrast (.00095) and lower-quantile contrast
(.0092 in magnitude) are within their prefix discrepancies (up to .00247
and .0203). Those differences remain unresolved at this integration
resolution. The long-horizon means should approach 0.5 by stationary
Gaussian sign symmetry under the model. The extended arms' 48 s means
near .493 show residual quadrature error. Use the receipt for sensitivity
and convergence details across all horizons.

The frozen persistence policy repeats the whole issue marginal. The
matched cases remain conditioned, missing codes give flagged prior fallback,
and unknown range triggers abstention. The calculation also reports the
existing RGB/LWIR transmission threshold probabilities, using the frozen
dimensionless optics. The threshold probabilities are coarse at 128
marginal samples and can vary across quadrature prefixes.

At 6 s, expected burden CRPS for C00/C10 forecasts is .10775/.10788 under
the independent C00 reference integration and .10915/.10922 under C10.
Persistence gives .13916 and .14184 under those respective reference laws.
Within the four candidate arms, differences are small and sensitive to the
integration and compression. No candidate ranking is established. Expected
CRPS integrates the squared CDF difference plus the reference's integrated
Bernoulli variance, so it applies to the discrete compressed forecasts
without requiring a continuous density. The misspecified sweeping
comparator is restricted to Gaussian covariance recovery. The nonlinear
forecast integration uses the frozen OU-state interface.

[Full machine-readable comparison](results.json)

![Conditioned burden mean and variance across the four factorial configurations](forecast.png)
