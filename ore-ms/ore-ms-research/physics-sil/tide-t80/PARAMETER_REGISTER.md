# Parameter register

| Class | Parameters and units | Treatment |
| --- | --- | --- |
| Frozen M05 reference | $L=64$ m, weights $(0.2,0.5,0.3)$, $\tau=6$ s and $\sigma=1$ for the baseline | C00 recovers the centered stationary latent law. The 1 m/s advection fixture follows the existing M05 transport convention and M08 default. |
| Mathematical constants | $k_n=2\pi n/L$ in rad/m, conjugate multiplicity two, quadrature split $P_n/2$ | A single real DC mode uses $P_0$. Angular units are dimensionless in rate calculations. |
| Configurable candidate | $L$, $U$, $\sigma$, uniform latent mean, $\lambda_0=1/\tau>0$ in s⁻¹, $\beta\ge0$ in m²ᐟ³/s, positive harmonic powers | The lower-level model accepts explicit nonnegative modal powers. The factorial builder normalizes extended non-DC ratios against M05 and shares the DC rate and power across arms. |
| Illustrative verification | $\beta=0.4$ m²ᐟ³/s, extended ratios $5:3:4:2$, linear observation noise, geometry and horizons | Shared where applicable. These values define synthetic fixtures. |
| Empirical identification | Spectral support and powers, intercept, effective mixing, mean and regime dependence, phase speed | T80 estimates none. $C_m$ and $\epsilon$ enter as the single product $\beta=C_m\epsilon^{1/3}$. Separation requires independent evidence. |
| Physical calibration | Optical extinction and thermal map, radiometry, path geometry, sensor noise and applicability in physical regimes | Requires independently qualified physical measurements and observation models. |

The real DC coefficient is stochastically forced at $\lambda_0$, following
the frozen M05 zero harmonic. This differs from a conserved physical volume
mean. The model's uniform deterministic mean is separate from stochastic DC.

T82 records the spectral redistribution fraction, observation-noise nuisance
parameters and conditional uncertainty bounds in its [updated parameter
register](../tide-t82/PARAMETER_UNCERTAINTY.md).
