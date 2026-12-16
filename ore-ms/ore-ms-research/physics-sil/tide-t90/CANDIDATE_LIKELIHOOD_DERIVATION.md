# Candidate likelihood derivation

The observation consists of four integer codes in the T87 domain after the
fixed T88 conversion. Each code is dimensionless. For a hypothetical mean
burden on the 10 m target ray, T87 computes the band-resolved surface and
path terms under the existing scenario extinction and response. Predicted
RGB signals are mean photoelectrons. The LWIR signal is band radiance in
W m⁻² sr⁻¹. The primary geometry and code draw come from T89.
[T87 derivation](../tide-t87/OBSERVATION_OPERATOR_DERIVATION.md) ·
[T89 likelihood analysis](../tide-t89/OBSERVATION_LIKELIHOOD_AND_SAMPLING.md)

For a visible bin with edges `a,b` in electrons, use

```text
P(code | burden) = Σ_n Pois(n; μ_e) [Φ((b−n)/σ_read) − Φ((a−n)/σ_read)].
Var(analogue visible signal | burden) = μ_e + σ_read².
```

For LWIR, integrate the Gaussian radiance distribution (local NETD-derived
scale) between the first and last native bin edges that map into the
adapted code. Both laws place clipped probability in the rail bins.
Conditioning omits rails and absent codes under the frozen eligibility
convention. The implementation sums log bin masses across usable channels
and evaluates normal tails with reflected log-CDF differences. It includes
Poisson and bin normalization without using a fixed variance or a Gaussian
approximation for shot noise.

Channel noise is independent **conditional on** burden, scene and the
fixed sensor parameters. All channels observe the same burden in the
candidate posterior. Marginal errors can be dependent through that shared
state. No optical, material, registration, timing or calibration uncertainty
is marginalized. The nominal T87 homogeneous thin-fog scenario, fixed
camera settings and declared 10 m geometry limit the claim. Its conversion
from burden to optical depth remains assumed. The likelihood describes
encoded observations and supplies no probability of candidate correctness.
