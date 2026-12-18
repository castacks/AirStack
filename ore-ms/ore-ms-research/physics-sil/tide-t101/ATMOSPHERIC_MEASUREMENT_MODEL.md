# Issue-time atmospheric measurement

One separately simulated photometer observes a fixed T87 target
on the T90 10 m camera-forward ray. Its timing packet declares
coincident exposure end, availability and issue cutoff at the
recorded left-image timestamp. The synthetic measurement is available
by construction. Real MS² exposure timing is still qualified.

The nominal likelihood is [frozen T90](../tide-t90/CANDIDATE_LIKELIHOOD_DERIVATION.md).
RGB conditional means are photoelectrons, with Poisson shot noise
plus independent zero-mean Gaussian read noise (2.45 e⁻ RMS).
LWIR is integrated band radiance in W m⁻² sr⁻¹, with independent
NETD-derived Gaussian radiance noise (SD 0.0193684 W m⁻² sr⁻¹).
Conditional analogue RGB variance is mean electrons plus squared
read noise. All four channels share burden, and independence applies
to residual noise conditional on the fixed target and sensor state.
In the higher-noise arm, Gaussian read and LWIR SDs are doubled.
Poisson means and their signal-dependent variance remain unchanged.

T87 computes signal including surface and path contribution. The
upper scenario spectral column at 10 m is exactly represented by
evaluating T90 at effective burden `b × .0113 / .024`. This is a
dimensionless change of likelihood coordinates, with sensor units and
particle state unchanged. T87 rounds RGB to 12 bits and LWIR to
14 bits, then T88 adapts the latter to 12 bits. Likelihoods integrate
the corresponding bin masses at each state. Existing T90 rules
omit clipped and missing codes from conditioning. The RGB higher-noise
likelihood retains the Poisson-PMF convolution and changes only the
Gaussian bin integration. The LWIR higher-noise likelihood retains
the native adapted bin edges and changes only its Gaussian SD.

The frozen M08 bank RNG and evolution reconstruct all 2,048 issue
coefficient vectors. Every reconstructed trajectory is checked against
the original bank. T90 grid interpolation normalizes importance
weights. T90's existing prior fallback is retained. Report ESS as
`1/sum(w²)`, normalized ESS as ESS/2048, and maximum normalized
weight. Candidate and issued diagnostics distinguish concentration
before a fallback from the uniform prior delivered after fallback.
The T90 historical 170.20/2048 (8.31%) is context. It is neither a
qualification threshold nor evidence that any posterior forecasts well.

Persistence and OU forecasting share the same measurement-conditioned
coefficient samples. P1 carries those coefficients while using
the unchanged advection. P2 adds the frozen OU law. P0 carries
observed issue image information. Its environmental diagnostic
carries the current posterior burden. P3 alone receives the true
issue coefficients. Its rephasing to the issue frame permits common
OU innovations while preserving the T100 conditional law. Future
recorded imagery and depth are offline intervention/scoring inputs.
The issue photometer is simulated separately from recorded codes.
No physical photometer, camera response or empirical atmosphere is
inferred. [L1 image-domain scopes](../tide-t100/IMAGE_DOMAIN_OBSERVATION_MODEL.md)
