# Coupled observation operator

```mermaid
flowchart LR
  G[M04 first-hit geometry] --> P[Surface identity and slant range]
  F[M05–M08 path burden] --> O[Scenario spectral extinction]
  H[Independent scene truth] --> P
  P --> R[Direct and path radiance]
  O --> R
  R --> C[Camera bands and detector codes]
  C --> B[M10 B01/B02 and A01 smoke]
  C --> Q[M09 admission check]
  Q --> T[T54 forecast admission or baseline fallback]
  B --> T
  H --> S[Scorer geometry only]
```

The M04 unit ray selects the nearest opaque rectangle. Its material defines
the surface term and its slant range `d` ends the atmospheric segment.
Foreground replaces the target wherever it is the first hit. Visible target
fraction uses first-hit target count divided by the clear target-ray count.
This fixture estimates visibility on sampled rays, without subpixel coverage.

```text
T(λ) = exp(−τ(λ))
L_cam(λ) = T(λ) L_surface(λ) + (1−T(λ)) S(λ)
L_surface,RGB = ρ E(λ)/π
L_surface,LWIR = ε B_λ(T_surface) + (1−ε) B_λ(T_ambient)
S_RGB = ω J_RGB
S_LWIR = (1−ω) B_λ(T_air) + ω B_λ(T_ambient)
```

(J_{
m RGB}) and the thermal ambient blackbody are prescribed illumination
closures. The Planck spectral radiance is evaluated in SI at wavelength in
meters and multiplied by 10⁻⁶ to express density per µm. Integrating
`L_λ` with dimensionless band response over µm gives W m⁻² sr⁻¹.
The diagnostic band-mean direct transmission divides the response-weighted
integral of `T` by integrated response. Total at-sensor radiance can increase
for a surface darker or colder than the path source.

RGB photoelectrons integrate `L_λ QE λ/(hc)` and multiply by
exposure, pixel area and assumed image-side optical throughput and solid angle.
The calculation uses a paraxial lens and omits vignetting and native ISP.
LWIR broadband radiance noise uses the local derivative of band-integrated
Planck radiance times the lens-adjusted NETD. Fixed linear windows round and
clip the two detector signals. [Spectral model](SPECTRAL_EXTINCTION_MODEL.md) ·
[Camera provenance](RGB_LWIR_SENSOR_SPECIFICATIONS.md)

Uncertainty sources retain distinct semantics. The temporal electronic draws
are conditionally independent given the modeled scene. The same burden and
geometry drive both observations, so model error can be correlated across
modalities. Quantization is deterministic. Fixed-pattern residuals, absolute
calibration and registration error need separate characterization.
