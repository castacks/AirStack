# Spectral extinction and atmospheric source

The reference aerosol is homogeneous liquid-water fog with spherical droplets
and a truncated lognormal **number** distribution. The radius sweep represents
three scenario populations. The visible and infrared extinction of water fog is
size- and wavelength-dependent. [Deirmendjian, 1964](https://doi.org/10.1364/AO.3.000187)

Use Hale–Querry liquid-water optical constants at 25 °C, piecewise linear in
wavelength for real and imaginary refractive indices. The simulation uses
Lorenz–Mie efficiencies for independent spheres in air of refractive index
approximately one. The solver uses the absorbing `n − ik` sign convention.
Visible loss is predominantly scattering. In the LWIR, absorption and
scattering both contribute. [Hale and Querry](https://doi.org/10.1364/AO.12.000555) ·
[Optical constants data subset](water.csv)

```text
C_e(λ) = E_r[π r² Q_ext(m(λ), 2πr/λ)]           [m² per droplet]
C_s(λ) = E_r[π r² Q_sca(m(λ), 2πr/λ)]           [m² per droplet]
N = α b / C_e(0.55 µm)                          [droplets m⁻³]
κ_e(λ) = N C_e(λ),  κ_s(λ) = N C_s(λ)            [m⁻¹]
κ_a = κ_e − κ_s,  ω = κ_s / κ_e,  τ = κ_e d
```

Here `b` is dimensionless M08 burden and `α` is the assumed 550 nm extinction
per unit burden in m⁻¹. The mapping requires burden on the same path, or an
explicit homogeneous-scene assumption for the authored fixture. The frozen
128-member M08 burden marginal is propagated to transmission and radiance
only on its declared 10 m support, using the fixture target as the illustrative
surface boundary.
Its original transmission columns use the frozen M05/M07 mapping and are
incompatible with the fog conversion. A single marginal cannot establish
spatial covariance or provide independent samples for pixels or shorter paths.
[Parameter register](parameters.json) · [Sensitivity rows](evidence.json)

The slab uses a prescribed direction-independent scattering source and
isothermal absorption/emission. This omits angular detail, spatial variations
in illumination, gas lines, and multiple scattering. The model refuses paths
whose sampled spectral optical depth exceeds 0.30. For a straight Poisson
interaction path, the probability of two or more interactions at that limit is
approximately 3.7%. This proxy does not bound multiple-scattered radiance at
the sensor. Smoke, dust, droplets with other compositions or much denser fog
require their own optical properties and transport checks.

![Mie extinction normalized at 550 nm](spectral-extinction.png)
