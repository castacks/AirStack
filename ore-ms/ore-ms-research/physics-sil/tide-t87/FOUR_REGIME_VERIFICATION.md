# Four-regime verification

Central ray at column 16, row 12. Transmission is the band mean of the
direct-beam fraction. Contrast compares a still-visible target ray (18, 12)
to the nearby background ray (22, 12).

| Regime | Target rays visible | Center first hit | Range | Center green / LWIR direct fraction | Green / LWIR contrast (W m⁻² sr⁻¹) |
| --- | ---: | --- | ---: | ---: | ---: |
| Clear | 63/63 | Target | 10 m | 1.0000 / 1.0000 | 0.1364 / 8.5526 |
| Fog | 63/63 | Target | 10 m | 0.8872 / 0.9266 | 0.1213 / 7.9474 |
| Solid | 28/63 | Foreground | 4 m | 1.0000 / 1.0000 | 0.1364 / 8.5526 |
| Fog + solid | 28/63 | Foreground | 4 m | 0.9533 / 0.9699 | 0.1213 / 7.9474 |

The shorter fog path has higher transmission at the obstructed center, and
the detected surface there is foreground. The spectral and total radiance
values for all bands, including emitted/scattered path radiance, are in
[evidence.json](evidence.json).

![Fixed-scale RGB code and LWIR radiance comparison](four-regimes.png)

## Section 10 checks

| # | Independent control or comparison | Result |
| --- | --- | --- |
| 1 | Clear reference computed from surface values and scalar Planck integration | Maximum absolute radiance error 2.84 × 10⁻¹⁴ W m⁻² sr⁻¹. Path source exactly zero. |
| 2–3 | Band bounds and nine ordered optical depths evaluated at spectral nodes | Nominal fixture band means span 0.8629–1.0000. Direct spectral transmission decreases across the ordered sweep. |
| 4 | Flat-spectrum integral against width × density | Absolute integral error 2.78 × 10⁻¹⁷ W m⁻² sr⁻¹. |
| 5–6 | Planck using separate radiation constants, plus independent emitted and reflected band integrals | Maximum point relative error 7.77 × 10⁻¹⁶. Maximum component error 8.88 × 10⁻¹⁶ W m⁻² sr⁻¹. |
| 7–9 | Compare to integer truth regions and independently projected slant lengths | 35 target rays replaced by opaque foreground, 28 visible. Maximum slant error 3.55 × 10⁻¹⁵ m. |
| 10 | Independent spherical-Bessel Mie series in three regimes, and visible versus thermal spectral checks | Maximum efficiency difference 1.54 × 10⁻¹¹. |
| 11 | Electron variance, exposure doubling and LWIR finite-difference radiance derivative | RGB variance ratios 0.9959 and 0.9983. LWIR σ = 0.01937 W m⁻² sr⁻¹. |
| 12 | 12-/14-bit midpoint, limits and out-of-range inputs | Expected round-and-clip codes in both modes. |
| 13 | Isothermal equilibrium and numerical integration of independent scalar slab source | Maximum spectral equilibrium error 1.78 × 10⁻¹⁵ W m⁻² sr⁻¹ µm⁻¹. Slab error at float precision zero. |
| 14 | 12/128 wavelength/radius Gauss orders versus 20/192 across the declared sweep | Maximum relative total-radiance difference 8.70 × 10⁻⁵, maximum absolute band-transmission difference 1.61 × 10⁻⁴. These are observed numerical refinement bounds over the fixture. |
| 15 | Seeded noisy rasters, repeated | All four SHA-256 digests matched. |

The initial 48-node radius integration missed the convergence threshold.
Increasing to 128 nodes met the existing tolerance. The highest scale used in
the final sweep is 0.028 m⁻¹ per unit burden so the scenario sweep and the
frozen 10 m burden samples stay within the 0.30 spectral optical-depth cap.

Regressions passed for frozen M04–M09 and M10 package hashes and the T57/T58
source manifests. The M04 independent replay verified 5,610 geometry rays
with zero label mismatches. T54 verified 25 cases and 191 exact replay files.
All 11 T08 tests passed. Interface outputs reproduced under two Python hash
seeds. [Interface evidence](smoke.json)
