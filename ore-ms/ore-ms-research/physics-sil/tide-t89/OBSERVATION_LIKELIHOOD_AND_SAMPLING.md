# Observation likelihood and sampling

| Stage | T87 sensor law | Frozen M07 matched law |
| --- | --- | --- |
| Spectral transfer | Camera response applied to surface plus path radiance. Visible integrates photon-weighted radiance and QE; LWIR integrates spectral radiance in W m⁻² sr⁻¹. | Different material, illumination, air and spectral transfer. The visible statistic uses the frozen triangular spectral bands and gain convention. LWIR uses its own weighted band integral. |
| Sensor noise | RGB photoelectrons follow Poisson shot noise plus 2.45 e⁻ RMS Gaussian read noise. LWIR uses a local Gaussian band-radiance scale from the lens-adjusted NETD. | RGB uses fixed 45 e⁻ RMS read noise divided by its gain (6,500 e⁻ per model radiance unit). LWIR uses fixed 0.55 W m⁻² sr⁻¹. Both combine that scale with one quantization variance term. |
| Encoding | T87 12-bit RGB full-well scale and fixed 14-bit LWIR radiance window. T88 maps the thermal code to the 12-bit grid with fixed endpoints. | Interior codes decode linearly using cap 4,000/6,500 for visible and 110 W m⁻² sr⁻¹ for LWIR. M07 drops rail codes. The code fraction alone carries no radiance units. |
| Likelihood | Conditional probability mass per observed code. Integrate continuous or mixed sensor noise over each code's analogue bin. | Fixed-scale Gaussian kernel in the decoded model statistic. Each residual is dimensionless after division by its sigma. M07 normalizes over the finite burden grid; M08 applies the same admitted issue likelihood to its trajectory bank. M09 uses the corresponding encoded domain and learned checkpoint. |

For RGB code edges `a,b` in electrons, the conditional mass is the sum over
electron counts `n` of Poisson mass at `n` times
`Φ((b−n)/σ_read)−Φ((a−n)/σ_read)`. For LWIR, use the difference of Gaussian
CDFs at the two analogue radiance edges, then sum the native bins mapping
to each T88 code. The outside bins include saturated tails. Probability
masses are dimensionless and normalize to one. The spectral references
use the unchanged T87 quadrature data with independently evaluated scalar
transport, electron conversion and a finite-difference NETD derivative.
Temporal noise draws are independent conditional on the specified path and
scene. Shared atmospheric uncertainty enters through the common burden.
[Estimator](../../m07/estimate.py) · [T87 model](../tide-t87/OBSERVATION_OPERATOR_DERIVATION.md) ·
[T88 transfer](../tide-t88/DETECTOR_AND_PROJECTION_TRANSFER.md)

A continuous Gaussian with quantization variance can approximate a code
likelihood away from rails when the mean and variance have been qualified
on the same statistic. Shot noise may be approximated locally by a Gaussian
at high counts, with variance tied to the signal. Neither approximation
justifies the frozen mean or variance here. The decoded LWIR observation is
above the entire frozen matched prediction range, and T87 and M07 code
standard deviations disagree in all four channels. Replacing the code law
with contrast, direct transmission or candidate confidence would change
the inferred quantity.

## Sampling correction

The 18° common camera footprint restricts usable samples to 35 of PF1's
825 rays. At 10 m their pitch is 0.50 m. A denser native camera raster alone
cannot add PF1 rays because the frozen frontend pins the 20 px focal length
and raster. T88's target half extents are about 0.403 m and 0.307 m, so
only the center ray hits it. A predeclared 0.60 m half extent in both axes
puts the center and its eight neighbors on the target. The same physical
range, center, camera projection, material and detector minimum stay fixed.
M04 intersections matched the independent nine-ray mask exactly. This is
a geometric support result. A detector component still requires sufficient
contrast on those rays.
