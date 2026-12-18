# Conditional L1 image-domain models

| Arm | Normalization and encoding | Path term |
| --- | --- | --- |
| RGB-E0 | Divide 8-bit channel values by 255. Treat them as linear normalized signal. | Neutral .75 in all channels |
| RGB-E1 | Divide by 255, decode with the standard sRGB piecewise curve, mix in the assumed linear domain, and apply its inverse before rounding to 8-bit. | Neutral .75 in assumed linear signal |
| LWIR-E0 | Divide raw 16-bit codes by 65535 and assume a fixed affine response over the working interval. The same affine gain and offset must apply to scene and modeled path signal. | .75 in normalized code-equivalent signal |

An affine response preserves the blend under a common gain and offset.
That identity supplies the conditional LWIR model. The actual
LWIR response, path brightness and exposure/gain behavior remain
unidentified. No alternative thermal response was tested. T99 found
no RGB transfer metadata and documented the LWIR raw-code encoding.
Neither RGB assumption describes a verified source-camera transfer.

For supported pixels, apply `x' = x + (1−T)(.75−x)` in the working
domain. Transmission is T87 spectrally integrated with each band’s
quadrature weights. The interpolation table approximates only
precomputed T87 band averages as a function of the nonnegative
burden-weighted slant column. Camera spectral response and actual
airlight are unknown. The convex blend stays in range. Rounding is
the only quantization step after conversion. Zero optical depth
preserves the original integer codes exactly. Unsupported pixels and
right-view splat holes retain original codes. No sensor noise was
generated, so the original noise is neither duplicated nor
reconstructed as physical post-atmosphere noise.

The pre-existing left stereo depths determine the controlled
intervention. A nominal rectified left-to-right projection retains
the nearest depth on shared right pixel cells. This occlusion rule
leaves unmatched holes and cannot verify true dynamic visibility.
Unchanged holes and depth-edge artifacts can affect stereo scores.
Geometry is estimated again from the modified image pairs.

The T99 slab embedding uses camera-relative forward coordinates
and the unchanged M05/M08 advection and OU law. The same atmospheric
state is shared across modalities at equal timestamps. It models
neither a world-fixed 3D field nor a calibrated optical scene.
The issue latent state is supplied to P1 and P2 as an explicitly
simulated information ceiling. Forecasts use issue image quality,
state and scheduled elapsed time only. The future intervention uses
future native imagery and depths solely off line. Reference motion
is scorer-only. The 10 m transmission ratio is a fixed predictor
for crop image information. It supplies no pose, track-count or
covariance distribution.
