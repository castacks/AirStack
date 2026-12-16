# Detector and projection transfer

| Boundary | Qualified representation |
| --- | --- |
| T87 RGB | Linear photoelectron simulation, fixed 4 ms exposure and unity relative gain. R/G/B order, `uint16` storage for native simulated 12-bit codes. |
| T87 LWIR | Radiance over T87's fixed blackbody endpoint window (280–330 K), quantized to 14 bits. No AGC, display normalization or temperature-linear camera product. |
| PF1 raster | 25 × 33 × 4, `uint16` codes and `uint8` masks. Mask 0 marks unsupported rays, 1 marks interior codes, 2 marks rails. RGB passes unchanged. Thermal uses nearest-integer `4095 × code / 16383`. |
| M09 issue | Four scalar decimal codes R, G, B and LWIR at the common issue pixel. No raster enters M09. Frozen feature extraction masks absent and rail codes, divides valid codes by 4095, and applies checkpoint feature scaling. |

A rational-arithmetic reference verified all 16,384 thermal input codes.
Frozen M09 issued in all three modes on the unchanged native positive code
tuple. This qualifies software representation. The frozen M07 likelihood
expects its own optical coefficients, surface and illumination model,
relative gain/well, thermal window and noise model. T87 has a different
spectral response and radiance domain. A fixed code-range conversion supplies
no equivalence for those quantities. Leave the primary case guarded.
[M07 settings](../../m07/config.json) · [M09 contract](../../m09/DATA_CONTRACT.md) ·
[T87 parameters](../tide-t87/parameters.json)

## Projection

The ideal co-located pair uses x-right, y-down and z-forward with zero-based
integer pixel centers. The T87 common 18° horizontal footprint uses about
104.18 px focal length on the authored 33 × 25 image. PF1 has 20 px focal
length and the same (16,12) principal point. The adapter projects each PF1
unit ray into the T87 footprint, then evaluates the frozen M04 intersection
and T87 radiance kernels on that ray. The mapping uses no interpolation or
invented values outside support. The forward optical axis maps to the
longitudinal M08 X axis. RGB and LWIR share slant lengths under ideal
synchrony and co-location.

Independent projection and plane masks gave maximum correspondence error
1.42 × 10⁻¹⁴ px, maximum slant error 1.78 × 10⁻¹⁵ m and zero first-hit
disagreements. Of 825 output rays, 35 are supported. One hits the target
in the primary scene. The foreground control covers that ray and moves its
first hit from 10 m to 4 m in both modalities. Synthetic registration carries
no physical calibration claim. [PF1 contract](../../m10/preflight/TASK_CORPUS_CONTRACT.md) ·
[T58 geometry qualification](../target-scene-validation/README.md)

![PF1 sample grid, projected target and foreground, and center path](projection.png)
