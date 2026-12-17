# Geometric qualification

**Disposition D.** The nonperiodic fixture recovered strong measured
correspondences. The independent signed translation-direction gate
failed for two clear pairs in each modality, leaving both at 6/8
against the frozen 7/8 requirement.

## Gate A | Locked T96 forensics

| Check | Evidence |
| --- | --- |
| Indexing, direction and scoring | Re-read 20,428 saved correspondences. Source (u,v) indexing, destination-minus-source pixel flow, mask support and unset covariance agree. Separate float64 ray-plane intersection and reprojection reproduced all visible/invisible decisions and endpoint errors within 0.00003 px. The tolerance covers T96's float32 intermediate pixel arithmetic. The denominator is visible accepted tracks for T96 endpoint metrics. |
| Intrinsics, visibility and pose convention | Independent K-based unprojection/reprojection and nearest-hit tests incorporate actual camera centers, optical axes and foreground occlusion. The pose maps source-camera to destination-camera coordinates using `R₁₀=R₁R₀ᵀ` and `t₁₀=R₁(C₀−C₁)`. |
| Oracle diagnostic | Exact independently visible correspondences on all three depths, 130 per motion sign, recovered both rotations and signed unit translations to numerical precision under the frozen estimator. These points were used only for diagnosis. |
| Texture ambiguity | First clear RGB horizontal offsets were +9.227 and −9.266 px for opposite motions, close to the dominant far-wall horizontal period of 9.308 px. LWIR showed horizontal offsets around ±10.6 px and vertical offsets around ±5 px. The periodic coating is a supported explanation for the RGB alias and a plausible contributor for LWIR. The audit does not identify a unique LWIR cause. |

No reference or convention discrepancy explains the T96 systematic
offsets. The oracle establishes that the exact fixture geometry permits
pose recovery, while measured correspondences failed amid repeated
texture. T97 retains the matcher and estimator and changes the material
coating. T96's published results remain intact. [Audit results](gate-a.json)

## Gate B | New nonperiodic clear fixture

| Metric | RGB | LWIR |
| --- | ---: | ---: |
| Minimum correct fraction of all tracker-accepted points | 96.2% | 96.7% |
| Minimum correct yield | 179 | 178 |
| Median correct yield | 183.5 | 181 |
| Median endpoint p50 / p90 / p95, px | .140 / .693 / .929 | .091 / .501 / .638 |
| Median occupied cells /32 | 32 | 32 |
| Median RANSAC inlier fraction | 1.00 | 1.00 |
| Median min/max pose Jacobian singular value | .00472 | .00481 |
| Median rotation error | 1.27° | 0.80° |
| Median signed translation-direction error | 17.72° | 6.52° |
| Translation errors exceeding 35° | 85.30°, 71.78° | 85.33°, 90.26° |
| Qualifying pairs (+ motion / − motion) | 4/4 and 2/4 | 3/4 and 3/4 |

All pairs passed the correspondence, yield, rotation and numerical
pose-validity gates. Full numerical rank and low image error did not
ensure a correct signed translation direction. All measured results
and pose errors remain in the [pair records](gate-b.json). Maximum
spectral depth over the full ray layout at unit burden was **0.28927**,
including the far wall. The conditional fog arm remained closed.

![Root-cause diagnostic and clear-scene qualification](geometry-qualification.png)

## Local image information

We used the trace and smallest eigenvalue of a 7×7 mean structure
tensor with normalized-code Sobel derivatives in intensity per pixel.
We sampled the tensors at measured destination pixels and ranked
them against independent endpoint errors within each visible cohort.
Median within-history Spearman correlations for trace and minimum
eigenvalue were **+.019 and +.034 for RGB**, and **−.096 and −.148
for LWIR**. These weak descriptive clear-scene associations do not
calibrate geometric covariance. The sparse adapter covariance field
remains unset. [Diagnostic values](diagnostics.json)
