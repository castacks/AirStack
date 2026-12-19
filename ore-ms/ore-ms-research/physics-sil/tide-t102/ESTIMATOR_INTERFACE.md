# Estimator interface and admission

T102 reuses the [T96 audit](../tide-t96/VO_OBSERVATION_MODEL.md), its
source pins and the [verified thermal stereo adapter](../../../experiments/EXP-043-ms2-mac-adapter.md).
Only the covariance and prospective insertion points were checked again.

| Contract | Existing behavior and T102 boundary |
| --- | --- |
| Stereo | Rectified left/right images, pixel K, metric baseline, integer-nanosecond clocks and SE(3) sensor/body extrinsic. The MS² adapter handles native uint16 thermal stereo with explicitly selected preprocessing. Adapter verification supplies neither a runnable MACThermal model nor its checkpoint preprocessing. |
| Measured correspondence | `IMatcher.Output` supplies source-indexed `(Δu,Δv)` px, optional bool validity and optional `(var u,var v,cov uv)` in px². Its mask marks valid/nonoccluded output. The T96 sparse adapter supplies measured flow with validity and `cov=None`. The T98-R classical solver takes 3D issue points in meters and destination pixels and estimates `X_dst=R X_src+t` in optical coordinates. |
| Uncertainty | MAC-VO propagates disparity uncertainty through `Z=fₓB/d`, uses a configured pixel variance default when covariance is absent, and projects match and depth uncertainty to m² in the camera point frame. Variance clamps are existing numerical policy. A usable 2×2 covariance for Gaussian kernels and inversion needs positive diagonals and positive determinant. A symmetric PSD information tensor can be singular and has no interchangeable covariance payload. |
| Factors and frame | MAC-VO permutes optical right/down/forward into forward/right/down for stored 3D points. Two-frame factors use metric 3D, pixel reprojection, or reprojection-plus-disparity residuals. Use residual-frame covariance with the corresponding units and rank. T102 produces normalized pose information in the optical frame, with no `IMatcher.cov` conversion or factor injection. |
| Prospective hook | An external scheduler can freeze a depth-aware candidate subset before acquiring or processing the next observation, then pass its realized correspondences to an unchanged estimator. MAC-VO's current `KeypointSelector.select_point` already receives destination depth and flow. Calling it in place cannot implement a prospective decision. A future hook belongs upstream, passing only issue-time data into selection and keeping current realized matcher/optimizer uncertainty handling. |

See [matcher fields](../../../MAC-VO-main/Module/Frontend/Matching.py),
[projection covariance](../../../MAC-VO-main/Module/Covariance/Project2to3.py),
[selector call](../../../MAC-VO-main/Odometry/MACVO.py), and
[residual factors](../../../MAC-VO-main/Module/Optimization/TwoFramePGO/Graphs.py).
The T102 selection policy is limited to the fixed-budget classical pilot.
A learned integration would require verified runtime types, timing,
mask plumbing and an independently measured decision benefit. Actual model
execution and physical covariance calibration are outside this study.
