# VO observation model and interface contracts

## Repository interfaces

| Contract | Verified source behavior and T96 boundary |
| --- | --- |
| Camera data | [StereoData](../../../MAC-VO-main/DataLoader/Interface.py) carries rectified left/right tensors, pixel K, metric baseline, image size, integer timestamps in ns, and a PyPose SE(3) extrinsic. The TartanAir camera loader uses identity `T_BS`. [Trajectory export](../../../MAC-VO-main/Odometry/Interface.py) applies the stored `T_BS @ sensor_pose @ T_BS.Inv()` convention. T96 uses coincident synthetic optical frames with x right, y down, z forward, no distortion and exact synchronized timestamps. Its modalities are independent monocular streams, so neither supplies a right image or stereo baseline. |
| Measured features | [IFrontend](../../../MAC-VO-main/Module/Frontend/Frontend.py) supplies metric stereo depth and left-view temporal flow. [IMatcher](../../../MAC-VO-main/Module/Frontend/Matching.py) indexes flow at source (u,v), with values (Δu,Δv) in pixels. T96's executable NumPy adapter preserves that convention at distinct integer Shi–Tomasi corners. Its mask means accepted measured support and explicitly marks unmeasured pixels. It conveys no guarantee of physical visibility. |
| Uncertainty | `IMatcher.Output` stores (var u, var v, cov uv) in px² or `None`. The adapter returns `None`. LK status, forward/backward error and RANSAC support are consistency checks. [StereoDepth](../../../MAC-VO-main/Module/Frontend/StereoDepth.py) uses Z=fₓB/d and propagates disparity variance via (fₓB/d²)². [MatchCovariance](../../../MAC-VO-main/Module/Covariance/Project2to3.py) uses pixel uncertainty, local depth variation and floors to produce 3D covariance in m². |
| Frames and factors | [MACVO tracking](../../../MAC-VO-main/Odometry/MACVO.py) adds source-indexed flow, samples stereo depth, and inserts `MatchObs` and points into a visual map. [Point conversion](../../../MAC-VO-main/Utility/Point.py) rolls optical (right, down, forward) into (forward, right, down). [Two-frame factors](../../../MAC-VO-main/Module/Optimization/TwoFramePGO/Graphs.py) include a 3D point residual in meters, a pixel reprojection residual, and a reprojection-plus-disparity residual in pixels. They apply SE(3) and rotate point covariances into the residual frame. T96 estimates `X₁ = R₁₀X₀ + t₁₀` in optical coordinates. Its unit translation and sparse flow cannot supply the metric map, graph constraints or runtime types. |
| Thermal capabilities | [The in-tree MS² adapter](../../../MAC-VO-main/DataLoader/Dataset/MS2.py) and [its historical validation](../../../experiments/EXP-043-ms2-mac-adapter.md) implement native uint16 thermal stereo reads, intrinsics and baseline, left/right timestamp provenance, and an explicitly selected percentile/CLAHE/bilateral recipe producing three normalized channels. This is an exercised adapter in the historical runtime. MACThermal's separately documented learned stereo/flow path and its exact checkpoint preprocessing are unverified on this machine. The source tree has the MAC-VO implementation and thermal adapters. A standalone runnable MACThermal source and compatible checkpoint pair were unavailable here. T96 uses fixed full-scale codes before classical tracking. |

The checkout also contains historical MS² and TartanDrive3 fixtures
and cross-modal geometry scripts. Those use data, depth and frame
contracts beyond this fixture. PyTorch and local learned weights were
unavailable. T96 verified the matcher **field semantics** using the
measured sparse flow adapter and executed OpenCV independently of
the learned frontends and pose graph.

## From radiance to geometry

For a band, the fixed T87 operator has
`L(u)=T(u)L_surface(u)+(1−T(u))L_path(u)`. Differentiation gives
`∇L=T∇L_surface+(L_surface−L_path)∇T+(1−T)∇L_path`.
The first term attenuates texture when the path field is locally
constant. Path gradients, visibility changes, clipping, shot/read
noise and NETD can change the other terms or invalidate a match.
CNR measures a radiometric signal difference relative to noise.
A strong single edge can have high CNR and leave along-edge
displacement unobservable.

For a small static patch under brightness constancy, linearize the
two-frame residual as `r_k ≈ g_kᵀ δu + ε_k`, with pixel gradients
in both coordinate directions and stacked matrix G. With zero-mean
noise of known covariance Σr, fixed linearization, correct associations,
and rank-two texture, generalized least squares gives the local
displacement covariance `(GᵀΣr⁻¹G)⁻¹` in px². With estimated residual
weights, the sandwich form retains the actual residual-noise covariance.
Exposure or affine photometric nuisance terms consume information via
their Schur complement. The conditional covariance about a true
association does not describe false matches. T96 did not estimate or
use a calibrated Σr or covariance in its estimator.

For a metric depth source, `X = Z K⁻¹[u,v,1]ᵀ`; propagate pixel–depth
covariance through its Jacobian and transform by rotation as the
point moves frames. For a reprojection residual, the local pose
information depends on stacked projection and SE(3) Jacobians,
residual covariance, and scene directions and depths. For T96's
essential residual, the condition diagnostic uses three local
rotation directions and two unit-translation tangent directions.
Its smallest-to-largest singular-value ratio reflects local
geometry on accepted points under this scaling. It is neither
a calibrated covariance nor evidence that an estimated pose is
correct. Translation magnitude is absent and large errors remain
in the endpoint records.

RGB and LWIR have shared atmosphere, scene, texture geometry and
occlusions. Conditional detector noise can differ while marginal errors
are coupled via shared latent state. A joint factor would require measured
cross-covariance or an explicitly justified conditional model. Transmission
and T94 probabilities have no direct inverse-covariance interpretation.
Forecasts may predict texture attenuation and noise when path, surface,
exposure and geometry are sufficiently constrained. The fixed proxy in
T96 tests that link separately from pose performance.
