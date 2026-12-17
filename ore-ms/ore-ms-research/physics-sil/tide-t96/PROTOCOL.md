# T96 frozen design

Baseline `18bcb4f50f2d9d703ce522380d3a7f2e780ee191`. Independently
execute classical RGB (V0) and LWIR (V1) temporal correspondences. The
CPU checkout has no eligible learned runtime or weights. No V2 policy
has a verified interface for these monocular measurements.

| Item | Frozen specification |
| --- | --- |
| Geometry | M04 first-hit rectangles, far wall z=10 m, staggered panels z=6.8/8.2 m, optional opaque foreground z=4.5 m. Texture is a world-fixed 12-level material coating defined in the evaluator. Co-registered RGB and LWIR exposure, common pinhole 120×90, fx=fy=120 px, center (59.5,44.5), zero distortion |
| Motion | At t=0 origin and identity optical axes. At +2 s centers (±.32,±.08,0) m and yaw ±.025 rad, common sign. Allocate 16 histories per sign by alternating ID |
| Atmosphere | 32 independent matched M08 OU histories, IDs 11000000–11000031. RGB and LWIR paired, clear and nominal fog (.024 m⁻¹ at unit burden), plus fog with foreground. Same history and seed per paired condition. Shared 10 m burden applied as homogeneous ray-average approximation. All rays pass spectral τ≤.30 at burden 1 |
| Sensor | Unchanged T87 spectral physics, shot/read noise, NETD and 12/14-bit codes. Fixed full-scale conversion to 8-bit gray, with no per-frame gain. Independent issue/future noise streams at ID offsets 100000 and 200000; separate issue photometer noise at 300000 |
| Measured baseline | Repository Shi–Tomasi 200 corners, quality .01, spacing 5 px. Pyramidal LK 21×21, max level 3, status and ≤1 px round trip. Calibrated essential-matrix RANSAC 1 px, confidence .999, 1000 iterations. Recover pose by maximum supported cheirality over returned essential candidates, minimum 8 accepted for pose. Preserve all failures |
| Budget | One single-threaded CPU campaign, 96 paired scene/motion conditions, 192 modality estimates. Hard wall cap 900 s. Stop for invalid source, seed or optical support. No sample or scene tuning |

The fixed renderer evaluates M04 first-hit points in world coordinates and
assigns material values by deterministic harmonic coating. RGB reflectance
ranges .16–.74 and LWIR temperature 296–320 K, independent spatial patterns
on the same rigid surfaces. Use the nominal T87 emissivity, band responses
and detector limits. The foreground is a static occluder and can also carry
measured tracks.

Score 8×4 occupied cells and retained correspondence count, RANSAC fraction,
visible correspondence endpoint error and ≤2 px reference consistency.
Use M04 exact first-hit source points, reproject them in the second camera,
and require the same visible world point (within 1e−6 m on the ray). Score
estimator-owned inlier Sampson and triangulated reprojection residuals,
local pose Jacobian singular-value ratio in its 5 observable pose
coordinates, and angular rotation and signed translation direction errors.
The latter are scale-free. Do not exclude large-error outputs or substitute
ray-traced labels for measured tracks. Paired history bootstrap (2,000,
seed 96096) assesses count and pose-availability shifts versus clear.
Material shifts are 10 correspondences or 10 percentage points.

Forecast diagnostics use fog without occlusion. A separate synthetic
co-located 10 m known-material photometer provides T90 issue codes, with
the frozen T87 sensing and M08/T90 mappings. It is not used for
correspondences or pose. R0 uses unconditional +2 s burden and issue-image
texture, R1 the issue-posterior persistence, and R2 the +2 s posterior.
Report ensemble CRPS for 10 m path burden and band-effective transmission
(5% relative CRPS materiality). Use cause-available issue gradient RMS
times expected future transmission divided by expected issue transmission
as a fixed photometric proxy. Score absolute relative gradient prediction
error and compare Spearman association of this proxy with future
reference-consistent correspondence count, with paired 95% history
intervals for R2 minus R1 and a .10 relevance reference. No fitting.
Scorer-only future reference evaluates correspondence quality.

Disposition C applies if the achieved scope is correspondence or
two-view evaluation with trajectory-level VO unsupported. Report forecast
relevance separately. D applies if the geometry or execution is invalid.
