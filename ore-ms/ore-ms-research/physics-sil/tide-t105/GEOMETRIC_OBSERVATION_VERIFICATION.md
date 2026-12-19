# Geometric observation verification

| Measured quantity | Result |
| --- | --- |
| Duration and resolution | 12.0 s, 121 pairs at 640 × 480 RGB and depth |
| Queried timeline interval | 0.09999999999999964–0.10000000000000142 s; strictly increasing |
| Frame continuity | 0 missing IDs, 0 duplicate IDs, 0 duplicate native writer references |
| Camera motion | 1.889 m path length, 1.867 m maximum displacement and 8.446° maximum orientation change from start |
| Multidepth content | Minimum 10th-to-90th percentile sampled valid depth span 11.203 m |
| Per-frame depth control | At least 833 modeled hit rays per frame; every modeled hit sample agreed with the rendered depth within 5 cm |
| Cross-view verification, frames 35 → 45 | 840/860 in-frame projected depth samples agreed within 5 cm; 166 RGB forward/backward-consistent LK tracks |

The same blocking Replicator writer packet contains RGB, depth and native
ReferenceTime for one render product. The camera transform and queried timeline
are fixed across each capture. The post-render camera transform agrees with
the scripted transform. A per-frame ray/box intersection audit uses recorded
pose and calibration and the static scene geometry. The cross-view control
back-projects source depth and projects it into a later frame, counting
unfiltered in-frame agreement, including possible occlusion mismatches.
LK serves only as an overlap probe. No estimator was fitted or scored.

The timestamp is the actual queried **kinematic timeline** value. Native
writer reference integers are separate render-capture identifiers. Observed
roundoff is below 2 fs from the requested 0.1 s increment in the queried
timeline and does not affect offline sequencing. This test leaves the
native R4 exact-physics-cadence failure and INT-17 hold in force.

`calibration.json` provides the integer pixel-center convention (principal
point 319.5, 239.5), focal lengths 480 px, zero skew and a centered pinhole.
Depth is metric optical-axis distance `Z`, from `distance_to_image_plane`.
For T87, slant range is `Z * ||K⁻¹ [u,v,1]ᵀ||` on positive finite depth.
Represent far/background no-hit samples with the archived float32 infinity
and exclude them from metric reconstruction. Pose is the 4×4 column-vector
world-from-optical transform, with optical right/down/forward, USD world
Z up and world positions in meters.
