# T106 frozen protocol

Baseline `389847774f0d2bcd88b877cd56b73f982f5bd952`. Reuse only the T105
archive. CPU limit 900 s, one clean control before comparisons. One
straightforward implementation correction is allowed. M11 remains open,
INT-17 held, M12 deferred and M13 unauthorized.

| Item | Frozen design |
| --- | --- |
| Roster | All 121 frames on their recorded timeline. Eight atmospheric histories 106100–106107, nominal T101 measurement noise and T101 scale .0113 m⁻¹. One RGB-E0 encoding, T100/T87 spectral transport and T100 timeline using T105 slant paths. Preflight every history on every frame; reject a whole history over spectral optical depth .30, with no replacement. Require at least 4 admitted histories. Depth is operational simulated clean metric depth, outside the degradation model. |
| Frontend | Up to 400 ORB descriptors per keyframe, cross-checked Hamming ≤64, source axial depth 1–30 m, EPNP RANSAC with threshold 2 px, 100 iterations, .99 confidence and fixed seed 106. Require 12 inliers and third centered 3D singular value ≥.01 m. LM inlier refinement. Match each incoming feature set directly against every active keyframe. A factor maps source optical points to destination optical coordinates. |
| Graph | Four resident keyframes plus one transient incoming processing slot. Every admitted frame becomes a keyframe; the incoming keyframe is protected during eviction. Three fixed Gauss–Newton iterations in the common first-camera gauge. Huber IRLS norm threshold 2.5 with residual scales .04 m and .025 rad in every arm. Fix the first pose exactly while present. Marginalize the evictee's incident factors plus existing prior at its current linearization. Preserve both Schur matrix and gradient in the fixed global translation/rotation-vector chart. Remove all consumed factors and evicted observations. |
| Prospective retention | After processing the current frame, choose among the four resident candidates before any next-frame input. All arms use the same input candidate stream, eligibility and rule, conditional on their own prior evictions. Keep the three highest utility historical candidates. Utility is the mean positive ORB response of admitted depth-supported features, with response-weighted photometric adjustment. P0 uses unity. P1/P2 use mean squared ratio of future to issue RGB transmission at each stored depth/slant and a 0.6 s horizon (six scheduled frames, shortened at sequence end). Use the T101 10 m effective-burden draws as a fixed-path proxy in the retention score. Use each keyframe's issue-time stored bearing/depth and identity future motion; no later image or pose enters. P1 uses frozen advection and P2 OU-propagation. Only the prediction changes. Ties retain newer IDs. No observed future re-selection. |
| Clean admission | P0 clean run must emit ≥115/121 estimates, ≥100 successful relative factors, ≥1 historical-to-current factor (source earlier than preceding frame), positive graph solves, >0.5 m translation and >3° orientation change. First-pose-fixed metric ATE RMSE ≤0.20 m and adjacent RPE median ≤.04 m and ≤1°. No scale fit or missing-pose fill. |
| Primary | P2 vs P1 metric translation ATE RMSE across available poses in the first-camera gauge, also P2 vs P0. Include every admitted history, disclose missing estimates and common-success ATE. Material requires P2 availability ≥ each control on every history and ratio-of-mean RMSE gain ≥10% with paired 95% bootstrap lower bound ≥10% vs both controls. Any arm/history with <90% availability precludes materiality. Bootstrap histories (2,000 draws seed 106200), not frames. |
| Mechanism | Log evictions, retention duration, active-set overlap, attempts and successes, nonconsecutive direct factors absent from a control's retained set, prior gradient/matrix norms, state/edge counts and observed descriptor bytes. Assess whether forecast changes lead to realized new historical factors and trajectory benefit. No covariance substitution, no descriptor retrieval after eviction. |
| Boundaries | Truth poses enter only the scorer. Actual factors only after image arrival. One shared frontend, graph and resource limit, no extra rendering, learning, physical claims, new pilot or T107. |

Truth atmosphere is available only to generate simulated issue photometer
codes and degraded RGB. Verify archive and member hashes before use.
For dispositions, B requires executable forecast-sensitive retention and
temporal graph evaluation without established material benefit. A failed
clean or numeric admission is D. C applies if a feasible re-observation
mechanism cannot be demonstrated. One scene/motion path limits inference.
