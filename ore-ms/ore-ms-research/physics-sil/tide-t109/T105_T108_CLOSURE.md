# Closure of the T105 route-indexed investigation

| Task and retained disposition | What was established | Evidence limit |
| --- | --- | --- |
| T105 A | One 12.0 s Isaac RGB/depth trajectory with 121 paired 640×480 observations, calibrated camera poses and approximately 100 ms queried timeline steps. Zero missing/duplicate frames. Motion was 1.889 m path length, 1.867 m maximum displacement and 8.446° orientation change. All modeled ray hits agreed within 5 cm, with 840/860 cross-view projected depth agreements and 166 round-trip RGB tracks. [T105 verification](../tide-t105/GEOMETRIC_OBSERVATION_VERIFICATION.md) | Kinematic timeline and clean simulated depth. Native physics timing and optical environmental modeling retain separate gates. |
| T106 C | The four-resident-keyframe RGB-D graph and Schur reduction of matrix and gradient passed. Clean estimation returned 121/121 poses at 1.863 cm ATE RMSE. Eight L1 histories returned 968/968 poses per arm with 1.471 cm mean ATE RMSE. M08 changed the median retention score by 0.365% versus persistence; all 936 evictions and 2,832 historical factors per arm matched. [T106 evaluation](../tide-t106/TRAJECTORY_ESTIMATION_EVALUATION.md) | No forecast-sensitive re-observation or trajectory benefit in the tested policy. A transient fifth processing slot was common, and the atmosphere affected RGB only. |
| T107 C | Eight completed missions per arm. N0 used stride 2 and finished in 6.0 s, with 61 poses per mission. N1/N2/N3 used stride 3 and finished in 4.0 s, with 41 poses per mission. All 21 shared checkpoints returned poses. Shared-checkpoint mean ATE RMSE was 1.44 cm for N0 and 1.50 cm for each adaptive arm. N2/N3 acquisitions and factors matched, with zero incremental mission utility and paired interval [0.000, 0.000]. [T107 evaluation](../tide-t107/NAVIGATION_POLICY_EVALUATION.md) | Route-indexed execution; the two-second advantage over N0 reflects stride choice common to all adaptive arms. No forecast-conditioned navigation benefit. |
| T108 C | Verified maximum effective advance over 15,360 corner states and 69,120 pairwise checks. The stride-3 lower margin versus stride 2 was 0.0761 away from the terminal cap. Terminal label changes preserved destination. Recorded degraded stride-2/3 minimum accepted adjacent factors had 137/121 inliers against the 12-inlier gate. [T108 synthesis](../tide-t108/README.md) | The gate is realized after acquisition. The evidence lacks an admitted issue-time mapping to action-specific support or risk. No alternative comparison ran. |

This closes predictive navigation using the existing T105 route-indexed
environment. Reopening that research requires independently qualified
action-conditioned geometric observation support. Further changes to
utility weights, budgets, artificial degradation, stride or landmark
policies on this trajectory would leave the missing evidence unresolved.
These results bound particular tested mechanisms and preserve predictive
VO and navigation as open scientific questions.
