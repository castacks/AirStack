# Empirical geometry on the recovered EXP-048 pilot

**Outcome B.** The renewed Box credential enabled the fixed CPU pilot
on day sequence `_2021-08-06-11-23-45`, stems `000000–000019`.
Measured stereo disparity and temporal LK correspondences supported
metric two-view PnP. The evaluator used source-bound OpenCV inputs
because the learned runtime was unavailable. Pose reference labels
were used only after estimation. [Protocol](PILOT_PROTOCOL.md) ·
[Per-interval results](pilot-results.json)

| Metric | RGB | LWIR |
| --- | ---: | ---: |
| Estimated adjacent motions / 19 scheduled | 19 | 6 |
| Skipped on source stereo timestamp offset | 0 | 13 |
| Median depth-supported tracks | 184 | 165 |
| Median PnP inliers | 180 | 157 |
| Median per-pair reprojection residual, px | 0.154 | 0.172 |
| Median nominal rotation discrepancy | 0.029° | 0.035° |
| Median nominal metric translation discrepancy | 0.030 m | 0.097 m |
| Median gradient energy / structure minimum eigenvalue | .000463 / .0000512 | .000299 / .0000403 |

Depth scale uses the verified source horizontal baselines of 0.299184 m
RGB and 0.303900 m LWIR under the supplied rectification. All source pose
matrices passed numerical rigidity checks. The nominal reference
composition follows EXP-045's camera-to-initial interpretation.
Exposure timing, physical calibration and absolute reference accuracy
remain unverified. The modalities retain different interval populations,
so the table does not establish a relative sensor ranking. There is no
trajectory estimate, no 100–300-frame evaluation, and no empirical
atmospheric forecast result. Physical calibration remains deferred to
M12 HIL.

**Next action for Director review.** Make one contiguous 100–300-frame
MS² segment accessible with independently bound exposure times and
metric reference poses for the intended longer evaluation.
