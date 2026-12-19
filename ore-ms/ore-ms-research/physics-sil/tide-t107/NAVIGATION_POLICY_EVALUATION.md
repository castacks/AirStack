# T107 navigation policy evaluation

**Disposition C.** The discrete route and RGB-D estimator ran all eight
paired histories. N3 made the same choices as N2 and N1. All three
adaptive arms always chose stride 3. Atmospheric predictions changed,
while acquisition times, viewpoints, geometric factors and pose
estimates matched across adaptive arms. The fixed N0 maintained stride 2.

## Mission and estimation outcomes

The conservative optical-depth guard ranged from 0.15628 to 0.19625,
below 0.30 in all eight histories. All missions covered the entire
1.889 m route and reached viewpoint 120. Viewpoint coverage below describes
the fraction of the 121 distinct recorded camera views acquired.
There were zero failed or unsupported actions, holds, slow steps and
pose failures across arms, so recovery was not observed.

| Metric | N0 | N1 | N2 | N3 |
| --- | ---: | ---: | ---: | ---: |
| Completed missions | 8/8 | 8/8 | 8/8 | 8/8 |
| Mission duration, s | 6.0 | 4.0 | 4.0 | 4.0 |
| Distinct acquired views per mission | 61 | 41 | 41 | 41 |
| Viewpoint coverage | 50.41% | 33.88% | 33.88% | 33.88% |
| Pose availability across histories | 488/488 | 328/328 | 328/328 | 328/328 |
| Accepted geometric factors across histories | 1,872 | 1,232 | 1,232 | 1,232 |
| Mean acquired-frame maximum spectral depth | 0.10106 | 0.10086 | 0.10086 | 0.10086 |
| Mean history ATE RMSE at common checkpoints, cm | 1.437 | 1.500 | 1.500 | 1.500 |
| Median history translation RPE, cm | 0.679 | 0.722 | 0.722 | 0.722 |
| Median history rotation RPE, ° | 0.0535 | 0.0612 | 0.0612 | 0.0612 |
| Mean mission utility | 126.324 | 127.250 | 127.250 | 127.250 |

All 21 frozen checkpoints were estimated in every mission. ATE uses
those exact shared views in the first-camera metric gauge. RPE uses
the same 20 six-index geometric intervals. Their endpoint distances
and relative errors are retained in the receipt, with no missing
pose replacement. Across histories, the peak was four resident
keyframes, five during processing and six resident explicit factors.
Peak resident descriptor storage was 49,792 bytes for N0 and 49,696
for each adaptive arm. Median matching and graph time per history
was 2.58 s for N0 and 1.71–1.74 s for the adaptive arms. Median
whole-history CPU replay wall time was 12.65 s for all four arms
together, including shared inference and image processing.

N3's mean paired mission-utility difference was **0.000 points**
against N2 and N1, both with [0.000, 0.000] history-bootstrap intervals.
Against N0, it was +0.926 points [0.818, 1.025], below the declared
two-point threshold. That contrast includes the designed stride and
time difference. It is not evidence of a forecast-dependent gain.
The independent atmospheric histories reuse one simulated geometry
and motion route.

## Onset, clearing and the utility limitation

At matched N2/N3 decisions, the scorer identified 131 six-tick onset
cases and 108 clearing cases at the frozen 10 m quality threshold.
As a descriptive check, mean absolute error of predicted quality
change was 0.01635/0.01539 for N2/N3 on onset and 0.01707/0.01650 on
clearing. Neither cohort produced any change in action or acquisition.
The quality proxy and its forecast errors do not measure physical
sensing or benefit from holding.

The admitted action space had a clean support-versus-progress
trade-off. The **frozen utility could not express that trade-off
on the exercised route**. When at least three indices remain,
the scored advantage of stride 3 over stride 2 is bounded below by
`0.32 − 1.6(242.5−229)/257.5 − 0.12 − 0.04 = 0.0761` for every
admissible photometric input in [0,1]. This covers the largest possible
support difference, signed lookahead effect and switch penalty. The
analogous lower bounds against stride 1 and hold are 0.1429 and
0.4800. Starting at 0 then stepping by 3 keeps the mission in this
domain until completion. Thus the frozen progress weighting rules out
an operational forecast-dependent action change on this replay.
T107 retains that limitation rather than retuning the policy or
drawing a general conclusion about forecast value.

## Scope and decision

The route/tick formulation, shared causal acquisition and budget checks
passed. T107 measured no incremental forecast-dependent navigation or
estimation benefit under its policy. The experiment uses a kinematic
route index, an assumed L1 RGB operator and clean simulated metric
depth. Continuous dynamics, physical transfer and live Isaac readiness
remain unqualified. T106 remains disposition C and its evaluated
retention investigation is closed. Full M11 acceptance remains open,
INT-17 remains on hold, M12 HIL is deferred and M13 is unauthorized.

Five T107 numerical and boundary tests and four T106 regression tests
passed. The audit independently reconstructed the stride paths, packet
cutoffs, budget, common support and paired uncertainty from the retained
streams. The archived data and Box read-back digest are in the
[evidence manifest](evidence.json).

**Recommended next action.** Submit the frozen utility for Director
review with a pre-execution sensitivity check that requires a plausible
observation-quality change to alter at least one feasible action.
