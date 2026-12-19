# Frozen decisions and realized outcomes

**Disposition B.** T103 verified that G2 changed the landmark sets
and evaluated those frozen decisions. It found no material realized
weakest-mode benefit over both controls. T102 retains its separate
disposition B and its failed prediction gate.

The original paired stream matched its T102 digest. The CPU replay
reconstructed all 792 candidate rosters and ordered top-16 lists
from the frozen issue inputs, checked the stereo and photometer
cutoffs, and wrote a separate digest-bound issue receipt before
scoring. The original T102 code generated each decision before
tracking its target. Its combined stream does not independently
witness wall-clock issuance or physical sensor delivery.

## Membership and realized utility

| Cohort and contrast | Rows with changed membership | Replaced slots | Median Jaccard overlap |
| --- | ---: | ---: | ---: |
| RGB G2 vs G0 | 490/576 | 1,139/9,216 | 0.778 |
| RGB G2 vs G1 | 404/576 | 920/9,216 | 0.882 |
| RGB G1 vs G0 | 490/576 | 1,163/9,216 | 0.778 |
| LWIR G2 vs G0 | 76/216 | 144/1,924 | 1.000 |
| LWIR G2 vs G1 | 71/216 | 152/1,924 | 1.000 |

RGB G2 replaced a median of two slots against G0 and one against G1.
Rows with only an ordering change retained the same estimator input
order. Across the full population, 603 rows differed for at least
one pair of methods. In 302 of these rows at least one frozen set
provided a supported patch. Missing patches contributed zero
information in every arm.

The primary endpoint was the minimum eigenvalue of the realized
normalized pose-information sum. For G0/G1/G2, pooled RGB means were
912,176 / 1,002,681 / 961,845. G2's paired absolute and relative
changes were:

| Control | Absolute change [95% interval] | Relative change [95% interval] |
| --- | ---: | ---: |
| G0 | +49,668 [−42,719, +172,903] | +5.45% [−4.56%, +19.51%] |
| G1 | −40,837 [−167,310, +109,464] | −4.07% [−15.27%, +11.95%] |

Neither interval met the preregistered 5% lower-bound rule. Intervals
resample 12 atmospheric histories in paired blocks. All blocks reuse
a single pilot and share repeated frames, encodings and noise-arm
outcomes. These are exploratory uncertainty intervals for the replay.

| RGB realized outcome | G0 | G1 | G2 |
| --- | ---: | ---: | ---: |
| LK-valid selected correspondences | 2,458 | 2,450 | 2,460 |
| Selected patches with target-depth support | 2,246 | 2,259 | 2,274 |
| Rank-six selected information, rows | 286 | 289 | 289 |
| Mean regret against hindsight feasible reference | 1,889,294 | 1,798,789 | 1,839,625 |

LK validity measures observed round-trip survival under the tracker.
It does not independently verify correspondences. Of the RGB rows
with simple full-rank weakest modes in both arms, G2's weakest-axis
change was a median 5.44° versus G0 (284 rows) and 3.29° versus G1
(287 rows). The offline reference uses the best feasible result among
the realized greedy subset and the logged choices. Its regret is a
gap to this hindsight reference, not to an exhaustive optimum. It
cannot inform an operational selection.

## Actual classical pose estimates

The unweighted solver used the same T102 EPNP RANSAC and LM refinement
settings. All returns came from short-horizon RGB. The intermediate
RGB cases and all LWIR cases lacked eight LK-valid selected tracks
in every arm. The largest LWIR count for G0/G1/G2 was 4/6/4.
Rotation and translation discrepancies use the supplied relative pose
labels. The published pose export direction, frame binding and time
interpretation remain qualified by the [T98-R pilot](../tide-t98/EMPIRICAL_VO_BASELINE.md).

| RGB result across 576 rows per arm | G0 | G1 | G2 |
| --- | ---: | ---: | ---: |
| Pose returned | 142 | 144 | 139 |
| Insufficient LK support | 426 | 430 | 430 |
| Insufficient RANSAC inliers | 8 | 2 | 7 |
| Median nominal rotation discrepancy, ° | 0.538 | 0.598 | 0.531 |
| Median nominal translation discrepancy, m | 0.0718 | 0.0794 | 0.0741 |
| Median inlier reprojection residual, px | 0.645 | 0.652 | 0.632 |

Median errors summarize each arm's successful rows. On common returns
(134 rows versus G0 and 139 versus G1), the paired mean G2-minus-control
differences were:

| Metric | Versus G0 [95% interval] | Versus G1 [95% interval] |
| --- | ---: | ---: |
| Nominal rotation, ° | +0.053 [+0.005, +0.106] | −0.034 [−0.091, +0.027] |
| Nominal translation, m | +0.0069 [−0.0037, +0.0177] | −0.0036 [−0.0143, +0.0068] |
| Inlier reprojection, px | −0.023 [−0.044, −0.001] | +0.005 [−0.018, +0.029] |

A smaller fitted residual accompanied a larger nominal rotation
discrepancy versus G0 on common returns. G2 returned fewer RGB poses
than either control. The nominal labels, reused scene and success
conditioning limit interpretation of these exploratory differences.
The study supplies no trajectory-level VO or calibrated covariance.
M12 HIL stays deferred.

## Verification

All protocol and frozen input hashes passed. Six T103 tests and 20
T98–T102 regression tests passed. The outcome replay resumed from
the sealed issue digest after the parity check switched to T102's
original eigensolver for numerically null modes. A separate audit of
the two streams reproduced the RGB paired bootstrap and pose
summaries, checked all 792 original choices and verified identical
pose results for identical landmark sets.

**Next action.** Close prospective landmark selection on this MS²
pilot in the M11 evidence review.
