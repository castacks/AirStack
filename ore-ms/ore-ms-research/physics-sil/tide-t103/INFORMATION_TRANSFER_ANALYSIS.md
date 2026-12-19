# Transfer from landmark information to pose information

T102 retained disposition B. On 792 paired rows, G2 improved RGB
weakest-mode CRPS by 0.51–2.81% against G0 and 0.51–1.99% against G1.
Every RGB comparison missed the 5% gate. T102 froze its top-16 choices
and withheld decision and pilot pose scoring. T103 examines those same
choices under a separately frozen exploratory protocol.

The issue replay used the same T90 packets, M08 draws, slant-path operator
and identity motion approximation. For each landmark, the first two
translation columns of the fixed pose Jacobian supply an invertible map
from normalized transverse translation to pixel displacement. Congruence
through its inverse recovers the mean 2×2 directional information from
the corresponding pose block. This calculation preserves off-diagonals.
It supplies conditional information in px⁻² under the assumed T102
photometric residual variance. It does not calibrate correspondence
covariance.

## Depth and directional information

The 5 m split uses axial depth. Attenuation uses slant path and the frozen
spectrally integrated per-pixel operator. The table reports descriptive
RGB medians, with both noise arms retained. The transmission statistic
uses the original draw-wise future/issue ratios at patch centers. It
is not applied as an information weight.

| RGB diagnostic | Near, axial <5 m | Far, axial ≥5 m |
| --- | ---: | ---: |
| Candidate slots | 5,840 | 18,818 |
| G2 selected slots | 2,576 | 6,640 |
| G2 selected axial / slant medians, m | 4.58 / 5.68 | 7.09 / 8.07 |
| G1 future/issue transmission ratio | 1.00006 | 1.00005 |
| G2 future/issue transmission ratio | 1.00047 | 1.00059 |
| G2 landmark pose-matrix change from G1, median Frobenius relative | 0.324% | 0.408% |
| G2 selected pixel-information median weak / strong eigenvalue, px⁻² | 150 / 733 | 147 / 772 |

Near candidates accounted for 23.7% of RGB slots, 41.5% of G2
translation-block trace and 26.6% of rotation-block trace. The larger
translation contribution per near slot is consistent with projection
sensitivity increasing as depth decreases. Image structure and bearing
also vary across slots, so these trace shares cannot isolate the causal
effect of depth. The far RGB G2 transmission ratios had a wider 10th–90th
percentile range (0.99866–1.00309) than near ratios (0.99894–1.00192).
For LWIR, the far/near medians were 0.99899/0.99994 and the G2-versus-G1
landmark changes were 0.896%/0.406%. These are responses of the declared
optical and encoding assumptions on this pilot. They do not measure
physical RGB or LWIR atmosphere.

## Coupling, weak axes and selection

Across RGB rows, median G2 changes in the full summed matrix were
0.369% versus G0 and 0.345% versus G1. The corresponding median changes
in its identifiable weakest direction were 0.015° and 0.016°. Median
aggregate translation–rotation coupling-block norms were 35.95, 36.01
and 36.08 billion in the common normalized coordinates for G0/G1/G2.
The candidate-wise changes were generally small, and aggregating them
did not substantially rotate the weakest direction. In LWIR the
weak-axis comparison was defined in 136/216 rows and median shifts
were 0.124° and 0.146° against G0/G1.

The small full-roster changes still altered membership in 490/576 RGB
rows versus G0 and 404/576 versus G1. Changes were usually small
replacements within a 16-slot set. Near/far allocation and the
directional eigenvalue distributions remained similar. For example,
G1/G2 selected 2,545/2,576 near RGB slots, and their median strong
pixel eigenvalues were 731/733 near and 770/772 far. The observed
pattern supports sensitivity of the fixed greedy ranking to modest
information changes. T103 did not isolate the contribution of ties,
depth, coupling or particular optical terms to individual rank swaps.

See the [decision evaluation](PROSPECTIVE_DECISION_EVALUATION.md) for
realized outcomes and the [result receipt](results.json) for distributions
by arm, sensor and depth. All counts reuse the same recorded scene and
therefore describe slots within the designed replay.
