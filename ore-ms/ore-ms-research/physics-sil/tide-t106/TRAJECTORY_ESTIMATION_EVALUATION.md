# T106 trajectory estimation evaluation

**Disposition C.** The metric RGB-D graph and marginalization were
verified on the nominal clean trajectory. The forecast changed score values without changing any eviction. All resident sets matched, so there was no exclusive historical factor and no operational forecast-sensitive re-observation in this replay.

## Clean admission and atmospheric evidence

Clean P0 returned 121/121 poses with ATE RMSE 1.863 cm,
median adjacent RPE 0.617 cm and 0.0593°,
and final estimated displacement 1.864 m and rotation
8.436°. It admitted 474 pairwise
factors, including 354 nonconsecutive re-observations.
Clean admission passed before atmospheric scoring.

All 8 predeclared histories cleared the all-frame optical guard.
History peaks spanned 0.12115–0.18348
against 0.30. There were 936 nominal T90 simulated issue packets
(934 conditioned, 2 prior_fallback). The terminal issue used
identity propagation. This was the single permitted implementation
correction after the positive-duration OU function rejected zero time.
The replay reused the frozen clean run, inputs, thresholds and seeds.

## Actual trajectory performance

First-pose rigid gauge, metric scale fixed. The ATE column is the mean of
per-history RMSEs. RPE columns are medians of per-history medians over
adjacent estimated pairs. Availability counts include all frames and all
eight histories. The machine results preserve all-frame and common-success
errors separately, with explicit failure IDs. All frames returned poses,
so no dropout or recovery episode was observed.

| Arm | Available | ATE RMSE (cm) | Translation RPE (cm) | Rotation RPE (°) | Actual factors | Historical factors |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| P0 | 968/968 | 1.471 | 0.586 | 0.0506 | 3,792 | 2,832 |
| P1 | 968/968 | 1.471 | 0.586 | 0.0506 | 3,792 | 2,832 |
| P2 | 968/968 | 1.471 | 0.586 | 0.0506 | 3,792 | 2,832 |

| P2 control | Relative ATE gain [paired 95% interval] | Different evictions | Different resident sets | Exclusive realized historical factors, P2/control |
| --- | ---: | ---: | ---: | ---: |
| P0 | +0.000% [+0.000%, +0.000%] | 0 | 0 | 0 / 0 |
| P1 | +0.000% [+0.000%, +0.000%] | 0 | 0 | 0 / 0 |

The frozen materiality rule requires the lower paired interval endpoint
to be at least +10% against both controls with the availability gate.
Bootstrap blocks are whole atmospheric histories. The single T105
camera path and scene are shared across all histories. RGB exposure,
transfer and simulated clean depth assumptions limit the inference.
No physical sensor calibration or independent scene generalization follows.

## Mechanism and budget

For comparable nonzero P1 utility entries, the median absolute P2 score
change was 0.365% and the maximum was 1.163%.
The operational test is whether scores change membership and thereby
produce future measured factors. Raw receipts preserve each prospective
decision, its candidate scores and all subsequent factor admissions.

| Resource | P0 | P1 | P2 |
| --- | ---: | ---: | ---: |
| Peak resident / processing states | 4/5 | 4/5 | 4/5 |
| Peak resident descriptor bytes | 50,944 | 50,944 | 50,944 |
| Peak processing descriptor bytes | 63,552 | 63,552 | 63,552 |
| Peak explicit resident factors | 6 | 6 | 6 |
| Median eviction age across history medians, s | 0.1 | 0.1 | 0.1 |
| Median per-history matching/graph time, s | 5.26 | 8.05 | 8.24 |

P2 built 936 reduced priors with numerical ranks
24–24, and median information/gradient norms
1.61e+05 / 15.1
in the fixed chart. Shared feature extraction, image intervention and
atmospheric inference are excluded from per-arm elapsed-time totals.
Resident descriptors are bounded at 51,200 bytes and transient processing
at 64,000 bytes per arm. The archived pose and factor receipts contain
the measured availability and wall time of each frame. All figures use
the first admitted history, fixed independently of performance.

**Recommended next action.** Submit this frozen negative mechanism result for
Director review to decide whether an independently qualified loss-of-support
regime warrants a separate temporal retention experiment. This review
does not initiate another experiment.
