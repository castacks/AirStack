# T93 protocol

Baseline `26742cbde1c725e8bcf3f39d44f80bd65bc73e85`. Preserve the T92 map
and default T08 policy. Enable a T90-specific policy only by explicit
selection. Pin the actual code, configuration, 10 m paths and T87
spectral map. Use 128 equal-weight direct-transmission samples at +2 s.
Only approved model and map hashes, unflagged conditioning, ESS ≥24
and actual witnessed payload delivery qualify.

Primary replays T92 issue codes and the seed-9101 raster. Warm fixed
spectral computations and the bank before the issue. Use monotonic
elapsed time anchored to synthetic issue time 1.000 s to timestamp
actual producer emission and delivery to a separate receiver process.
Require delivery before RGB exposure start at 2.996 s. Generate target
observations only after that exposure boundary. Use T92's authored end,
availability and decision times 3.000, 3.003 and 3.005 s. Archive actual
software timestamps separately. Do not advance target generation on a
failed primary admission. Test nominal-producer rejection, wrong mapping
identity, wrong path, missing and stale context, and disabled T54.

Evaluation roster, frozen before performance. Allocate 12 independent
realization slots to each of the eight ordered strata below, and eight
additional fixed-scene electronic-noise controls each for nominal
Atmospheric and Combined. Primary and repeated execution for verification
are outside the evaluation denominators. Cap at 96 independent slots
and 16 electronic controls per evaluation, with no substitute slots.

| Index | Stratum | Concentration | Current foreground |
| --- | --- | ---: | --- |
| 0 | Clear | 0× | Absent |
| 1 | Atmospheric nominal | 1× | Absent |
| 2 | Atmospheric moderate | 6× | Absent |
| 3 | Atmospheric heavy | 12× | Absent |
| 4 | Solid | 0× | Hidden as in T92 |
| 5 | Combined nominal | 1× | Hidden as in T92 |
| 6 | Combined moderate | 6× | Hidden as in T92 |
| 7 | Combined heavy | 12× | Hidden as in T92 |

For atmospheric history slot j of index i, frozen M08 synthetic OU
history seed is 9300000 + 100i + j. Generate the current burden only
after issue processing, using the same latent trajectory and a fresh OU
innovation. Use the frozen homogeneous-path scene closure. Apply the
declared concentration to both observations and the forecast model.
Use disjoint issue and current noise seeds 9400000 + 100i + j and
9500000 + 100i + j. For fixed electronic controls use issue seeds
9600000 + 100i + j and current seeds 9700000 + 100i + j, both at the T92
fixed burden 0.5. These controls do not count as independent atmospheric
histories. Use the T89 layout and T92 hidden negative.

Preflight the actual frozen spectral transfer at reference burden 0.5
and all relevant first-hit distances. Block an entire stratum when the
declared reference concentration exceeds the frozen 0.30 spectral
optical-depth limit. Keep blocked slots in the roster, with null metrics.
No extrapolation, resampling, cap relaxation or effective-band rendering.
The 1× T90 likelihood and spectral map remain fixed. The 0× strata have
no eligible T90 issue. Domain screening requires the exact T92 templates
and fixed nominal burden. For dynamic atmosphere and clear observations
retain uncalibrated proposals as diagnostics and apply identical
out-of-domain abstention to both policies. No A01 score-bin extrapolation.

Run paired P0 instantaneous and P1 unchanged T54 on common observations.
The conditioned joint T08 envelope cannot represent persistence or
climatology as a separately identified method. P2 remains ineligible
without mislabeling. Correctness requires a visible target and ≤1 px
center error. Compute coverage, selective risk, misses, false issuance,
abstention, localization error, ESS, forecast validity and admission by
stratum. Paired differences use an independent-realization paired
bootstrap (2,000 draws, seed 93093), with electronic controls reported
separately. With no discordant pairs, also report a two-sided 95% Wilson
upper bound on discordance. Selective risk is null at zero coverage.
Compare risk at matched observed coverage only if both issue.
