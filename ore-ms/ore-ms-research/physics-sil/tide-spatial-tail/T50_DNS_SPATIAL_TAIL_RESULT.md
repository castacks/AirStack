# M11-SIL-T50 independent TIDE DNS spatial-tail validation

8 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11 ·
predecessor `0e252403c` · branch `ore-ms-orb-development`.

**INCONCLUSIVE.** The independent auditor reproduced the eight-seed
outer interval of **[−5.255, +6.997] percentage points**. It crosses
both locked ±5 point boundaries. The 64³-cell dependence screen also
exceeded |0.30| for seed 1 along z and seed 2 along y. The experiment
leaves spatial-tail equivalence unresolved at the requested precision.
[Locked execution](EXECUTION.md) ·
[Frozen T49 protocol](../public-data-qualification/T49_PUBLIC_DATA_QUALIFICATION.md)

## Per-seed results

Each row uses 32,768 native equal-time pairs at +16 x cells with periodic
wrapping. Retention is the mean of the lower- and upper-decile conditional
frequencies. Discrepancy is observed minus the Gaussian reference at
the measured Kendall association. Intervals are the separate 99.75%
block-bootstrap intervals in percentage points.

| Seed | Kendall τ-b | Observed retention (%) | Gaussian reference (%) | Discrepancy (pp) | 32³-cell interval (pp) | 64³-cell interval (pp) |
|---:|---:|---:|---:|---:|---:|---:|
| 0 | 0.3588 | 34.651 | 34.560 | +0.090 | [-2.621, +2.946] | [-3.528, +4.017] |
| 1 | 0.3889 | 36.619 | 37.172 | -0.553 | [-3.746, +2.202] | [-5.175, +3.532] |
| 2 | 0.4457 | 43.607 | 42.292 | +1.315 | [-2.200, +4.605] | [-3.857, +6.036] |
| 3 | 0.3748 | 38.785 | 35.938 | +2.848 | [-0.609, +6.141] | [-1.781, +6.997] |
| 4 | 0.4306 | 41.440 | 40.905 | +0.535 | [-2.785, +3.654] | [-4.045, +4.417] |
| 5 | 0.3802 | 35.780 | 36.409 | -0.629 | [-3.209, +2.374] | [-3.923, +3.038] |
| 7 | 0.4168 | 40.464 | 39.657 | +0.807 | [-2.841, +4.272] | [-5.255, +6.134] |
| 8 | 0.3898 | 37.336 | 37.257 | +0.079 | [-2.876, +3.044] | [-3.991, +3.938] |

## Support and dependence gates

All eight complete cubes had 3,277 anchors in each tail. No full-cube
tie crossed a cutoff, all associations satisfied |τ| < 0.98, and none of
the 256,000 draws was undefined. Lower- and upper-interval endpoint
changes were within 3 points for every seed. The 64³-cell intervals give
the outer lower bound for seed 7 and the outer upper bound for seed 3.

| Seed | Lower / upper retained counts | Lag-one residual correlation (x, y, z) | Block-scale endpoint change (lower, upper, pp) | Gates |
|---:|---:|---|---|---|
| 0 | 1,098 / 1,173 | -0.161, +0.259, +0.163 | 0.907, 1.071 | All met |
| 1 | 1,244 / 1,156 | -0.009, +0.041, +0.410 | 1.429, 1.330 | Dependence |
| 2 | 1,284 / 1,574 | -0.024, +0.321, +0.097 | 1.657, 1.431 | Dependence |
| 3 | 1,203 / 1,339 | +0.228, +0.130, +0.143 | 1.171, 0.857 | All met |
| 4 | 1,383 / 1,333 | -0.086, +0.131, +0.052 | 1.259, 0.762 | All met |
| 5 | 1,267 / 1,078 | +0.022, +0.177, +0.002 | 0.714, 0.664 | All met |
| 7 | 1,353 / 1,299 | +0.083, +0.174, +0.119 | 2.415, 1.862 | All met |
| 8 | 1,216 / 1,231 | +0.070, +0.239, -0.158 | 1.116, 0.894 | All met |

The two dependence failures limit the block interval interpretation.
Spatial pairs share support within snapshots. Inference across seeds
assumes the independent velocity histories and forcing documented by
the publisher, conditional on the fixed scalar initialization and
selected release. The interval and result concern those retained
periodic DNS snapshots. All point estimates were within the tolerance,
ranging from −0.629 to +2.848 points. The interval and dependence
results prevent a claim of equivalence, and the data do not
establish a departure outside the margin.

## Verification and evidence

- All eight original compressed objects matched the T49 SHA-256
  identities and frame/seed roster. The native Blosc/Zarr payloads
  decoded to finite, nonconstant 256³ float32 cubes with
  `k_max η ≥ 1.5`. None was replaced.
- Before scoring, deterministic independence and tail-dependent controls
  yielded 0 and +40 percentage points. Strict monotone remapping
  preserved the endpoints, and the scorer rejected duplicated objects,
  a wrong axis, a wrong shift and a corrupted identity. The independent
  controls checked the CDF over nine associations using both Owen's T
  and direct conditional integration, and checked exact fixture tail
  counts before scoring.
- The auditor independently rebuilt all eight pair arrays, computed
  their Kendall associations and tail counts, regenerated the bootstrap
  draw hashes, and expanded 80 fixed draws to verify their counts and
  scores directly. It separately recomputed the derived arithmetic for
  all 256,000 draws, both percentile scales, the residual correlations,
  and the aggregate decision.
- The original implementation lock is `1e78e4026`. The first invocation
  admitted all inputs but stopped on a list-to-array type error in the
  dependence diagnostic. It emitted no scientific results or bootstrap
  draws. The retained correction `dcbb39583` changed the type handling
  and added a diagnostic regression control. All controls were rechecked
  before the completed evaluation. Protocol, cube hashes, pair support,
  RNG seeds, replication counts, gates and margins were identical.

Evidence is under `/root/ore-ms-artifacts/t50/`, including the original
crash log and both locks. The completed evidence is under
`continuation/`. The checked evidence manifest, result and audit
SHA-256 digests are:

| Evidence | SHA-256 |
|---|---|
| `SHA256SUMS` | `68b5c4bf05a7287b59f27d3a44017d370eb208bceaaa2ef65b1c413a3131d73a` |
| `continuation/result.json` | `45e7c951dc77bdc84f2cf4fb9a50209f9a130ec7c41c45ee5857937a4ca0da45` |
| `continuation/audit.json` | `975816f409a45a864290a644b8cfee1812c3e7949dcc8929a70438869f7ae752` |

## Scientific traceability

WP04/V02/V06 covers M05-R01/R02/R06 → MATH-11/MATH-12/MATH-13 and
realization accounting. M08-R01 → MATH-21/ML-10 shares the latent
law. This comparison evaluates one equal-time rank dependence implication
in the numerical reference. Physical plume validation, optical
calibration, M08 forecast skill and RGB/LWIR perception benefit remain
outside its evidence. T47 and T34 remain **HOLD**, the T35 route stays
closed, and existing M11 acceptance dispositions retain their scope.
[M11 scientific status](../../M11_SCIENTIFIC_STATUS.md) ·
[M11 traceability register](../../m11/REQUIREMENTS_TRACEABILITY.csv)
