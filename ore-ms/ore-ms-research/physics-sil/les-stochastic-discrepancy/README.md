# M11-SIL-T29 independent LES stochastic discrepancy

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP04 and WP05 boundary · predecessor M11-SIL-T28 `9f7284a49` · branch `ore-ms-orb-development`.

**The 6.25 mm spatial contrast shows a discrepancy. The 50 ms temporal contrast is inconclusive.** The difference in normalized spatial correlation limits the transfer of M05's homogeneous correlation assumption to this plume at the selected height and separation. The inference is conditional on one independently generated LES history. [Frozen T28 protocol](../passive-scalar-qualification/README.md#bounded-held-out-experiment) · [Numerical results](results.json)

## Primary results

Estimates are near minus far, at x = 0.322265625 m and 3.198046875 m and z = 0.15234375 m. Intervals are the frozen 97.5% percentile intervals with 2,000 draws per block choice.

| Contrast | Near Pearson r | Far Pearson r | Near minus far | Pairs per station | One-member interval | Two-member interval | Decision |
|---|---:|---:|---:|---:|---:|---:|---|
| Fixed-world temporal, 50 ms target | 0.0334 | 0.0024 | +0.0310 | 448 | [−0.1876, +0.2362] | [−0.2165, +0.2419] | **INCONCLUSIVE** |
| Same-time crosswind, 6.25 mm | 0.0258 | 0.9628 | −0.9370 | 512 | [−1.0164, −0.8294] | [−1.0376, −0.8283] | **DISCREPANCY** |

**DISCREPANCY** follows T28 when both intervals exclude zero in the same direction, with complete pair support, nonzero paired variance and stable uncertainty across block sizes. **INCONCLUSIVE** applies when the direction is unresolved or a support, numerical or dependence limitation undermines that rule. **PASS** denotes a successful acquisition or analysis check here. T28 defines no positive agreement criterion for either scientific contrast, so PASS was unavailable as a scientific verdict. An interval containing zero leaves the magnitude and direction unresolved.

The temporal match retained 28 pairs per member per station. The realized primary lag was 50.838–51.546 ms, with median 51.203 ms and interquartile range 51.105–51.309 ms. The spatial contrast retained all 32 same-time pairs from every member. All 2,000 draws for each endpoint and block size were defined. The block implementation used 16 singleton blocks or eight fixed, nonoverlapping adjacent pairs of members. Each draw kept near and far synchronized, with all time pairs contained in the original members. One PCG64 stream seeded at 260028 generated the singleton draws followed by the paired draws, reused for both primary contrasts.

The spatial contrast was negative in all 16 members, ranging from −1.134 to −0.451. The first and last eight members gave pooled differences of −0.893 and −0.978. Delete-one contribution correlations at member lags 1–4 were +0.287, −0.425, −0.352 and −0.017. These short diagnostics show some serial structure and no clear sustained same-sign dependence beyond the two-member block. Doubling the block changed the lower spatial interval bound by 0.021 and the upper bound by 0.0011. With only eight longer blocks of about 0.8 s each, uncertainty remains exploratory and longer dependence cannot be ruled out. The temporal contrast changed sign between halves (−0.021 and +0.053) and both temporal intervals cross zero. [Support and dependence diagnostics](results.json)

## Descriptive profiles and drift

| Temporal target | Realized min / median / max (ms) | Pairs per station | Near r | Far r |
|---|---|---:|---:|---:|
| 25 ms | 25.246 / 25.596 / 25.950 | 480 | 0.107 | 0.228 |
| 50 ms | 50.838 / 51.203 / 51.546 | 448 | 0.033 | 0.002 |
| 100 ms | 102.035 / 102.398 / 102.757 | 384 | 0.037 | 0.049 |

| Crosswind separation | Pairs per station | Near r | Far r |
|---|---:|---:|---:|
| 3.125 mm (2 cells) | 512 | 0.559 | 0.987 |
| 6.25 mm (4 cells) | 512 | 0.026 | 0.963 |
| 12.5 mm (8 cells) | 512 | −0.199 | 0.901 |

The first descriptive temporal 1/e crossings are bracketed between zero and the 25 ms target bin at both stations. The crosswind crossing is between 3.125 and 6.25 mm near, with no crossing through 12.5 mm far. These brackets describe the observed profile. They do not identify an OU time constant or a periodic correlation length.

| Center-cell drift in stored units | First 256 frames | Last 256 frames |
|---|---:|---:|
| Near mean | 616.24 | 762.53 |
| Near variance | 1,154,098 | 1,349,901 |
| Far mean | 3.580 | 4.549 |
| Far variance | 30.845 | 47.692 |

These half-window changes are descriptive. Neither the drift nor the spatial contrast establishes temporal nonstationarity as a population property.

## Provenance and reproducibility

- Preflight admitted exactly the 16 manifest members and native time axes for one-based parent indices 4001–12000 of `higres_fnl_6mm_yz.6`. PALM title and NCO selections bind one parent run. Time axes were strictly increasing in seconds, with native within-member steps of 0.683–1.140 ms and boundary steps of 0.693–1.101 ms. All spatial axes matched across members, with the slice coordinates tied to T28. [Sigma2 archive](https://doi.org/10.11582/2024.00142) · [Range receipts](receipts.json)
- Acquired 608 validated HTTPS ranges totaling **3,446,402 bytes (3.29 MiB)** within the 8 MiB cap. Each receipt records the canonical URL, manifest full-member MD5, stable ETag, original byte size, range SHA-256, selected timestamps and scalar hash. Full-object MD5s were outside the bounded retrieval. The per-range hashes identify the retrieved bytes. They are not publisher checksums. The contiguous HDF5 layout was read with full x spans on the fixed y band to avoid fragmented responses. The scorer received only the two frozen x indices. [Acquisition code](acquire.py)
- The output contains **33,792 finite scalars** across 512 frames and 33 y cells at two stations. No fill values, negatives or zeros were observed in the selected values. Selected times were 186.2006755–192.5974695 s. Qualification frames and all other parent ranges were excluded. The scalar-byte SHA-256 is `53633561cf17ff9e070b9437666f757338136036085e565fafe225a81509a11c`. An offline replay reproduced the results JSON byte for byte. A separate calculation checked range counts and hashes of selected arrays, closest-lag pairing, station correlations and all four intervals with `numpy.corrcoef`. [Analysis code](analyze.py) · [Results](results.json)

Use CPython 3.12, h5py 3.16.0, NumPy 2.5.5 and requests 2.34.2. Replay needs only the retained `subset.npz` and `receipts.json` at `/root/ore-ms-artifacts/t29`. To reproduce acquisition, use the pinned manifest and a fresh output directory. The experiment itself made one bounded acquisition.

```sh
manifest_url='https://data.archive.sigma2.no/dataset/2f530182-5748-4344-8190-24638fa31e37/download/table_of_contents_10.11582_2024.00142.csv'
curl --fail --silent --show-error --location "$manifest_url" -o /tmp/t29-sigma-toc.csv
python3 -B acquire.py /tmp/t29-sigma-toc.csv /tmp/t29-acquisition
python3 -B analyze.py /tmp/t29-acquisition /tmp/t29-acquisition/results.json
cmp results.json /tmp/t29-acquisition/results.json
```

## Interpretation and Director decision

**Observed discrepancy.** At like crosswind separation, the near plume had substantially weaker normalized correlation than the far plume. At the locked fixed-location time lag, the data permit either direction of difference.

**Model implication.** The spatial result constrains where M05's homogeneous stationary correlation is an adequate surrogate for this near-source and downstream LES field. M05's original numerical acceptance concerns the prescribed model. Scalar-source geometry and LES numerics are part of the tested regime. [PALM plume methods](https://doi.org/10.1017/jfm.2024.861) · [M05 model](../../m05/SCIENTIFIC_MODEL.md)

**Unresolved claims.** Optical equivalence, co-moving OU persistence, forecast calibration, physical sensor response and transfer across independent realizations remain unresolved. The archived scalar has simulated concentration units and no validated mapping to optical burden.

For the next Director decision, retain the spatial result as a scoped transfer limit. If broader support is needed, authorize a replication with the same contrasts in an independently forced plume realization with comparable source geometry and observation scales. A further window from the same run would inform within-run persistence and still leave between-realization uncertainty unresolved.

## Exact T28 crosswalk

| Governing scope | Exact register linkage |
|---|---|
| WP04 / M11 V02, V06 | M05-R01 → MATH-11 ← MATH-09 and MATH-13 ← MATH-11 (stationary dynamics). M05-R02 → MATH-12 ← MATH-06 (spatial correlation and advection). M05-R03 → MATH-14 ← MATH-13 supplies frozen discretization context. Archived timestamp checks do not verify the M05 integrator. |
| WP04 scope limits | M05-R04 → MATH-09 and MATH-13 covers the dimensional bounded interface. M08-R01 → MATH-21 and ML-10 covers the shared transition reference. Neither is scored on these observations. |
| WP05 / M11 V02, V07 boundary | M05-R05 → MATH-09 ← MATH-06, PHY-13. M06-R02 → PHY-22 ← PHY-13, PHY-17 and INT-09 ← INT-08, PHY-10. The selected scalar supplies environmental context. It does not exercise the spectral adapters, paired detectors or path transfer. |
| M11 V10 | M05-R06 and MATH-23 ← MATH-22 provide the realization and discrepancy-accounting context. This one-run design does not change WBS status. |

[M05 traceability](../../m05/REQUIREMENTS_TRACEABILITY.csv) · [M06 traceability](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [M08 traceability](../../m08/REQUIREMENTS_TRACEABILITY.csv) · [M11 crosswalk](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](../../17_TASK_DEPENDENCIES.csv)

M11-R1 conditional acceptance, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL**, and INT-17 **OPEN/HOLD** retain their dispositions. T29 neither changes the frozen models, T05 thresholds, WBS or acceptance conditions nor closes AC02. [M11 Director dispositions](../../18_RESEARCH_ROADMAP.md)
