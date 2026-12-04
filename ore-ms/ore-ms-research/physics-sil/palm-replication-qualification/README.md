# M11-SIL-T31 independent PALM replication qualification

4 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP04 and WP05 · predecessor M11-SIL-T30 `8db41247f` · branch `ore-ms-orb-development`.

**NOT READY — INDEPENDENT REPLICATION.** The public PALM release exposes one geometry-matched D6 plume history in five chronological sections. The archive and associated publications did not identify two additional matched source-on histories with independently initialized or forced turbulence. T31 stopped at provenance qualification. Zero additional histories were admitted or scored. [Sigma2 archive](https://doi.org/10.11582/2024.00142) · [Cassiani et al., Table 1 and Appendix C](https://doi.org/10.1017/jfm.2024.861) · [Header and time-coordinate evidence](evidence.json)

## What the archive establishes

The live file inventory matched the T28 pinned SHA-256 `fde1c64816ff462782593d967978b6d735c82eabf1b04441185b6092dcf9c4c8`. It lists 2,567 NetCDF files across 11 top-level case or ancillary groups. The D6 group `higres_fnl_6mm` contains 375 instantaneous files and 10 profile/average files. Each of its five instantaneous series has 75 numbered 500-frame files covering indices 1–37500 of that section's parent. Appendix C describes the subdirectories of each case as time sections of a complete simulation. [Publisher inventory](https://data.archive.sigma2.no/dataset/2f530182-5748-4344-8190-24638fa31e37/download/table_of_contents_10.11582_2024.00142.csv) · [Paper Appendix C](https://doi.org/10.1017/jfm.2024.861)

Read the NetCDF headers and time/space coordinate vectors of the first and last instantaneous member in each D6 section. The PALM titles identify suffixes .04 to .08. NCO histories bind the inspected objects to the first and last 500 frames of their corresponding section parents. Actual seconds at the section boundaries give the following continuity record.

| PALM output section | First archived time (s) | Last archived time (s) | Step into next section (ms) |
|---|---:|---:|---:|
| .04 | 123.000683 | 153.000176 | 0.770 |
| .05 | 153.000946 | 183.000180 | 0.762 |
| .06, T29 parent | 183.000942 | 213.000099 | 0.764 |
| .07 | 213.000863 | 242.999977 | 0.745 |
| .08 | 243.000722 | 272.999833 | — |

The four boundary steps fall within the 0.716–1.183 ms step range observed in the sampled files. The ten files agree in scalar shape, axis bindings and hashes of the complete spatial coordinate vectors. They contain the T29 near and far x stations at 0.322265625 and 3.198046875 m, z at 0.15234375 m, and the y pair at 0.39609375 and 0.40234375 m. Source case, grid and probe placement therefore match at the inspected section edges and the archive contains multiple time windows of sufficient nominal duration. The paper's continuity description and the one-step timestamp joins establish how to treat those windows for replication. Separate output suffixes and header dates cannot establish separate forcing histories. The archive inventory and dataset metadata supply no independent run ledger, initial/restart-state lineage or forcing identifiers for additional D6 histories. [Metadata evidence](evidence.json) · [Original T29 sample and time joins](../les-stochastic-discrepancy/receipts.json)

The check read **464,370 bytes** in validated HTTPS ranges from the ten original objects. The evidence records exact member URLs, lengths, ETags, range hashes, parent histories and coordinates. Whole-member MD5s were recorded from the archive inventory. No full-member verification or new scalar value array was requested. The publisher directory summary and metadata were also read. Their SHA-256 digests are `1d05e94fcc3865111fd0f21368fbf16bd7892726cb1584fa83def21a9dd5f136` and `bcb86ee02c114c190e96ddf4c8a6d26e7a718408d779c61507a72a2206dc39ea`, respectively. [Publisher directory summary](https://data.archive.sigma2.no/dataset/2f530182-5748-4344-8190-24638fa31e37/download/summary_contents_10.11582_2024.00142.csv) · [Publisher metadata](https://data.archive.sigma2.no/dataset/2f530182-5748-4344-8190-24638fa31e37/download/dataset_metadata_10.11582_2024.00142.json)

## Candidate disposition

| Candidate | Decisive evidence |
|---|---|
| D6 sections outside .06 | Same 6.25 mm source at 0.19 boundary-layer depths, with matching sampled axes and a continuous output timeline. They can provide within-history observations. The publication describes one complete simulation for the source case and the headers contain no independent initialization or forcing witness. |
| Other high-resolution cases | The 6.25 mm cases use ground-level, near-ground or mid-layer sources. The remaining high-resolution cases use a 12.5 mm source at different elevations. A geometry change confounds the planned repeatability test even if the velocity histories were independent. [Case definitions, Table 1](https://doi.org/10.1017/jfm.2024.861) |
| Lower-resolution and radiation products | The ancillary 12 mm families vary grid resolution and correspond to the larger source. The 2020 convergence study used the 12.5 mm source at the D6 elevation. The separate `AMT_radiation` inventory provides no matched D6 source-and-realization record. [Convergence study](https://doi.org/10.1007/S10546-020-00537-6) · [Archive inventory](https://doi.org/10.11582/2024.00142) |
| Associated records and bounded discovery | The paper's archive links and the related convergence study identify the source and resolution comparisons. A focused search of the D6 case name and published project records yielded no alternate archived pair with qualifying run provenance and coordinate/time coverage. The conclusion concerns the material inspected. |

## Scientific decision

T29 remains the one observed spatial **DISCREPANCY**, near minus far `−0.9370` at 6.25 mm, with 97.5% intervals `[−1.0164, −0.8294]` and `[−1.0376, −0.8283]` for the single-member and paired-member bootstrap. Its 50 ms temporal contrast remains **INCONCLUSIVE** and concerns fixed-world correlation. No new contrast or interval exists for either requested replication. The negative direction has no independent repeatability evidence. T29 still limits spatial homogeneity as a surrogate for the one observed plume, with between-realization transfer unresolved. [T29 primary results](../les-stochastic-discrepancy/README.md#primary-results)

**Director decision.** Close this archive route for independent replication. Reopen only with two original source-on time series and author run records linking each to its own initialization or forcing history, independently of D6 and of the other series. The source geometry, resolution, probe coordinates and time coverage must support the locked T29 analysis separately for each realization. A distinct filename, a later window or an output average cannot supply that evidence.

## Exact T30 crosswalk

| Verified or reviewed boundary | Originating requirements and WBS |
|---|---|
| WP04 / M11 V02/V06 | M05-R01 → MATH-11 ← MATH-09 and MATH-13 ← MATH-11. M05-R02 → MATH-12 ← MATH-06. M05-R03 → MATH-14 ← MATH-13. M05-R04 → MATH-09 and MATH-13. M08-R01 → MATH-21 ← MATH-18, MATH-20 and ML-10 ← MATH-17, ML-09. M05 transition/discretization and T05 criteria keep their frozen scope. |
| WP05 / M11 V02/V07 boundary | M05-R05 → MATH-09 ← MATH-06, PHY-13. M06-R02 → PHY-22 ← PHY-13, PHY-17 and INT-09 ← INT-08, PHY-10. M06-R03 → PHY-22/PHY-27 and M06-R04 → PHY-22/PHY-27/ML-07 retain their separate synthetic degradation and paired-coverage gates. |
| WP06 / M11 V02/V08/V10 | M07-R01/R03/R04 → MATH-15, MATH-16, INT-13. MATH-15 ← MATH-10, MATH-14. MATH-16 ← MATH-15. INT-13 ← INT-12, MATH-16. M08-R02 → MATH-21 and INT-14 ← INT-13, MATH-21. M08-R04 → MATH-21/ML-12, R05 → ML-12/ML-13, R06 → ML-11/ML-13. M09-R01/R02/R03/R04/R05/R06 map to PHY-26/ML-14, MATH-22, ML-14/ML-15/ML-16, PHY-26/ML-15, MATH-22/ML-19 and ML-17/ML-18, respectively. M05-R06 and MATH-23 ← MATH-22 provide uncertainty and realization accounting. |
| WP07 / M11 V05/V09/V10 interface review | ML-20 ← ML-19, ML-21 ← ML-20, ML-22 ← ML-21, ML-23 ← ML-22, and INT-16 ← INT-15, ML-22. INT-17 ← INT-16, ML-23 stays held. The review qualifies no new task or runtime claim. |

[M05 requirements](../../m05/REQUIREMENTS_TRACEABILITY.csv) · [M06 requirements](../../m06/REQUIREMENTS_TRACEABILITY.csv) · [M07 requirements](../../m07/REQUIREMENTS_TRACEABILITY.csv) · [M08 requirements](../../m08/REQUIREMENTS_TRACEABILITY.csv) · [M09 requirements](../../m09/REQUIREMENTS_TRACEABILITY.csv) · [M11 crosswalk](../../m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependency register](../../17_TASK_DEPENDENCIES.csv)

M11-R1 conditional acceptance, V09/V11 **INCONCLUSIVE**, R4 cadence **FAIL**, INT-17 **OPEN/HOLD**, and the existing acceptance conditions retain their dispositions. T31 adds no optical equivalence, co-moving OU, physical sensor or downstream model-performance evidence. [Scientific status](../../M11_SCIENTIFIC_STATUS.md) · [Director dispositions](../../18_RESEARCH_ROADMAP.md)
