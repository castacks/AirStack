# M11-SIL-T60 D6 spatial-discrepancy replication gate

9 December 2026 UTC · ORE-MS-EXP-PER-001 · baseline `f98d88743` ·
[T59 discrepancy decision](../model-discrepancy/README.md).

**REPLICATION BLOCKED — INDEPENDENT HISTORY UNAVAILABLE.** The bounded
inventory admitted zero previously unexposed, independently evolved
D6-matched histories. No scalar payload was opened, no new protocol
was frozen for a candidate, and no replication statistic was computed.

## Bounded source inventory and eligibility

One metadata pass used the already identified Sigma2 collection
`10.11582/2024.00142`. Its table of contents, directory summary and
RO-Crate were retrieved once (1,379,797 bytes total). Their SHA-256
values exactly match the T28/T31 identities. The table of contents
contains 2,567 NetCDF files across 11 groups, with no additional
member visible relative to that manifest. The publisher describes
each source case as one simulation split into time sections. The
matched D6 group has **375 instantaneous members and ten profile or
average files**. The independent audit reconstructs the five
instantaneous series, each with 75 consecutive 500-frame members.
[Publisher table of contents](https://data.archive.sigma2.no/dataset/2f530182-5748-4344-8190-24638fa31e37/download/table_of_contents_10.11582_2024.00142.csv) ·
[Publisher metadata](https://data.archive.sigma2.no/dataset/2f530182-5748-4344-8190-24638fa31e37/download/dataset_metadata_10.11582_2024.00142.json) ·
[Publication, Appendix C](https://www.cambridge.org/core/journals/journal-of-fluid-mechanics/article/dynamics-of-concentration-fluctuations-within-passive-scalar-plumes-in-a-turbulent-neutral-boundary-layer/97A549E39AD0A9EC711296DBBF7B2E4B)

| Candidate | Eligibility finding |
|---|---|
| D6 sections .04–.08 | Same neutral rough-wall half-channel and 6.25 mm elevated source. Native station and grid metadata match. The five sections span about 123–273 s as one continuous history. The four joins are 0.770, 0.762, 0.764 and 0.745 ms, all inside the sampled 0.716–1.183 ms native step range. No independent initialization, forcing or restart record distinguishes a second history. |
| T29 parent .06 | The exposed comparison uses parent frames 4001–12000, across 16 members. Other windows of .06 could be nonoverlapping in time but share its lineage. The preceding and following sections are out of sample in time only. |
| Other PALM source and ancillary groups | High-resolution ground, near-ground and middle-source releases change geometry, or use a different source diameter. Convergence and radiation products change resolution, quantity or support. The profile products are time averages. No matched, independently evolved D6 record is established by those groups. |
| Retained project evidence and Box | Reviewed tracked T28/T29/T31/T48 metadata and accessible local artifact/workspace paths. There was no additional original D6 scalar packet and run ledger. A read-only filename scan covered 519 files under the Box research tree and 275 immediate backup-directory names. No name identified a separate D6 history. The scan did not open unrelated backup bundles or warrant a conclusion about undisclosed archives. |

[T31 header and edge records](../palm-replication-qualification/evidence.json) ·
[T29 acquisition receipts](../les-stochastic-discrepancy/receipts.json) ·
[T48 archive limitations](../palm-reference-acquisition/README.md)

The minimum new input is **one original, unexposed D6-matched run
with an independent turbulence initialization and forcing pedigree**.
The ledger must distinguish it from the full exposed D6 parent and
identify any restart ancestry. It must bind the release and native
scalar grid, source-on time support, case configuration and candidate
member checksums. One run would address T60's directional replication
question only. T31's broader request for two additional independently
evolved histories remains unmet.

## Independent verification

The audit reads metadata and retained evidence only. It independently
parses the publisher TOC, compares group and file inventories, and
checks TOC URL, byte count and published whole-member MD5 fields
against ten original T31 header/edge receipts and all 16 T29 member
receipts. These are metadata identity comparisons. Whole NetCDF
member verification stays outside this check. The excerpted T31
axis hashes match across the edges. The stored native time
coordinates reproduce the four section joins.

The verified original support is `s_yz` (kg/m³ in the header,
absolute scalar scaling unqualified), at (x_{near},x_{far}) =
(0.322265625, 3.198046875) m, (z=0.15234375) m, and
(y=(0.39609375,0.40234375)) m at both x stations. The paired
flanks are 6.25 mm apart. T29 selected 32 native times in each of
16 members, giving 512 synchronized pairs per station. Subtracting
the retained correlations (0.0257683 - 0.9627916) reproduces
(-0.9370233). The retained 97.5% intervals are
[−1.01639, −0.82940] and [−1.03757, −0.82829] for the single-member
and adjacent two-member block analyses. The audit checks the
arithmetic and the interval direction against the existing output.
It does not recompute the raw correlations, blocks or intervals.
The member intervals quantify within-history variation. They contain
no between-history replication information. [Historical T29 method](../passive-scalar-qualification/README.md#bounded-held-out-experiment) ·
[Historical results](../les-stochastic-discrepancy/README.md) ·
[Executed metadata audit](independent-audit.json)

If an eligible run is supplied in a later authorized task, freeze its
original native support, source-on window and sample roster before
opening scalar values. Carry forward the synchronized near/far Pearson
contrast, one- and two-member block definitions, missing/variance
gates and directional sign checks. A negative contrast with both
qualified intervals below zero would support directional replication.
A positive contrast with both above zero would challenge it.
Unsupported or sign-unresolved intervals leave it inconclusive.
The exposed −0.937 observation is a historical reference value.
The cohort gate stopped T60 before any candidate-specific choices,
threshold changes or rescoring.

## Crosswind-to-forecast consequences

At the observed height, the PALM results show a location-dependent
**crosswind** correlation contrast at a fixed transverse separation.
They do not establish which change in plume width, meander, transport,
nonstationarity or numerical filtering caused it. Conditional
within-history rejection of homogeneous correlation does not identify
the covariance law or its variability between turbulence realizations.

M05 uses one longitudinal periodic coordinate `ℓ`, with
`Cov(F(ℓ,t), F(ℓ+h,t+s)) = σ² exp(−|s|/τ) K(h−us)`.
Its (h) is an offset along the represented axis. Substituting the
PALM (y) flank separation into (K), or interpreting either
station correlation as a longitudinal kernel parameter, is unsupported.
Pointwise logistic transformation preserves ranks on the modeled
support and does not supply a crosswind coordinate.

A testable future extension needs downwind, crosswind and vertical
coordinates `r=(x,y,z)`, a documented plume-center or source geometry,
independently measured flow or an explicit transported coordinate map,
and a covariance kernel whose transverse dependence can vary with
downwind position and height. A positive-semidefinite candidate has
`C((r,t),(r',t')) = Σ σⱼ² exp(−|t−t'|/τⱼ) φⱼ(r,t) φⱼ(r',t')`
using independently forced modes and fixed features of the surveyed
geometry and transport. Distinguishing mean advection, shear, plume
meander and intrinsic field persistence requires independent flow,
paired spatial support in different directions and time lags.
No such extension was fitted.

M08's 16-midpoint 10 m forecast uses
`B_h = (1/16) Σ b(rᵢ,h)`.
The variance of (B_h) sums the within-ray pair covariances divided by
(16^2). The cross-time covariance between issue and future rays
affects how much current-code evidence can inform the later burden
distribution. A spatial change can therefore alter uncertainty width,
tail probabilities and conditional forecast means when it changes
one of those supported joint laws. The per-band optical map
`Tλ = exp[−L (κ₀,λ + aλ B_h)]` can transmit the change differently
to RGB and LWIR. Conversely, an extension that leaves the full joint
law restricted to the existing issue/future rays and likelihood
unchanged leaves those forecasts unchanged, even if it adds
crosswind variation elsewhere. Neither direction of calibration
change, nor any calibrated optical or M10 benefit, follows from the
observed PALM contrast. These are mathematical hypotheses.
[T59 model and forecast diagnostics](../model-discrepancy/README.md) ·
[Frozen M08 law](../../m08/SCIENTIFIC_MODEL.md)

## Reproduce and trace

The three original metadata files are retained at
`/root/ore-ms-artifacts/t60.XlpK2Z/`. From this directory:

```sh
sha256sum -c INPUT_SHA256SUMS.txt
python3 -B audit.py /root/ore-ms-artifacts/t60.XlpK2Z | cmp - independent-audit.json
```

WP04/V02/V06 covers M05-R01/R02/R06 and MATH-11–MATH-13 plus
realization accounting. WP05/V02/V07 concerns native support
provenance at INT-09–INT-12. WP06/V02/V08/V10 covers the downstream
M08-R01/R02 hypotheses at MATH-21, INT-14/INT-15 and MATH-23.
T29's scoped discrepancy, T34/T47 HOLD, T35 closure, T50 INCONCLUSIVE,
the T51/T52 operator limit, T54 CONTRACT PASS, T58 scene disposition
and INT-17 HOLD remain in force. [Scientific status](../../M11_SCIENTIFIC_STATUS.md) ·
[Traceability register](../../m11/REQUIREMENTS_TRACEABILITY.csv)
