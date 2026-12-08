# M11-SIL-T49 public atmospheric data qualification

8 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11 · predecessor
`2cb8adef3` · branch `ore-ms-orb-development`.

**READY FOR INDEPENDENT VALIDATION** in the scoped numerical reference
regime. The acquired TIDE passive-scalar ensemble supports one
equal-time test of the frozen M05 Gaussian spatial dependence assumption.
Eight seed-specific raw cubes are ready for a separate offline analysis.
The physical PLIF and RED:VAPOR acquisitions are retained as measured
evidence with observation-operator limits. No model comparison was scored.
[Acquired-data manifest](T49_ACQUIRED_DATA_MANIFEST.json) ·
[Frozen M05 model](../../m05/SCIENTIFIC_MODEL.md)

## Source inventory and actual acquisition

| Candidate | Observed access and contents | Qualification |
|---|---|---|
| **TIDE passive-scalar DNS**, v1 DOI `10.5281/zenodo.21589490`, arXiv `2608.04222`, case `scalar_sc1_256_fp64` | Anonymous, revision-pinned Zarr access. Decoded all 1,089 time and seed entries. Acquired one original `theta` chunk from each of eight seeds, 425,328,616 compressed bytes total, and matched all eight LFS SHA-256 identities. All 134,217,728 scalar values were finite. The DOI datasheet and code ZIP matched publisher MD5s. Inspected solver config and seed wiring as text. | **Selected.** Native nondimensional periodic scalar at a fixed grid support without detector filtering or a concentration calibration. The release excludes frames below its resolution gate, so inference is for retained, resolved snapshots. [Datasheet and code](https://zenodo.org/api/records/21589490) · [Publication](https://arxiv.org/abs/2608.04222) · [Pinned field archive](https://huggingface.co/datasets/ydai17/TIDE-scalar_sc1_256_fp64/tree/d6ce3abda4c5e688d0ee9ae187385cf769408122) |
| **ETH acetone wind-tunnel PLIF**, DOI `10.3929/ethz-c-000782611`, handle `20.500.11850/782611` | The repository API identifies the CC-BY record and two MD5-verified data dictionaries. Its public Libdrive link contains ten v2 CSVs across five conditions, with two repetitions per condition. Acquired full original `enose_plif_r56.csv` and `enose_plif_r59.csv` from the center, 10 cm/s condition, 204,652,212 bytes checked against listed sizes and ETags. Each contained 274,965 rows and 5,500 native PLIF frames over 274.954 s, median native step 49.998 ms, no nonadvancing native steps or missing/nonfinite measured PLIF values. Three exact zero values across all measured ROI channels remain in the record. | This is the strongest acquired **physical** tracer evidence. Measured PLIF is a dimensionless, source-normalized acetone estimate averaged over four housing ROIs. The processing alternates laser heads and applies background, flat-field, per-shot source normalization, unwarping and a spatial median filter before ROI averaging. Those operations need a matched forward observable or a verified pointwise restriction for the selected copula test. The 1 kHz timestamps and PCHIP columns add no measured concentration samples. Do not use MOx resistance or treat normalized fluorescence as optical burden. No large HDF5 stack was acquired. [Publication](https://arxiv.org/html/2604.19626v1) · [ETH data record](https://www.research-collection.ethz.ch/entities/researchdata/daaf7564-b392-4c47-94ca-51f9743ec912) |
| **RED:VAPOR**, DOI `10.5281/zenodo.18299926`, paper DOI `10.1038/s41597-026-06927-8` | Inspected the public overview and CSV dictionary with verified publisher MD5s. Used 3,299,044 bytes of ZIP ranges to recover two original `info.yaml` and two fixed upstream PID CSVs for Runs 4 and 8, with member CRCs verified. Both coordinates are (7.5, 0.5, 0.0) m. Runs have 71,104 and 71,531 rows over 7,236 and 7,236 s. Median steps are about 100.94 ms. All timestamps advance and PID values are finite. Maximum gaps are 5.27 and 3.94 s. Both are setup C on separate dates, with logged winds 1.412 and 1.498 m/s and differing ethanol content. | Native PID voltage in V. Sensor response to the mixture, bandwidth and environmental correction have no qualified transfer to point concentration at the selected support. Raster measurements are sequential and voxel means suppress time variability. The two runs do not supply a matched calibration or simultaneous field. [Publication](https://www.nature.com/articles/s41597-026-06927-8) · [Repository record](https://zenodo.org/api/records/18299926) |
| **TURB-Smoke**, DOI `10.1038/s41597-026-06774-7` and **JHTDB** | The Smart-TURB portal now delivered a public landing page. This check obtained no original TURB-Smoke HDF5 member or independently initialized run ledger. The publication describes modeled particle counts per spatial cell and shared flow across source positions. The public JHTDB forced-isotropic archive documents time-resolved velocity and pressure. Its catalog also lists stably stratified atmospheric-boundary-layer LES. | No native passive plume concentration record was qualified from those routes. JHTDB velocity/pressure can inform a separate flow question. Time sections and multiple sources do not establish independent draws. [TURB-Smoke publication](https://www.nature.com/articles/s41597-026-06774-7) · [JHTDB variable roster](https://flow.pha.jhu.edu/Forced_isotropic_turbulence.aspx) · [JHTDB dataset catalog](https://turbulence.idies.jhu.edu/home) |
| **Cross-ventilating tracer experiments**, SOTON `10.5258/SOTON/D3672` | DataCite resolved the public study record to Southampton ePrint 507214. The archive landing and alternate read route returned HTTP 403 during T49. The paper reports 200 Hz wind-tunnel fast flame-ionization measurements and water-tunnel fluorescence. | Publication-level candidate. Native timestamps, filtering, repeat roster and accessible source bytes remain unverified. [Publication](https://link.springer.com/article/10.1007/s00348-025-04118-6) · [DataCite record](https://api.datacite.org/dois/10.5258/SOTON/D3672) |

The T48 D12 discovery was outside this acquisition. Its archived result
remains zero of six T47-eligible histories.
[T48 acquisition record](../palm-reference-acquisition/README.md)

## Selected reference and entry gates

The TIDE config uses a periodic cube of side `2π` in solver length units,
`256³`, with `Sc=1` and `ν=κ=0.0022` in solver units. The scalar
perturbation evolves through advection and diffusion with mean vertical
gradient production `−w G`, `G=1`. Velocity is driven by low-band
stochastic OU forcing within the Navier–Stokes solver. The depositor
documents independent velocity initializations and a distinct driving RNG
per seed. The archived driver retains the same scalar initialization
seed and derives the OU forcing seed from the velocity IC seed. Treat
the eight flows as independent conditional on the shared fixed scalar
initial field and common recipe. Stored seeds `0,1,2,3,4,5,7,8` and
distinct field hashes support that lineage. They do not replace the
author's run provenance. The case has neither a localized emitter nor
atmospheric optics.

The retained native times reset by seed. Within-seed median cadence is
0.1033–0.1034 solver time units. Some gaps reach 9.0004 units and run
spans range from 15.412–19.342 units. Those observations preclude
substituting a nominal time grid. The test uses only the **first retained
cube per seed**, selected from the time and seed arrays, so it needs no
temporal interpolation or unfiltered full history. Admit all eight
manifested cubes together. Require expected Zarr encoding, index-to-seed
binding, finite nonconstant scalar nodes, resolution `k_max η ≥ 1.5`
and verified object identity. Use raw `theta` with no normalization
constants fit on split frames. A failed cube gate yields inconclusive
readiness for scoring, without substitution.

## Recommended experiment · same-time spatial tail concordance

**Hypothesis.** The frozen Gaussian latent is an adequate surrogate for
the *spatial association of extreme scalar ranks* at one horizontal
separation in this resolved periodic DNS regime. At any equal-time
point pair, M05 has bivariate Gaussian latent values with correlation
`K(h)`. Applying the pointwise logistic burden map preserves their
Gaussian copula. A common monotone point transform or unknown scalar
unit therefore leaves the tested equality intact. The test does not match
a solver-unit separation to a physical distance in the M05 domain or fit
the frozen covariance parameters. The precise prediction is the
Gaussian-copula relationship between overall association and joint-tail
frequency. A symmetric but tail-dependent alternative can violate it.

1. **Fixed support.** In each cube use anchors on the index grid
   `(0:256:8, 0:256:8, 0:256:8)` and a second point 16 native cells along
   +x, with periodic wrapping. This gives 32,768 associated pairs per
   cube, with separation `2π/16` solver length units. The x direction
   is perpendicular to the documented z gradient. Use point nodes at
   their native support, without averaging, interpolation or unit
   conversion. The seed is the independent unit. Cells, pairs and
   subregions remain dependent within it.
2. **Endpoint.** Separately midrank the anchor and partner values as
   `(rank−0.5)/n`. Measure the mean of the two conditional same-tail
   frequencies at the bottom and top deciles. Let `τ_K` be the sample
   Kendall association and `ρ_G = sin(π τ_K / 2)`. A Gaussian copula at
   that association has mean same-tail retention
   `10 Φ₂(q,q;ρ_G)`, where `q=Φ⁻¹(0.1)` and `Φ₂` is the standard
   bivariate normal CDF. Score observed retention minus this quantity,
   times 100, in percentage points. M05 predicts zero regardless of
   the nuisance association. Kendall association defines a comparison
   coordinate and supplies no new model parameter or optical mapping.
3. **Uncertainty and support.** Keep all paired endpoints and resample
   their anchor blocks together. Use 16,000 PCG64 draws each at
   32³-cell and 64³-cell nonoverlapping anchor-block scales. Seeds
   for the draws are `26004900 + 10×IC_seed + scale_index` with
   scale indices 1 and 2. Use the same number of drawn blocks as
   in the cube, recompute both margins, association and retention in every draw,
   and take the hull of the two 99.75% percentile intervals per
   seed, at percentiles 0.125 and 99.875 with linear interpolation. Require at least 3,000
   issue cases in each tail in each complete cube, no tied group
   crossing a decile cutoff, finite nondegenerate association with
   `|τ_K|<0.98`, no undefined draws, and block-scale interval endpoints
   agreeing within 3 percentage points. Hold for unresolved long-range
   dependence if the absolute lag-one correlation of centered block
   tail residuals exceeds 0.3 at the larger scale along any grid axis.
   Use periodic block neighbors and calculate each direction separately.
   Treat this as a screening diagnostic and interval validity as
   approximate. The eight-seed outer interval is the minimum of the
   lower and maximum of the upper seed limits. With true seed effects
   the independent order-statistic interval has at least 99.22%
   median coverage. Allowing 2% family error for the block intervals
   gives about 97.22% nominal combined coverage under the stated
   assumptions.
4. **Controls and decision.** The analytical independent Gaussian
   control gives tail retention 0.10 and zero discrepancy at Kendall
   zero. A 50:50 mixture of perfectly concordant and perfectly
   discordant continuous uniform rank pairs also has Kendall zero,
   with true same-tail retention 0.50. Its discrepancy is +40 points,
   so passing an association check alone cannot pass this test.
   Monotone remapping preserves the empirical endpoint. A duplicated
   object, axis/shift error, or corrupted file identity must fail
   admission. Verify the CDF and counts independently before scoring.
   **PASS** when all controls and support gates pass and the entire
   outer interval falls strictly within ±5 percentage points.
   **FAIL** when they pass and the interval lies wholly outside that
   margin on one side. **INCONCLUSIVE** for an overlap, a boundary
   touch, weak support, failed identity or unstable uncertainty.
   The margin is a T49 research tolerance of five extra or missed
   extreme retentions per 100 tail anchors. It does not modify any
   frozen milestone acceptance limit.

A PASS supports this one Gaussian-copula implication in the resolved
DNS regime. A FAIL challenges using the frozen Gaussian dependence as
a surrogate for these spatial extremes, even at the observed overall
rank association. The result does not establish material-frame
persistence, a calibrated spectral coefficient, M07 burden recovery,
M08 forecast skill or physical atmospheric validity. Use CPU on the
already acquired cubes. Preserve controls, the cube roster, per-seed
results and both block scales. The T47 temporal design keeps its own
eligibility gate.

## Provenance and traceability

The manifest records original file identities, timestamps, units,
checksum or bounded range evidence, run IDs and acquired paths under
`/root/ore-ms-artifacts/t49/`. Original payloads and source receipts
are retained outside Git. The T49 direct boundary is WP04/V02/V06,
M05-R01/R02/R06 → MATH-11/MATH-13, MATH-12 and realization accounting.
M08-R01 → MATH-21/ML-10 shares the latent law. WP05 spectral transfer and
WP06 M07/M08 operational estimation and calibration remain outside
this reference contract. T34 remains **HOLD**, T35 remains closed and
the previously recorded M11 dispositions and AC02/AC10/AC11/AC15/AC17/AC19
retain their scopes. T49 executed no model or validation scorer.
[Scientific status](../../M11_SCIENTIFIC_STATUS.md) ·
[Acceptance register](../../ACCEPTANCE_CONDITIONS_REGISTER.md)
