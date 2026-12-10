# M11-SIL-T64 independent turbulence evidence bridge

10 December 2026 UTC · ORE-MS-EXP-PER-001 · predecessor `9f35d722b` · protocol lock `78fadaa43` · source-axis correction `09997e328`.

**PHYSICAL TEST INCONCLUSIVE.** On eight original TIDE DNS scalar snapshots, the new rank-normal mixed-fourth residual at the locked displacement of +32 physical-x cells averaged **+0.0883**. Seven histories gave positive effects; the locked exact sign rule required eight. The two-sided sign p-value was 0.0703. The secondary +32 physical-y result was positive in all eight histories and remains descriptive. These are new computations on previously exposed, independently generated numerical turbulence fields. They supply exploratory evidence on native solver support.

## Evidence and eligibility

The local artifact tree and read-only Box project file inventory contained none of the original TIDE scalar chunks. One bounded restoration retrieved the exact 18 T49 objects (426,405,102 bytes) from T49's revision-pinned origin URLs. All lengths and SHA-256 values matched the earlier manifest. The native scalar cubes total 425,328,616 compressed bytes. The other restored objects establish the release, native clock, seed array, resolution signal and solver lineage. No additional fields or replacement frames were acquired. [T49 data manifest](../public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json) · [Evidence hashes](evidence.sha256)

| Evidence | Directly supported | Boundary for a new calculation |
|---|---|---|
| TIDE `scalar_sc1_256_fp64` | Eight `256³` native periodic fields of nondimensional scalar perturbation `θ`, one frame from each seed. Equal-time spatial covariance and pairwise mixed moments are executable. Pairing is on native point nodes. Directional support is explicit. | The retained packet has one cube per seed and no aligned velocity values. Finite-tail temporal transition, autocorrelation and scalar–velocity coupling require a verified sequence of native same-seed scalar fields, with matching velocity fields for coupling or a material-frame test. Direction-dependent summaries on this lattice do not establish spatial variation from station to station. |
| PALM D6 | T29/T31 receipts and retained native metadata establish the transverse station geometry, header quantity `s_yz`, nominal kg/m³ storage units, time support and continuous D6 lineage. Prior crosswind correlation results are available as exposed summaries. | The original 16 T29 scalar excerpts or `subset.npz` are absent in the accessible store. A new D6 original-data statistic would need those bytes, or an original independently evolved matched run for fresh replication. The 16 exposed members and other sections share one lineage. |
| PALM D12 | T33/T34 receipts describe 24 original members across development and holdout windows, including native scalar and staggered velocity support. Prior spatial-width and +50 ms results remain available. | The original fields and retained sample/prediction packet are absent from the accessible store. A new autocorrelation or coupling diagnostic needs the native scalar and synchronized staggered velocity excerpts with their coordinate binding. The exposed sections share one D12 history and cannot substitute for T47's six independent histories. |

The verification read publisher metadata and original release code. The DNS uses a periodic side length of $2\pi$ solver units, Schmidt number 1, diffusivity and viscosity 0.0022 in solver units, and an imposed vertical scalar gradient. The passive-scalar forcing term is $-G w$ with $G=1$. It has no localized emission source or qualified optical observation operator. The velocities use distinct initial conditions and per-IC OU forcing, from base seed 1234 plus the original IC seed. The scalar initialization seed is shared (7). Thus the eight histories give independent forcing/velocity replicates conditional on the common scalar initialization, recipe and release selection. Each field is the first eligible stored snapshot for its seed. Native $k_{max}\eta$ values span 1.502–1.720. Seven snapshot times are near 30 solver units and seed 8 is at 31.345. The release filters on instantaneous resolution, which limits high-order inference to its retained support. [T49 qualification](../public-data-qualification/T49_PUBLIC_DATA_QUALIFICATION.md) · [T60 D6 lineage](../d6-replication-gate/README.md) · [T34 D12 evidence](../d12-width-forecast/README.md)

### Source-axis correction and T50 scope

The publisher's `solver/grids.py` specifies array order **(z, y, x)**. The run driver writes `θ` directly from the inverse FFT and the Zarr exporter copies the tensor without transposing. The first T64 pass inherited T50's contrary axis convention and put the primary shift on stored axis 0. That output is retained as `axis-label-mismatch.json`. The correction moved the originally declared physical-x comparison to stored axis 2 with the same scientific displacement, block rules and decision criteria. The independent audit reconciles all three 32-cell results across the two labelings, including the permutation of the block dependence axes. The incorrect output predates the corrected lock and had already exposed the 32-cell directions under their old labels. The corrected analysis retains the physical-x primary named in the original design, and all secondary results keep their descriptive status.

The T50 scorer used stored axis 0 for a 16-cell shift. Its independent auditor used the same stride under the name x. The recorded T50 numbers therefore concern the physical vertical axis z. The published horizontal interpretation has a source-axis qualification issue. T64 did not rescore T50 or alter its frozen report or **INCONCLUSIVE** disposition. [T50 execution contract](../tide-spatial-tail/EXECUTION.md) · [Historical T50 result](../tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md)

## Locked diagnostic and results

M05's bivariate equal-time Gaussian latent implies zero mixed fourth residual for standardized latent values $X,Y$,

$$
D = E[X^2Y^2] - 1 - 2\rho^2.
$$

This identity also holds for latent Gaussian copula scores after the population probability-integral transform. T64 used empirical midpoint ranks with midranks for ties and normal quantiles on the fixed sparse lattice. The rank transform avoids requiring a concentration scale and is invariant to monotone point conversion. Every displacement permutes the same marginal lattice. The primary shift is 32 physical-x cells, or $\pi/4$ solver lengths. Anchors are $(0,8,\ldots,248)$ along each coordinate with periodic partners. Each seed contributes 32,768 pairs and one effect estimate. The raw affine transform provides a separate sensitivity that also reflects the native marginal distribution. No DNS distance was converted into metres.

The uncertainty calculation preserves paired endpoints in 4,096 whole-anchor-block resamples at each of 32³ and 64³ native cells. Full-lattice ranks are held fixed for those resamples. Means, variances, correlation and the mixed fourth moment are recomputed. The within-snapshot intervals are conditional and approximate. In particular, the primary large-block influence showed lag-one correlation up to 0.500 on physical y in seed 2. The across-seed sign rule and the later-frame sensitivity guard against using spatial pairs as independent histories. [Locked protocol and disposition rule](protocol.json)

| Primary physical +32 x | Correlation $\rho$ | Rank-normal $D$ | 64³ within-seed block interval |
|---|---:|---:|---:|
| Seed 0 | 0.2584 | +0.1493 | [+0.0642, +0.2375] |
| Seed 1 | 0.4037 | +0.0774 | [−0.0380, +0.1930] |
| Seed 2 | 0.4316 | +0.0524 | [−0.0790, +0.1846] |
| Seed 3 | 0.3017 | +0.1691 | [+0.0582, +0.2765] |
| Seed 4 | 0.3751 | −0.0163 | [−0.1233, +0.0827] |
| Seed 5 | 0.2892 | +0.0673 | [−0.0220, +0.1634] |
| Seed 7 | 0.3579 | +0.1432 | [+0.0056, +0.2853] |
| Seed 8 | 0.3628 | +0.0638 | [−0.0419, +0.1762] |

The primary across-seed t interval is **[+0.0367, +0.1399]** and the min/max median interval is **[−0.0163, +0.1691]** under a common-median assumption. The fixed-eight-seed block intervals are [+0.0600, +0.1145] at 32³ and [+0.0475, +0.1259] at 64³. The prespecified t interval omitting the later first snapshot is [+0.0309, +0.1526]. The intervals for the mean favor positive excess. The seed sign and median criteria leave the locked decision inconclusive. Gaussian closure remains unresolved.

| Physical direction and native shift | Mean rank-normal $D$ | Positive seeds | Mean raw-affine $D$ |
|---|---:|---:|---:|
| x +8 cells | +0.0379 | 7/8 | −0.0550 |
| x +16 cells | +0.0690 | 7/8 | +0.0265 |
| **x +32 cells** | **+0.0883** | **7/8** | **+0.0816** |
| x +64 cells | +0.0378 | 5/8 | +0.0423 |
| y +32 cells | +0.1173 | 8/8 | +0.1032 |
| z +32 cells | +0.0443 | 7/8 | +0.0256 |

The y-direction mean t interval is [+0.0589, +0.1758]. The primary contrast stays positive in seven histories with either transformation, while the x +8 mean changes sign. That sensitivity supports reporting the dependence diagnostic separately from the raw scalar's fourth moments. These auxiliary comparisons are descriptive. Their fixed-support differences do not identify translation nonhomogeneity or a plume-width mechanism. The numerical report includes both block scales for every seed, direction and normalization.

## Physical and forecast interpretation

On standardized rank-normal support $D$ is the excess amplitude co-variation beyond the bivariate Gaussian prediction $2\rho^2$. A positive physical-x result replicated on the same native support would challenge the point-pair Gaussian copula approximation. Pooled spatial variation can also produce this signature. For example, conditionally Gaussian pairs with the same marginal means and variances and different local correlations have $D=2\operatorname{Var}(\rho_{local})$ after pooling. This is a mathematical ambiguity of the statistic. It leaves local non-Gaussian dependence and spatially varying correlation unresolved. The T61 alternatives are Gaussian on every specific equal-time point-pair geometry. The T61 switching and multiscale mechanisms cannot be distinguished by this snapshot diagnostic.

For the standardized latent amplitude average $Q=n^{-1}\sum_i (X_i^2-1)$, nonzero pair residuals would change its variance relative to a matched-covariance Gaussian calculation by $n^{-2}\sum_{i,j}D_{ij}$. M08 instead predicts $B_h=n^{-1}\sum_i g(F_{i,h})$ with logistic $g$ and transmission $T_\lambda=\exp[-L(\kappa_{0,\lambda}+a_\lambda B_h)]$. The variance of $B_h$ depends on all pairwise covariances of the transformed fields, and its conditional tail probabilities also depend on the joint law linking the issue and forecast-time rays. The even–even fourth residual alone does not specify the covariance of centered logistic responses, which are odd about zero. It supplies no sign or magnitude for the change in burden variance, optical event probabilities, coverage or forecast skill. No operational parameter was fitted. [Frozen M05 model](../../m05/SCIENTIFIC_MODEL.md) · [Frozen M08 model](../../m08/SCIENTIFIC_MODEL.md)

A quantitative forecast test requires independent histories with same-support measurements of the issue ray and future ray on the original native clock, qualified concentration-to-burden/optical transfer and independent future transmission outcomes. Coincident scalar and velocity sequences with verified geometry would additionally separate intrinsic temporal dependence from advection. A predeclared unexposed horizontal DNS cohort could test only the native equal-time copula finding. T47 remains **BLOCKED**, T50 remains **INCONCLUSIVE**, and the T34 HOLD, T35 closure, T51/T52 operator limits and INT-17 HOLD are preserved.

## Verification and replay

The independent verifier bound the 18 restored identities, publisher code and native metadata, and used integer subscripts to construct the physical periodic partners. It independently computed ranks, direct centered moments, both block bootstraps, influence correlations, across-seed intervals and the disposition. It also replayed the retained T60 metadata audit byte for byte. The initial pre-data check corrected a codec-metadata expectation for the native time and seed arrays (LZ4 instead of the scalar cube's Zstd). The output with the wrong storage-axis labeling remains outside Git as a QA record.

Run from this directory with Python 3.12.3, NumPy 2.5.5, C-Blosc 1.21.5 and single-threaded BLAS. If C-Blosc is outside the default loader path, point `T64_BLOSC_LIB` to it and bind its local dependency directory. The already verified originals are under `/root/ore-ms-artifacts/t64/originals`.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B score.py /root/ore-ms-artifacts/t64/originals /tmp/t64-results.json
python3 -B score.py /root/ore-ms-artifacts/t64/originals /tmp/t64-repeat.json
python3 -B audit.py /root/ore-ms-artifacts/t64/originals /tmp/t64-results.json \
  /root/ore-ms-artifacts/t60.XlpK2Z /tmp/t64-audit.json --repeat /tmp/t64-repeat.json \
  --rejected-axis-pass /root/ore-ms-artifacts/t64/axis-label-mismatch.json
cmp /tmp/t64-audit.json independent-audit.json
```

[Independent audit](independent-audit.json) · [Original and derived evidence hashes](evidence.sha256) · [Scientific status](../../M11_SCIENTIFIC_STATUS.md) · [Requirements traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv)
