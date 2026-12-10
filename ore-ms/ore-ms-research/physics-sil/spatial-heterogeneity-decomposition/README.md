# M11-SIL-T65 Gaussian dependence and spatial heterogeneity decomposition

10 December 2026 UTC · ORE-MS-EXP-PER-001 · predecessor b477a6b9e · protocol lock d416ab9ab.

**MECHANISMS NOT IDENTIFIABLE.** At the locked physical-x displacement of +32 cells, the T64 pooled excess was **+0.08827**. On the primary 64-cell grid, measured variation in local correlations contributed **+0.06148**, about 70% of that excess. Including local means and variances raised the fitted regional-Gaussian prediction to **+0.12407**. The remaining global-rank residual was **−0.03580** (across-seed 95% t interval **[−0.08096, +0.00937]**). On the coarser 128-cell grid that residual was **+0.02447 [−0.01825, +0.06719]**. The locked comparisons established neither residual equivalence nor a robust positive residual beyond the declared ±0.04 margin.

## Reproduced baseline and locked support

The T64 independent verifier replayed byte for byte. T65 separately reproduced the eight physical-x rank-normal effects and Pearson associations, and their raw-affine counterparts, before computing any new region statistics. It retained the publisher-verified **(z, y, x)** storage order, physical x on axis 2, the original rejected-axis output and the T64 correction audit. T64 remains **PHYSICAL TEST INCONCLUSIVE**. T50's scoring files and **INCONCLUSIVE** disposition remain intact. [T64 report and correction](../turbulence-evidence-bridge/README.md) · [T64 audit](../turbulence-evidence-bridge/independent-audit.json)

The analysis uses the same eight original TIDE DNS fields and periodic lattice of 32,768 anchors per field. The lattice stride is eight native cells. Each partner lies +32 physical-x cells away, modulo 256. Pairs remain assigned to the anchor's region even when their partners cross a boundary. The primary cubes are 64 cells per edge at origin (0,0,0). Prespecified comparison cubes are 64 cells at a common 32-cell translation, 128 cells at origin, and a descriptive finite-window stress at 32 cells at origin. These contain 512, 4,096 and 64 anchors per region respectively, in 64, eight and 512 regions. The displacement is π/4 nondimensional solver lengths. Each seed is one history with separate velocity initialization and forcing, conditional on common scalar initialization and release selection. A region, cell pair or multiplier block does not add an independent history. [Prospective protocol](protocol.json)

## Mathematical decomposition

Let $X,Y$ be the two pooled, centered, unit-variance margins under the chosen transform. Let $w_g$ be the anchor fraction in region $g$. Within $g$, write $X=a+\epsilon$ and $Y=b+\eta$ with conditional means $a,b$, centered variances $v,u$, covariance $c$, and correlation $r_g=c/\sqrt{vu}$. Write $M_{ij,g}=E[\epsilon^i\eta^j\mid g]$ and $\kappa_{22,g}=M_{22,g}-vu-2c^2$. The exact population expansion is

$$
E[X^2Y^2\mid g]
=vu+2c^2+a^2u+b^2v+4abc+a^2b^2
  +2aM_{12,g}+2bM_{21,g}+\kappa_{22,g}.
$$

The pooled covariance is $\rho=\sum_g w_g(c+ab)$ on this standardized support. Subtracting $1+2\rho^2$ from the weighted first six terms gives $D_G$, the fitted Gaussian-region predictor. The remaining exact plug-in terms are the interaction of local offsets with centered third moments and the weighted local fourth cumulant. The calculation recomputes centering and scaling after spatial reweighting.

When local means are zero and both variances one at the pooled standardization, $D_G=H_\rho=2\operatorname{Var}_w(r_g)$. If each pair is conditionally Gaussian, the other two terms vanish. Without common local means and variances, $D_G-H_\rho$ includes location and scale variation **and their interactions with covariance**. It is not a standalone variance component. For locally standardized variables, the exact identity is $D_{\mathrm{local\ pool}} = H_\rho + \sum_g w_g D_g$. This describes a different pooled variable.

The primary input is the T64 full-lattice normal score, using midpoint ranks with midranks for ties. A sensitivity uses affine-standardized raw scalar. A third view ranks the two margins separately within each anchor region, then centers and scales locally. A global marginal rank transform does not guarantee Gaussian regional margins. Local re-ranking addresses that issue at the cost of changing the pooled target and using a finite empirical transform. If local correlations vary within a region, its mixed fourth residual can still include unresolved subregion mixing. Neither fitted-region transform establishes a unique local copula.

## Original-data results

All results refer to the same T64 pair geometry. The reported units are dimensionless standardized mixed-fourth moments. The comparison columns show across-seed means with 95% t intervals where indicated. The last column is the locally re-ranked mean of the per-region residuals, rather than the residual from the global rank fit.

| Region grid | Correlation term $H_\rho$ | Gaussian-region prediction $D_G$ | Global-rank residual $D-D_G$ [interval] | Local-rank mean residual [interval] |
|---|---:|---:|---:|---:|
| **64, origin 0** | +0.06148 | +0.12407 | **−0.03580 [−0.08096, +0.00937]** | +0.01327 [−0.00616, +0.03269] |
| 64, origin 32 | +0.04994 | +0.12122 | −0.03294 [−0.08450, +0.01861] | +0.01829 [−0.00450, +0.04108] |
| 128, origin 0 | +0.01674 | +0.06380 | +0.02447 [−0.01825, +0.06719] | +0.06761 [+0.02305, +0.11216] |
| 32, origin 0 (descriptive) | +0.12075 | +0.13227 | −0.04400 [−0.05934, −0.02865] | −0.07613 [−0.08187, −0.07039] |

On the primary grid the exact decomposition of +0.08827 is +0.06148 correlation heterogeneity, +0.06259 additional Gaussian mean/scale interactions, −0.03275 third-moment interactions and −0.00305 weighted fourth cumulant. The full global-rank residual adds the last two terms. The raw-affine primary view gives −0.03966 [−0.09205, +0.01273] after the Gaussian predictor. That normalization sensitivity retains the partition dependence.

| Seed | Baseline $D$ | Primary $H_\rho$ | Primary $D_G$ | Primary global-rank residual | Primary local-rank residual |
|---|---:|---:|---:|---:|---:|
| 0 | +0.1493 | +0.0528 | +0.1298 | +0.0196 | +0.0284 |
| 1 | +0.0774 | +0.0528 | +0.0522 | +0.0252 | +0.0411 |
| 2 | +0.0524 | +0.0652 | +0.1579 | −0.1056 | −0.0153 |
| 3 | +0.1691 | +0.0723 | +0.1601 | +0.0090 | +0.0156 |
| 4 | −0.0163 | +0.0658 | +0.0703 | −0.0866 | +0.0068 |
| 5 | +0.0673 | +0.0649 | +0.0841 | −0.0168 | +0.0386 |
| 7 | +0.1432 | +0.0591 | +0.1767 | −0.0336 | +0.0132 |
| 8 | +0.0638 | +0.0588 | +0.1614 | −0.0976 | −0.0224 |

Fixed-eight-seed spatial reweighting gave primary global-rank residual intervals **[−0.06503, −0.02993]** and **[−0.06984, −0.02645]** using 32- and 64-cell dependence blocks. The matching primary local-rank intervals were **[−0.00389, +0.02106]** and **[−0.00342, +0.02642]**. These are conditional multiplier percentiles with fixed ranks and refitted moments. The 1,024 draws carry both endpoints with the anchor and use common weights across regional fits, preserving co-movement across regions within a draw. The multipliers change moment-estimation noise, so these intervals are sensitivity summaries alongside the independent-history intervals. Neighbor correlations of local correlation on the primary grid reached +0.320. On the eight-region coarse grid the neighbor statistics are themselves unstable. Removing the later first eligible time of seed 8 left the primary global-rank interval at [−0.07483, +0.02089]. All three gated partitions passed the finite-window guard and failed both residual rules.

## Method controls and finite-window limits

- Exact Gaussian polynomial quadrature yielded residual zero at correlation 0.35. Two equal regions at correlations 0.05 and 0.65 gave the same pooled correlation, with **0.180** excess explained entirely by regional correlation variation. Allowing Gaussian means and scales to vary gave **0.47065** excess, of which only **0.12500** is the correlation term.
- A non-Gaussian matched-covariance control mixed correlations +0.7 and −0.7 in proportions 0.75/0.25 within each region. Its pooled correlation was 0.35 and its **0.735** mixed fourth residual survived the regional Gaussian adjustment. A 40-node rank fixture with ties was invariant under a strictly increasing transform. This validates the finite roster's rank convention.
- In repeated homogeneous IID Gaussian control panels, the plug-in correlation term was +0.02344, +0.00299 and +0.00037 at 64, 512 and 4,096 pairs per region. Cross-half estimates were −0.00022, +0.00006 and +0.00001. A stationary, periodic Gaussian field control with known physical-axis correlation 0.3243 produced mean plug-in and cross-half terms 0.00342 and 0.00031 on the 64-cell partition. These controls show finite-window noise even for homogeneous fields. They do not supply a bias correction calibrated to TIDE.
- On TIDE the primary plug-in correlation term of 0.06148 changed to **0.05833** under the split-product sensitivity (difference 0.00315 [0.00270, 0.00359]). The difference on 32-cell regions was 0.04175. The split follows the parity of the sum of native 16-cell tile indices. The +32 physical-x partner preserves that parity. The two halves have disjoint nodes but correlated spatial support, and their correlation errors can co-vary. The cross-product may retain that error covariance. Its strength is as a finite-window sensitivity, with negative estimates retained.

## Implications for M05–M08

The data show substantial measured regional variation and a positive Gaussian predictor at the tested geometry. At the declared resolution, neither a homogeneous Gaussian spatial model nor Gaussian local copulas can be rejected on the strength of this decomposition. One snapshot per seed uses the same field to estimate region parameters and assess their residuals. Region size changes what gets called local dependence, and the primary fit overpredicts the pooled excess. The coarse local-rank positive estimate does not clear the prespecified uncertainty and cross-partition requirements. T65 therefore leaves the mechanism unresolved.

For $B_h=n^{-1}\sum_i g(F_{i,h})$ with logistic $g$, conditioning on a spatial regime gives

$$
\operatorname{Var}(B_h)=
E_g\big[\operatorname{Var}(B_h\mid g)\big]
+\operatorname{Var}_g\big(E[B_h\mid g]\big).
$$

The within-regime term sums covariances of logistic-transformed field pairs along the ray. Region means and scales can alter both terms. The even–even fourth residual alone cannot determine centered logistic covariance, which depends on odd components at symmetric margins. Nor can it determine conditional lower-tail RGB/LWIR transmission probabilities. Those require the joint law on issue and future rays and a qualified optical map. No TIDE solver length was assigned physical metres or used to set an M05 parameter. [Frozen M05 model](../../m05/SCIENTIFIC_MODEL.md) · [Frozen M08 model](../../m08/SCIENTIFIC_MODEL.md)

The minimum mechanism test needs unexposed, independently forced histories with the same registered pair support, using separate histories to fit regional means, scales and correlations and to test their fourth-moment predictions. A forecast test also needs time-aligned issue and future same-support scalar and optical references, and velocity if testing transported persistence. T47 remains **BLOCKED**, T50 remains **INCONCLUSIVE**, and previous calibration and scientific holds are preserved.

## Independent verification and replay

The verifier independently loads the provenance-checked originals and builds partners from native integer indices. Its centered moments use binomial transforms of moment tensors. It separately reconstructs the Gaussian-region prediction, local ranks, all local and pooled statistics, group intersections, spatial draw weights, seed intervals and the locked decision. A first execution stopped while packing seed sign counts into the report. Correcting list-to-array conversion left the protocol and roster unchanged.

Run in this directory with Python 3.12.3, NumPy 2.5.5, C-Blosc 1.21.5 and single-threaded BLAS. If needed, bind the local C-Blosc library with the T64 runtime variables. The T64 audit replay receipt is outside Git under the T65 artifact root. Fresh output file names are required.

```sh
export OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
python3 -B study.py /root/ore-ms-artifacts/t64 /root/ore-ms-artifacts/t65/t64-reverified.json /tmp/t65-results.json
python3 -B study.py /root/ore-ms-artifacts/t64 /root/ore-ms-artifacts/t65/t64-reverified.json /tmp/t65-repeat.json
python3 -B verify.py /root/ore-ms-artifacts/t64 /root/ore-ms-artifacts/t65 /tmp/t65-results.json /tmp/t65-repeat.json /tmp/t65-audit.json
cmp /tmp/t65-audit.json independent-audit.json
```

[Independent audit](independent-audit.json) · [Evidence hashes](evidence.sha256) · [Scientific status](../../M11_SCIENTIFIC_STATUS.md) · [Requirements traceability](../../m11/REQUIREMENTS_TRACEABILITY.csv)
