# T74 phase-aligned spectral relaxation

14 December 2026 UTC · [Locked protocol](PROTOCOL.md) · [Numerical receipt](results.json) · [Comparison figure](comparison.png)

**BAND-DEPENDENT RELAXATION SUPPORTED**

The comparison used all 182 verified T71 frames at their exact native timestamps and 71 calibration-slab anchors. T71 remains failed under its locked stationarity criteria. Time and phase are nondimensional. Lag labels count frame opportunities. S and ST use the same spectrum and phase speed. S fits one relaxation timescale and ST fits two.

## Decision and calibration

The fitted signed phase speed was +0.0395 periods per solver unit. The fitted times are 0.877 for S and 3.662 / 0.390 for ST (original / added band). The speed and all timescales were interior to the search grid. The calibrated separation is specific to this realization and the fixed phase alignment.

S minus ST improvements on primary band covariance MAE, aggregation MAE and CRPS were **+0.1984, +0.0202, +0.0363** against the locked joint minima of 0.02, 0.01 and 0.002. Their seven deleted-block ranges were [+0.1897, +0.2032] / [+0.0202, +0.0202] / [+0.0320, +0.0398] in the same order. All three improvements remained positive in both spatial slabs and both surge windows. S also missed all three spatial-sufficiency limits in the primary holdout.

| Cohort | Band MAE S / ST | Aggregation MAE S / ST | CRPS S / ST | Maximum spatial error, both |
|---|---:|---:|---:|---:|
| holdout | 0.2369 / 0.0384 | 0.0380 / 0.0178 | 0.3818 / 0.3455 | 0.1326 |
| 45–55 | 0.2355 / 0.0449 | 0.0390 / 0.0187 | 0.3414 / 0.3100 | 0.1628 |
| 55–60 | 0.2358 / 0.0336 | 0.0406 / 0.0203 | 0.4668 / 0.4229 | 0.1001 |
| low_slab | 0.2306 / 0.0340 | 0.0398 / 0.0195 | 0.3983 / 0.3619 | 0.1062 |
| held_slab | 0.2261 / 0.0430 | 0.0303 / 0.0101 | 0.3660 / 0.3363 | 0.0830 |

## Discrepancies in the time holdout

Residuals are DNS minus each candidate. Deleted-block ranges describe sensitivity to contiguous 2.2-unit time deletions. They are neither confidence intervals nor independent replications.

| Endpoint | DNS | S | ST | DNS − S | DNS − ST | Deleted block residual ranges, S / ST | Limitation |
|---|---:|---:|---:|---:|---:|---|---|
| Aligned band covariance at lag 5 · n=0–2 | 0.8406 | 0.5340 | 0.8604 | +0.3065 | -0.0199 | [+0.2981, +0.3118] / [-0.0283, -0.0146] | Fixed phase speed; band energy varies. |
| Aligned band covariance at lag 5 · n=3–15 | 0.2091 | 0.5340 | 0.2436 | -0.3249 | -0.0345 | [-0.3312, -0.3171] / [-0.0408, -0.0267] | Fixed phase speed; band energy varies. |
| Spatial correlation · 8 cells | 0.8118 | 0.8420 | 0.8420 | -0.0302 | -0.0302 | [-0.0337, -0.0274] / [-0.0337, -0.0274] | Shared spectrum and no calibration refit. |
| Spatial correlation · 16 cells | 0.6386 | 0.6453 | 0.6453 | -0.0067 | -0.0067 | [-0.0115, -0.0022] / [-0.0115, -0.0022] | Shared spectrum and no calibration refit. |
| Spatial correlation · 32 cells | 0.4061 | 0.3560 | 0.3560 | +0.0501 | +0.0501 | [+0.0483, +0.0528] / [+0.0483, +0.0528] | Shared spectrum and no calibration refit. |
| Spatial correlation · 64 cells | 0.0770 | -0.0556 | -0.0556 | +0.1326 | +0.1326 | [+0.1211, +0.1458] / [+0.1211, +0.1458] | Shared spectrum and no calibration refit. |
| Segment − point at lag 1 | 0.0256 | 0.0018 | 0.0153 | +0.0238 | +0.0103 | [+0.0230, +0.0252] / [+0.0095, +0.0117] | Overlapping endpoint pairs in a single history. |
| Segment − point at lag 5 | 0.0714 | 0.0223 | 0.0489 | +0.0491 | +0.0225 | [+0.0447, +0.0521] / [+0.0182, +0.0255] | Overlapping endpoint pairs in a single history. |
| Segment − point at lag 10 | 0.0672 | 0.0260 | 0.0466 | +0.0412 | +0.0206 | [+0.0338, +0.0473] / [+0.0132, +0.0268] | Overlapping endpoint pairs in a single history. |

The covariance table below gives aligned real and quadrature components in original / added band order. Quadrature captures phase mismatch under the fixed alignment. Innovation correlation uses the two predicted band residuals at the paired starts and is descriptive.

| Lag | DNS real | DNS quadrature | S, both bands | ST | Innovation correlation S / ST |
|---:|---|---|---:|---|---|
| 1 | 0.9837, 0.8448 | +0.0192, +0.1163 | 0.8821 | 0.9704, 0.7539 | +0.007 / +0.012 |
| 5 | 0.8406, 0.2091 | +0.0748, +0.1006 | 0.5340 | 0.8604, 0.2436 | -0.004 / +0.001 |
| 10 | 0.6892, 0.0385 | +0.1110, +0.0341 | 0.2852 | 0.7404, 0.0593 | -0.008 / -0.011 |
| 20 | 0.4703, 0.0075 | +0.1422, +0.0036 | 0.0813 | 0.5481, 0.0035 | -0.014 / -0.014 |
| 40 | 0.2727, -0.0081 | +0.1687, +0.0168 | 0.0066 | 0.3005, 0.0000 | -0.012 / -0.010 |

| Lag | Mean native Δt | Time pairs | Point CRPS S / ST | Segment CRPS S / ST |
|---:|---:|---:|---:|---:|
| 1 | 0.110 | 135 | 0.2002 / 0.1863 | 0.1632 / 0.1406 |
| 5 | 0.550 | 131 | 0.4550 / 0.4240 | 0.4021 / 0.3605 |
| 10 | 1.101 | 126 | 0.5579 / 0.5077 | 0.5123 / 0.4538 |
| 20 | 2.202 | 116 | 0.6213 / 0.5791 | 0.5861 / 0.5390 |
| 40 | 4.403 | 96 | 0.6616 / 0.6537 | 0.6261 / 0.6172 |

CRPS is in calibration point-SD units. The same issue and target pairs enter both candidates. The score reference is the observed DNS target. S and ST are forecast models, so DNS has no corresponding forecast score. The forecast conditions on the sampled latent observable at the issue time.

## Spectral energy and variance surge

Energy uses the same calibration DC offset and Parseval normalization for every cohort. Omitted energy is the share at n ≥ 16. Frame-level energy correlation describes cross-band dependence within each window.

| Cohort | Total energy | Original n=0–2 | Added n=3–15 | Omitted share | Cross-band energy correlation |
|---|---:|---:|---:|---:|---:|
| calibration | 4.756 | 3.680 | 1.005 | 1.50% | +0.666 |
| 45–50 | 3.474 | 2.505 | 0.902 | 1.94% | +0.748 |
| 50–55 | 4.201 | 3.220 | 0.909 | 1.71% | +0.712 |
| 55–60 | 7.204 | 5.415 | 1.664 | 1.74% | +0.941 |
| holdout | 4.954 | 3.710 | 1.156 | 1.78% | +0.933 |
| low_slab | 5.507 | 4.126 | 1.289 | 1.67% | +0.875 |
| held_slab | 4.477 | 3.316 | 1.076 | 1.90% | +0.922 |

Centered scalar energy rose from 4.201 in 50–55 to 7.204 in 55–60. Cross-band energy correlation reached 0.941 during the surge, while paired linear innovation correlations in the full holdout were small. These measure different forms of dependence. The 45–55 holdout sensitivity excludes the scalar-variance surge. The 55–60 stratum gauges the late behavior using identical model parameters. The exact time and per-cohort counts are in the numerical receipt. Unsupported lags with fewer than eight paired opportunities have no comparison. The records cannot resolve dynamics below the first observed lag. Time blocks, slabs and repeated locations offer sensitivity checks within the same dependent trajectory.

## Implications

The added band contributes 23.3% of the holdout energy and decays faster than the original band under fixed phase alignment. The shared spectrum captures the 16-cell spatial correlation within 0.007 and misses the 64-cell correlation by 0.133. ST still underpredicts the observed segment advantage at all three primary lags. The residual quadrature and correlated energy changes limit the interpretation of the fitted timescales as intrinsic dynamics. A Gaussian covariance comparison on signed DNS fields does not establish accuracy of the M07 observation likelihood or the M08 posterior path forecasts. A change to those models would require qualified observables and independent histories that can discriminate relaxation from changing energy and residual phase evolution. Carry the two-timescale structure into an independent comparison as a candidate. Defer a frozen M05 revision until qualified histories separate band decay from phase and variance effects.

## Reproduce and audit

Use the [T71 Box archive](https://app.box.com/folder/446736911841) with the checksum index, native ledger and all 182 frame files under its run directory. The analysis checks every used file against the archived digests before deserializing the tensors. The read-back was performed during T74. Run from this directory using Python 3.12 with NumPy 2.5.5, SciPy 1.18.1, PyTorch 2.15.0+cpu and Matplotlib 3.11.2.

```bash
CUDA_VISIBLE_DEVICES='' OPENBLAS_NUM_THREADS=1 python3 analyze.py RUN results.json
CUDA_VISIBLE_DEVICES='' OPENBLAS_NUM_THREADS=1 python3 audit.py RUN results.json
python3 plot.py results.json comparison.png
```

The analysis checks Parseval energy and reconstructs the segment filter against direct 16-cell averages. The independent audit recomputes spatial and temporal correlations in real space on the same holdout. The protocol hash and source archive hashes are stored in the receipt.
