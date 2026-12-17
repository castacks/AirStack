# Independent predictive reliability replication

**Disposition D.** Both frozen maps missed the predeclared calibration
gate on 192 independent moderate-contrast histories at +2 s. RGB exceeded
the 0.20 ECE limit under every policy. LWIR exceeded it narrowly
(0.20172–0.20185). Both modalities retained strong discrimination.

| Modality | Policy | Brier | Log loss | ECE | ROC AUC |
| --- | --- | ---: | ---: | ---: | ---: |
| RGB | R0 | .147512 | .465970 | .25802 | .98268 |
| RGB | R1 | .143494 | .456807 | .22634 | .98586 |
| RGB | R2 | .144636 | .459441 | .24762 | .98563 |
| LWIR | R0 | .164062 | .514126 | .20185 | .95486 |
| LWIR | R1 | .164453 | .514842 | .20172 | .95150 |
| LWIR | R2 | .164302 | .514562 | .20178 | .95291 |

| Modality | Contrast | ΔBrier [paired interval] | Relative Δ [paired interval] | Δ log loss [95% interval] |
| --- | --- | --- | --- | --- |
| RGB | R2−R1 | +.001143 [−.000010, +.002305] | +0.80% [−0.01%, +1.64%] | +.002635 [+.000509, +.004760] |
| LWIR | R2−R1 | −.000151 [−.000369, +.000061] | −0.09% [−0.22%, +0.04%] | −.000280 [−.000686, +.000113] |
| RGB | R2−R0 | −.002876 [−.005031, −.000724] | −1.95% [−3.41%, −0.49%] | −.006529 [−.011056, −.001984] |
| LWIR | R2−R0 | +.000240 [−.000167, +.000655] | +0.15% [−0.10%, +0.40%] | +.000436 [−.000427, +.001326] |

Brier intervals are 97.5% for the two primary R2−R1 comparisons and 95%
for secondary contrasts. Both primary intervals lie inside ±.005. The RGB
log score favors persistence, with a small absolute difference. The fixed
calibration gate determines the disposition even though the primary score
intervals resolve differences smaller than the materiality threshold. For
example, RGB R2's .4–.6 probability bin predicted .486 and observed .962
(51/53); LWIR R2's .2–.4 bin predicted .335 and observed 0/57. See
[results.json](results.json) for all bins and relative log-score intervals.

![Brier scores and paired primary intervals](predictive-scoring.png)

| Execution check | Result |
| --- | --- |
| Independent roster | 96 full and 96 partial, one paired outcome per history |
| T90 issue response | 188 conditioned, 4 retained prior fallbacks |
| Maximum spectral optical depth | .29608 at burden 1, limit .30 |
| Frozen T94 solver | Trust-region exact-Hessian implementation hash verified. Saved coefficients passed ridge stationarity at 4.13×10⁻¹² RGB and 7.13×10⁻¹⁰ LWIR |
| CPU evaluation | 28.5 s wall on the valid roster, under the 900 s cap |

The first execution had cross-role seed overlap with T94. It was excluded
in full. The replacement used the next disjoint million-aligned seed block
with the same allocation, models and endpoints. The
[attempt receipt](rejected-attempt.json) identifies the retained files
in the local artifact directory `/root/ore-ms-artifacts/t95-rejected-seed-overlap`.

**Next action for Director review.** Authorize a prospectively specified
moderate-contrast calibration study of the frozen ranking features, with
persistence as the control and a disjoint calibration and holdout design.
