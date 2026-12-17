# Predictive reliability evaluation

**Disposition B.** Both separate models qualified. The evolving M08
forecast did not improve proper scores over both controls under the
predeclared paired criterion.

| Visible holdout | RGB R0 | RGB R1 | RGB R2 | LWIR R0 | LWIR R1 | LWIR R2 |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Brier | .04969 | .04745 | .04802 | .05337 | .05363 | .05358 |
| Log loss | .17977 | .17588 | .17693 | .18171 | .18228 | .18218 |
| ECE | .09681 | .10203 | .09677 | .09243 | .09854 | .09283 |
| ROC AUC | .99447 | .99585 | .99585 | .99669 | .99611 | .99611 |

| Paired contrast | Mean Brier difference | 98.75% bootstrap interval |
| --- | ---: | ---: |
| RGB R2 − R0 | −.001670 | [−.004071, .000251] |
| RGB R2 − R1 | +.000568 | [−.000071, .001399] |
| LWIR R2 − R0 | +.000215 | [−.000158, .000652] |
| LWIR R2 − R1 | −.000048 | [−.000241, .000121] |

RGB showed a lower R2 score than R0, while persistence gave the lowest
RGB error. Both LWIR differences were small. Every adjusted interval
spans zero. The disjoint calibration ECE gate passed for both modes.
The holdout contains 144 visible and 18 negative scenes. T90 supplied
160 conditioned forecasts and two low-ESS prior fallbacks across all
162 holdout histories. The largest spectral optical depth over the
declared burden range was 0.29608.

| Holdout contrast level | RGB intrinsic / observed / CNR medians | RGB correct | LWIR intrinsic / observed / CNR medians | LWIR correct |
| --- | --- | ---: | --- | ---: |
| Low | .01079 / .01109 / 4.20 | 0/48 | .01717 / .01906 / 30.41 | 0/48 |
| Moderate | .03746 / .03335 / 13.75 | 13/48 | .04801 / .04755 / 75.92 | 31/48 |
| High | .06258 / .05526 / 23.89 | 48/48 | .09878 / .09394 / 149.95 | 48/48 |

Both frontends produced zero false proposals on the 18 negatives.
Across visible targets, both succeeded on 36 histories, RGB alone on
25, LWIR alone on 43 and neither on 40. Paired correctness φ was 0.072
(0.073 full and 0.069 partial). These finite-roster dependence estimates
do not justify multiplying marginal probabilities. Separate conditional
burden/visibility counts are in [results.json](results.json).
Development-history refits give median R2 mapping interval widths of
0.0630 (RGB) and 0.0332 (LWIR), with forecast samples held fixed.

![Reliability and paired Brier differences on visible holdout](reliability.png)

The 162 development, 90 calibration and 162 holdout histories have disjoint
seeds. The cutoffs, ranges and roster were frozen before detector outcomes.
The first bootstrap attempt hit a numerical optimizer failure. The final
runs use the same ridge objective with a trust-region solver and exact
Hessian. Their outputs matched byte for byte. No scene or scientific gate
changed. Frozen source, package and documentation checks passed.

**One action for Director review** — Authorize independent replication on
the prespecified moderate-contrast families, with R2 versus persistence
as the primary comparison and the current detector unchanged.

The result concerns predictive PF1 task reliability, with no adaptive
fusion claim. The sensor and burden mappings remain synthetic assumptions.
Physical calibration remains deferred under the
[T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md).

## Reproduce

Use the pinned [T87 CPU environment](../tide-t87/requirements.txt).
Run from this directory.

```sh
sha256sum -c PROTOCOL.sha256
sha256sum -c SOURCE_SHA256SUMS.txt
export OPENBLAS_NUM_THREADS=1
out="$(mktemp -d)"
PYTHONHASHSEED=1 python3 -B study94.py "$out/first"
PYTHONHASHSEED=31 python3 -B study94.py "$out/replay"
diff -qr "$out/first" "$out/replay"
cmp results.json "$out/first/results.json"
python3 -B -m unittest -q test_reliability
MPLBACKEND=Agg python3 -B plot.py
```
