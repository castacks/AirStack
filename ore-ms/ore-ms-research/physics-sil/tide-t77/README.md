# T77 | Stationarity, dependence and the T78 design

**Decision. Freeze one prospective T78 history.** The former four-block 10% screen mixed physical equilibration with the sampling variability of correlated turbulence. Keep it as a diagnostic. Preserve the terminal state, let numerically valid runs collect the fixed sampling window, and decide stationary-model eligibility separately. [T78 v1](../tide-t78/PROTOCOL.md) · [Requirement changes](../tide-t78/CHANGES.md)

## What the three histories establish

The offline comparison uses 23,345 T69 steps, 26,760 T71 steps and 28,068 committed T76 steps plus its preserved t=60 crossing diagnostic. T69 used ν=κ=0.0022 and seeds 670001/671235/7. T71 used 0.0024 and seeds 670002/671236/7. T76 used 0.0024 and seeds 761513/762521/763531. Different viscosity, seeds and history lengths preclude attributing the differences to any one of them. T69 ends at 50, T71 and T76 at 60. Their nominal spin-up ages are 16.65, 18.17 and 27.25 turnovers. The first two use their archived references. T76 stopped before sealing its own reference, so 27.25 is a proxy using T71's 2.20162. The [numerical receipt](results.json) gives the common [30,50] and [40,50] windows, a matched 16–22 turnover-age comparison with that caveat, native five-unit blocks, and cumulative source and sink totals from the first native point.

| History and screen window | Max four-block deviation K / H | Net budget ΔK / ΔH | Observed ΔK / ΔH | Relative closure K / H |
|---|---:|---:|---:|---:|
| T69 [30,50] | 19.14% / 60.86% | −0.0650 / +1.1542 | −0.0639 / +1.1542 | 0.03282% / 0.000180% |
| T71 [40,60] | 10.50% / 53.31% | −0.0324 / +1.7950 | −0.0315 / +1.7949 | 0.02809% / 0.000124% |
| T76 [40,60] | 25.90% / 15.23% | −0.0069 / −0.1023 | −0.0060 / −0.1023 | 0.02504% / 0.000137% |

H is scalar half-variance. The small T69 and T71 block rounding differences reflect right-end duration weighting for the common reanalysis. The observed T69/T71 conservation calculations agree with their published receipts. T76 closure above is an offline spin-up diagnostic. Its scheduled sampling acceptance was never reached. [T69](../tide-gpu-qualification/t69-production/README.md) · [T71](../tide-t71/README.md) · [T76](../tide-t76/OUTCOME.md)

On the common [40,50] interval, K changes were +0.0735, −0.0811 and +0.2602 for T69, T71 and T76. H changes were +1.4339, −0.3739 and −0.3048. Over each historical screen, the signed budgets explain the changes. T69 gained 1.199 H on [45,50] as production exceeded diffusion. T71 gained 2.169 H across [50,60]. T76 reversed direction across successive final blocks, with net H changes −0.144, +0.447 and −0.244 and a recovering K excursion followed by −0.223 net K on [50,55]. These are resolved physical changes in the observed windows. The small net T76 change and within-window reversals support a correlated-fluctuation explanation for some block deviations, while the larger late T69/T71 H gains show sustained production excess in those intervals. The three histories cannot identify a stationary late regime or establish the cause of changing scalar production.

## What depends on assumptions

Autocorrelations use linearly resampled 0.02-unit diagnostic series and the T72 positive-lobe integral, with detrending and 2-, 4- and 6-turnover cutoff sensitivities in the receipt. Effective counts are heuristic for approximately stationary series. The relevance of correlated blocks follows the general correlated-data error principle. [T72](../tide-t72/README.md) · [Flyvbjerg and Petersen](https://doi.org/10.1063/1.457480)

| History | CV K / H | Correlation time K / H, solver units | Detrended time K / H | Heuristic ESS K / H | Gaussian false-failure K / H |
|---|---:|---:|---:|---:|---:|
| T69 | 0.156 / 0.399 | 3.28 / 2.15 | 1.88 / 2.01 | 3.05 / 4.65 | 64.9% / 96.3% |
| T71 | 0.071 / 0.340 | 2.18 / 2.69 | 2.04 / 2.43 | 4.58 / 3.71 | 5.6% / 94.7% |
| T76 | 0.193 / 0.138 | 2.58 / 1.68 | 2.36 / 1.59 | 3.88 / 5.95 | 77.6% / 50.0% |

The probabilities condition on a stationary exponential ACF and observed marginal CV and correlation time. The calculation integrates the adjacent block covariance exactly, draws 60,000 vectors at seed 7201 and applies the existing 20-unit, four-block max deviation test. Lognormal and variance-matched t5 block laws give T76 marginal failure probabilities of 77.4% / 49.7% and 64.4% / 37.4%, respectively. Halving or doubling the correlation time gives Gaussian T76 endpoints of 70.6% / 76.0% for K and 31.8% / 56.1% for H. The receipts include Monte Carlo standard errors. True stationarity, the process law and the estimates of CV and dependence are uncertain. The marginal rates do not identify a joint error rate, and none is an empirical false-failure rate for these three runs. T72's 636 solver units is an illustrative parameter-dependent crossing, never a required budget.

## Prospective use

T78 retains the finite spin-up age, 60-turnover sampling, operational limits and exact frozen T76 scoring algorithms. The t₀ state is sealed and independently preserved before statistical evaluation. The replacement inference screen tests practical half-window equivalence using contiguous blocks and retains the frozen per-tier ESS and robustness rules. A complete numerically valid history with inconclusive equilibrium can inform descriptive model diagnostics. Qualified independent replication requires the separate inference gates. Earlier dispositions remain in force. The exit paths for supported, unsupported and inconclusive results return to a specific modeling question, with no automatic DNS repetition. [T78 protocol](../tide-t78/PROTOCOL.md)

## Reproduce and verify

Run from `physics-sil` with NumPy 2.3.5. The three inputs are T69 `native.jsonl` in [Box](https://app.box.com/folder/446733148180), T71 `run/native.jsonl` in [Box](https://app.box.com/folder/446736911841), and T76 `failure/batch-000/native-journal.tar.gz` in [Box](https://app.box.com/folder/447259962822). The code checks each archive SHA-256. The terminal diagnostic comes from the committed T76 outcome receipt.

```bash
python3 tide-t77/analyze.py T69_NATIVE T71_NATIVE T76_TAR tide-t77/results.json
(cd tide-t77 && python3 -m unittest -v test_analysis)
(cd tide-t78 && python3 -m unittest -v test_screen)
```
