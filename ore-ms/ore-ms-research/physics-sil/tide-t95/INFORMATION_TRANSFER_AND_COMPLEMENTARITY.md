# Information transfer and modality complementarity

All comparisons use the same 192 independent histories at +2 s. Negative
relative CRPS differences favor M08 (R2) over persistence (R1).
Intervals are paired 95% bootstrap intervals.

| Forecast target | R1 CRPS | R2 CRPS | Relative difference [95% interval] |
| --- | ---: | ---: | --- |
| 10 m path-average burden | .11234 | .07989 | −28.9% [−32.9%, −24.5%] |
| Effective optical depth, RGB bands | .02672–.02712 | .01900–.01928 | −28.9% [−32.9%, −24.5%] in each |
| Effective optical depth, LWIR | .01709 | .01215 | −28.9% [−32.9%, −24.5%] |
| Latent center-ray contrast, RGB | .000749 | .000530 | −29.3% [−33.2%, −24.8%] |
| Latent center-ray contrast, LWIR | .000174 | .000125 | −27.9% [−32.5%, −22.7%] |
| Modeled CNR, RGB | .2110 | .1490 | −29.4% [−33.4%, −24.9%] |
| Modeled CNR, LWIR | .2778 | .2002 | −27.9% [−32.5%, −22.7%] |
| Independently noisy ROI contrast, RGB | .000949 | .000711 | −25.0% [−28.6%, −21.1%] |
| Independently noisy ROI contrast, LWIR | .000232 | .000178 | −23.1% [−27.0%, −18.8%] |

Burden forecast mean MAE fell from .12129 to .11297 and signed mean
error from +.01603 to +.01217. Mean predictive SD rose from .01677 to
.13936. The proper-score improvement accompanied a much wider
predictive distribution. Optical depth uses band-weighted transmission
over the same 10 m support as the matched burden. The optical advantage
survived radiance transfer and was smaller against noisy ROI observations.

| Contrast component | RGB | LWIR |
| --- | ---: | ---: |
| Intrinsic contrast SD across fixtures at zero burden | .004031 | .004671 |
| Mean R2 atmospheric ensemble SD of ROI contrast | .000918 | .000188 |
| Noisy ROI minus latent ROI, RMS including quantization | .000785 | .000193 |
| Mean absolute change in predicted correctness, R2 vs R1 | .00643 | .00128 |

The optical improvement did not translate into a material task-score
gain with the frozen maps. These maps ranked outcomes well, but their
probabilities failed the moderate-cohort calibration gate. This design
cannot isolate how much of the task-score result comes from map
misspecification versus the small probability changes induced by the
forecast.

## Paired correctness

| Geometry | n | Both | RGB only | LWIR only | Neither | RGB | LWIR / best fixed | Oracle | Gap [95% CI] | φ [95% CI] |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | --- |
| All | 192 | 37 | 32 | 59 | 64 | 35.9% | 50.0% | 66.7% | 16.7 pp [11.5, 22.4] | .054 [−.089, .192] |
| Full | 96 | 23 | 16 | 30 | 27 | 40.6% | 55.2% | 71.9% | 16.7 pp [9.4, 24.0] | .063 [−.139, .259] |
| Partial | 96 | 14 | 16 | 29 | 37 | 31.3% | 44.8% | 61.5% | 16.7 pp [9.4, 24.0] | .025 [−.172, .228] |

![Joint RGB and LWIR correctness by geometry](joint-correctness.png)

On the 91 discordant histories, the issue-time RGB-minus-LWIR probability
margin ranked all RGB-only cases above all LWIR-only cases for R0, R1 and R2
(AUC 1.00 each, empirical bootstrap intervals 1.00–1.00 at shown precision).
The bootstrap reuses the observed ranks and gives no guarantee on unseen
cases. The gap exceeds the predeclared 5 pp reference on this roster and
the ranking signal was already present with instantaneous information.
The oracle uses future labels by construction. The study estimated
neither an achievable selection accuracy nor a fusion policy.

These findings are conditional on the matched synthetic OU dynamics,
fixed T87 optical mapping, known geometry and materials, and PF1 task.
Physical measurements remain deferred to M12 HIL under the
[T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md).
