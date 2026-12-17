# Paired evaluation and severity limits

| Stratum | Reference max spectral τ | Independent histories run / planned | Calibrated issues P0/P1 | Fixed-scene controls, issued and admitted |
| --- | ---: | ---: | ---: | --- |
| Clear | 0 | 12/12 | 0/0 | None |
| Atmospheric 1× | 0.1480 | 12/12 | 0/0 | 8/8 issued and admitted |
| Atmospheric 6× | 0.8882 | 0/12 | — | Optical refusal |
| Atmospheric 12× | 1.7765 | 0/12 | — | Optical refusal |
| Solid | 0 | 12/12 | 0/0 | None |
| Combined 1× | 0.1480 | 12/12 | 0/0 | 0/8 issued or admitted |
| Combined 6× | 0.8882 | 0/12 | — | Optical refusal |
| Combined 12× | 1.7765 | 0/12 | — | Optical refusal |

The preflight ran the actual T87 spectral attenuation gate. At reference
burden 0.5 the 6×/12× cases exceed its τ ≤0.30 scope. For scale, the
straight-path Poisson proxy for two or more interactions at the maximum
optical depth is 0.010, 0.223 and 0.530 at 1×, 6× and 12×. It gives no
bound on multiple-scattered radiance. T87 uses prescribed path radiance
and a thin-fog scattering approximation. No out-of-scope sensor image,
scaled likelihood, or forecast was generated. Supported images use
full spectral transport and band integration in T87.
[Optical preflight](optical-preflight.json)

| Paired metric | 48 independent histories | 16 fixed-scene controls |
| --- | ---: | ---: |
| T92 calibration coverage | 0% | 100% |
| Valid forecasts / admitted | 24 / 0 | 16 / 8 |
| P0 and P1 issuance / abstention | 0% / 100% | 50% / 50% |
| P0 and P1 correct / incorrect issues | 0 / 0 | 8 / 0 |
| Selective risk | Undefined | 0/8 in both |
| False issuance / missed visible target rate | 0% / 100% | 0% / 0% |
| Mean issued localization error | Undefined | 0 px |
| Correct / incorrect vetoes | 0 / 0 | 0 / 0 |

The history cohorts sample independent frozen OU trajectories and sensor
noise. The T92 map applies to the fixed nominal templates, so changing
burdens and clear scenes abstain under both policies. Raw proposals and
per-stratum ESS remain in the [evaluation record](evaluation.json).
Fixed-scene controls independently sample noise while holding atmosphere
and geometry to T92. They are reported separately from independent
environmental histories. P2 was ineligible under the unmodified conditioned
joint contract.

Coverage and correct-issue paired differences were zero in both cohorts.
Bootstrap intervals on observed differences also collapse to zero because
there were no discordances. The 95% Wilson upper bounds on discordance
are **7.41%** for histories and **19.36%** for fixed-scene controls.
At the controls' matched 50% coverage both policies had risk 0/8, with
a 95% Wilson upper bound of 32.44%. There were no baseline errors to remove.

![Optical support and observed paired risk–coverage point](paired.png)

**Disposition C.** Within the accepted optical scope the direct fraction
is at least exp(−0.30) ≈ 0.741. The authorized 1× forecast has the stronger
floor exp(−0.24) ≈ 0.787. T54 requires at least half its samples below
0.5, so no valid forecast in this scope can trigger a veto. These
observations establish the limitation of this binary rule. They provide
no evidence of improvement from continuous modality weighting or of
empirical forecast skill or VO performance. The burden mapping remains
assumed. Physical calibration is deferred under the
[T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md).

**One next action for Director review** — Decide whether to authorize a
different predictive decision criterion that can operate within qualified
optical and correctness domains, given that the frozen T54 veto is
unreachable there.
