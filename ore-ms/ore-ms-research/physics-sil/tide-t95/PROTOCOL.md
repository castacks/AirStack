# T95 protocol

Baseline `ebcb18df578d5a6096346af9e0ec611ac45ee66c`. Freeze the
T94 model, observation, calibration, detector, and M08/T90 configuration.
Use its only assessed horizon, +2 s, with one paired outcome per history.
This is a replication on new synthetic histories from the same generator.

| Allocation | Predeclared design |
| --- | --- |
| Geometry | 96 full and 96 partial, T89 target at 10 m; all issues full |
| Materials | Both moderate, independent uniform RGB background 0.41–0.48 and LWIR ΔT 1.65–2.45 K |
| Seeds | Slots 10000000–10000191, full first; offsets 0 atmosphere, 100000 material, 200000 issue noise, 300000 future noise |
| Controls | R0 unconditional +2 s burden with current ROI, R1 issue posterior persistence, R2 +2 s posterior. 128 equal-weight samples per arm; retain T90 prior fallback |
| Budget | One single-threaded CPU evaluation, 192 issue/future pairs and 192 condition calls, 900 s wall cap. Stop at the fixed count or on seed overlap, invalid support, source failure or timeout. No expansion or result-dependent retries |

T94 pooled R2−R1 differences were +0.000568 RGB and −0.000048 LWIR
with adjusted interval widths 0.00147 and 0.00036 over 144 visible
histories. Moderate-only outcomes concentrate near detector thresholds.
A budget of 192 (four times T94's 48 moderate histories per modality)
halves the nominal standard error relative to 48 at equal variance.
Even tripling the pooled paired standard deviation gives an approximate
RGB interval half-width of 0.002 under square-root scaling. The design
targets resolution of a 0.005 absolute Brier change (roughly 10% of T94
pooled error), with no power guarantee for differences of T94's size.

**Primary.** R2−R1 Brier per modality. Use 10,000 paired percentile
bootstrap draws, seed 95095, within fixed geometry strata, with 97.5%
intervals per modality (Bonferroni family). D takes precedence if either
model has one outcome class or any policy ECE exceeds T94's 0.20 gate.
A requires an upper bound below −0.005 in at least one modality and no
material degradation in the other (upper bound below +0.005).
B requires both lower bounds above −0.005. Otherwise C. End on the
predeclared count regardless of disposition.

**Secondary.** Report R2−R0 and log-loss contrasts, calibration in fixed
quintile bins and ROC AUC, with descriptive 95% paired intervals for
score differences. Relative differences use the paired comparator mean
with the same bootstrap weights. Report the sole +2 s horizon explicitly.

**Transfer.** Compare R2 with R1 on the unitless 10 m path-average burden
and band-effective 10 m optical depth (negative log of band-weighted
transmission). Use ensemble CRPS, mean bias, MAE and mean ensemble SD.
Use T94 center-ray normalized radiance contrast and CNR against their
latent future values, and separately score expected fixed-mask ROI
contrast against independently noisy, quantized ROI observations.
The ROI projection applies the same T87 signal to the same target and
background ray paths, averaging before clipping and rounding. The ROI
diagnostic retains quantization and clipping in the observation residual.
Report per-stage relative CRPS changes and 95% paired intervals.
A 5% relative CRPS change is material for these diagnostics. Report
intrinsic contrast, atmospheric ensemble spread, and the noisy ROI minus
its noise-free latent signal separately. The CNR target is the T87 modeled
single-pixel contrast-to-noise ratio.

**Joint outcomes.** Report all four outcomes, marginals, phi, best fixed
modality and the retrospective oracle and gap overall and by geometry.
Report 95% independent-history bootstrap intervals for phi and the gap.
Measure whether the frozen RGB-minus-LWIR probability ranks RGB-only
above LWIR-only on discordant pairs using ROC AUC, including a 95% interval
for each policy. A 5 percentage point oracle gap and 0.60 discordant AUC
are the descriptive materiality reference points. No selection policy.

Use issue codes and issue ROI only for conditioning and prediction,
with known future fixture geometry/material. Generate future innovations
and noise after forming predictions. Optical preflight covers every ray
for burden in [0,1] at the frozen fog multiplier with spectral τ ≤0.30.

The attempted 9510000 block was invalidated in full after detection of
cross-role seed overlap with T94. The million-aligned replacement block
is disjoint from T94 and the rejected run. See the [attempt receipt](rejected-attempt.json).
