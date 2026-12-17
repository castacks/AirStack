# T94 protocol

Baseline `c946c4096a36579ea2f898d539b450e2e5477e25`. Use the T89 target
at 10 m with its T87 material unchanged. Independently cross three
background reflectances and three target-minus-background temperatures.
Draw uniformly within each range before any detector output. Hold
illumination, emissivities, reflected ambient radiance, optics and noise
parameters fixed. The atmospheric transfer is frozen nominal 1× fog.

| Level | RGB background reflectance (target 0.64) | LWIR ΔT (target 313.15 K) |
| --- | --- | --- |
| Low | 0.56–0.61 | 0.30–0.90 K |
| Moderate | 0.41–0.48 | 1.65–2.45 K |
| High | 0.27–0.34 | 4.0–6.0 K |

The pre-outcome T87 calculation places the moderate range across the
frozen 0.035 and 0.045 normalized PF1 contrast thresholds (for example,
at burden 0.5, RGB contrast is 0.03496 at reflectance 0.44 and 0.02828 at
0.48. LWIR contrast is 0.04287 at 1.9 K and 0.04993 at 2.3 K).
The window is band radiance, with the unchanged emissivities and
reflected term. Sensor noise is applied before rounding or clipping.
Keep the full spectra. Preflight and enforce τ ≤0.30 on all paths and
burdens. Use M04 first hits on the T89 projection, with the T93 full,
hidden and absent geometry and one partial case. The partial foreground
uses T87 material at 4 m, center (-0.20,0,4) m and half extents
(0.09,0.24) m. It covers the left target column, leaving six rays.
All issue scenes show the full target. Future geometry and background
parameters are known fixture configuration. Future atmosphere and noise
are unknown at issue. Labels use independent pixel geometry and physical
target center (16,12), within 1 px for a correct PF1 proposal.

Every split crosses 3 × 3 contrast families with full and partial target.
Use 8 independent histories per cell for development and holdout, 4 for
calibration diagnosis. Add 9 hidden and 9 absent controls in each split
(one per contrast pair). Totals are 162/90/162, 414 paired histories.
Use split seeds 9410000/9420000/9430000 plus the sequential slot. Each
slot has four separate seeds drawn from offsets 0 (atmosphere), 100,000
(scene material), 200,000 (issue noise) and 300,000 (future noise).
Use frozen stationary M08 then one +2 s OU update after issue processing.
One paired outcome per history avoids treating modalities or pixels as
independent replicates. CPU cap 414 issue/current observation pairs per
run, 252 candidate forecasts, and two verification runs. No retries on
low-information or unfavorable outcomes.

Fit a separate five-coefficient ridge logistic model per modality on
visible development outcomes. Inputs are an intercept, predicted
normalized contrast divided by the PF1 contrast threshold minus one
(at the conditional burden), predetermined issue ROI contrast on that
same scale, a partial-visibility indicator, and the interaction of
partial visibility with predicted contrast margin. Ridge penalty 1 on
non-intercept coefficients, with summed binary log loss. Clip final
probabilities only for logarithmic scores at 1e−6. The no-visible-target
probability of correct localization is structurally zero, with false
proposals retained separately. Development requires ≥16 visible
successes and ≥16 failures and ≥6 of each within the modality's
moderate contrast family. Select neither records nor features afterwards.
Calibration is diagnostic and does not refit. Require visible
calibration ECE ≤0.20 in fixed quintile-width probability bins for
all three forecasters, and both outcomes present. Report each failure.

R0 integrates over the unconditioned +2 s M08 marginal and uses current
sensor evidence in the reliability relationship. R1 integrates the T90
conditioned issue marginal as persistence. R2 uses the conditioned +2 s
marginal. Use the existing 128 equiprobable samples, unchanged 10 m
mapping and T90 fallback. Current ROI and forecast inputs are frozen
before generating independent future innovations. Evaluate visible
holdout and report negatives separately. Report Brier, log loss,
calibration, AUC, joint outcome counts and observed cross-modal
dependence. Use paired percentile bootstrap on independent holdout
histories (2,000 draws, seed 94094). R2 adds measurable information
only if its paired Brier confidence intervals against R0 and R1 are
both below zero (98.75% intervals for four modality/comparator
contrasts), with corresponding mean log-score differences negative.
Separately use 100 development-history bootstrap refits (seed 94095)
for mapping uncertainty at fixed holdout inputs and forecast samples.
No fusion implementation, threshold change or T08 admission rerun.
