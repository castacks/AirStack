# Predictive geometric observation evaluation

**Disposition A at L1 image-domain scope.** Upper-severity RGB
gradient-energy forecasts met the material CRPS gate against both P0
and P1 at short and long horizons under both assumed encodings.
The result concerns image-information prediction conditional on
the reused pilot and synthetic issue state. Pose prediction and
improved geometric estimation were not established.

## Timing and optical admission

| Mode | Horizon | Recorded candidates | Excluded by endpoint depth/timing | Eligible | Evaluated | Evaluated elapsed (s) |
| --- | --- | ---: | ---: | ---: | ---: | --- |
| RGB | Short | 54 | 3 | 51 | 6 | .067–.333 |
| RGB | Intermediate | 81 | 6 | 75 | 6 | .400–.933 |
| RGB | Long | 40 | 8 | 32 | 6 | 1.133–1.800 |
| LWIR | Short | 54 | 51 | 3 | 3 | .072–.329 |
| LWIR | Intermediate | 81 | 74 | 7 | 6 | .401–.803 |
| LWIR | Long | 39 | 34 | 5 | 5 | 1.127–1.601 |

Recorded left-clock durations were 1.933 s RGB and 1.876 s LWIR.
The longest eligible evaluated intervals were 1.800 s and 1.601 s.
Intervals in the protocol's gap between bands are outside the
comparison. The endpoint exclusions include frames without a saved
stereo depth raster. Three recorded stems qualified under the existing
joint timestamp diagnostic, below the four-stem requirement for a
multispectral decision comparison. Physical synchronization remains
unverified.

All 12 moderate histories passed, with peak spectral τ .14918.
Eleven upper histories passed, with peak .27519, slightly below
the nominal .28–.30 target. The frozen scale was retained. History
100107 reached .30649 and the entire upper-severity history was
excluded before scoring in all encoding arms. The clear arm has
zero added optical depth. Timing and optical exclusions were kept
apart from estimator failures.

## Predictive scoring

Relative P2 gradient-energy CRPS change. Each cell gives P2 versus
P0, then P2 versus P1, with paired 95% history intervals in brackets.
Negative changes favor P2. Predictors and targets share the same
observations and histories at each horizon.

| Scenario and encoding | Short | Intermediate | Long |
| --- | --- | --- | --- |
| Moderate RGB-E0 | −7.74% [−9.30, −5.86] / −8.15% [−9.35, −6.53] | −7.79% [−11.29, −4.67] / −8.75% [−11.10, −6.34] | −6.05% [−9.36, −2.91] / −6.58% [−8.90, −4.10] |
| Moderate RGB-E1 | −7.09% [−8.69, −5.38] / −7.48% [−8.73, −6.04] | −7.71% [−11.07, −4.42] / −8.73% [−11.17, −6.25] | −6.33% [−9.69, −3.10] / −6.92% [−9.34, −4.37] |
| Moderate LWIR-E0 | −5.98% [−7.16, −4.69] / −6.30% [−7.37, −5.21] | −2.06% [−2.72, −1.33] / −2.44% [−3.10, −1.85] | −1.46% [−2.25, −.59] / −1.93% [−2.63, −1.19] |
| Upper RGB-E0 | −16.13% [−18.72, −13.68] / −16.74% [−18.56, −14.85] | −17.01% [−22.72, −11.52] / −18.44% [−22.24, −14.26] | −14.61% [−20.53, −9.14] / −15.22% [−19.22, −10.81] |
| Upper RGB-E1 | −12.27% [−15.25, −10.19] / −12.65% [−14.66, −11.06] | −14.98% [−20.96, −10.31] / −15.76% [−19.68, −12.35] | −16.66% [−23.35, −10.00] / −17.48% [−22.74, −12.11] |
| Upper LWIR-E0 | −15.06% [−16.73, −13.05] / −15.02% [−16.60, −13.10] | −5.55% [−7.34, −3.84] / −6.03% [−7.31, −4.66] | −4.44% [−6.55, −2.57] / −4.82% [−6.24, −3.36] |

Burden and effective transmission CRPS also improved: against P1,
upper RGB burden fell 29.7%, 31.9% and 29.7% by horizon, with a
similar transmission reduction. At upper severity the RGB structure
minimum-eigenvalue CRPS also improved under both encodings and all
three horizons. The LWIR gradient gain met the material threshold
at upper short only. RGB encoding changed effect magnitudes and
geometric measurements while preserving the upper-severity primary
forecast conclusion. Alternative thermal response models were
untested. See [absolute scores and all intervals](results.json).

![Horizon-specific gradient score change and encoding sensitivity](forecast-sensitivity.png)

## Measured two-view geometry

The frozen first admitted common history (100100) supports a separate
geometric stress check. Each row pools the listed fixed pairs for
descriptive geometry only. Medians apply to returned poses. The
forecast comparison above remains horizon-specific.

| Arm | Pose returns clear/moderate/upper | Median inliers clear/moderate/upper | Median reprojection px clear/moderate/upper | Median nominal translation m clear/moderate/upper |
| --- | --- | --- | --- | --- |
| RGB-E0 | 18/18 · 18/18 · 18/18 | 119 · 123.5 · 105.5 | .401 · .453 · .404 | .363 · .345 · .367 |
| RGB-E1 | 18/18 · 18/18 · 18/18 | 119 · 66.5 · 36 | .401 · .388 · .352 | .363 · .574 · 1.003 |
| LWIR-E0 | 14/14 · 13/14 · 7/14 | 93.5 · 11 · 8 | .485 · .916 · .804 | 1.151 · 2.061 · 2.001 |

RGB-E1's lower residuals accompanied reduced inlier support and
larger nominal translation discrepancy. LWIR showed actual
estimator failures after the same recorded-time gate. A comparison
using only returned LWIR poses changes the sample. The per-pair
record retains all failures, estimated depth support and relative
rotation and translation against the nominal supplied reference.
No fit maps predictive image quality to future pose, yield or
covariance. No trajectory or learned-stack evaluation ran.

![Measured geometric availability](geometric-availability.png)

The 12 simulated atmospheres reuse a single recorded pilot.
Uncertainty intervals resample atmospheric histories conditional
on that pilot. No physical camera transfer or calibration, empirical
atmospheric validation, or predictive VO superiority was established.
The [T86 measurement register](../tide-t86/MEASUREMENT_FIELD_REGISTER.md)
remains the physical calibration record for M12 HIL.

**Next action for Director review.** Authorize one prospective test
of the frozen predictor comparison with an independently timed,
issue-time atmospheric measurement, to assess whether the observed
image-information gain survives removal of the supplied latent-state
assumption.
