# Admission of an observation-sensitive support criterion

The verified T106 relative-factor gate requires at least 12 PnP
inliers and a centered 3D singular value of at least .01 m, in
addition to the correspondence and robust fit conditions. T107
also required clean stride pose availability ≥95%, consecutive
factor availability ≥90%, metric ATE RMSE ≤.20 m and median
adjacent RPE ≤.04 m / 1°. These are numerical admission rules and
mission diagnostics, with no physical safety or forecast-risk
calibration. [T106 protocol](../tide-t106/PROTOCOL.md) · [T107 protocol](../tide-t107/PROTOCOL.md)

| Positive stride | Clean median adjacent inliers | Degraded adjacent factors | Degraded adjacent inliers min / median / max | Degraded returned poses |
| --- | ---: | ---: | ---: | ---: |
| 1 | 257.5 | Unobserved | Unobserved | Unobserved |
| 2 | 242.5 | 480/480 | 137 / 235 / 266 | 488/488 |
| 3 | 229.0 | 320/320 | 121 / 218 / 247 | 328/328 |

Every attempted factor passed on the retained degraded paths
(1,872 at stride 2 and 1,232 at stride 3). Accepted factors also
passed the frozen 3D spread and RANSAC requirements. This audit
retains a clean reduction of support with stride and ample
threshold headroom even on the observed degraded acquisitions.
A difference in inlier counts does not identify a decision-switching
boundary for the existing support requirement.

The hard threshold has two limitations for prospective use. The
inlier count and 3D spread are measured after arrival. T107's
transmission proxy supplies no independently qualified conversion
into a conservative probability or bound for passing either gate.
Also, the degraded strides visited different viewpoints at different
times. The evidence contains no degraded stride-1 comparison and
no counterfactual all-stride, same-issue matrix. The successful
admissions cannot establish zero failure risk in unvisited
conditions. T105's clean projection and overlap verification
cannot supply that conditional mapping.

**Stopping condition met.** No retained estimator gate provides both
a decision-relevant action distinction and a defensible causal
forecast of that distinction within the supported domain. An inlier
reserve chosen to split the observed 121–266 range would add a new
requirement without independent justification. No alternative
policy, threshold or new atmospheric roster was executed.
