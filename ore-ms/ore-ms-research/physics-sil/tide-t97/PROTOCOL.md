# T97 frozen protocol

Baseline `2218246a1eda16d9157f8878a44b11c6ffe7d440`. Gate A
independently reprojects all saved T96 tracks, checks visibility and
flow semantics, and uses exact multidepth correspondences for a
separately identified pose oracle at both motion signs.

| Design | Frozen choice |
| --- | --- |
| Geometry and time | T96 cameras, +/- motion signs, co-registration and +2 s. M04 planes at 6.8, 8.2 and 10 m, with optional 4.5 m foreground. The independent vectorized ray-plane scorer checks visible world-point identity. |
| Texture | One fixed nonperiodic continuous random coating per plane and modality. Bicubic interpolation of independent Gaussian grid values with 0.24 m spacing, mapped through tanh and rounded to 12 levels. Seeds 97000 through 97007. Physical spans: reflectance .22–.66 and temperature 300–316 K. |
| Rationale | The coating provides distinguishable two-axis gradients without repeated motifs. The half-range .22 reflectance and 8 K temperature span give moderate local variation across much of the bounded texture response. At the far plane 0.24 m spans 2.88 px, and near, middle and far surfaces supply different parallax. Fixed T87 illumination, emissivity, quantization and noise retain their measurement units. |
| Estimator | Frozen T96 Shi–Tomasi, bidirectional LK, essential RANSAC and cheirality. Sparse temporal covariance unset. No parameter changes. |
| Gate B roster | Eight clear pairs, seeds 12000000–12000007, alternating motion sign. Noise offsets 100000 and 200000. |
| Gate C roster | 32 independent histories, seeds 13000000–13000031 with intentional across-arm common random numbers. Same T96 atmosphere, noise offsets and independent 10 m photometer. Clear, varying fog and fog + foreground. Preflight actual rays at all six camera/occlusion layouts at unit burden, spectral depth at most .30. |
| Stop | One bounded CPU session and one run per gate, 900 s total analysis-execution cap. Do not execute C on B failure. No fixture or matcher tuning. |

**Gate B.** All references must agree with independently implemented
projection/visibility on measured points, and exact multidepth oracle
poses must match both known motions. Each modality must qualify in at
least 7/8 histories and at least 3/4 at each motion sign. A qualifying
pair requires at least 75% of *all tracker-accepted points* to be
independently visible and within 2 px, at least 60 such points, rotation
error ≤3°, signed translation direction error ≤35°, and a finite proper
rotation, unit direction, and numerically rank-five inlier epipolar
Jacobian with at least eight cheirality-supported measurements.
The count and fraction require broad usable support beyond a minimal
pose fit. The angular limits resolve errors near the imposed yaw and
exclude substantial translation direction mistakes. Record occupancy,
conditioning, residuals, localization percentiles, RANSAC support and
local image information as diagnostics.

**Gate C.** Retain the T96 outputs and compare all three conditions with
paired 95% history intervals (2,000 stratified draws, seed 97097). For
information proxies use Sobel derivatives /8 in normalized code units
per pixel, a 7×7 mean structure tensor and its trace and minimum
eigenvalue. Evaluate local proxies at measured destination pixels
using bilinear sampling, and compare their rank associations with
independent endpoint errors per history. Score forecast proxy means
on a fixed 7 px cropped image area, known at issue. Predictions use
issue-only measured proxy times squared mean future/issue transmission
ratio from F0 prior, F1 persistence or F2 M08. Use paired MAE, and CRPS
for burden and transmission. Compare proxy ranks with correct yield,
pose angular errors and localization where defined without fitting a
mapping. Material forecast proxy improvement requires ≥5% relative MAE
reduction with upper paired interval ≤−5% in at least one prespecified
proxy/modality, plus a positive F2 association with independently correct yield
whose paired bootstrap interval excludes zero for disposition A. Otherwise use B if C runs.
Missing or constant associations remain undefined.
