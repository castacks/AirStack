# T101 frozen protocol

Baseline `7e9756c0e95d562dd768467b0beec0cf885dd7fb`. Reuse T100's
pilot, frame roster, actual elapsed horizons, upper severity .0113 m⁻¹,
RGB-E0, RGB-E1 and LWIR-E0. Use fresh atmospheric seeds 101100–101111.
Keep T100's entire-history optical guard, both-eye checks and 0.30
spectral limit. Report all rejected histories. Stop after the roster
or 900 s, with no replacements, threshold tuning or geometry rerun.

| Item | Frozen specification |
| --- | --- |
| Measurement | One co-located synthetic T90 known-material 10 m forward photometer. Separate from MS² imagery and scoring. Known T87 target, independent RGB Poisson shot and Gaussian read components, and independent Gaussian LWIR NETD term in radiance units. Native T87 quantization and T88 adapted bins. Retain T90 conditional independence and rail eligibility. |
| Scale mapping | Pass effective burden `b*.0113/T90_SCALE` to the T90 signal and encoded likelihood. This maps the same 10 m spectral column at the T100 severity into the T90 calibration scenario. No image-domain code is fed to T90. |
| Timing | Synthetic measurement ends and is available at issue on the recorded left-image clock. Cutoff is the issue time. T90 clock/support checks apply. Exact scheduled elapsed times are known. No future image, state, pose or measurement enters P0–P2. |
| Noise sensitivity | Nominal uses the exact frozen T90 likelihood. Higher noise doubles Gaussian read and NETD radiance standard deviations, equivalent to adding three times the nominal independent Gaussian variance. Poisson shot noise, means, quantization and all other conditions are unchanged. Use common Poisson counts and normal draws across noise conditions for paired sensitivity. No SNR tuning. |
| Conditioning | Reconstruct and verify the frozen M08 2,048 issue particles from the bank RNG and evolution. Use T90's M08 grid interpolation and normalized weights at actual burden after the scale mapping. Keep T90's existing ESS floor 24 and prior fallback. Report candidate and issued ESS, normalized ESS, maximum weight, burden mean/SD/90% range, coefficient SDs, and status/reason for every issue. Compare historical T90 ESS 170.20/2048 as context only. |
| Sampling | 64 stratified posterior coefficient draws ordered by issue burden, shared across P1/P2, and common OU innovations across the two noise arms and P3. Stationary phase origin is local at each issue. No posterior fitting or stochastic-model change. |
| Predictors | P0 carries measured crop quality. Its environmental diagnostic uses the measurement-conditioned issue marginal carried forward. P1 carries the conditioned coefficients with frozen advection. P2 propagates those same draws with M08 OU. P3 alone sees the truth coefficients and uses the T100 OU reference. P1/P2 divide by their paired sampled issue transmission; P3 uses true issue transmission. All use the same observed issue-image quality, scheduled elapsed time and crop score. |
| Outcomes | Same augmented source frames and future labels across predictors and noise conditions. Score 10 m burden, transmission, crop gradient energy, and minimum structure-tensor eigenvalue with CRPS. Disaggregate by original modality, encoding, noise and horizon. No variance-to-covariance mapping. |
| Materiality | P2 must reduce gradient CRPS by ≥5% vs both P0/P1 with paired 95% upper relative endpoints ≤−5%. Nominal A requires both short and long in both RGB encodings. C takes precedence if a matching RGB horizon clears both controls under one noise/encoding and the counterpart excludes that improvement by a lower bound above −5% against at least one control. Otherwise B if executable. Report P2 vs P3 independently. |
| Uncertainty | 2,000 paired bootstrap draws by independent atmospheric seed, seed 101200. Average fixed eligible frame pairs per history before resampling. Same history draws across comparisons. The recorded scene is reused. |

Generate simulated issue codes and observable issue-image quality first.
Freeze P0–P2 forecasts from these inputs before reading future outcomes
for scoring. Compute P3 separately. Reuse the three jointly timestamp-
admitted stems as the reason to keep the multispectral decision closed.
