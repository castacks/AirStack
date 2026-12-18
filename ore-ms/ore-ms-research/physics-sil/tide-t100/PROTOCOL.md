# T100 frozen protocol

Baseline `19b1f4ec6c85a8a9046a229e1298a1d82fc9db81`. Use only the
recovered EXP-048 pilot and every hash-verified T98-R depth raster.
No additional acquisition.

| Item | Frozen specification |
| --- | --- |
| Timing | Both endpoint stereo pairs must satisfy the existing 2 ms recorded-time diagnostic and have saved depth. Use actual left-clock elapsed time. Short (0,.35] s, intermediate (.35,.95] s, long [1.10,1.81] s. Select at most six pairs per modality/bin evenly by elapsed rank, including endpoints; use every pair where fewer. Report all candidate counts/exclusions. |
| Images | RGB-E0 normalized code as linear; RGB-E1 standard sRGB decode and encode; LWIR-E0 fixed affine normalized ADC proxy. Airlight/path contribution .75 in the assumed working domain; single blend, no extra noise. Valid 1–30 m slant paths only. Preserve all other codes. |
| Atmosphere | Camera-relative forward slabs from T99; common seed per history across modalities and encodings. 12 stationary histories (100100–100111). M08 OU transitions at the union of actual timestamps, existing advection, 16 midpoint samples. No camera pose input. Fixed scales 0, .0055 and .0113 m⁻¹. T87 particle size and extinction unchanged. |
| Optical guard | Preflight both eyes, all frozen frames, all bands and selected paths for every history. Any spectral τ >.30 rejects that history for that severity across all modalities and encodings. Record realized maxima and exclusions. No clipping burden or rescaling per frame. |
| Predictors | P0 reactive carry-forward; P1 carry issue coefficients with existing advection; P2 same issue coefficients, evolved through M08 OU with 64 draws at actual elapsed time. The simulated issue coefficient state is explicitly available and common to P1/P2. No sensor retrieval or future geometry at issue. |
| Forecast quantities | Proper CRPS for center-ray 10 m burden/transmission. Forecast central-crop trace and minimum eigenvalue by scaling issue observations with squared future/issue 10 m transmission (mean RGB bands or LWIR band); score actual augmented crop (320×160 centered), using normalized grayscale codes and T98-R Sobel/7×7 definitions. Issue observations alone set proxy magnitudes. No forecast of pose or yield distribution. |
| Geometry | Original clear plus moderate/upper images on first history valid for both fog severities. Forward-project left axial depth to rectified right, nearest z wins; holes remain original. Recompute StereoSGBM and frozen T98-R LK/PnP on eligible pairs; LWIR conversion uses clear first-left 1st/99th percentile fixed across conditions. Retain failure, depth yield, inliers, reprojection and nominal relative pose discrepancies. Depth used to construct intervention is separate from re-estimated depth. |
| Uncertainty | Pair by history and bootstrap 2,000 histories (seed 100200), independently within severity. Histories share a recorded scene and are not independent empirical acquisitions. Evaluate each horizon separately. |
| Decision | Material improvement means ≥5% lower primary gradient-energy CRPS than both controls with paired 95% upper bounds ≤−5%. Disposition A requires short and long support in at least one modality, consistent across its assessed assumptions. C requires a material pass in one RGB encoding and exclusion of material improvement in the other for the same horizon/severity. Otherwise B if executable. Joint decision requires at least four admissible source stems under existing 30 ms cross-left and both stereo gates. |
| Budget | One CPU campaign, 900 s hard cap, no performance-based pair, model, encoding or severity changes. |

The latent issue state is a semi-synthetic information ceiling, not a
demonstration of real-world atmospheric observability. Time intervals
are known scheduling offsets. Reference poses are scorer-only.
