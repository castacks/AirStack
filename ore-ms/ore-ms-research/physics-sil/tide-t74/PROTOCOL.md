# T74 phase-aligned spectral relaxation protocol

Locked before T74 computation against T73 and the preserved T71 archive. T71
failed both stationarity gates. This study uses its existing fields and exact
native timestamps for an exploratory comparison within one history.

- Use 256 periodic x cells and phase 2πx/256. Use the 256 T73 line anchors and
  starting cells, reproducing NumPy seed 7202 and the preceding 3 × 2048 draw.
  Use the same starting cells for paired point and forward 16-cell box averages.
  Use rFFT divided by 256 with Parseval weights 1 at DC/Nyquist and 2 elsewhere.
  Retain temporal-mean DC centering per cohort via a common offset fitted in
  calibration, with other harmonics uncentered. Report total variance and omitted
  energy as well as energy in original n=0–2 and added n=3–15. This additional
  band spans the first segment-filter lobe outside frozen M05 support, motivated
  by T73's measured higher-mode energy. Mode 16 is the first box-filter zero.
- Keep the frozen relative M05 weights for n=0,1,2. Estimate their total energy
  and individual added-mode energies in calibration. Use this identical spectrum
  for S and ST. Apply the exact discrete box filter and periodic Fourier kernel.
- Calibration uses solver time [40,45) in z=[0,64). Primary time holdout uses
  [45,60] over all anchors, with separate z=[0,64) and z=[128,192) assessments,
  and chronological strata [45,50), [50,55), [55,60]. Also report [45,55) as an
  exclusion of the surge. Require both endpoints inside each window. Lag offsets
  are 1, 5, 10, 20 and 40 native frame opportunities. Use exact pair time
  differences and retain counts. Suppress comparisons with fewer than eight
  pairs. Do not interpolate missing pairs or estimate sub-cadence dynamics.
- Fit one signed phase speed by the summed wrapped-phase fit of modes 1 and 2
  at offsets 1 and 5 in calibration, anchored to all exact pair times. Search
  [-0.5,0.5] periods per solver unit, with grid spacing 0.0005. Multiply
  conjugate issue times target coefficients by exp(+2π i n speed Δt). Report
  band covariance normalized by the geometric mean of issue and target energy.
  Retain its imaginary component as a residual phase check. Use the same
  speed in both candidates, fixed at assessment. Estimate cross-band dependence
  from frame-level energy correlation and forecast innovation correlation at the
  sampled starts, without an independence test on the spatial samples.
- Fit S's one timescale and ST's two timescales by equal-weight squared error
  against normalized real band covariances at offsets 1 and 5, over
  500 log-spaced values 0.1–30 solver units. Predict band decay with the mean
  of exp(-Δt/τ) over each group's exact times. Compare point and segment Pearson
  autocorrelations and their difference in the fixed DNS coordinates using the
  advected Gaussian covariance. Compute two-time Gaussian conditional CRPS with
  calibration mean and each candidate's implied marginal variance. Normalize
  scores by observed calibration point SD. Compare spatial Pearson covariance
  at periodic separations 8, 16, 32 and 64 cells using full sampled lines.
- Delete consecutive 2.2-solver-unit blocks anchored at 45, dropping any pair
  touching the block. Keep all spatial samples together. Report min/max paired
  contrasts only when at least three valid deletions exist. Also report early vs
  late and slab sensitivities. These ranges carry no confidence coverage.
- Primary comparisons use offsets 1, 5 and 10 in the time holdout, giving each
  lag equal weight. ST must improve band-decay mean absolute error by ≥0.02,
  point-minus-segment difference mean absolute error by ≥0.01, and mean
  point/segment CRPS by ≥0.002 over S. Require the three improvement signs to
  persist across valid block deletions, the pre-surge and late strata, and both
  slabs. Require nonboundary timescale and speed fits. The thresholds apply
  jointly and account for ST's extra timescale through held-out performance and
  minimum improvement. If cleared, report BAND-DEPENDENT RELAXATION SUPPORTED.
  Otherwise report SPATIAL ENRICHMENT SUFFICIENT WITHIN EXPLORATORY LIMITS only
  if S band MAE ≤0.05, aggregation difference MAE ≤0.02 and max spatial
  covariance error ≤0.10, and all three error limits hold in the [45,55) window,
  both slabs and valid primary block deletions. Otherwise report SPECTRAL
  RELAXATION NOT IDENTIFIABLE. An unresolved disposition does not establish
  equality of relaxation times or invalidate the T73 spatial discrepancy.

All mappings and time units are nondimensional. No physical coefficients or
independent forecast skill follow. Frozen M05 and M07–M08 remain unchanged.
