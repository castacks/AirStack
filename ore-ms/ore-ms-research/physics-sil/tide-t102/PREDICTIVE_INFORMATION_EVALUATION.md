# Predictive pose-information evaluation

**Disposition B.** The mathematical representation and estimator boundary passed
verification. G2 yielded small reductions in weakest-mode CRPS against both
controls, but no RGB comparison met the frozen 5% materiality criterion.
The prospective selections were computed at issue time. The decision comparison
and pose estimator remained gated.

## Comparison

792 paired rows cover 12 reused atmospheric histories, three encodings,
two horizons and two measurement-noise arms. The target reused the same recorded
scene. G0 carries current information, G1 uses persistence and G2 propagates
the T101-conditioned M08 ensemble. Every issue used the same candidate roster
across those three arms. The maximum simulated stereo packet assembly delay
was 169,192 ns. This timing comes from recorded clocks and assumes availability
at the simulated cutoff. Physical delivery and exposure binding remain unqualified.

Primary CRPS change in percent, with paired 95% history-bootstrap intervals.
Negative values favor G2. Histories, rather than individual patches or frames,
are the bootstrap unit.

| T90 noise | Encoding | Horizon | G2 vs G0 | G2 vs G1 |
| --- | --- | --- | --- | --- |
| nominal | RGB-E0 | short | -0.51% [-0.63, -0.38] | -0.51% [-0.63, -0.38] |
| nominal | RGB-E0 | intermediate | -0.63% [-0.90, -0.37] | -0.58% [-0.82, -0.34] |
| nominal | RGB-E1 | short | -1.82% [-2.43, -1.19] | -1.60% [-2.08, -1.08] |
| nominal | RGB-E1 | intermediate | -2.68% [-3.49, -1.88] | -1.96% [-2.60, -1.35] |
| nominal | LWIR-E0 | short | -2.43% [-3.00, -2.04] | -2.02% [-2.59, -1.69] |
| nominal | LWIR-E0 | intermediate | -1.50% [-2.74, -1.02] | -0.71% [-2.01, -0.29] |
| higher | RGB-E0 | short | -0.53% [-0.64, -0.42] | -0.53% [-0.64, -0.42] |
| higher | RGB-E0 | intermediate | -0.65% [-0.91, -0.39] | -0.60% [-0.83, -0.37] |
| higher | RGB-E1 | short | -1.93% [-2.53, -1.29] | -1.58% [-2.04, -1.09] |
| higher | RGB-E1 | intermediate | -2.81% [-3.63, -2.03] | -1.99% [-2.61, -1.42] |
| higher | LWIR-E0 | short | -2.47% [-3.13, -2.13] | -2.11% [-2.81, -1.83] |
| higher | LWIR-E0 | intermediate | -1.60% [-2.96, -1.10] | -0.92% [-2.33, -0.47] |
The fixed-geometry diagnostic was very similar. For RGB the absolute
difference in relative CRPS gain between fixed and changing target Jacobians
was at most 0.12 percentage points. Both diagnostics share tracked outcomes
and depth support, so their agreement does not establish that identity is a
good motion prior. The experiment separates scoring a pose matrix from scoring
scalar image energy. It does not isolate incremental value over an optimized
scalar predictor, which was outside the frozen comparison.

## Realized observability and support

Counts below use one copy per outcome because T90 noise arms share outcomes.
A tracked point still needs a fully supported future patch to contribute.
Track yield measures adherence to a consistency screen; the pilot supplies
no independent point associations for correctness calibration.

| Encoding | Horizon | Pairs | Issue candidates | LK tracks | Future patches | Rank-six targets |
| --- | --- | ---: | ---: | ---: | ---: | ---: |
| RGB-E0 | Short | 72 | 3,211 | 1,779 | 1,648 | 60 |
| RGB-E0 | Intermediate | 72 | 3,450 | 272 | 264 | 23 |
| RGB-E1 | Short | 72 | 2,624 | 1,448 | 1,336 | 60 |
| RGB-E1 | Intermediate | 72 | 3,044 | 142 | 141 | 12 |
| LWIR-E0 | Short | 36 | 558 | 51 | 40 | 4 |
| LWIR-E0 | Intermediate | 72 | 1,582 | 25 | 8 | 0 |

12 short RGB outcomes per encoding and 48/56 intermediate outcomes
(E0/E1) had no supported future patch. Median intermediate weakest-mode
information was zero in both RGB encodings. Across unique outcomes, 10,752
candidates failed LK or its round-trip check, 3 reached outside the future
patch boundary, and 277 lacked supported future depth. Forecasts assumed
visible landmarks at issue geometry. The realized endpoint therefore also
reflects support loss, whose causes the pilot cannot independently label.
The paired stream preserves spectra, weakest eigenspace projectors,
condition numbers, translation–rotation coupling and qualified Schur
spectra. For nominal RGB-E0 intermediate, both Schur spectra were defined
on 24/72 rows and 23/72 rows were full rank. RGB-E1 inverse blending
clipped roughly 0.6% of nominal draw codes at both horizons, with almost
none in RGB-E0 and none in LWIR-E0.

## Decision, scope and continuity

- **Mathematical validity.** Verified conditional patch information,
  normalized pose propagation, tests of depth scaling, coupling,
  singularity, anisotropy and the covariance expectation distinction.
- **Causal predictive skill.** Small conditional score reductions on
  this single reused scene. The materiality gate did not clear.
- **Prospective decision.** Top-16 selections were frozen separately
  for G0/G1/G2. No realized budgeted benefit is established. The shared
  LK pass provided the full-roster information outcome for this trial.
- **Actual pose performance.** The PnP path passed a numerical fixture.
  The pilot PnP comparison did not run. Relative-pose accuracy and
  trajectory-level performance remain unmeasured in T102.
- **Calibration and readiness.** The fixed residual noise and nominal
  stereo depth define a conditional information metric. They provide
  no empirical covariance calibration. The classical scheduler interface
  is verified in code and fixture scope, with learned integration and
  runtime execution unverified. Three jointly admitted stems still
  withhold multispectral decision evidence.

T101 remains disposition B. Both RGB encodings and both T90 noise
arms cleared the short and intermediate scalar gradient-energy criterion.
Long-horizon materiality remained unresolved and LWIR material improvement
was short-only. Median ESS was 283.88/2048 nominal and 522.23/2048 with
higher noise. Higher noise widened posterior burden uncertainty. The
short RGB burden CRPS penalties versus supplied state were 21.1% and
55.0%. Those simulated results established neither predictive pose
improvement nor qualified physical atmosphere. Preserve the current
[M12 HIL requirements](../../M12_STATIONARY_FORECAST_PROTOCOL.md) and deferral.

## Verification

The archived pilot matched its full-archive hash and 151 member pins.
All 25 regenerated depth files matched T98-R byte for byte. T102
re-inferred each used T90 issue packet against the frozen posterior mass
digest. Seven T102 tests and 18 T96/T98–T101 regression tests passed.
An independent aggregation of the 792 paired rows reproduced the
reported scores and bootstrap intervals and checked candidate budgets
and time cutoffs. The study's detailed paired output is bound by SHA-256
in [the result receipt](results.json).

**Next action.** Qualify an issue-time motion and track-survival model
against independently time-bound metric observations before reconsidering
prospective landmark selection.
