# Smallest credible calibrated evaluation

Start with a fixed surveyed target, two camera paths with independently
bounded alignment error, one measured attenuation regime, one +2 s
issue-to-target interval and one existing M10 center/abstain task. Freeze
the target center convention and mapping to the 33×25 grid. A one-pixel
success radius applies only if the transfer to that grid and independent
label uncertainty support it. An episode comprises an independently
reset or independently qualified condition with issue and target
measurements. Adjacent frames remain correlated. Ground truth stays with
the scorer. Labels for feasibility must be defined independently of
whether the method detects the target. Keep physically present,
projected, geometrically visible and task-feasible separate.

| Route | Minimum qualified evidence | Available and blocked |
| --- | --- | --- |
| **S. Calibrated simulation** | Known target/foreground geometry and depth, separately varied opaque mask and atmosphere, shared truth across all arms, independent path transmission and geometry references, registered RGB and LWIR with characterized response and noise, and an independently witnessed issue/forecast/target-exposure sequence. Use a verified optical reference distinct from the predictor, with declared discrepancy bounds, and hold out scene/episode conditions. | T58 verifies authored USD target presence/absence, independent depth and projection, RGB buffers and renderer timing in its scope. M04/M06 demonstrate reduced-order coupled physics offline. The simulator LWIR path, RGB detector-code conversion, cross-camera registration, qualified attenuation and physical exposure/forecast join remain unqualified. A synthetic thermal approximation can only support a separately scoped simulation claim. [T58 sensor gate](../target-scene-validation/README.md#m10-boundary-and-label-isolation) |
| **R. Independent RGB–thermal observations** | Raw/sufficiently traceable paired records with exposure windows and delivery times, independently bounded intrinsics/extrinsics/depth or registration error, reference presence, foreground visibility and center, measured environmental path support with uncertainty, and the independently timed target record. Qualify the relevant attenuation and solid-occlusion strata, including negative and distractor cases. | T55 had no qualifying cohort. T56 metadata and sample recovery establishes partial evidence. It leaves a task label, exposure/path and detector-domain join open. Use existing records only for the proposed initial qualification review. [T55](../fusion-propagation/T55_COHORT_QUALIFICATION.md) · [T56](../fusion-propagation/T56_SMOKEROOM_EPISODE_RECOVERY.md) |
| **B. Minimal M12 bench** | Fixed camera/target geometry, independently surveyed removable opaque foreground and controlled attenuation. Separate reference transmission beam(s), stable source monitor, traceable visible/LWIR responses, target temperature/emissivity and reflected background, and air/path radiance or a bound. Characterize spectral weighting, gain/exposure, NUC, clipping, timing, drift and shared covariance. Include pre/post clear references and independent episode resets. Define future reference custody before issue. | The current M12 plan defines the visible-transmission forecast endpoint and calibration gates. A qualified allocated rig, radiometric/reference binding and eligible physical issue producer are still open. Its attenuation endpoint is separate from the proposed candidate-center task. [M12 readiness](../../M12_BENCH_READINESS_R1.md) · [Frozen M12 protocol](../../M12_STATIONARY_FORECAST_PROTOCOL.md) |

### Multi-range bench justification

The T82 10 m + 24 m result used a periodic 64 m longitudinal model,
six lags, known advection, fixed normalized error scenarios and 64
independent blocks. The normalized average transfer at harmonic $k$ is
$e^{ikc}\mathrm{sinc}(kh/2)$. For an oblique probe the relevant quantity
is projected wavenumber times path length, and a shifted path also
changes phase and cross-covariance. Shorter paths or displaced chords may
serve if the actual powered band gives distinctly different normalized
transfer vectors, temporal sampling resolves the same decay contrasts,
and the whitened sensitivity matrix with measured noise retains adequate
precision for the forecast target. Scaling all lengths can preserve
$kh$ only if the supported spatial scales change consistently. Match
dimensionless lag relative to decay and advection, and account for
absolute optical depth, source and path heterogeneity separately. A
signal increase from integration length does not itself improve
spectral identifiability under consistent noise rescaling. Use measured
or defensibly bounded shared path noise and effective independent
replication when comparing choices. A single path can qualify radiometric
and task transfer before any multiscale identification claim.
[T82 observation requirements](../tide-t82/OBSERVATION_REQUIREMENTS.md)

## Bounded evaluation matrix

Cross two attenuation states with three visibility states on the same
target. In every row keep paired detector bytes and reference truth
across policies. Add a target-absent/distractor negative control because
the frozen PF1 distractors defeated every nonprivileged arm. Record
partial visibility from independent pixel support, and lock eligibility
and label ambiguity tolerances before seeing scores.

| Atmosphere | Geometry | Independent reference and expected attribution |
| --- | --- | --- |
| Clear | Unobstructed | Both band references, target center and clear calibration. Establish baseline task risk and confidence. |
| Degraded | Unobstructed | Synchronized transmission and target/background radiance or measured contrast. Isolate attenuation and detector degradation. |
| Clear | Partial opaque foreground | Surveyed first-hit support, remaining target center convention and distractor label. Isolate geometric loss of information. |
| Degraded | Partial opaque foreground | Both path references including foreground path, support and boundary contrast. Compare with the two single-factor cells. |
| Clear | Complete opaque obstruction | Independently verify zero target-visible support. Any target issue is false acceptance. |
| Degraded | Complete opaque obstruction | Same opaque reference and shortened atmospheric path. Test that forecast context cannot override visibility feasibility. |
| Matched clear and degraded negatives | Target absent, including distractor | Independent absence and distractor identity. Report false acceptance separately from full obstruction. |

In each cell compare B01/B02 modality proposals, the unchanged
instantaneous A01 policy and an admitted +2 s forecast-conditioned
retain/abstain policy on the same A01 proposal. Add a blinded forecast
unavailable arm and stale/invalid controls. Verify their byte-identical
fallback with eligible current inputs. Use the same observations and a
locked current-evidence-only selection at matched coverage to test
incremental forecast value. If separating dynamics from extra issue-time
information is necessary, use frozen issue-conditioned persistence as an
additional control with the same inputs, path, availability and loss.

Primary measures are correct centers per feasible opportunity and
selective error at matched coverage, with center error on eligible
detections. Include per-modality correct/error and missingness, false
acceptance by negative type, feasible reject rate and abstention,
reliability diagrams and Brier score against the actual correctness
event. Report both admitted-only comparison and all-opportunity coverage
with fallbacks. A lower selective risk obtained by rejecting more cases
is insufficient on its own. Forecast benefit requires a prespecified
practically meaningful paired improvement at matched coverage or loss,
uncertainty clustered by independent episode excluding an immaterial
gain, and passing independently locked negative, calibration and
admission checks. Report support and all failure strata. No measurement,
scoring run or simulator execution was undertaken in T85.
