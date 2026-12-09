# M11-SIL-T57 multispectral perception experiment design freeze

9 December 2026 UTC · ORE-MS-EXP-PER-001 · baseline `8bb974ab1` ·
[T56 recovery](../T56_SMOKEROOM_EPISODE_RECOVERY.md).

**DESIGN READY — ACQUISITION PENDING.** This freezes the bench design,
records, comparison, primary endpoint, development-only policy selection
and stop conditions. An allocated and qualified rig, physical observation
adapters, independently witnessed acquisitions and a qualified task policy
are prerequisites. The protocol preserves the frozen numerical acceptance
criteria and INT-17 HOLD.

## Minimum apparatus and trial

Use one stationary 10 m controlled optical path, one fixed target slot
and a permanently registered RGB/radiometric-LWIR pair. Use a qualified
common-pupil optical assembly, or demonstrate that both surveyed modalities'
candidate-ray tubes fit the same supported path within the physical
transfer error budget. Visible and LWIR beam paths, window transmission
and band responses require their own measurements. A bracket that points
two cameras at the scene does not establish shared optical support. Set
a common 33×25 observation grid with the frozen M10 projection and
sampling semantics. Operate manual exposure/gain, log corrections
and rails, and retain native unprocessed data. Require an observation-only
registration/quantization adapter qualified over the used codes and mask
range, including raw-to-grid pixel support and missing/rail propagation.
The pilot may restrict decision candidates to a small predeclared
geometric ROI for **forecast association**. A01 continues to see the full
fixed grid, and out-of-ROI proposals retain the baseline decision.

Use a surveyed target carrier and opaque, mechanically indexed reference
and task positions at the same end of the path. During both modalities'
issue exposures, present the same radiometrically characterized issue
reference under all trial assignments. It supplies independently known
range, material, illumination, emissivity and source temperature for
M07/M08. Switch it away after issue capture. Behind the plane, a shuttered
target station reveals the positive target or the indexed empty slot for
the target exposure. Use a separate controller for the assignment.
It releases no cue or command to the forecast processor. The selector
and carrier must be outside the perturbed air path or have measured
noninterference. Record settling and prove that neither the control
signal nor physical state observed before issue identifies the later
target assignment. Source light or reference beams must be spectrally
separated, time-multiplexed or independently shown to contribute
negligibly to task cameras within the approved error budget.

Use the same fixture for two stages:

| Stage | Minimum acquisition | Result allowed |
| --- | --- | --- |
| Integration pilot | One clear-path episode with two recorded opportunities, one feasible target and one explicit absent target. Use a fixed bench, independently witnessed dual target exposures, surveyed registration and isolated reference. A prospectively logged issue pair and time chain can be exercised, with no assumed forecast eligibility. | Check exposure/candidate joins, then prove disabled and absent-context T54 parity. Record any unqualified slot. No effect estimate. |
| Scientific qualification and comparison | Same bench with controlled attenuation and independently recorded clear/attenuated state, a qualified dual-band issue transfer, genuine pre-exposure receipt, a separate development/calibration set, and independent holdout episodes. | Paired effect of the locked forecast-conditioned policy on this bench and declared mixture. |

For science, an independent direct-beam monitor and source monitor on the
surveyed optical support track attenuation at the 550 nm and 11 µm bands.
Use dark/clear controls and independently measured LWIR radiance and
temperatures to separate absorption from path emission and background.
Track measured temperature/material/illumination and repeatability.
Qualification must establish response, noise, range, optical depth and
conditioning assumptions **before** using the M08 `matched` issue case.
The four issue codes are projections of actual pre-issue observations
with the frozen likelihood's meanings. They are not generated from
reference transmission, held-out labels or the nonlinear forecast.
Use the existing M12 bench radiometry/timing design as the starting
envelope. If the serial-specific transfer, process validity or nuisance
bounds fail, report inadmissible context. No unqualified code conversion,
regime relabeling or threshold change rescues that case.
[M12 bench readiness](../../../M12_BENCH_READINESS_R1.md) ·
[M12 stationary protocol](../../../M12_STATIONARY_FORECAST_PROTOCOL.md) ·
[M07 input limits](../../../m07/DATA_CONTRACT.md) ·
[M08 input limits](../../../m08/DATA_CONTRACT.md)

## Independent reference and registration

- **Positive truth.** Survey a planar target footprint and fiducials
  with independent metrology. Use a witnessed position encoder and
  separate reference imager or short, surveyed reference view that can
  confirm the target plate and its identity while the task cameras are
  exposed. Compose `T_grid←world · T_world←target` from independently
  measured transforms. Project the surveyed polygon through the locked
  grid model, intersect with valid grid support and compute the centroid
  of visible pixel centers. The reference custodian checks visibility,
  absence of intervening obstructions and the existing PF1 feasibility
  definition before decisions. Retain survey coordinates, reprojection,
  instrument receipts and geometry source hashes. A bounding-box center,
  target image detection or A01 proposal cannot supply the reference.
- **Explicit negatives.** The truth custodian records a verified empty
  target slot with both the actuator/hard-stop evidence and independent
  observation covering both target exposures. Retraction with a hidden
  target, an unobserved condition or failed witness is `reference_unqualified`.
  The planned negative has no target present in the test field. A
  target already installed but invisible through attenuation is a
  separate condition and never an absent label.
- **T57 metrology admission.** On a multispectral fiducial plane,
  validate independent survey points across the full declared task ROI
  and both acquisition stages. Require maximum measured RGB/LWIR
  registration residual plus expanded uncertainty **≤0.5 M10 pixel**
  in Euclidean distance, and expanded reference-centroid uncertainty
  **≤0.25 M10 pixel**. Include grid resampling, distortion, survey,
  mount drift, timing and any residual target motion, with shared error
  terms retained. Check before and after each session and reserve
  independent check points. Reject intervals if a drift witness fails or
  support/feasibility is ambiguous. These are prospective T57 physical
  metrology budgets. Existing PF1/A01 thresholds and M05–M08 criteria
  keep their original values.
- **Candidate binding.** Register the nominal M08 ray per band and its
  transform hash before issue. The T08 serialized ray remains exactly the
  supported 10 m model path. A separate surveyed uncertainty tube and
  transfer evidence qualify the corresponding **physical** path. An
  independent binder uses the native exposure digest, the registered
  grid and the actual B01/B02 candidate coordinates/support to check
  that each candidate contributing to the chosen A01 context can be
  associated with the prequalified path. It preserves the original
  per-band rows and the M10 numeric opportunity ID. No adjustment to
  fit an observed centroid, no label-based association and no off-axis
  path substitution. Both bands must bind for the minimum treatment
  scope. Unmatched or conflicting geometry leaves the original A01
  output available.
- **Custody.** The independent label/reference custodian records truth,
  assignment and uncertainty on a separate store before opening any
  algorithm output. An audit may inspect separate calibration controls.
  Inference and policy processes cannot read scorer-only reference
  data, assignment, target survey coordinates used to derive labels,
  label hashes or future reference traces. Use separate filesystem
  permissions, the existing M10 isolation entry point and an equivalent
  allowlist for the prospective wrapper. Candidate adapters can read
  public rig/path calibration, never the reference-only support table
  or target truth. Decision rows, audit metadata and model/policy
  digests are sealed before the evaluator receives a read-only label
  join keyed by the opaque ID. Record both access-denial and post-seal
  custody evidence. [Frozen PF1 frame and label contract](../../../m10/preflight/TASK_CORPUS_CONTRACT.md) ·
  [Independent PF1 geometry check](../../../m10/preflight/LABEL_VERIFICATION.md)

## Timing and record join

Use a single independently observed DAQ counter for actual RGB/LWIR
exposure-active edges, issue cutoff and receiver witnessing. A device
on a different counter needs measured pre/post offset, drift and
quantization residuals plus a pinned mapping and uncertainty bound.
Record original counters as well as mapped times. An epoch change,
clock discontinuity or failed uncertainty bound invalidates context.
Hardware trigger events and scheduled timestamps alone are insufficient.
Bind the reset/readback and both observations to one opaque reset ID
(`realization` in the M08 issue CSV and `realization_id` in T08).
The larger episode ID is held independently of assignment.

| Stage | Required event evidence and handoff |
| --- | --- |
| Ready/reset | Log episode ID, opaque reset ID, epoch, schedule commit, sensor serial/mode and calibration digests, initial-condition readback and pre-registered surveyed path for each band. Unlabeled arm-blind slot IDs survive missing data. |
| Issue | Bind the actual tensor/ROI bytes to two issue exposures and their modality-specific rays. Record exposure start, end, data availability and independent association before the issue cutoff. Use a recorded fixed cutoff event. Preserve native code bytes, derivation and nuisance evidence. Forecast worker sees only the strict M08 CSV and frozen package. |
| Forecast publication and receipt | Capture actual publish and independent full-byte receipt per band. Preserve the exact M08 +2 s `joint` row hash, package/config hashes, spectral projections, envelope hashes, receiver-side receipt time and original bytes. Match both bands to the same issue and reset. Require the **latest plausible receipt time** to be strictly earlier than the **earliest plausible target exposure start**. Apply the same conservative ordering to issue input delivery and cutoff. Byte integrity does not prove event timing or custody. |
| Target exposure | The same counter measures actual exposure start/end and payload delivery for both modalities. T08 requires `target_end_ns = issue_ns + 2_000_000_000` **exactly in the witnessed integer counter mapping**. Choose a hardware timing mode that can meet this for both physical exposure-active edges and demonstrate it in the first qualification recording. An off-tick edge refuses that context even if the trigger fired at the nominal time. No relabeling, fabricated sensor timestamp, or posthoc clock snap. Independently carry bounded timing uncertainty around recorded ticks, including start/stop lag. |
| Candidate and A01 decision | Bind the actual received target bytes, calibration, grid codes/masks, both B01/B02 rows and the A01 row to a numeric `id`. Candidate association and real decision timing must follow payload delivery and be witnessed. Scope T57 to target age within the existing 20 ms M10 eligibility. Project to the local 2,000 ms M10 decision axis by subtracting the ceiling of the conservative elapsed age from the recorded exposure end in milliseconds. Preserve the actual integer ns events separately and retain ineligible ages. Use the strictly measured registration flag. |
| Consumer and truth join | Evaluate frozen T08 separately for each candidate modality. The wrapper sees only admitted, digest-checked envelopes; B01/B02 and A01 inputs are shared. Seal exact A01/C0 and proposed C1 row files and their per-episode audit. Scorer opens separately sealed, clock-indexed references only afterward. |

For the first timing configuration, use the 20 ms issue-input and
current-observation age limits from the existing T08 fixture, a
2.020 s maximum issue age and the frozen +2 s horizon. These choices must
be demonstrated on the actual rig and cannot relax exact horizon,
pre-exposure order, range or receipt authenticity. Require conservatively
bounded dual exposure midpoint separation and reference event offset
within the existing M12 proposal's 20 ms screening limit. Also require
overlapping witnessed reference target state throughout both exposures.
If the DAQ cannot realize and witness the shared exposure-end condition,
record the refused context. The current integration baseline can still
qualify, while forecast use on that rig remains blocked under T08.

[Machine-readable schemas and field map](contract-map.json) lists the
minimal capture records and the exact interface schema attached to each
handoff. The event ledger links rig → epoch → episode/slot → reset/issue →
band-specific exposure/path/receipt → candidate → decision seal.
`scorer_only_reference` is stored separately from every inference
input. Preserve raw witness timestamps and payloads even when a derived
receipt is refused. Multiple candidates in a single modality are outside
the minimal interface. Use one B01 and one B02 row as frozen, keyed
by the same row ID. Seal the planned opaque slot roster before capture.
For replay, assign contiguous zero-based numeric IDs to staged
observations in sealed roster order, without using labels, and lock
the slot-to-ID table before inference. A slot with no stageable payload
keeps its opaque ID and explicit missing status. It has no fabricated
PF1 row. Keep its label or refusal in scorer custody for the full-roster
accounting. Never reuse an admitted context on a different row.
[T08 contract](../../predictive-interface/README.md) ·
[T54 binding](../../../m10/forecast-consumer/README.md)

## Admission, controls and audit

The integration pilot can enter replay only with native payload integrity,
verified camera timing/registration, adequate reference labels for both
classes, and a label-free mapping to frozen PF1 inputs. For scientific
C1, require qualified physical issue transfer, both matching T08
admissions and exact candidate/policy binding. Require nominal conditioned
joint forecasts with no disqualifying flags and the existing ESS and
128 equal-weight-sample contract. The two spectral marginals do not
certify joint RGB/LWIR reliability. If context fails, C1 returns the C0
row exactly. Keep the reason and include the opportunity in the primary
paired analysis if its task truth is qualified. A01 abstentions are
never promoted. Stop the pilot if any parity or join invariant fails.

Freeze runs of the existing T08/T54 refusal mechanisms in the future
qualification plan using copies of genuine receipts and keeping originals
immutable. Exercise wrong candidate, path, reset, epoch, dropped sensor,
stale exposure, missing arrival, late receipt, unconditioned or flagged
forecast, bad hash, source row substitution, and altered label access.
Do not create a positive receipt by editing one of these tests. From
the original evidence, a separate auditor checks cable/channel and
clock maps, reproduces candidate and calibration hashes, checks T08
cutoffs and interval ordering, verifies spectral conversion against the
pinned M08 row, rebuilds the label transform and fixed denominators,
and checks C0 parity with disabled and genuinely missing context.
Audit that a label-only file change or removal cannot affect any issue
or decision bytes. Keep all failed attempts, scheduled slots and receipt
reasons. Only an independently witnessed forecast can enter a positive
science trial.

## Paired design and policy lock

**C0** is the frozen A01 decision, forecast disabled. **C1** uses that
same decision and a prospective independently qualified retain-or-withhold
policy on both admitted M08 marginals. Both arms see identical native and
mapped observation bytes, masks, candidates, decision clock, frame
eligibility and evaluation labels. No intervention changes exposure,
candidate extraction, association or A01 calibration across arms. Preserve
original p_correct solely as an A01 diagnostic. The treatment can withhold
existing issues and cannot improve localization on already-incorrect
positive cases by generating a candidate. T54's fixed test rule is
excluded from C1. Its validation, identity, passthrough and evidence
format define the contract for the future separately versioned wrapper.

**Development-only policy.** Obtain whole independent development
episodes under the same physical procedure, including clear and
attenuated conditions, target/absent trials, late or unavailable
context, and both losses and retained correct decisions. Use independent
transmission and raw detector calibration to predefine low-transmission
levels per band, then use independently held development labels to
estimate the relationship between adverse marginals and correctness
of an existing A01 issue. Restrict policy candidates to a conjunctive
rule, requiring the empirical low-tail probability to exceed a cutoff
on both supported bands. No multiplication or independence assumption.
Freeze candidate cutoffs and their deterministic tie rule before
development policy selection. Select on one development partition
using the primary endpoint and report false support and positive loss.
Evaluate the selected rule once on a separate qualification partition
with its same held-out controls. Require evidence of decision-changing
eligible contexts and report conditional correctness and its episode
uncertainty. Before that qualification, lock task tolerances for
acceptable target-issuance loss and calibration uncertainty using
application requirements. If data or tolerances cannot support a
calibrated decision rule, halt before holdout. Once qualified, seal its
code, numerical settings, operating scope and validation results.
No training, selection or change follows holdout exposure.

**Primary endpoint.** Use a held-out 2×2 roster of clear and attenuated
conditions crossed with feasible target and explicit target absence,
with one prespecified opportunity per cell per episode, trial order
randomized before collection. Each episode is an independently restarted
physical block. Use separate reset/witness IDs for its trials. If
shared conditioning or drift remains across blocks, cluster at the
highest independently sampled session. For a feasible target an issued
candidate is correct if its Euclidean error is **≤1 M10 pixel**.
For explicit absence only abstention is correct. Within each cluster
first compute equally weighted cell differences in correctness
(C1 minus C0), then average across independent clusters. Retain paired
counts and use whole-cluster paired bootstrap with 10,000 draws and seed
10091, reporting the 2.5% and 97.5% percentiles. Frames, within-episode
conditions and the 128 empirical forecast draws are not separate
replicates. Report all per-cell rates, paired disagreements, false
support, coverage, abstentions by reason, admissibility/fallback and
correct target issuance using stated denominators. Post-policy p_correct
calibration is outside the primary endpoint.

Predeclare the set of scheduled slots and apply only acquisition/reference
admission rules independent of arm. Preserve all misses and reasons,
and lock qualified support with the reference custodian before opening
decisions. For the primary estimate, include clusters that have a
qualified paired decision and reference in every cell. Within a cell,
average all qualified slots of the cluster. Retain every forecast
failure with a qualified reference and intact C0 decision in both arms. Treat missing
scheduled cell outcomes in a separate full-roster sensitivity with
difference in `[-1,+1]`; where a common decision is preserved, that
pair's difference is zero regardless of unknown truth. Publish
localization sensitivity using the reference uncertainty disk at the
one-pixel boundary. Report a positive scoped result only if the paired
interval is above zero and the direction survives the missingness and
geometry sensitivity. Unqualified/underpowered or ambiguous evidence
remains inconclusive. Do not change thresholds, exclusions, label
centroids, the mixture or policy after inspecting held-out outcomes.

**Independent episode budget.** The two-trial integration pilot yields
no scientific replication. For a future science run, plan at least 30
independent clusters as a T57 design floor. Use independent development
episodes to estimate dispersion `s` of the prespecified paired
cluster-level differences and freeze `N = max(30, ceil((1.96*s/0.10)^2))`
as a 10-percentage-point planning half-width, with any attrition
allowance and independence unit also locked before holdout. This is a
planning approximation. Verify achieved interval width, report wider
intervals as such and never add episodes based on interim effect.
If session-level dependence determines the cluster, count independent
sessions in `N`, not the resets.

## Execution boundary and resources

**Available offline today.** Check the declared schemas, units,
serialization roles and frozen source pins without importing the
predictors or using authored observations. From this directory:

```sh
python3 -B check_contracts.py
sha256sum -c SOURCE_SHA256SUMS.txt
```

**First future authorized pilot.** Reserve a fixed optical bench with a
10 m path, two independently timed calibrated cameras, one shared-counter
DAQ and source monitor, a surveyed target/empty carrier, an independent
reference sensor and custodian, and a CPU workstation. Add the
band-matched direct-transfer/radiometry instruments and controlled
attenuation only for the science scope. Two issue/target pairs per
opportunity at example 640×480 RGB uint16 ×3 plus 640×512 LWIR uint16
cost about 5 MB of raw camera data per opportunity. Two integration
opportunities cost about 10 MB and four planned science opportunities
cost about 20 MB per episode, plus reference, capture overhead and
calibration. Budget at least two CPU processes (producer and independent
receipt recorder), separate custody and enough disk for two copies and
the raw timing traces. Minimum optical record duration is 2 s after
each issue plus acquisition, settling, reset and verification time.
Budget a bench qualification session before estimating throughput.
No GPU is required for these software paths.

After a separately authorized rig qualification and two recorded pilot
opportunities, run the following unchanged interfaces on the qualified
files. Paths below are prospective names, with adapters and custodian
tools still to be provided. Failure to produce admissible rows blocks
only the appropriate integration or forecast branch.

```sh
python3 "$research/m10/preflight/baseline.py" "$packet/frontend" "$packet/frontends.csv"
# Seal the observation-only A01 directory with frames.csv, masks.npy and
# B01/B02 rows from frontends.csv as candidates.csv in original opportunity order.
python3 "$research/m10/experiment/isolate.py" "$packet/a01-input" \
  "$research/m10/experiment/evidence/deployment.json" "$packet/all-decisions.csv" --issue
# Retain exact header and each A01 row in a distinct file for candidate replay.
python3 "$research/m10/forecast-consumer/consume.py" "$row" "$disabled" "$disabled_audit"
# Opt in on the missing-context branch without supplying any forecast.
python3 "$research/m10/forecast-consumer/consume.py" "$row" "$absent" "$absent_audit" --enable-test-gate
cmp "$row" "$disabled"
cmp "$row" "$absent"
# Science scope, after physical issue transfer qualification.
python3 "$research/m08/predict.py" "$issue_csv" "$forecast_csv"
python3 "$research/physics-sil/predictive-interface/contract.py" "$policy" "$receipt" "$payload"
```

The M08 command is the inference step on actual issue inputs, before
target exposure. The second command in that scope is receipt validation
once the actual candidate and witness exist. A scientifically qualified
C1 wrapper, immutable event producer and independent physical label
scorer are acquisition-phase deliverables. Stop the integration pilot
after timing, registration, binding and exact parity. A qualified
development cohort and a pre-holdout lock are required before paired
performance measurement. No acquisition or scoring was executed in T57.

WP05/V02/V07 and INT-09–INT-12 cover sensor and path provenance.
WP06/V02/V08/V10 and INT-13–INT-15 cover estimator/forecast/receipt.
WP07/V05/V09/V10 and INT-16 cover the candidate consumer and paired
task decision. INT-17 stays OPEN/HOLD and V09/V11 stay INCONCLUSIVE.
T47/T34 remain HOLD, T35 remains closed, T50 remains INCONCLUSIVE,
T51/T52 keep the PLIF limitation and T54 retains CONTRACT PASS.
[T53 causal trace](../T53_INTEGRATION_READINESS.md) ·
[M11 status](../../../M11_SCIENTIFIC_STATUS.md) ·
[Traceability](../../../m11/REQUIREMENTS_TRACEABILITY.csv)
