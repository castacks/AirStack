# M11 scientific status

3 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV, Verification and Physical Validation · M11, Independent Simulator Verification · T25 reconciliation for Program Director review.

This addendum records detailed scientific evidence, limitations and open findings alongside the frozen M11 records. The operational roadmap carries the R4 and M11-R1 decisions, including the scoped passes, inconclusive gates and INT-17 hold. The mandate governs authorization and acceptance. [Director decisions](18_RESEARCH_ROADMAP.md#m11-phase-iv-r4-int-17-decision-for-the-program-director) · [Mandate](RESEARCH_ROADMAP_MANDATE.md) · [Frozen verification plan](m11/VERIFICATION_PLAN.md) · [Frozen verification report](m11/VERIFICATION_REPORT.md) · [Frozen discrepancy register](m11/DISCREPANCY_REGISTER.md) · [Independent review](m11-review/README.md)

## Scientific findings and open evidence

| Scientific scope and traceability | Supported evidence | Open finding and required evidence |
|---|---|---|
| **RGB radiometry · WP01 · V02/V03.** M02-R01 → MATH-06/PHY-09 and M02-R02 → PHY-13/PHY-14/PHY-23 for the T01–T04 comparison. | R1 supports matched transport and detector controls, and T02 froze the acquisition and validation contract. T03 stopped at 0/16 engineering frames. T04 synchronized diagnostic packets, with an unresolved effective renderer/scene association and accumulation-reset witness. | Native direct transmission remains blocked. It requires scene-linear transfer and uncertainty evidence consistent with the frozen **±0.02** transmission criterion, plus independently witnessed effective state and common-frame RGB/depth/instance identity. AC02 and AC05 remain open. [T01](physics-sil/README.md) · [T02](physics-sil/acquisition/README.md) · [T03](physics-sil/acquisition/T03_ENGINEERING_QUALIFICATION.md) · [T04](physics-sil/acquisition/provenance/README.md) |
| **Geometry · WP03 · V02/V05.** M04-R01 → MATH-07/INT-08 and M04-R02/R03 → MATH-10/INT-08 in the static scope. M06-R01 → INT-09/INT-10/INT-11/INT-12 for paired geometry and timing. | An independent mathematical reference agrees with M04 over 3,300 tested planar pixel-center rays. T11–T12 retained two historical 15 m native ray checks. T13–T24 established a separately scoped Kit bootstrap and render-product/frame provenance. | Full-frame native 15 m verification is incomplete. The original archive remains unrecovered. The current T24 route is closed as **NOT READY** at scene admission, with no scientific score. T24 corrected traversal, but the writer graph and playback bounds still fail the scene gate and lack a measurement bracket that excludes an effect on frame delivery. T22's root-layer discrepancy is separately unresolved because field-level data were absent. A future separately authorized capture requires materially new scene-equivalence evidence. The frozen criteria remain exact support over **825 pixels** and maximum slant-range error **≤1 mm** across the **25 target pixels**. [R1 geometry](m11/GEOMETRY_COMPARISON.md) · [T11](physics-sil/verification-recovery/README.md) · [T12](physics-sil/archive-verification/README.md) · [T19](physics-sil/kit-evidence/README.md) · [T22](physics-sil/dual-product/README.md) · [T24](physics-sil/witness-readiness/README.md) |
| **Stochastic environmental dynamics · WP04 · V02/V06.** M05-R01 → MATH-11/MATH-13, R02 → MATH-12, R03 → MATH-14, R04 → MATH-09/MATH-13, and M08-R01 → MATH-21/ML-10. The M06-R02 path check supports WP05/V02/V07 through PHY-22/INT-09. | T05 supports the stationary advected Gaussian burden field mathematically and through independently sampled offline tests of distribution, covariance, and transition behavior at locked endpoints. T29 found weaker near-downwind spatial correlation at 6.25 mm in one independent PALM plume. Its 50 ms temporal contrast was inconclusive. [T29 results](physics-sil/les-stochastic-discrepancy/README.md) | NVIDIA Flow documents independent smoke evolution and grid readback. T26 found no qualified smoke-to-burden mapping or completed-state binding for the pinned Isaac runtime. The native test remains unscored. T30 showed that an illustrative spatial covariance change altered the synthetic M08 forecast spread at fixed issue evidence and pointwise variance. T31 found one continuous D6 history and no qualifying independent replication pair in the public PALM release. T33 verified original scalar and staggered velocity bytes in the larger-source D12 case. T34 improved the held-out spatial contrast prediction with plume width, left the +50 ms CRPS effect inconclusive, and held preparation of the external-field replay. [T34 results](physics-sil/d12-width-forecast/README.md) Optical equivalence and between-realization uncertainty remain unresolved. T47 preregisters a pointwise tail-persistence symmetry test at 25 ms. **DATA REQUIRED** for six fresh matched D12 plume histories with independent turbulence provenance. [T47 validation design](physics-sil/independent-tail-persistence/README.md) T48 qualified zero of six histories. Native header checks bind the published D12 output to one approximately 90 s instantaneous record. [T48 acquisition](physics-sil/palm-reference-acquisition/README.md) T49 acquired eight TIDE scalar cubes from separately driven velocity histories for a distinct same-time Gaussian tail-concordance test. **READY** for that offline numerical comparison. Physical PLIF and PID samples retain observation-operator limits. [T49 qualification](physics-sil/public-data-qualification/T49_PUBLIC_DATA_QUALIFICATION.md) T50 is **INCONCLUSIVE** for the same-time Gaussian rank-tail implication. The independent audit reproduced the eight-seed outer interval [−5.255, +6.997] percentage points against ±5 and dependence failures in two seeds. [T50 audited result](physics-sil/tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md) T51 verified the native r56/r59 PLIF records. **OBSERVATION OPERATOR NOT QUALIFIED** for a frozen M05 test pending head-specific relative ROI response and residual evidence. [T51 qualification](physics-sil/plif-observation-qualification/T51_PLIF_OBSERVATION_QUALIFICATION.md) T52 restored both hash-verified PLIF CSVs. **CALIBRATION GAP REMAINS** for the independent head-specific A/B differential check. [T52 evidence recovery](physics-sil/plif-observation-qualification/T52_EVIDENCE_AND_CALIBRATION.md) T59 identifies a scoped homogeneous-correlation transfer discrepancy in the sampled PALM crosswind geometries. Independent analytic checks pass within the frozen M05–M08 law. Gaussian tail transfer, temporal asymmetry and calibrated physical forecasts remain evidence-limited. No frozen model changed. [T59 analysis](physics-sil/model-discrepancy/README.md) T60 **REPLICATION BLOCKED — INDEPENDENT HISTORY UNAVAILABLE** reverified the unchanged Sigma2 inventories and continuous D6 section provenance. Zero independent D6 candidates were admitted. The historical crosswind contrast gives no longitudinal kernel estimate or validated optical forecast effect. [T60 replication gate](physics-sil/d6-replication-gate/README.md) T61 **NO MATERIAL SENSITIVITY RESOLVED** at the locked +6 s endpoint. All four synthetic laws share exact M07 issue evidence. Spatial rotation narrows ray uncertainty and covariance-matched switching and multiscale relaxation alter short-horizon persistence under the declared laws. The audit passed. Physical identification and calibration remain open. [T61 baseline, comparisons and audit](physics-sil/dependence-sensitivity/README.md) T62 **DISCRIMINATING OBSERVATION IDENTIFIED** under declared synthetic laws. Simultaneous spatial scalar pairs distinguished the spatial alternative from the three same-time-equivalent laws. The +2 s model-uncertain CRPS interval crossed the locked materiality threshold on independent synthetic histories. Physical measurement qualification and optical forecast calibration remain open. [T62 observability and audit](physics-sil/forecast-observability/README.md) T63 **TEMPORAL DISCRIMINATION RESOLVED** for all three prespecified temporal pairs on an independently evaluated synthetic flow-following sequence. The matched-covariance switching law separates by transition shape. The locked +2 s CRPS gain did not reach its forecast materiality gate and eight augmented histories failed the particle-support floor. Physical transport, timing and scalar measurement qualification remain open. [T63 temporal results and audit](physics-sil/temporal-observability/README.md) T64 **PHYSICAL TEST INCONCLUSIVE** on eight original TIDE DNS snapshots. The new physical-x mixed-fourth test had seven positive seed effects and did not clear the locked sign rule. Publisher source verified the physical (z,y,x) storage order and scoped the T50 historical axis-0 statistics to the vertical direction. T50 stays INCONCLUSIVE and T47 stays BLOCKED. [T64 original-data computation and audit](physics-sil/turbulence-evidence-bridge/README.md) T65 **MECHANISMS NOT IDENTIFIABLE** on the same eight TIDE snapshots. Local Gaussian moment pooling accounts for substantial excess, and the adjusted residual changes with region size and rank support. Neither residual equivalence nor a robust positive residual clears the prospective gate. The corrected physical-x T64 result and rejected-axis record were independently reproduced. [T65 decomposition and audit](physics-sil/spatial-heterogeneity-decomposition/README.md) T66 **INDEPENDENT GENERALIZATION BLOCKED**. The matching TIDE release has eight histories, all exposed in T50/T64/T65. The empirical branch is held for a new qualified independent roster. The physical handoff separates the scalar mechanism test from forecast qualification against independent future ray and optical outcomes. [T66 eligibility and physical handoff](physics-sil/independent-history-generalization/README.md) T67 **DNS REPRODUCTION PARTIALLY VERIFIED**. The unchanged CPU solver passed bounded FP64 numerical checks, including three original-grid 256³ steps. Target-device stationarity and resource qualification and end-to-end restart remain open. No confirmatory history was generated. [T67 solver verification and replication design](physics-sil/tide-solver-reproduction/README.md) T68 **GPU PARTIALLY QUALIFIED**. Original publisher CUDA tests and bounded 256³ FP64 GPU stepping passed, including independently reproduced full-state engineering restart. [T68 GPU evidence](physics-sil/tide-gpu-qualification/README.md) T69 **PILOT NUMERICALLY INVALID** completed one development history and passed equation, budget and export checks, with failures on sampling-window stationarity and instantaneous resolution persistence. [T69 audit](physics-sil/tide-gpu-qualification/t69-production/README.md) T70 verified the durable archive and diagnosed two extended export gaps. The focused pass proposed 256³ with ν=κ=0.0024. [T70 diagnosis](physics-sil/tide-diagnosis/README.md) T71 **NUMERICALLY INVALID UNDER THE LOCKED T71 CRITERIA** completed one independent development history. All resolution, equation, balance and export gates passed, with zero rejected frames. Both stationarity limits failed. [T71 audit](physics-sil/tide-t71/README.md) T72 **M05–M08 EXPLORATORY ANALYSIS READY** traced the late scalar rise to net production and retained the locked failures. Existing fields support exploratory point and signed path discrepancy diagnostics. [T72 offline diagnosis](physics-sil/tide-t72/README.md) T73 **M05 STRUCTURAL DISCREPANCY IDENTIFIED** in the nondimensional latent-field comparison. The frozen spatial kernel omits resolved longitudinal spectral content and underpredicts short-lag point–segment differences. Population covariance heterogeneity, temporal-law changes, independent forecast performance and physical validation remain unresolved. [T73 comparison](physics-sil/tide-t73/README.md) [T33 research decision](physics-sil/atmospheric-flow-evidence/README.md) [T31 replication qualification](physics-sil/palm-replication-qualification/README.md) [T30 implications](physics-sil/spatial-nonhomogeneity/README.md) [T26 qualification](physics-sil/stochastic-qualification/README.md) · [T28 dataset qualification](physics-sil/passive-scalar-qualification/README.md) AC02, AC11 and AC15 remain open. [T05](physics-sil/stochastic/README.md) |
| **Forecast uncertainty · WP06 · V02/V08/V10.** M08-R01/R02/R04–R07 map to MATH-21, ML-10–ML-13, INT-14 and INT-15. MATH-23 covers uncertainty and discrepancy. | In T06 the frozen six-second forecast issued the same prediction and diagnostics under the hidden persistence shift. Increased persistence produced opposing low- and high-burden conditional biases. Only the moderate regime met the pooled calibration gate, and mismatch-specific undercoverage was inconclusive. In a separate synthetic spatial mismatch, T32 measured +6 s overcoverage and a reduced CRPS advantage over climatology, alongside lower absolute CRPS on narrower truth. [T32 results](physics-sil/spatial-covariance-forecast/README.md) | T35 found development-only temporal support at the far D12 station at 12.5 and 25 ms. The frozen forecasts separated too little to resolve a width advantage under the locked screen. The D12 width-conditioned forecast route is closed with **NO QUALIFIED FORECAST HORIZON**, and T34’s replay preparation remains **HOLD**. [T35 results](physics-sil/d12-temporal-information/README.md) Robust calibration and detection under hidden shift remain unverified. A wider claim needs independent constraints or an explicit discrepancy model and blind horizon-wise proper scores and conditional coverage. AC10, AC17, AC19 and AC21 retain their respective estimation, forecast and learned-robustness scopes. [Exact task mapping and T06 results](physics-sil/forecast-mismatch/README.md) · [Acceptance conditions](ACCEPTANCE_CONDITIONS_REGISTER.md) |
| **PALM transport and consumer readiness · WP05/WP06 · IS02–IS08.** M06-R01/R02 → INT-09–INT-12 and PHY-22. M08-R02/R07 → INT-14/INT-15 and MATH-21. | T36 verified three retained D12 revisions and source byte ranges for scalar and staggered u/v/w, and confirmed the pinned Isaac 5.1 image and composed-stage query primitives. | T37 qualified the reader and consumer receipt offline. T38 stopped before Kit startup at the GPU allocation gate. [T38 disposition](physics-sil/palm-replay-live/README.md) T46 **PASS** verified live transfer of three sealed PALM revisions, 72 exact binary32 values at consumer ingress, five rejected faults, and future-label access denial across eight Kit update brackets. Its independent audit passed. This establishes live field transport and consumer visibility for the sealed fixture. [T46 result](physics-sil/palm-replay-live/T46_SINGLE_GPU_REPLAY.md) T34’s replay HOLD and T35’s forecast-route closure retain their scientific scope. [T36 design](physics-sil/palm-replay-readiness/README.md) · [T37 qualification](physics-sil/palm-replay-adapter/README.md) |
| **Forecast-to-fusion influence · WP07 · V05/V09/V10.** ML-20–ML-23 and INT-16, with M08-R02 → MATH-21/INT-14 and M08-R07 → INT-14/INT-15 at the proposed boundary. | R1 supports fixture-specific recovery. T07 verified that the frozen M10 decision path has no M08 forecast consumer, T08 tested structural receipt rules, and T10 witnessed forecast-byte transport. | M08's actual downstream influence, direction of effect and conditional task confidence remain unverified. T09–T10 were blocked with zero genuine dual-modality receipts admitted. Causal admission needs independently witnessed RGB/LWIR exposure and forecast arrival on a common clock, linked to the same realization, update and modality-specific ray. Decision influence additionally requires a separately authorized runtime consumer and a controlled task comparison. T53 identified the missing candidate-level forecast input to M10 (INT-16). T54 **CONTRACT PASS** closes the offline software wiring check with an opt-in test-only retain-or-withhold adapter, exact A01 fallback parity and an independently audited decision change. T55 **DATA GAP** found no integration-ready or science-ready cohort. The recovered native archive verified depth/instance provenance only. A qualified RGB/LWIR exposure and target-reference packet is the immediate missing evidence. [T55 cohort qualification](physics-sil/fusion-propagation/T55_COHORT_QUALIFICATION.md) T56 **PARTIAL EVIDENCE** recovered and verified two original SmokeRoom RGB/LWIR sample pairs and nominal export stamps. Independent task references, registered geometry and exposure binding are still missing. A01/T54 parity on the episode was not executed. [T56 recovery](physics-sil/fusion-propagation/T56_SMOKEROOM_EPISODE_RECOVERY.md) T57 **DESIGN READY — ACQUISITION PENDING** freezes the stationary integration pilot and independently labeled paired comparison. Static source and schema checks pass. Physical adapters, actual timing and reference qualification, and a locked development-qualified task policy remain pending. [T57 design](physics-sil/fusion-propagation/t57-design/README.md) T58 **SCENE VALIDATION PASS — SENSOR GAP** verified native RGB, depth and instance-ID for target-present and target-absent Isaac scenes against independent USD projection. LWIR and RGB/LWIR registration/code transfer are unqualified, so A01/T54 were not executed. [T58 scene evidence](physics-sil/target-scene-validation/README.md) [T54 contract](m10/forecast-consumer/README.md) [T53 readiness](physics-sil/fusion-propagation/T53_INTEGRATION_READINESS.md) [T07](physics-sil/fusion-propagation/README.md) · [T08](physics-sil/predictive-interface/README.md) · [T09](physics-sil/receipt-replay/README.md) · [T10](physics-sil/causal-receipt-acquisition/README.md) |
| **Broader multispectral verification · WP02 · V02/V04 and WP05 · V02/V07.** M03-R01–R06, M05-R05 and M06-R01–R04 in the frozen M11 mapping. | Matched LWIR numerical controls and selected coupled paths retain their scoped R1 dispositions. | Whole-sequence and physical agreement require qualified references. External dataset validation needs independently qualified labels, synchronization and sampling limits. Controlled physical claims require applicable calibration, atmosphere, registration and representativeness evidence under AC03–AC06 and AC15. Formal organizational assurance remains subject to AC01. [LWIR reference](m11/LWIR_COMPARISON.md) · [Coupled reference](m11/MULTISPECTRAL_COMPARISON.md) · [Acceptance conditions](ACCEPTANCE_CONDITIONS_REGISTER.md) |

## T75 independent-history decision

T74 supported band-dependent relaxation in the single failed T71 history. T75
locks a zero-shot transfer test and a separately calibrated structural test
for one future independent history. The execution gate is blocked by the
current workflow's short remaining window, GPU contention and outstanding native
export/restart qualification. The design keeps numerical validity, statistical
precision and model transfer separate. T69 and T71 remain failed and T72–T74
remain development-only. No frozen M05–M08 revision or T76 execution follows.
[T75 decision](physics-sil/tide-t75/README.md) · [Replication protocol](physics-sil/tide-t75/PROTOCOL.md)

## T78 independent-history status

T78 stopped on severe cgroup memory pressure at 30 turnovers. The sealed prefix
contains 601 of 1,201 frames and four of seven checkpoints. T78A verified that
prefix and found that cache and reclaim contention are the leading explanation,
with insufficient stop-window telemetry to attribute the root cause. Both
scientific tiers remain ineligible and T78 remains **inconclusive**. Execution
is closed for the current phase. The verified checkpoint is a conditional
recovery option for separate Program Director review.
[T78 outcome](physics-sil/tide-t78/OUTCOME.md) · [T78A engineering review](physics-sil/tide-t78a/README.md)

## T79 spectral stochastic mathematics

T79 verified exact spectral OU propagation, signed path-integrated covariance
and linear Gaussian conditional forecasts on synthetic CPU fixtures. The
one-coefficient R1 mixing correction is the smallest candidate worth developing
alongside the frozen constant-rate reference. The T73–T74 development evidence
leaves the role of mixing, molecular diffusion and sweeping empirically
unresolved. The mathematics supplies no new physical or M05–M08 forecast
validation. [T79 report](physics-sil/tide-t79/README.md)

## T80–T81 controlled spectral candidate and integration

T80 verified the longitudinal R1 candidate at equal stationary point variance
and M05 DC power across four configurations. T81 established C00 equivalence
through the frozen nonlinear M07–M08 forecasting interfaces on a synthetic
fixture, using shared-draw and independent-bank checks. C10, C01 and C11 passed
integration smoke tests. Empirical identification and physical validation
remain open. [T80 comparison](physics-sil/tide-t80/README.md) · [T81 results](physics-sil/tide-t81/README.md)

## T82 identifiability and nonlinear forecast sensitivity

T82 found partial rate identifiability under declared synthetic observation
conditions. A single frozen M07 issue has no stationary rate information.
Across known timed blocks a second, spectrally distinct path improves
practical resolution. Early conditioned burden means respond to β on the
original spectrum. Noise calibration, physical support and empirical skill
remain open. [T82 report](physics-sil/tide-t82/README.md)

## T83 parameter-aware nonlinear forecasting

T83 verified joint parameter and issue-state conditioning, coherent
multi-horizon burden forecasts and the total covariance decomposition.
Neither illustrative parameter distribution cleared the forecast materiality
rule. The candidate implementation can close at the synthetic verification
scope. Empirical parameter identification and physical validation remain open.
[T83 report](physics-sil/tide-t83/README.md)

## T84 scientific disposition

The candidate mathematical and forecasting implementation phase is closed
at its verified scope. Frozen M05–M08 and the verified research capabilities
remain available. Empirical mechanism identification, independent forecast
assessment, physical RGB–thermal calibration and downstream performance
remain open. T78 remains scientifically inconclusive, and recovery of the
preserved checkpoint remains optional and unverified. [T84 synthesis](physics-sil/tide-t84/README.md)

## T85 RGB–thermal forecast-to-task design audit

Physical sensor and reference transfer is the primary blocker. A01 remains
a current-evidence policy. T54 demonstrates one optional authored forecast
veto and exact fallback at the synthetic contract boundary. Calibrated
forecast-conditioned correctness and the physical issue-to-candidate
receipt remain open. The proposed Program Director review covers one
surveyed fixed-path transfer using existing records. T84 mathematical
phase closure and all M11 qualification gates retain their scope.
[T85 design basis](physics-sil/tide-t85/GO_NO_GO_DESIGN_BASIS.md)

## T86 single-path calibration evidence

The existing RC7 pair is verified at the payload and nominal timestamp
boundary. The target and first-hit physical path, radiometric transfer,
exposure and arrival timing, and independent task reference remain
unqualified. No reviewed record supplies a complete path or physical
forecast receipt. The Program Director accepted disposition C and deferred
the physical bench to M12 HIL. The T86 measurement register remains the
physical calibration specification. [T86 qualification](physics-sil/tide-t86/README.md)

## T87 RGB–LWIR SIL observation operator

**Disposition B.** The reference-camera operator passed all 15 numerical
checks across clear, fog, partial solid obstruction and their combined control.
Frozen M09 abstained on the unqualified T87 issue context. The frozen M10
interface executed and T54 preserved its decisions on missing forecast
context. A same-path issue-to-candidate sensor transfer and admitted receipt
remained open at T87. The Director accepted disposition B and authorized T88.
[T87 evidence](physics-sil/tide-t87/README.md) · [Parameters](physics-sil/tide-t87/PARAMETER_PROVENANCE_REGISTER.md)

## T88 synthetic forecast admission

**Disposition C.** On the fixed nominal fog record, the PF1 projection and
code-format adapter verified independently. T87-to-M07 detector likelihood
transfer remains unqualified. Frozen M09 and M08 abstained. The common
projection resolves one target ray, and A01 returned no proposal. Frozen T08
returned unavailable for the primary and rejected the 4 m path substitution
control. The frozen positive receipt admitted on its own realization.
M12 physical calibration remains deferred. [T88 evidence](physics-sil/tide-t88/README.md)

## T89 likelihood and sampling

**Disposition C.** The centered 1.2 m square at 10 m resolves nine PF1
target rays. T87's issue code law and the frozen M07 observation statistic
differ in their signal, spectral transfer and noise. The frozen matched
counterfactual returns mismatch at 15.15 standard deviations against its
five-sigma limit. The primary chain stopped at M07 before candidate or
forecast admission. Physical calibration remains deferred to M12 HIL.
[T89 evidence](physics-sil/tide-t89/README.md)

## T90 candidate observation likelihood

**Disposition B.** The T87-native encoded observation likelihood
conditioned the frozen M08 trajectory bank with ESS 170.20 out of 2,048.
Independent direct bank weighting differs from interpolated weighting by
5.47 × 10⁻⁴ in total variation. The frozen M09 checkpoint abstained on
the unsupported sensor domain, so candidate and forecast admission remain
open. Physical calibration remains deferred to M12 HIL.
[T90 evidence](physics-sil/tide-t90/README.md)

## T91 T87-domain perception

**Disposition C.** M09's forecast-only checkpoint cannot emit a spatial
candidate and abstained on the T87 issue. The T90 posterior reproduced.
Frozen PF1 formed two correct center proposals on nine target pixels. A01
withheld the primary decision because bin 5 is unqualified. T08 returned
unavailable without an issued candidate path or an eligible forecast
publication. Physical calibration remains deferred to M12 HIL.
[T91 evidence](physics-sil/tide-t91/README.md)

## T92 synthetic A01 calibration

**Disposition C.** A01 bin 5 qualified on 96 correct proposals out of 96 in
each split of the fixed T87 scene templates, with both negative controls
below the frozen Wilson upper risk bound. The separate map issued the
primary 10 m center. T08 accepted the candidate path context and returned
unavailable because no T90 payload is authorized by the nominal producer
policy. The four-regime evaluation did not run. Physical calibration
remains deferred to M12 HIL. [T92 evidence](physics-sil/tide-t92/README.md)

## T93 forecast admission and paired SIL

**Disposition C.** The witnessed T90 forecast admitted for the issued 10 m
candidate. T54 retained the decision. Of eight severity strata, four
exceeded the frozen optical-depth limit. Both policies abstained on
48 independent histories outside T92's fixed atmosphere. In 16 fixed-scene
controls they issued the same eight correct candidates and produced zero
vetoes. The frozen veto threshold is below the valid thin-fog transmission
range. Physical calibration remains deferred to M12 HIL.
[T93 evidence](physics-sil/tide-t93/README.md)

## T94 modality reliability

**Disposition B.** Both modality reliability models qualified in the
prespecified contrast and visibility design. RGB and LWIR holdout
recorded 13/48 and 31/48 correct in their moderate contrast families.
R2 did not beat both instantaneous information and persistence under the
predeclared paired Brier criterion. No new fusion policy was evaluated.
The result is synthetic and physical calibration remains deferred to M12.
[T94 evidence](physics-sil/tide-t94/README.md)

## T95 independent predictive reliability replication

**Disposition D.** Both frozen reliability maps exceeded the ECE gate in
192 new moderate-contrast histories at +2 s. The paired Brier intervals
against persistence stayed within ±0.005. M08 reduced path-burden CRPS by
28.9% and noisy RGB and LWIR ROI contrast CRPS by 25.0% and 23.1%.
Best fixed correctness was 50.0%, with a retrospective oracle bound of
66.7%. Physical calibration remains deferred to M12 HIL.
[T95 evidence](physics-sil/tide-t95/README.md)

## T96 VO-specific classical geometry

**Disposition C.** Synchronized moving-camera M04/T87 observations
supported classical correspondences and calibrated two-view scoring over
32 synthetic histories. The fixed tracker yielded zero reference-consistent
matches in clear and fog-only arms. M08 reduced 10 m burden CRPS by 35.9%,
but the constant correspondence endpoint leaves geometric predictive
relevance unresolved. Learned frontends and trajectory-level VO were
outside the executable scope. [T96 evidence](physics-sil/tide-t96/README.md)

## T97 clear-scene geometric qualification

**Disposition D.** The T96 audit supports texture ambiguity, with exact
multidepth correspondences recovering both poses. T97's nonperiodic
fixture restored over 96% independently correct correspondences per
clear pair in both modalities. Each modality qualified in only six
of eight pairs after applying the 35° signed translation gate.
The conditional atmospheric evaluation remained closed.
[T97 evidence](physics-sil/tide-t97/README.md)

## T98 MS² observation availability

**Disposition D (data unavailable).** The in-tree adapter and historical
calibration, timing and reference records were located. No recorded
segment was accessible in the inspected workspace. No segment was
selected and no empirical geometric or atmospheric forecast evaluation
ran. [T98 evidence](physics-sil/tide-t98/README.md)

**T98-R outcome B.** Renewed Box access recovered the verified EXP-048
20-frame pilot. The limited CPU run returned 19 RGB and six LWIR
two-view estimates. Pose discrepancies use the nominal supplied
reference. Trajectory evaluation remains unsupported.
[Pilot results](physics-sil/tide-t98/EMPIRICAL_VO_BASELINE.md)

## T99 MS² observation feasibility

**Disposition B.** The accepted short T98-R empirical baseline stands.
A longer segment remained unavailable. Three pilot stems supported
metric slant-path construction and bounded T87 transport controls.
Missing RGB transfer and LWIR code-to-radiance information kept both
recorded-image operators gated. [T99 evidence](physics-sil/tide-t99/README.md)

## T100 semi-synthetic predictive image information

**Disposition A at L1 image-domain scope.** M08 improved upper-severity
RGB gradient-energy forecasts over both controls at short and long
horizons under both encoding assumptions. The pilot comparison supplies
the simulated issue latent state. One upper history exceeded T87's
optical-depth limit and was excluded from all arms. Geometry was scored
separately, with fewer LWIR pose returns under upper severity.
The existing timing gate withheld a multispectral decision comparison.
[T100 evidence](physics-sil/tide-t100/README.md)

## T101 measurement-conditioned image information

**Disposition B.** The simulated T90 issue measurement supported
material RGB gradient-energy CRPS gains at short and intermediate
horizons for both encoding and noise assumptions. Long-horizon
materiality remained unresolved. Both noise arms completed all issue
posteriors without fallback. The higher-noise arm increased ESS
and widened burden uncertainty. This is conditional simulated
sensing evidence. [T101 evaluation](physics-sil/tide-t101/README.md)

## T102 predictive pose-space measurement information

**Disposition B.** Verified directional patch information and its normalized
SE(3) propagation on analytical fixtures. The 792 conditional pilot comparisons
gave G2 small weakest-mode CRPS reductions, below the frozen 5% criterion
against both controls. Intermediate-horizon RGB support was sparse. The
prospective gate withheld budgeted selection evaluation and real-pilot PnP.
Correspondence covariance calibration, physical atmosphere and learned
integration remain unverified. M12 HIL remains deferred.
[T102 evaluation](physics-sil/tide-t102/README.md)

## T103 exploratory predictive information-to-decision transfer

**Disposition B.** Recovered all 792 T102 decisions at their original budget.
G2 changed membership in 490/576 RGB rows versus G0 and 404/576 versus G1.
Realized weakest-mode information changed +5.45% and −4.07% against the two
controls, with both history-paired intervals crossing zero. Classical RGB
PnP returned 142/144/139 poses in G0/G1/G2. LWIR and intermediate RGB lacked
eight selected valid tracks. Nominal pose and photometric precision do not
establish physical accuracy or covariance calibration. This closes the
bounded pilot selection study. T102 remains B and M12 HIL remains deferred.
[T103 evaluation](physics-sil/tide-t103/README.md)

## T104 consolidated scientific evidence and convergence

**Disposition B.** The 13-domain review supports scoped mathematical,
software and scientific contributions and reconciles 221 requirement,
task and gate rows. Full M11 acceptance remains open. M11-R1 conditional
acceptance and R4 Option A retain their scope, including INT-17 OPEN /
HOLD, exact cadence FAIL and sealed geometry NOT EXECUTED. T102's failed
materiality gate and T103 exploratory B are preserved. The evaluated
MS² pilot selection mechanism is closed. M12 physical execution is
deferred with no qualified candidate, and M13 remains pending.
[T104 review](physics-sil/tide-t104/README.md)

## T105 Isaac moving-camera trajectory

**Disposition A at observation-availability scope.** Isaac Sim recorded and
archived 121 clean 640×480 RGB/depth pairs over 12.0 s, with associated camera
poses, calibration and kinematic simulation times. The depth projection and
overlap checks passed. Box read-back matched the archive SHA-256. This result
leaves INT-17 OPEN / HOLD, full M11 acceptance open, M12 deferred and M13
unauthorized. [T105 trajectory](physics-sil/tide-t105/README.md)

## T106 forecast-conditioned temporal RGB-D estimation

**Disposition C.** A common four-keyframe RGB-D pose graph passed clean
admission and returned all poses in eight controlled atmospheric histories.
Forecast-conditioned scores changed, but all policies made identical
evictions, constructed identical historical factors and achieved the same
1.471 cm mean history ATE RMSE. The tested policy showed no forecast-sensitive
re-observation. Operational clean depth, one reused T105 motion path and
L1 image assumptions limit this result.
[T106 trajectory evaluation](physics-sil/tide-t106/README.md)

## T107 discrete route-stride navigation

**Disposition C.** Three positive strides passed clean RGB-D admission,
and every mission finished the eight-history replay. N1, N2 and N3
all selected stride 3 throughout. Their acquisition schedules, factors
and pose results matched. The frozen utility's progress term dominated
the strongest possible forecast effect on the exercised route. N0
retained stride 2. The T106 scope closure, INT-17 hold and M12 deferral
remain in effect. [T107 evaluation](physics-sil/tide-t107/README.md)

## T108 navigation decision sensitivity

**Disposition C.** T107's frozen utility globally favors maximum effective
route advance within the bounded quality domain. Terminal label changes
reach the same viewpoint. The retained degraded stride-2/3 runs returned
every pose and all immediate factors, with minimum accepted adjacent
inlier counts of 137 and 121 against the 12-inlier gate. The records
supply no qualified issue-time mapping from predicted optical information
to action-conditioned geometric admission. The conditional comparison
did not run and the evaluated T105 navigation line is closed. T107
remains C. Full M11 stays open, INT-17 held and M12 HIL deferred.
[T108 review](physics-sil/tide-t108/README.md)

## T109 scientific convergence and remaining gaps

**Disposition B.** The current SIL investigation has converged at its
demonstrated scope. T105 A and T106–T108 C remain in force. The
evaluated T105 route-indexed navigation line is closed. Reopening
requires independently qualified action-conditioned observation
support. Full M11 acceptance remains open, with M11-R1 conditional,
INT-17 OPEN / HOLD, M12 deferred and M13 unauthorized. The sole
recommended next step is offline review of one Director-supplied
stationary PHY-28 candidate dossier. [T109 review](physics-sil/tide-t109/README.md)

## T110 bounded independent simulator qualification

**Disposition B.** All 11 frozen M11-R1 science tables replayed exactly,
including the omitted fusion CSV. Native WP03 verified all 2,379
non-boundary first hits and 273 ray ranges within 1.92 μm. Native T105
depth and pose replay passed; RGB was not byte-identical. Direct evidence
confirmed the constant binary32 step bias and cumulative timestamp
deviation. The frozen R4 exact cadence remains FAIL and the fresh
worker did not clear ROS startup delivery. INT-17 is OPEN / HOLD
pending a Director decision on the proposed route-scoped tolerance and
a full paired evidence retest. Full M11 remains open. M12 HIL is
deferred and M13 unauthorized. [T110 qualification](physics-sil/tide-t110/README.md)

## Traceability and gates

T25 is a governance assignment under Phase IV and M11. The canonical catalog has two M11 WBS rows, `MATH-23` (WP06/V10 uncertainty and discrepancy, `← MATH-22`) and `INT-17` (V11/V12 latency, throughput and failure telemetry, `← INT-16, ML-23`). Their catalog dispositions remain **PLANNED**. The current INT-17 decision remains **OPEN/HOLD**. The T01–T24 evidence above maps to existing work packages and tasks. T25 adds no WBS row or dependency. [M11 traceability](m11/REQUIREMENTS_TRACEABILITY.csv) · [WBS](14_WORK_BREAKDOWN_STRUCTURE.csv) · [Dependencies](17_TASK_DEPENDENCIES.csv)

The mandate restores the original M11 objective from the M01 baseline (`1a4e4e973`). The M11-R1 conditional decision remains in its scoped status record. The traceability check compared all 13 milestone objectives with that baseline, verified the WBS and dependency files byte for byte, and checked that the 147 unique relationships among 105 tasks form an acyclic graph. All 21 acceptance-condition rows and the frozen M11 verification and discrepancy records match their predecessor versions. [Mandate](RESEARCH_ROADMAP_MANDATE.md) · [Acceptance conditions](ACCEPTANCE_CONDITIONS_REGISTER.md)

The operational roadmap traces the downstream M12 and M13 gates, and ranks the next proposals under those dependencies. Its first priority uses the frozen M11-SIL-T05 design once independent scalar observation is available. [Dependency impact](18_RESEARCH_ROADMAP.md#roadmap-and-dependency-impact) · [Research priorities](18_RESEARCH_ROADMAP.md#research-priorities)
