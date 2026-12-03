# Research roadmap mandate

- **Experiment** ORE-MS-EXP-PER-001
- **Project** ore-ms-research
- **Research** Predictive Multispectral Perception in Stochastic Degrading Environments
- **Project Director and Chief Systems Architect** ChatGPT
- **Software development and IV&V** Codex

Amendment A1 governs execution order, milestone authorization, and reporting. The original research specification remains the scientific authority. Future handoffs, implementation plans, milestone reports and acceptance records must reference this mandate.

This mandate governs scientific objectives, authorization, acceptance and change control. The operational roadmap records the scientific execution sequence, research priorities, dependencies and current decisions under this mandate. The M11 status addendum records detailed evidence, limitations and open scientific findings. [Operational roadmap](18_RESEARCH_ROADMAP.md) · [Identifier and traceability guide](18_RESEARCH_ROADMAP.md#task-identifier-vocabulary-and-traceability-guide) · [M11 scientific status](M11_SCIENTIFIC_STATUS.md)

### 2. Required milestones and phases

| Milestone | Title | Primary objective |
|---|---|---|
| M01 | Existing Capability Audit and Deterministic Physics Baseline | Audit existing software, establish mathematical foundations, and implement verified RGB/LWIR baseline models. |
| M02 | RGB Environmental Degradation Modeling | Model visible-light attenuation, scattering, illumination changes, noise, and RGB image degradation. |
| M03 | Thermal Radiative Transfer Modeling | Model LWIR radiation, emissivity, atmospheric transmission, thermal contrast, and sensor response. |
| M04 | Geometric and Dynamic Occlusion | Model static and moving obstacles, visibility masks, partial occlusion, and line-of-sight obstruction. |
| M05 | Stochastic Environmental Evolution | Model randomly evolving fog, dust, smoke, rain, temperature, and environmental disturbances using stochastic processes. |
| M06 | Combined Multispectral Simulation | Integrate RGB, thermal, occlusion, and environmental degradation into a unified simulation framework. |
| M07 | Environmental State Estimation | Estimate hidden environmental variables and degradation parameters from sensor observations. |
| M08 | Classical Probabilistic Prediction | Predict future environmental conditions and sensor degradation using Bayesian and statistical methods. |
| M09 | Physics-Informed Machine Learning | Develop learning models that combine physical equations with data-driven prediction. |
| M10 | Adaptive Multispectral Sensor Fusion | Dynamically combine RGB and thermal observations based on predicted sensor reliability and uncertainty. |
| M11 | Independent Simulator Verification | Verify mathematical correctness, physical accuracy, numerical stability, and reproducibility through independent simulation comparisons. |
| M12 | Physical Sensor Verification | Validate simulation predictions against controlled experiments using physical RGB and thermal sensors. |
| M13 | ORE-MS Predictive World-Model Integration | Integrate environmental observability, sensor-quality prediction, and uncertainty-aware reasoning into the ORE-MS predictive world model. |

### 3. Research execution phases

**Phase I — Deterministic Physics (M01–M04)**

Establish deterministic physics for RGB and LWIR transport and response, environmental degradation, scene geometry and static and dynamic occlusion. State the physical assumptions, units, numerical error and validity limits for each model.

**Phase II — Stochastic Environmental Simulation (M05–M06)**

Model temporal and spatial environmental variability, correlated disturbances, and their effects on paired multispectral observations. Verify transitions, correlation structure and uncertainty. Phase II is conditionally complete under M07-R1 (2026-11-25). Independent simulator and physical validation have their own evidence gates.

**Phase III — Predictive Intelligence (M07–M10)**

Estimate latent environmental state, forecast degradation and sensor reliability, develop physics-informed learning, and evaluate uncertainty-aware adaptive fusion. Judge forecasts by predictive accuracy, calibration and availability. Demonstrating a downstream decision benefit also requires a verified causal input to the consumer and a controlled comparison on a decision endpoint. Phase III is conditionally accepted under the M11-R1 prerequisites.

**Phase IV — Verification and Physical Validation (M11–M12)**

Test frozen predictions against qualified independent simulator observations, external benchmarks and real RGB/LWIR datasets within their reference limits. Use controlled, calibrated physical sensor measurements for M12 claims. Record synthetic numerical agreement, native simulator verification, external dataset validation and controlled physical validation separately. AC01 governs claims of organizationally independent assurance.

**Phase V — World-Model Integration (M13)**

Integrate qualified environmental prediction, multispectral observability and uncertainty-aware perception into the predictive world-model architecture under M13's authorization and upstream evidence gates.

### 4. Work breakdown and traceability

The program retains 25 mathematics, 30 physics, 30 machine learning and 20 systems integration tasks. The [105-task catalog](14_WORK_BREAKDOWN_STRUCTURE.csv) links each task to a scientific objective, milestone, status, verification method and evidence. The [dependency table](17_TASK_DEPENDENCIES.csv) retains all 147 predecessor relationships. M01 planning tasks retain their planning scope. Future implementation requires explicit approval for the relevant milestone.

### 5. Milestone authorization policy

**Current execution authorization. Additional scientific execution requires separate Project Director authorization.**

The M11-R1 directive, received 2026-11-26, records M01–M10 as accepted with conditions. M11-R1 now has a scoped conditional acceptance. The separately authorized R4 pilot is closed under Option A. The 2026-12-01 M12 directive authorizes offline readiness and experimental design review. M12 implementation and physical execution, M13, Option B, Option C, and additional live execution require separate authorization. [M12 readiness review](M12_BENCH_READINESS_R1.md)

Codex shall not begin implementation of a subsequent milestone without explicit authorization from the Project Director.

For every milestone, the required progression is:

1. Define requirements and scientific acceptance criteria.
2. Implement the authorized scope.
3. Execute numerical or physical experiments as appropriate.
4. Measure results against defined references and baselines.
5. Perform documented verification and validation.
6. Submit an acceptance package.
7. Await Project Director authorization before proceeding.

A milestone is not complete merely because code executes or automated tests pass.

### 6. Mandatory anti-drift rules

Codex shall:

- Follow the original scientific objectives and the approved milestone sequence.
- Avoid substituting existing AirStack research priorities for this experiment's objectives.
- Avoid introducing unrelated capabilities, algorithms, datasets, or integration requirements.
- Establish deterministic physics before stochastic environmental models.
- Establish classical statistical and probabilistic baselines before machine learning.
- Preserve the distinction between physical ground truth, sensor observations, estimated states, and predicted future sensor quality.
- Prefer mature scientific software where technically justified.
- Maintain explicit physical units, assumptions, validity domains, numerical tolerances, and uncertainty.
- Preserve reproducible experimental evidence and negative results.
- Clearly distinguish implemented, verified, planned, and experimentally unvalidated capabilities.
- Escalate proposed scope changes before implementation.

The governing research principles are:

**Approximate the solution, not the problem.**

**Execute → Measure → Verify → Improve → Scale.**

Every future experiment must record its scientific hypothesis, independent evidence source, frozen prediction, acceptance criterion and the decision that a pass, failure or blocked result would change. The decision identifies one bounded experiment and its authorization gate. A readiness check or successful execution supports only the scope it measures. [Current research priorities](18_RESEARCH_ROADMAP.md#research-priorities)

### 7. Milestone status register

| Milestone | Authorization | Execution status | Requirements | Deliverables | Verification | Open issues | Acceptance decision |
|---|---|---|---|---|---|---|---|
| M01 | Authorized | Accepted | [R01–R08](02_SYSTEM_REQUIREMENTS.md) | [M01 evidence and mapping](M01_ACCEPTANCE_REPORT.md) | [G0–G6](24_ACCEPTANCE_GATES.md) | External review and physical validation pending | Conditionally accepted under M03-R1, recorded 2026-11-25 |
| M02 | Authorized | Accepted | [M02 requirements](m02/REQUIREMENTS_TRACEABILITY.csv) | [RGB degradation model and evidence](m02/ACCEPTANCE_REPORT.md) | [V01–V06 passed](m02/VERIFICATION_REPORT.md) | Physical spectral response and multiple-scattering validity remain open | Conditionally accepted under M03-R1, recorded 2026-11-25 |
| M03 | Authorized | Accepted | [M03 requirements](m03/REQUIREMENTS_TRACEABILITY.csv) | [Thermal model and evidence](m03/ACCEPTANCE_REPORT.md) | [V01–V07 passed](m03/VERIFICATION_REPORT.md) | Physical response, atmospheric coefficients and external review open | Conditionally accepted under M04-R1, recorded 2026-11-25 |
| M04 | Authorized | Accepted | [M04 requirements](m04/REQUIREMENTS_TRACEABILITY.csv) | [Geometry and visibility evidence](m04/ACCEPTANCE_REPORT.md) | [V01–V08 passed](m04/VERIFICATION_REPORT.md) | Physical camera and complex geometry validation pending | Conditionally accepted under M05-R1, recorded 2026-11-25 |
| M05 | Authorized | Accepted | [M05 requirements](m05/REQUIREMENTS_TRACEABILITY.csv) | [Stochastic evolution evidence](m05/ACCEPTANCE_REPORT.md) | [V01–V09 passed](m05/VERIFICATION_REPORT.md) | [Classified acceptance conditions](ACCEPTANCE_CONDITIONS_REGISTER.md) | Conditionally accepted under M06-R1, recorded 2026-11-25 |
| M06 | Authorized | Accepted | [M06 requirements](m06/REQUIREMENTS_TRACEABILITY.csv) | [Paired dataset and simulation evidence](m06/ACCEPTANCE_REPORT.md) | [V01–V10 passed](m06/VERIFICATION_REPORT.md) | [Classified acceptance conditions](ACCEPTANCE_CONDITIONS_REGISTER.md) | Conditionally accepted under M07-R1, recorded 2026-11-25 |
| M07 | Authorized | Accepted | [M07 requirements](m07/REQUIREMENTS_TRACEABILITY.csv) | [Conditional estimation evidence](m07/ACCEPTANCE_REPORT.md) | [V01–V07 and V09–V10 passed, V08 not tested](m07/VERIFICATION_REPORT.md) | AC10 open for unconstrained nuisance identification | Conditionally accepted under M08-R1, recorded 2026-11-25 |
| M08 | Authorized | Accepted | [M08 requirements](m08/REQUIREMENTS_TRACEABILITY.csv) | [Classical forecast evidence](m08/ACCEPTANCE_REPORT.md) | [V01–V10 passed](m08/VERIFICATION_REPORT.md) | [Classified acceptance conditions](ACCEPTANCE_CONDITIONS_REGISTER.md) | Conditionally accepted under M09-R1, recorded 2026-11-25 |
| M09 | Authorized | Accepted with conditions | [M09 requirements](m09/REQUIREMENTS_TRACEABILITY.csv) | [Learning comparison evidence](m09/ACCEPTANCE_REPORT.md) | [V01–V10 passed](m09/VERIFICATION_REPORT.md) | [Classified acceptance conditions](ACCEPTANCE_CONDITIONS_REGISTER.md) | Conditional acceptance recorded by M11-R1 prerequisite |
| M10 | Authorized (R1 only) | Accepted with conditions | [Controlled synthetic fusion protocol](m10/experiment/PROTOCOL.md) | [Held-out adaptive comparison](m10/experiment/RESULTS.md) | [M10-R1 verification](m10/experiment/VERIFICATION_REPORT.md) | [Acceptance recommended with conditions](m10/experiment/ACCEPTANCE_REPORT.md) | Conditional acceptance recorded by M11-R1 prerequisite |
| M11 | R1, R4 and bounded T01–T24 work ran under separate scopes. T25 and T25A are offline governance. Further scientific execution requires separate authorization. | R1 accepted with conditions within its scoped numerical and source assessment. [Current execution dispositions](18_RESEARCH_ROADMAP.md#m11-phase-iv-r4-int-17-decision-for-the-program-director) | [M11 plan](m11/VERIFICATION_PLAN.md) | [Frozen submission](m11/ACCEPTANCE_REPORT.md) | [V01–V13 results](m11/VERIFICATION_REPORT.md) · [Independent review](m11-review/README.md) | [Scientific status and open findings](M11_SCIENTIFIC_STATUS.md) | Director conditionally accepted M11-R1 on 2026-12-01. R4 Option A remains approved. |
| M12 | Offline readiness and design review only | Physical execution pending | [Physical sensor verification](14_WORK_BREAKDOWN_STRUCTURE.csv) | Calibrated sensor recordings and transfer report | [Proposed controlled exposures and scoring](M12_STATIONARY_FORECAST_PROTOCOL.md) | [Bench, metrology and task-specific predecessor gaps](M12_BENCH_READINESS_R1.md) | Pending |
| M13 | Pending | Not Started | Predictive world-model integration | World-model interface and qualification packet | Planned: End-to-end trace and deployment checks | Interface and qualified evidence readiness | Pending authorization |

### 8. Mandatory pre-task alignment check

Before starting any future implementation task, Codex must confirm:

1. Which milestone authorizes the work?
2. Which original research requirement does it satisfy?
3. Which of the 105 tasks does it address?
4. What measurable scientific result is expected?
5. What verification method will establish correctness?
6. Does the work introduce any unapproved scope?

If authorization or traceability is missing, Codex must stop and request clarification.

### 9. Change control

This mandate governs changes to the operational roadmap and to the research program.

Codex may update factual progress, artifact references, verification status, and unresolved issues.

Codex may not independently alter milestone objectives, scientific requirements, task scope, milestone ordering, or acceptance criteria.

Any proposed change must include:

- Proposed modification.
- Scientific or engineering justification.
- Affected milestones and tasks.
- Impact on dependencies, experiments, and verification.
- Project Director approval status.

Until approved, the original roadmap remains in force.

### 10. Acceptance conditions governance

**ACCEPT WITH CONDITIONS** means the authorized milestone passed its acceptance criteria and any outstanding conditions are classified and tracked. The [Acceptance Conditions Register](ACCEPTANCE_CONDITIONS_REGISTER.md) records classification, originating milestone, responsible owner, target milestone or gate, closure evidence and progression impact for each item.

- **Required acceptance obligation** applies before the named scientific claim, integration gate or milestone acceptance.
- **Deferred validation** is required verification assigned to an explicit later milestone. M11 covers independent simulator verification and M12 covers physical sensor verification.
- **Optional future extension** is outside accepted scope and applies only if separately authorized or needed for a later claim.

Organizationally independent assurance has its own review gate. Procedural separation within Codex is numerical verification evidence, with organizational independence still open. This amendment preserves all historical reports, numerical results, protocols and manifests.
