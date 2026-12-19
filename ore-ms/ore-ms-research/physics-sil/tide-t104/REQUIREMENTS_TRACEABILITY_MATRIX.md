# Requirements and acceptance reconciliation

[Requirement-level CSV](requirements.csv) gives each identifier, objective,
source evidence, verified scope, remaining limit and current disposition.
It carries M01 R01–R08, all M02–M09 issued requirement IDs, the 105 original
WBS tasks, M01 G0–G6, M11 V01–V13 and IS01–IS08, and AC01–AC21. M10–M13
task objectives use the original WBS IDs. Earlier task rows retain catalog
status and point to any explicit requirement-sheet cross-reference;
a catalog link is not an inferred task acceptance. The original
[mandate](../../RESEARCH_ROADMAP_MANDATE.md), [WBS](../../14_WORK_BREAKDOWN_STRUCTURE.csv),
[dependency graph](../../17_TASK_DEPENDENCIES.csv) and
[conditions register](../../ACCEPTANCE_CONDITIONS_REGISTER.md) govern.

| Milestone | Reconciled scope | Governing disposition and remaining boundary |
| --- | --- | --- |
| M01 | Audit, equations, paired deterministic baseline and reproducibility in recorded runtime. [Acceptance](../../M01_ACCEPTANCE_REPORT.md) | Conditional; external review, cross-runtime byte replay and physical fidelity remain open where claimed. |
| M02 | Visible spectral/illumination transfer and detector modeling under synthetic controls. [Requirements](../../m02/REQUIREMENTS_TRACEABILITY.csv) | Conditional; physical spectral response and approximation validity AC03/AC05. |
| M03 | LWIR emission/reflection, path terms and controlled detector behavior. [Requirements](../../m03/REQUIREMENTS_TRACEABILITY.csv) | Conditional; measured characterization M03-R08 and AC03–AC05 remain open. |
| M04 | First-hit binary geometry, transforms and sampled moving primitives. [Requirements](../../m04/REQUIREMENTS_TRACEABILITY.csv) | Conditional; real-rig registration and physical visibility AC06, optional complex geometry AC07. |
| M05 | Exact stochastic transitions, bounded field mapping, transport and replay. [Requirements](../../m05/REQUIREMENTS_TRACEABILITY.csv) | Conditional; empirical fit and faults remain untested under M05-R08, ambiguity AC10 and physical evolution AC11. |
| M06 | Synthetic paired observations, partitions and checks on selected paths. [Requirements](../../m06/REQUIREMENTS_TRACEABILITY.csv) | Conditional; external sequence parity and physical calibration/representativeness under AC02/AC15. |
| M07 | Range-constrained framewise effective burden. [Requirements](../../m07/REQUIREMENTS_TRACEABILITY.csv) | Conditional; joint unknown range/extinction, sequential scope and mismatch uncertainty remain AC10/AC17. |
| M08 | Frozen physics/persistence comparisons and proper scores within matched synthetic scope. [Requirements](../../m08/REQUIREMENTS_TRACEABILITY.csv) | Conditional; blind mismatch/robustness and physical calibration under AC19. |
| M09 | Synthetic learned/classical and physics-loss comparisons, with explicit failure cases. [Requirements](../../m09/REQUIREMENTS_TRACEABILITY.csv) | Conditional; unseen mechanisms and calibrated OOD abstention AC21 remain open. |
| M10 | Frozen current-evidence controlled fusion, measured CPU behavior and scoped optional consumer interface. [Acceptance](../../m10/experiment/ACCEPTANCE_REPORT.md) | Conditional on the original cohort; forecast-conditioned gain, false support, general alignment robustness and calibrated integration remain open. |
| M11 | Matched independent numerical checks, scoped synthetic challenges and source assessment. [Verification](../../m11/VERIFICATION_REPORT.md) · [Independent review](../../m11-review/README.md) | M11-R1 conditional, full M11 open. T104 B does not change R1 or R4. |
| M12 | Offline plan, metrology requirements and synthetic interface design. [Bench readiness](../../M12_BENCH_READINESS_R1.md) | No qualified candidate and physical execution deferred. PHY-28 can be considered separately from INT-17; MATH-24 and INT-18 retain that dependency. |
| M13 | Planned model integration, deployment review and artifact freeze. [Dependencies](../../17_TASK_DEPENDENCIES.csv) | Pending authorization and qualified upstream work. AC01 governs formal organizational assurance; AC08 governs bitwise portability claims. |

## M11 gate decisions carried forward

V01–V06, V10, V12 and V13 passed their original scope. V07 and V08
retain the submission's conditional scope and the independent review's
matched-check passes. Broad coupled-simulator, shift and replay claims
remain open. V09 aggregate transfer and V11 complete independent replay
and compute qualification remain inconclusive. IS01 is scoped numerical
evidence. IS02 records the R4 exact-cadence failure and the unexecuted
sealed receipt. IS03/IS04 passed source provenance and claim limits.
IS05/IS06 retain incomplete independent replay and capacity evidence.
IS07 has a frozen plan with the full fixture comparison outstanding.
IS08 passed for the bounded authorized R4 execution and restoration.
[Director's reconciliation](../../18_RESEARCH_ROADMAP.md#acceptance-reconciliation)

MATH-23 retains scoped uncertainty and discrepancy accounting while its
WBS status remains planned. INT-17 stays **OPEN / HOLD**. The R4 writer
and restoration passes coexist with cadence **FAIL** and sealed geometry
**NOT EXECUTED**. AC13, AC14, AC16, AC18 and AC20 close only their
documented progression decisions. AC07, AC09 and AC12 are optional
extension conditions. Remaining independent, physical and scope-dependent
conditions keep their original targets. [Acceptance conditions](../../ACCEPTANCE_CONDITIONS_REGISTER.md)
