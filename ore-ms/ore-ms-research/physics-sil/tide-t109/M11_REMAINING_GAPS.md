# Remaining M11 requirements and roadmap dependencies

Use the [T104 matrix](../tide-t104/REQUIREMENTS_TRACEABILITY_MATRIX.md)
for the original M01–M13 reconciliation and [requirement deltas](requirements.csv)
for the affected rows. M01–M09 retain their scoped conditional decisions,
M10 its controlled synthetic scope, M11-R1 its conditional acceptance,
M12 its deferred readiness status and M13 its pending authorization.
The new evidence is recorded simulator geometry and bounded offline RGB-D
and route-index work. It adds no qualifying downstream physical evidence.

The gap classes are **A** existing mathematical or numerical evidence,
**B** independent simulation evidence, **C** physical measurements,
**D** integrated system execution and **E** a limit of the supported claim.
These labels identify the kind of evidence required for a stronger claim
and create no new execution obligation.

| Area | Exact outstanding requirement or claim limit | Class and disposition |
| --- | --- | --- |
| Scientific transfer | V07 remains conditional for coupled sequences; V08 for wider estimation and forecast transfer; V09 aggregate fusion transfer remains inconclusive. AC10 retains joint range/extinction and latent-identification limits. AC17, AC19 and AC21 retain mismatch coverage, forecast calibration and learned-robustness gaps. | B/C/E. The T106–T108 negative results delimit claims, rather than turning positive forecasting benefit into a new engineering acceptance requirement. |
| Simulator qualification | AC02 and IS01 require qualified independent simulator agreement with explicit discrepancy and approximation scope. IS05/06 still need complete independent pinned replay and representative capacity data. IS07 retains the unexecuted full fixture comparison. | B/D. One usable kinematic observation sequence supplies stronger geometry evidence and leaves the broader qualification open. |
| Timing and integration | V11 remains inconclusive for complete independent replay and compute. R4 IS02 preserves native writer and restoration passes, exact cadence FAIL, sealed geometry NOT EXECUTED, and INT-17 OPEN / HOLD. | D. T105's queried kinematic timeline, T106 CPU graph and T107 offline route provide no native end-to-end timing or throughput closure. |
| Evidence availability and independence | The frozen M11 decision CSV was deliberately omitted, so V09's row-level interval recomputation remains unavailable in the retained packet. Original scope, reference summaries and hashes remain auditable. AC01 organizational sign-off and AC08 cross-runtime byte portability remain open in their named scopes. | A/B/E. Existing hashes and the T108 analytical diagnosis resolve scoped numerical questions. Availability of those results leaves the omitted table and independent assurance outstanding. |
| Physical dependencies | AC03/04/06/11/15 cover detector response, atmosphere/materials, geometry/exposure registration, dynamics and representativeness. AC05 requires validity evidence wherever physical regime accuracy is claimed. The M12 readiness review has no qualified candidate. | C. Preserve the original targets. Physical obligations at M12 are distinct from the scoped M11-R1 submission. |

## Sequencing

The dependency registry has no cycle or direct INT-17 edge into PHY-28.
PHY-28 requires PHY-18 and PHY-27 and is still subject to bench
readiness and separate authorization. The sequencing tension arises if
all M12 physical preparation is treated as dependent on the held
INT-17 route. The original graph permits scoped offline PHY-28
candidate review, while **MATH-24 and INT-18** still depend on INT-17.
M13 inherits those dependencies through MATH-25 and INT-19 and needs
its own authorization and assurance. T109 applies the existing graph
and recommends no gate revision. The Director alone can authorize a
change in task sequence or scoped execution.
[Dependency graph](../../17_TASK_DEPENDENCIES.csv) · [R4 and downstream closure](../../18_RESEARCH_ROADMAP.md#int-17-closure-by-downstream-use)
