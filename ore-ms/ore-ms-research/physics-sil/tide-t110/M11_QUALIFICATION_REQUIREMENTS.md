# M11 qualification requirements and dispositions

The [machine-readable matrix](requirements.csv) records criterion, method,
result and evidence for each outstanding item. Original acceptance
thresholds are retained. T110 applies the frozen R1 and R4 scopes
identified in [T104](../tide-t104/REQUIREMENTS_TRACEABILITY_MATRIX.md)
and [T109](../tide-t109/M11_REMAINING_GAPS.md).

| Requirement | Frozen criterion and prior result | T110 method and result | Disposition |
| --- | --- | --- | --- |
| AC02 / IS01 | Qualified independent simulator agreement; matched subsets only previously. | Native WP03 analytical check passed; independent whole-simulator comparison remains missing. | INCONCLUSIVE |
| AC05 | Bound physical model validity against qualified reference by claimed regime. | Reviewed shared model and clean native geometry scope. Qualified angular/spectral physical evidence absent. | BLOCKED BY EXTERNAL INPUT |
| V07 | Matched path errors ≤max(.005, .003×reference); full sequence scope conditional. | All frozen matched records reproduce exactly. Whole-sequence physical/external parity remains open. | INCONCLUSIVE for full scope |
| V08 | Matched posterior endpoints and mean within .015; covariance tolerance 1e−11; wider transfer conditional. | All frozen matched and stress-test outputs exactly replayed. Wrong-air/future-only findings remain. | INCONCLUSIVE for wider transfer |
| V09 | Frozen 48-scene paired challenge and its interval. Aggregate gain previously inconclusive. | Recovered frozen decision table. Gain −0.57 pp [−3.08,+1.62]. | INCONCLUSIVE |
| V11 science replay | Exact 11 science-table digests; independent review had ten retained files. | Fresh pinned replay 11/11 exact. | PASS |
| V11 live compute / IS06 | Measured runtime latency, throughput and failure telemetry with scoped load and provenance. No new numeric threshold. | CPU timing and bounded renderer wall time measured, with current startup failure logged. Representative end-to-end workload and overhead remain unqualified. | INCONCLUSIVE |
| IS02 / INT-17 native timing | Nine warm-ups, 21 epochs at exactly 100,000,000 ns, exactly 2,000,000,000 ns from tick 10 to 30, one native witnessed step with exact paired stamps. Historical 100,000,001 ns fail. | Historical cause verified with direct native traces and preserved wire packets. Fresh ROS startup stopped before measurement. | FAIL on exact cadence; fresh delivery INCONCLUSIVE |
| IS05 | Independent image/stage-pinned native replay and configuration/provenance. | Geometry and kinematic labels matched on T105. RGB bytes, writer references and exported stage did not all match. | INCONCLUSIVE for full native replay |
| IS07 | Exact non-boundary IDs, ≤1 mm ray error, ≤0.1 px projections, exact paired stamps and two independent pinned captures. | Three cases passed IDs and range. Remaining projection/pose, complete independent repeats and sealed stamp binding unqualified. | PASS geometry subset; INCONCLUSIVE full fixture |
| IS08 | Authorized bounded execution with operational restoration. Prior R4 bounded PASS. | Existing-container processes completed bounded checks with operational identity preserved. | PASS for T110 bounded execution |

Sources: [R1 plan](../../m11/VERIFICATION_PLAN.md),
[R1 gate verdicts](../../m11/VERIFICATION_REPORT.md),
[Isaac criteria](../../isaac-readiness/ISAAC_ENTRY_CRITERIA.md),
[WP03 fixture](../../isaac-readiness/GEOMETRY_FIXTURE_PROTOCOL.md),
[R4 cadence](../../STATIC_ISAAC_CLOCK_CADENCE_R4.md) and
[T110 results](results.json).
