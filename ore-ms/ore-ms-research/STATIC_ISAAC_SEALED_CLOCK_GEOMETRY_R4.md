# Static Isaac R4 sealed clock-to-geometry admission

```yaml
milestone: M11
phase: IV
iteration: R4
task_ids: [INT-17]
starting_commit: 3b49dde724841fe3c91ad53423f7d76f9a28060a
result: PASS
live_result: INCONCLUSIVE
```

30 November 2026 UTC. The offline admission path now reads the cadence worker's original sealed journals. The previous verifier required grouped JSON for ticks 10–30, which omitted warm-up evidence needed to identify a legitimate queued tick 9 callback at tick 10. The change supports M11 `INT-17` verification receipts. AC02 remains open. [Roadmap mandate](RESEARCH_ROADMAP_MANDATE.md) · [Task dependencies](17_TASK_DEPENDENCIES.csv) · [Acceptance conditions](ACCEPTANCE_CONDITIONS_REGISTER.md)

The existing verifier CLI accepts a manifest that pins `cadence-result.json`, the six worker journals and configuration files it seals, the receipt, raw geometry and TF files, and `endpoint-bindings.json`. Both the independently supplied manifest digest and the worker's journal hashes must match the raw files. The verifier joins native events, boundary snapshots, graph telemetry and raw ROS callback ranges for all 30 brackets, including duplicates. It derives accepted epochs itself and checks all 20 adjacent intervals and the exact two-second endpoint separation over ticks 10–30. The worker's result and claimed epoch list do not enter admission. The existing normalized bundle format remains readable. [Verifier](static-isaac-geometry-r4/clock_geometry_r4.py) · [Cadence worker](STATIC_ISAAC_CLOCK_CADENCE_R4.md)

For a sealed bundle, `endpoint-bindings.json` supplies the captured render settings and the `issue` and `target` records. Each record includes the experiment tick, native event sequence, host-monotonic receipt time of the matched writer pair, render product, prior reference, matched reference, and independently resolved native simulation time. The writer receipt must fall within the witnessed render bracket. The existing geometry checks compare the native references, depth and instance IDs, survey and pose, and exact-time TF. Each endpoint survey also records the native time at which the pose was sampled. The frozen receipt's clock artifact must name the sealed raw ROS journal. Its verification still determines admission and emits the same M08 issue-only binding. [Frozen receipt](STATIC_ISAAC_GEOMETRY_RECEIPT_R1.md) · [M08 adapter](OFFLINE_GEOMETRY_M08_ADAPTER_R1.md)

Eight synthetic integration tests exercise the production journal writer and receipt verifier. They cover valid admission, exact endpoints with an invalid intermediate cadence, an incomplete window, incorrect raw callback mapping, missing or inconsistent frame evidence, geometry or TF disagreements, and both hash layers. A valid target-only change alters the receipt hash while leaving the M08 issue binding and its hash identical. The 117 applicable CPU tests, frozen M05–M08 package and plan checks, and analytic adapter replay passed. [Machine-readable qualification](static-isaac-geometry-r4/sealed-clock-geometry-qualification.json)

Live admission still needs one acquisition that records the paired endpoint writer references, pose, TF and surveyed controls alongside the cadence journals from that same run. The clock-only worker supplies the clock side of this contract. Capture-side endpoint recording and an independent review of the original stage, frame, and shutdown evidence remain live prerequisites. [Synthetic bundle example](static-isaac-geometry-r4/test_sealed_clock_geometry.py)
