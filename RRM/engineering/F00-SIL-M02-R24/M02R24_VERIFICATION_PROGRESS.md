# M02-R24 actual verification progress

Baseline03cce6061d45dd622250f7a229b3b6325b277efd; target airstack-live-replan-ore-proj-one-gpu-5/workspace. R24 PD decision adopts risk-based preflight and removes comprehensive image equivalence as an entry prerequisite for these passive claims.

## Lightweight preflight

Authenticated OSMO query at2026-11-29T18:20:49.902173–18:20:51.530925UTC reports RUNNING; pod731047909eaa4a4c-9518aac32121470f matches this remote shell. Fresh scoped process/container metadata verifies running/unpaused robot94640be7feed... and Isaac0520ce17bc8e..., domain1/robot_1/Jazzy, native72465/MAVROS72464, Pegasus single-PX4 launcher40102 and px4_sitl_default71963 instance1. FCU udp://:14541@172.31.0.200:14581 remains the selected internal simulated chain. Simulation-only designation is scoped to that identified chain; privileged-container universal physical/network exclusion is not asserted. No physical device or external FC target was selected.

All seven pinned R20 source hashes match. Native process maps the guard library whose installed SHA2565173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b matches the historical fingerprint. This is file/mapping integrity, not a loaded-page or complete source-build attestation. Robot image d3580be... differs from77e4cfc...; R23 records its creation/tags/layers. Same Isaac image dfe91c2e... remains. No observed difference affects the scoped read-only sampler/known interfaces/guard fingerprint. Image/dependency equivalence remains unverified and cannot support frozen configuration qualification. Under the express R24 decision this does not block current-status observations. preflight.json records PASS_FOR_BOUNDED_READ_ONLY_DIAGNOSTICS.

## Actual bounded evidence

Unchanged validated R20 targeted discovery and prepared safety sampler executed once each against the newly bound robot container; no odometry sample, control client, parameter request or operational change. Metadata-only corrected identity inspection also cleanupPASS. Each owned-child deadline10s, outer transport16s; safety sampler cooperative8s/4096callbacks/32status entries/4096bytes per record/49152serialized bytes, supervisor64KiBstdout/16KiBstderr. Existing critical predicates unchanged; no motion-dependent measurement admitted. Stop reasons empty; all diagnostic children reaped/proc/group absent, cleanupPASS, no overflow/signals/retry. Resource/timestamp/exit/source identities retained in raw request/command/supervisor records.

Safety elapsed8.014370618853718s (cooperative polling, not an exact8.000s interval),196callbacks over8channels,16first/latest records retained. Every callback was safety checked; this is bounded sampled retention, not lossless recording. OBSERVATIONS.csv contains raw first/latest payloads/counts/receipt times; raw stdout also retains source headers, middleware/steady/wall times and optional metadata. Callback publisher GID remains unavailable; graph endpoint GIDs do not prove per-message source binding.

| Channel | Count | First/latest |
|---|---:|---|
| MAVROS State |5|connected=true, armed=false, AUTO.LOITER |
| MAVROS ExtendedState |29|landed_state1 ON_GROUND |
| actuation_ready |31|true / true |
| actuation_status |31|READY / READY |
| monitor state_estimate_timed_out |25|false / false |
| monitor state_health_reason |25|healthy / healthy |
| monitor pause_escalation_required |25|false / false |
| monitor pause_intervention_status |25|active=false; raw local intervention history retained |

Received disarmed/ON_GROUND reports are not independent physics/contact truth. No unsafe callback stop occurred; this is not a whole-vehicle safety proof. Monitor-local accepted pause history is not a new commanded transaction or independent physical-stop demonstration. No continuous disarmed-time integral, calibrated latency or statistical confidence is inferred.

## Task-status availability

All5 exact action status topics have1observed publisher of action_msgs/msg/GoalStatusArray. Takeoff/land owner metadata is takeoff_landing_task under /robot_1/takeoff_landing_planner; fixed trajectory owner fixed_trajectory_task under /robot_1/trajectory_controller; navigate metadata disparity_expander_node under /robot_1/droan; exploration random_walk_node under /robot_1. Preserve these raw identities rather than guessing from executable names. TASK_ENDPOINTS.csv retains GIDs/types/namespaces. All5yielded0callbacks in this8.014s sample. Therefore endpoint absence is not the observed explanation in this snapshot; publishers were present but no status reached this sampler. Inactivity, event-driven publication, QoS/discovery timing or insufficient duration remain alternatives; no active task or exclusive authority verdict follows. Smallest next read-only test is exact installed action-server status publication/QoS inspection and matching transient-local status subscription with unchanged safety predicates and bounds, qualified offline before use; no goal or control request is needed.

## Startup correlation and original requirements

Current READY is materially different from historical R20 false/STARTUP_DEADLINE. The authenticated new workflow/container/native process identifies a separate deployment episode. This is not evidence the old terminal latch recovered, nor proof the M04A startup proposal was deployed. No construction/dependency-ready/typed-transaction/startup transition interval was measured. Historical M03 root-cause chronology remains valid within its original episodes. Native10s deadline is an implementation setting, not an invented original acceptance criterion.

The29-row assessment preserves every R23 field and original acceptance criterion, appending per-row evidence and gaps. MAP-016 gains current readiness/healthy monitor subclaims but lacks original watchdog/stop stimulus and response scoring. MAP-022 gains reported monitor status but not the original independent disarmed-time/monitor evaluation. MAP-023 gains scoped source/runtime fingerprints, with image/source-build/frozen equivalence limitations explicit. AUT17/AUT16 rows gain current grounded/disarmed context, no commanded task/performance result. REC-01/zero-loss, boundary/fault/trial/physical rows retain their specific missing evidence. No original acceptance criterion is satisfied or contradicted by this passive sample alone:0PASS/0FAIL/28blocked-not-tested/1exclusion. M01-SF01 remains OPEN; READY does not address ignored DISARM result handling.

Independent stationarity/truth remains UNVERIFIED. Empty ISAAC_SIM_TRUTH_DIR on the selected process persists; this observation does not exclude every other output. R20 bounded recorder proposal remains unimplemented; separate approval required for activation/startup/configuration delta. No relaxation of motion stop or claim of stationarity is made.

## Reusable procedure and next test

SUCCESSOR_EVIDENCE_ACCEPTANCE.md now incorporates LIGHTWEIGHT_WORKFLOW_PREFLIGHT.md. Future image identifiers are recorded and investigated only for impacts on diagnostic safety, relevant interfaces or specific claim validity; comprehensive image equivalence is reserved for claims that require it. Next bounded task-status/QoS investigation can proceed under standing read-only authority. Independent truth requires its separate operational decision. No flight, restart or operational modification is requested to explain current READY.
