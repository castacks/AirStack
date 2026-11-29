# M02-R23 target reacquisition and compatibility assessment

Starting baseline 3ab6dc33391b9854273c6ca8094de6f8768393e5, ore_proj. Authenticated mounted OSMO CLI/config used; no credentials copied. Raw API and bounded metadata records are under RRM/evidence/F00-SIL-M02-R23.

## Inventory and authenticated target

At 2026-11-29 18:14:57–18:15:53 UTC, current-user pool airstack inventory returned the newest 100 workflows. That historical page is not an exhaustive all-user inventory. A separate RUNNING/PENDING/WAITING query returned exactly one workflow, airstack-live-replan-ore-proj-one-gpu-5, RUNNING. R22's -4 remains historical FAILED_CANCELED. WORKFLOW_INVENTORY.csv contains the 100-row page; active-inventory.stdout.txt preserves the active filter result. No workflow was created, resumed or restarted.

Candidate query verifies UUID 731047909eaa4a4c97f9d98b432c4248, workspace task retry 0 RUNNING, task UUID 9518aac32121470fafc278f26b5ac1fa, pod 731047909eaa4a4c-9518aac32121470f, pool airstack/backend default. API start_time 2026-11-29T16:53:16.843984 has no timezone suffix. This shell's hostname matches the authenticated pod name. Therefore container/process metadata collected here is associated with the queried remote workspace, rather than an assumed unrelated local daemon.

## Compatibility comparison

| Item | Candidate observation | Assessment against R19/R20 |
|---|---|---|
| Workspace checkout | ore_proj, 3ab6dc33391b9854273c6ca8094de6f8768393e5 | Authorized documentation successor; seven pinned observer/simulator file hashes exactly match R20 |
| Robot | 94640be7feed29a3ada874b675317b58ff8b621fe8bd37f937502773a00080de, running/unpaused/not restarting | New container and startup episode |
| Robot image | sha256:d3580be0c6e27fbf0933ed41ac6ccf079074de842c3b834fa881b7822c5b544f | Differs from 77e4cfc...; compatibility unresolved |
| Robot image provenance | Created 2026-11-29T17:10:56.608638364Z; same v0.20.8/cache tags, no RepoDigests | Tags do not prove equivalence; current layers retained; old image absent, old layer list unavailable in retained identity record |
| MAVROS/native | PIDs 72464/72465, Jazzy/domain1/robot_1, use_sim_time | Expected namespace and environment match |
| MAVROS FCU | udp://:14541@172.31.0.200:14581; target system2/component1/v2.0 | Matches recorded interface configuration |
| Guard library | installed libmavros_interface.so 41,140,792 bytes, SHA256 5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b | Matches retained M02 identity fingerprint; file read through native process root, not complete loaded-page/source-build attestation |
| Isaac | 0520ce17bc8e2f1a6734dcf189e5c2c98d45666b62780ba97f13a2a91ffda574; image dfe91c2e... | Image matches R19/R20; new container |
| Simulator/PX4 | Isaac PID40102, example_one_px4_pegasus_launch_script.py; PX4 PID71963, px4_sitl_default, instance1 | Selected single-Pegasus/PX4 SITL launch path matches; not full firmware/configuration attestation |
| Truth | ISAAC_SIM_TRUTH_DIR empty on simulator/PX4 process | Existing opt-in recorder remains uninitialized by this source path; not proof all possible independent output is absent |

Robot StartedAt is 2026-11-29T17:11:23.38005346Z; Isaac StartedAt is 17:11:11.33723338Z. Current process stat/argv/environment are retained. These identify a new deployment relative to R20; they do not reconstruct a native guard transition or current readiness state.

The first metadata child failed PARAM_BOUND on an 8,837-byte installed px4_config.yaml, child1, cleanup PASS. No telemetry or safety predicate ran. Failure is retained verbatim. A separately scoped metadata correction retained the oversized file's path/size and explicit CONTENT_NOT_RETAINED_BOUND, without increasing its 8 KiB content allowance. The corrected metadata child returned0/cleanupPASS, no signals/overflow; both request sources, raw stderr and supervisor records remain. This is a tool inspection failure and correction, not a bypass of MOTION_UNRESOLVED or a SUT safety stop. A prior commentary mentioned hashing the oversized file; its actual retained observation is size only, and no hash is claimed for that parameter file.

## Disposition and remaining deployment dependency

Candidate identity is authenticated and basic compatibility is supported. Full F00 replacement compatibility is NOT ESTABLISHED because the robot image was rebuilt, the previous image is unavailable locally, the retained historical image metadata lacks layers, and dependency/configuration equivalence is not proven. The matching guard library and checked-out files narrow the gap but do not prove the installed ROS/MAVROS/RMW/plugin/configuration set is equivalent. Under Task 2, no verification telemetry was collected from this unqualified candidate. No new publisher presence, task silence, armed/landed state, readiness or monitor status is asserted.

Smallest next executable work is a read-only provenance comparison of current robot image build inputs/package versions and effective relevant installed files against retained historical fingerprints or the previous image manifest/build record, then classify the observed delta for this bounded observation scope. An old image pull is not required merely to proceed with available records; no image pull or package installation occurred here. If equivalence cannot be established, an explicitly designated new prospective configuration with documented changes is needed. This is the precise configuration dependency, not absence of remote access or a requirement for independent stationarity before metadata inspection. No approval is requested for routine read-only comparison.

Current startup/readiness remains unmeasured. The new workflow/container/process identities preclude carrying R20's latch forward as an observed current state; a later STARTUP_DEADLINE, if observed, belongs to this separately identified episode unless finer process continuity proves otherwise. Historical M03 timing/latch evidence and M01-SF01 remain unchanged. A configured 10-second guard setting is not an original acceptance criterion.

All 29 mappings retain original fields/criteria. Appended R23 fields distinguish candidate configuration metadata from functional acceptance. No acceptance stimulus or required performance interval was acquired: 0 PASS / 0 FAIL / 28 blocked-not-tested / 1 exclusion. MAP-023 gains scoped configuration comparison evidence but lacks full configuration/source equivalence; no original requirement verdict changes. R20 safety/task observations remain historical.

Independent truth remains unverified. R20's unimplemented bounded PhysicalTruthCapture proposal remains applicable as a proposal; this new run also has empty initialization-time truth environment. Do not activate recording or change simulator startup without separate PD authorization. No diagnostic can infer stationarity or contact from empty environment or estimator coordinates.

## Validation

Validated authenticated candidate/pod association, seven exact R20 source hashes, all 29 inherited row dictionaries, all original tracked files except PROJECT_STATUS unchanged, raw API SHA256, and diagnostic cleanup PASS for both metadata children. No runtime safety sampler or new software was introduced; no new offline test-suite PASS is claimed. No flight/control, operational modification, restart or push.
