# M02-R18 targeted discovery and SIL progress

2026-11-29 UTC; ore_proj; parent5b88a76e3009a28fe22e5224c1373cc41086c98b.

**Outcome: targeted discovery implemented and offline validated; one live attempt stopped on a diagnostic GID-contract defect. No complete current endpoint inventory or telemetry capture.** Final correction is offline-tested but has not been run live. Original requirement verdicts remain0 verified/0 failed/28 NOT TESTED with blocked execution overlay/1 historical exclusion. No partial metadata result is promoted to acceptance.

## Implementation and scope

RRM/scripts/f00_targeted_discovery.py queries only20 exact observer/configured channels and the two known original service-owner nodes. bindings.json records names/types/namespaces and their provenance: unchanged observer.TOPICS/SERVICES plus approved R13 sensor/TF bindings. No guessed truth topics or new operational publisher. Topic cap256 is preserved; per-topic8 endpoints/total64,2 service owners/32services per owner/4types per service, bounded255-character identities, GID maximum24bytes, result49,152bytes and parent64KiB stdout/16KiB stderr. Service queries return metadata only: no client creation, parameter transaction or control-service request. Missing nodes preserve exact query/identity/typed exception; generic DDS/type errors remain hard failures. Missing topics/services explicitly mean not observed in the scoped snapshot, not nonexistent or verified safe.

There is **no get_topic_names_and_types or get_node_names_and_namespaces** call. Exact-topic publisher count precheck avoids knowingly requesting oversized responses; actual returned lengths are checked again for races. Known-node service queries are scoped to the2 existing owners rather than the whole graph. The ROS/DDS exact-topic/known-node APIs may allocate their scoped response internally; neither count/query atomicity nor a hard native allocator bound is claimed. This avoids whole-graph materialization; supervisor deadline/output limits and safe rejection remain final containment. A malicious single scoped response could still allocate before Python length checks, an API limitation retained explicitly.

Parser accepts one bounded JSON result, maximum nesting16, rejects duplicate JSON keys/malformed/oversized JSON, and validates top-level schema/collection bounds. No successful-result JSONL mismatch. Metadata lists preserve duplicate endpoint rows with a duplicate flag rather than inflating claims of unique publishers. Empty endpoint list, unavailable optional GID and discovery count races are explicit. Malformed/oversized identities, conflicting types, bad GID values and unsafe sizes stay fatal. Final GID contract supports valid16- and24-byte representations; null optional identity remains unavailable, not invented.

The telemetry observer, supervisor and all operational/protected F00 code remain unchanged. This module is a separate RRM metadata diagnostic; it neither changes stationarity policy nor forces readiness.

## Actual R18 runtime sequence

Fresh host bd3136cd8e5e432f-f0ef8a08b1784733; exact robot389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb and Isaac8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524 running/unpaused/not restarting. Images and mounts retained in target.stdout.txt. Robot image sha256:77e4cfc05630e9897b4146b50b8230bc0bd34efe9b363271e812e19dfedc5c33; Isaac sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf. PD-designated OSMO workflow airstack-live-replan-ore-proj-one-gpu-4/workspace is associated through current host/container continuity; no new OSMO API/spec attestation is inferred from Docker IDs.

Fresh selected processes confirm MAVROS66505/domain1/Jazzy/robot_1 and FCU udp://:14541@172.31.0.200:14581, native66506, Isaac38162 running the single-PX4 Pegasus launcher, PX4 SITL67413/instance1. Isaac environment still has ISAAC_SIM_TRUTH_DIR="". Source-selected opt-in truth initialization remains disabled, but loaded-state equivalence/all alternative sources are not proved. No current physical-isolation or armed/landed conclusion is inferred from process presence.

Executed exactly one targeted metadata child after offline validation under R18/R17 standing read-only authority. Exact prepared execution hash is in targeted-endpoints.request.json, command.json and supervisor.json; executed-child.py/module.py/manifest.json preserve the source **as run**, distinct from the later correction. Diagnostic-only domain1/robot_1 environment and installed Jazzy setup were supplied through the reviewed Docker exec path. Child internally permits1s discovery settling and5s total discovery deadline; unchanged supervisor10s and outer transport16s. No whole-graph enumeration was performed by this source.

The child failed at discover's GID length check with **ValueError:MALFORMED_GID**, before result serialization. Initial implementation incorrectly demanded len(endpoint_gid)==24. Historical R10 endpoint evidence already contains valid16-byte GIDs; gid-contract-evidence.json records exact retained values/hash. This is a diagnostic implementation defect, not a F00 defect. The actual R18 failing GID bytes/length were not printed; the trace proves it failed the24-byte-only check, not a specific emitted16-byte value. Retained16-byte runtime data is the evidence for correcting the invalid assumption.

By executed control-flow ordering, the first State-topic endpoint passed count/type/text checks before the GID failure; this is **source-derived trace inference**, not a retained raw endpoint inventory or proof of MAVROS connected/disarmed state. There is no current topic/namespace/GID/service result to report as observed metadata. stdout is empty and stderr/traceback retained. No truth source discovery was completed.

Child1; transport/supervisor0; cleanupPASS, child_reaped=true, child_proc_absent=true, owned_group_absent=true, no timeout/overflow/signals. Parent elapsed1.3721833548042923s, not a telemetry duration. Both preceding metadata inspections also cleanly exited. No live operation or automatic retry after this integrity stop. Telemetry captures0; vehicle-control/parameter requests0; operational changes0. Standing authorization persists prospectively; no new per-diagnostic PD approval rule is imposed.

## Offline correction and verification

After preserving executed sources, corrected GID handling to accept valid16/24 bytes, retaining the24byte upper bound and hard failures for malformed lengths/value encodings. No motion/time/output/graph limit was relaxed. New tests consume retained R10 endpoint records rather than only synthetic24byte fixtures. The final prepared-child.py is **NOT EXECUTED** after correction.

**105 final offline tests PASS:**15 targeted tests plus90 existing metadata/pairing/stationarity/observer/callback/graph/race/cleanup regressions. Coverage includes10,000 unrelated graph topics without any global API call; exact required queries; missing/duplicate endpoints; type conflicts; malformed/oversized identities/services/responses/JSON; missing nodes/races; deadline/count/endpoint/topic caps; parser duplicate keys/depth; null GID;16/24byte GIDs; retained full20-topic R10 replay. Historical replay successfully identifies those retained endpoints, which is offline algorithm validation and not current runtime availability.

Pre-execution tests passed but used an incomplete24byte-only GID fixture. Those logs are retained as initial-test*. A new replay test initially expected a missing channel in historical R10, but R10 actually has endpoint metadata for all20 bindings; the test assertion was corrected and its failure retained as initial-replay*. No historical record was altered. Final full-suite logs retain commands/source hashes/times/exits, separate from live evidence. These test failures are tooling/test findings, not F00 verdicts.

## Requirement and stationarity impact

| Area | Evidence / classification | Exact remaining evidence |
|---|---|---|
| SIL-01 selected configuration | Partial current host/process/image/FCU identity | Loaded executable/plugins/parameters/source equivalence and frozen historical association remain limited |
| SIL-02 interface discovery | Current metadata attempt incomplete due GID tooling defect; final targeted algorithm works in synthetic large graph and historical replay | Successful current exact endpoint/type/namespace/service snapshot; no service functionality demonstrated |
| SIL-03 / MAP-021 | NOT TESTED; no new clock/sensor/TF/odometry/truth samples | Paired raw truth/odom plus timestamp/frame/uncertainty registration; timing/zero-loss criteria still unmeasured |
| SIL-04 / MAP-016,MAP-022,MAP-029 contexts | NOT TESTED for original safety acceptance; diagnostic cleanupPASS only | Fresh connected/disarmed/ON_GROUND, task/monitor, independent stationary truth and applicable original stimulus |
| Remaining original trajectory/fault/physical requirements | No qualifying stimulus/measurement; NOT TESTED or original exclusion | Separately authorized appropriate test and acceptance evidence |

All29 original row fields and criteria are preserved in M02R18_REQUIREMENT_ASSESSMENT.csv with an added R18 overlay. Blocked28 is an overlay on NOT TESTED, not an extra requirement count. No F00 requirement PASS/FAIL or software defect established. M01-SF01 remains OPEN for future independent disarm and ON_GROUND verification with ground/truth evidence. M02R13-SF01 remains OPEN: one nonzero estimator velocity is neither confirmed motion nor proved noise. Native STARTUP_DEADLINE/10s and experimental180s budget, REC-01/zero-loss, source/build/frozen equivalence, physical/HIL/flight and independent qualification limitations remain unchanged.

Stationarity and current armed/landed state remain UNVERIFIED. No new truth binding is invented from backend class presence, map/base_link labels or blank truth env. Do not subscribe to a full SIL observation merely to get past the strict motion stop. Existing observer still stops on any nonzero estimator linear velocity/changed position and all prior unsafe/integrity cases. R14 conditional interval criterion remains dependent on externally justified truth/frame/clock/uncertainty; no numeric stationary tolerance is approved or introduced.

## Next executable activity

The current R18 attempt is stopped and preserved; no automatic retry. The next routine resumed activity can run the corrected offline-tested exact-topic diagnostic once under standing R17 authority after fresh target/source/bounds checks. It does not require a new general per-inspection release policy. If it succeeds, continue permitted metadata/producer/configuration review for an already-active independent truth source. Query exact source-bound candidates only; absence in a small list is not proof of global absence.

Only when independent truth/current-state/authority/ground/time-frame compatibility supports admission should bounded SIL telemetry proceed. If no truth is exposed, the precise operational decision is whether to qualify/enable existing PhysX truth recording at a separately approved controlled startup; do not implement activation or restart under read-only authority. Do not silently replace truth with PX4 estimates or drop safety channels. No flight or operational changes authorized.
