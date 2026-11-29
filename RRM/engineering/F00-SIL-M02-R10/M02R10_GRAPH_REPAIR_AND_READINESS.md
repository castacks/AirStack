# M02-R10 — graph identity repair and separate observation readiness

2026-11-29 UTC; ore_proj; parent `a8fc84db15a0d9c60726d96c765b73567995b460`. **Graph correction verified offline; package READY FOR PD REVIEW, telemetry repeat NOT AUTHORIZED.** R10 conducted one bounded exact-topic endpoint-only diagnostic to identify current metadata; no subscriptions, vehicle/control requests or telemetry observation. No R9 release reused, no operational F00 change/restart.

## Exact endpoint finding and historical limit

Fresh host/check-out and exact robot identity confirmed on bd3136cd8e5e432f-f0ef8a08b1784733, workflow PD-designated airstack-live-replan-ore-proj-one-gpu-4/task workspace. One1s discovery diagnostic queried publisher endpoint metadata only for the existing observer's fixed channels plus approved sensors/TF. At most8 endpoints/topic and64 total,12s owned supervisor/16s transport, stdout64KiB/stderr16KiB. It exited0 with cleanupPASS/reaped/group absence, no timeout/overflow/signals. No service query or control client was executed by the probe.

The sole non-absolute current pair is exactly:

```text
node_name      = _CREATED_BY_BARE_DDS_APP_
node_namespace = _CREATED_BY_BARE_DDS_APP_
```

It appears on `/robot_1/odometry_conversion/odometry` (endpoint GID010f4bc8564fa47f0000000000000103) and `/robot_1/sensors/front_stereo/left/image_rect` (GID010f4bc8564fa47f0000000000001303). Both topic types match their contracts. Raw endpoint identities, types, GIDs and receipt time are in evidence/F00-SIL-M02-R10/endpoints.stdout.txt. These are RMW endpoint marker identities, not resolvable ROS node names/namespaces. Do not assign a producer/controller identity or prefix '/' to turn a marker into an invented node.

R9 did not commit the partial endpoint snapshot or bad pair. Therefore the exact historical R9 pair cannot be authenticated retrospectively. This current exact pair is the only non-absolute pair in R10's scoped snapshot, and offline replay reproduces the old invalid-by-node-namespace mechanism. It is the evidence-backed explanation of the same failure, not reconstructed R9 raw metadata. Other nodes could have disappeared/appeared between snapshots. R9 raw failure remains unchanged.

## Installed Jazzy graph contract

Installed rclpy Node.get_service_names_and_types_by_node forwards supplied name/namespace to the extension without normalization. Installed RMW validator headers document token rules, absolute namespaces, root '/', no repeated/trailing slashes except root, token nonnumeric start and length bounds (node255, namespace245 from topic255 minus8 prefix and2 reservation). Source/header hashes and official rcl graph source URL/hash/derived contract are in graph-contract.json.

The rcl service-by-node implementation explicitly maps empty namespace to '/', otherwise validates the supplied namespace; it does not implicitly root arbitrary relative values. Reference: https://github.com/ros2/rcl/blob/jazzy/rcl/src/rcl/graph.c, rcl_get_service_names_and_types_by_node and __validate_node_name_and_namespace. Repository branch source supports the installed API interpretation; it is not compiled-source attestation. The actual R9 exception independently demonstrates absolute-namespace enforcement.

## Minimal handling policy and source changes

`graph_identity(name, namespace)` classifies raw endpoint metadata before a by-node query:

| Representation | Handling / identity preservation |
|---|---|
| Valid absolute namespace | Query using unchanged name/namespace |
| Root '/' | Query root unchanged |
| Empty namespace with valid node name | Query '/' because rcl defines empty as root; retain raw empty string and explicit EMPTY_NAMESPACE_IS_ROOT normalization reason |
| Syntactically valid relative namespace | Retain raw value; classify VALID_RELATIVE_NAMESPACE_UNSUPPORTED_BY_NODE_API and do not query. Distinct from malformed; no observer-namespace or root prefix guessed |
| Bare-DDS/unknown markers | Retain raw name/namespace/GID/type, mark UNSUPPORTED_NON_ROS_OR_UNKNOWN_IDENTITY, no synthetic ROS identity/query |
| Malformed node name/namespace | Retain raw metadata and explicit MALFORMED_NODE_NAME or MALFORMED_NAMESPACE unavailability. Do not call a guaranteed-invalid API or call this required service/type verification |

The by-node API requires a resolvable identity; “unavailable” is a recorded observation limitation, not a suppressed successful query. Valid-query exceptions still propagate, as do topic/service type conflicts and endpoint/node bounds. No broad try/except around graph calls. Existing fixed names, raw publishers/GIDs/types and known native/controller scoped queries remain.8 endpoints/topic,64 total endpoints and16 actual query nodes remain enforced; unsupported records consume the endpoint budget but never become query targets. No node-query allowance is increased; unqueryable metadata does not create invented query nodes.

Graph output adds queried_nodes, unavailable_service_discovery and service_discovery_complete. Endpoints retain raw node_name/node_namespace plus a classification/query_namespace object. Distinct empty/root aliases can share the contract-defined query target; raw aliases remain visible. A completed snapshot with unsupported identities is explicitly incomplete discovery, never a service PASS for those identities. Minimal evaluator addition exposes this completeness/unavailability summary alongside existing per-service observations; original requirement adjudication is unchanged.

Observer callback metadata repair, payload/unsafe/default-release logic, subscriptions/QoS/TF/8s4MiB/output/cleanup structure are unchanged. Supervisor and writer remain byte-identical. No control/action/parameter client, operational source or guard modification.

## Offline validation

47 tests PASS:12 graph tests,27 observer/session tests,7 unchanged supervisor own-process tests,1 callback-contract test. Graph tests cover absolute/valid services, root/empty mapping, valid relative classification without rooting, exact observed marker, malformed/unknown identities, type conflicts even on marker endpoints, endpoint and query-node bounds, propagation of genuine valid-query errors, replay of current endpoint snapshot, and partial-discovery preservation through recorder/evaluator. Current snapshot replay queries16 valid nodes, skips two bare-DDS endpoint records and returns explicit incomplete discovery without the namespace exception. Tests use fake query nodes; this is not live validation of corrected graph calls.

Existing dictionary/object/unavailable GID/stamp, safety-stop, malformed payload, per-record/cumulative output, source preparation/default-deny and cleanup regressions pass. Exact argv/times/exits/tested source hashes retained. Supervisor tests create/signal only their own disposable Python children/sentinel, never SUT processes. No complete SIL observation was executed in R10; one endpoint-only diagnostic is reported separately.

## R9 evidence and requirements carried forward

R9 immutable:26 actual messages/16,964 bytes, partial SIL-02 connectivity;9 progressing clock samples,7 camera/3 lidar headers, one static identity world→map TF; actuation_ready=false/STARTUP_DEADLINE, monitor healthy with timeout/escalationfalse. Message receipt span0.307201485s, child1/cleanupPASS, no full8s/graph. Armed/landed/odom/tasks/truth/full TF unobserved. These are partial measurements, not requirement PASS/FAIL or evidence of a new F00 defect. R10 endpoint metadata does not upgrade them. Existing startup-readiness finding and M01-SF01 remain OPEN.

All29 original mappings/criteria, native10s/experimental180s, source/build/frozen-equivalence/truth/REC-01/zero-loss/independent qualification limits preserved. No new compliance verdict. Seven untracked M04B-2 files unchanged/excluded; all protected/historical evidence preserved.

## New package and next release

Fresh denied package/config/run ID and exact corrected observer/session/request/child/supervisor/writer hashes under evidence/F00-SIL-M02-R10/prepared-repeat and repeat-package-identity.json. The preparer embeds the exact corrected observer; compile/input limits and default refusal before rclpy import/output creation checked. No package has run a corrected telemetry observation on the SUT.

Next action: PD reviews this limited graph/evaluator change and independently releases exactly one same8s/4MiB read-only observation with current target/SITL/intervention confirmation. Current state and runtime readiness must be checked under that separate release, not inferred from this endpoint probe. Re-prepare approved config (changes request/child hashes), verify tested observer/session hashes, and bind actual supervisor child hash after the one attempt. No retries, control/parameter requests, restart, fault/HIL/physical/flight actions or pushes. Stop after local commit for PD review.
