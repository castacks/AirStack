# M02-R12 — discovery-race isolation and separate-observation readiness

2026-11-29 UTC; ore_proj; parent `0975a144cc514826afed0b4ea7feca8fc8583f09`. **Expected typed missing-node races no longer terminate healthy telemetry in offline validation.58 tests PASS. New disabled package READY FOR PD REVIEW; no live observation executed.** No ROS participant, Docker/OSMO action, SUT modification, control/parameter/flight request or runtime retry in R12. Installed Python source was read without import/runtime use.

## Architecture correction

The telemetry thread owns subscriptions, callback payload/safety validation and the bounded Records writer. After the existing0.5s initial discovery delay it starts exactly one DiscoveryWorker. This separate daemon thread reads the same diagnostic node's local graph-cache APIs, with no publisher/client/control API and no recorder access. It returns one snapshot or a critical exception. The main loop polls without waiting, continues rclpy.spin_once and message writes, and alone commits graph/end evidence. No worker restart or per-query retry.

One snapshot retains8 endpoints/topic,64total endpoints and16 queryable node identities. The worker has a2s cooperative budget checked before each topic/node query, and records skipped pending work as DISCOVERY_BUDGET_OR_CANCELLATION. Planned/attempted nodes and scanned topics distinguish unknown/unattempted data from verified discovery. Original endpoint identities/GIDs/types and unsupported/malformed namespace handling remain. Known targets and normalized-empty-root identities are retained with original endpoint aliases.

For a service-by-node query, catch **only** the installed `rclpy.node.NodeNameNonExistentError` alias. Record affected API, original node_name/node_namespace, original endpoint identity aliases if available, reason NODE_NOT_AVAILABLE, fully qualified exception type, bounded exception text/truncation flag. Continue to the next distinct query once; no retry. Missing services or nodes never become verified. `service_discovery_complete=false`, explicit unavailable entries and discovery_limitations survive raw graph and minimal evaluator summary. A completed snapshot flag in observation_end denotes snapshot recording, not complete service availability or requirement compliance.

## Error classification

| Condition | Treatment |
|---|---|
| Typed node-disappeared/unavailable service lookup | Explicit per-query limitation, continue subscribed telemetry; no retry or inferred node absence beyond query result |
| Unsupported DDS identity / malformed or relative namespace | Preserve raw metadata, explicit unavailable service discovery; no invented query identity |
| Cooperative discovery deadline/cancellation | Retain partial publishers/services, planned/attempted/scanned identities and deadline limitation; no further queries |
| Same-named unrelated exception, generic graph/API error | Critical: worker returns the actual exception and main raises it; no broad catch-and-ignore |
| Genuine topic/service type conflict, endpoint/node bound | Critical and fatal as before; not reclassified as a race |
| Unsafe armed/landed/task/fault/motion, corrupt payload/serialization, recorder/output limit | Existing telemetry-thread stop/error behavior preserved, independent of discovery availability |
| Discovery worker cannot terminate | Explicit hard DISCOVERY_WORKER_NOT_TERMINATED failure, never silently claim cleanup or healthy capture |

The worker has no writer; all raw writes remain serialized by the telemetry thread. Shared node graph methods use their existing installed handle contexts; no new operational graph is launched. At observation end/error the worker is cancelled and joined with at most0.2s per check before node destruction. Native graph calls are not preemptible by Python: a stuck C call can exceed the cooperative2s query budget, and may also hold the Python GIL. Poll itself never waits, but this design does not guarantee callback scheduling during an unresponsive native/GIL-held call. A bounded join reports a critical cleanup failure when the main thread can run; the independent process supervisor remains the hard termination boundary. The unchanged12s process supervisor/owned TERM/grace/KILL/reap and16s transport supply the hard outer execution boundary. Python-thread isolation is not a WCET or native-call cancellation guarantee, and a stalled worker is not classified as a benign race.

Eight-second telemetry maximum,4MiB raw recorder, callback metadata/null-GID handling, payload/unsafe/default release checks, QoS, TF bounds, exact topics/types, output exclusivity and supervisor source unchanged. Worker cleanup time is distinct from subscribed-message coverage and never authorizes collecting extra messages or another attempt. A critical error discovered in the worker remains fatal when polled; a noncritical typed missing-node exception is retained inside its snapshot rather than thrown into the telemetry loop.

## Installed Jazzy contract

Read-only `/proc/.../opt/ros/jazzy/.../rclpy/node.py` source inspection verifies exact alias `NodeNameNonExistentError = _rclpy.NodeNameNonExistentError` and method documentation that this type signals a node not found. Path/hash/inspection scope retained in evidence/F00-SIL-M02-R12/installed-api-contract.json. Production imports that exact alias only after release validation. Offline tests use a fake installed alias of the same expected API; a different class merely named NodeNameNonExistentError is deliberately not caught. No actual rclpy initialization/node/subscription/graph query in R12, and no live concurrency qualification claimed. Existing installed executor-contract regression remains included.

## Offline regressions and outcomes

| Suite | Result |
|---|---|
| Discovery races/architecture |11 PASS: disappearing node retains query/raw identity/type; no retry; correct valid services preserved; generic/same-named exceptions still fatal; topic conflicts/bounds hard; budget/cancellation explicit; one worker/result; nonblocking poll; stuck worker cleanup failure; healthy fake telemetry continues32 callbacks through full simulated8s after race; later safety/corrupt-payload/overflow still stops; evaluator retains unavailable service status |
| Graph identities |12 PASS: bare-DDS, absolute/relative/root/empty/malformed identities, services, conflicts, endpoint/node caps, partial graph/evaluator and prior snapshot replay |
| Observer/session |27 PASS: callback metadata/null handling, payload/safety/TF/row+cumulative4MiB limits, source prep/default denial, incomplete/tampered evidence |
| Unchanged supervisor |7 PASS: own disposable local Python normal/error/timeout/escalation/interruption/overflow/failed-check/invalid-deadline cases; no SUT PIDs/groups |
| Installed callback contract |1 PASS: extracted installed executor/fake handle forwards dictionary timestamps without requiring GID |

58 offline tests, exact argv/times/exits/tested source hashes/raw outputs retained. The first race-test run failed because of a test fixture's bound-method signature; original failure output retained, fixture corrected, no operational source failure or runtime retry. The thread-aware fake spin yields scheduling time without creating actual ROS; eight-second test is a controlled fake-clock window, not a live run. Supervisor and stalled-worker test fixtures always terminate/reap their own children/threads. No blanket error masking or original requirement PASS arises from successful tooling tests.

## Historical evidence/claims preserved

R5/R7/R9/R11 raw evidence/manifests/results and historical findings unchanged. R5/R7 identity-metadata capture failures stay separate from F00 verdicts. R9 retains26 actual messages, progressing clock/camera/lidar stamps, static world→map, guardfalse/STARTUP_DEADLINE and limited monitor self-report. R11 retains7 messages/6213bytes, guardfalse/STARTUP_DEADLINE/staticTF/monitor and the unavailable-node failure, not a complete8s window. Unknown armed/landed/odometry/task/authority/truth and partial timing/frame coverage are not filled by offline tests.

All29 original mappings/criteria remain28 NOT TESTED/one survey exclusion;0 new PASS/FAIL. M01-SF01 and startup finding OPEN, native10s/experimental180s, physical/HIL/flight exclusions, source/build/frozen/truth/REC-01/zero-loss/independent qualification limits remain. Protected sources/history/seven unrelated untracked files preserved.

## New package and exact next decision

Fresh unique denied config/prepared source/request and hashes under evidence/F00-SIL-M02-R12. Source compiles, embeds corrected observer; input/source bounds and default refusal before ROS/worker/output creation verified. Flags remain released=false, simulation_only_confirmed=false and stop_procedure=null. R11 release is consumed and not reused.

Request separate PD release for one8s/4MiB read-only observation on existing designated workflow/robot_1/domain1, with current target/SITL/intervention checks, final approved config and bounded output/harvest scope. Re-prepare final approved request (config changes child/request hashes), match tested observer/session hashes and actual supervisor child_source_sha256 afterward. Missing-node limitations should permit a completed telemetry window while remaining explicitly unverified discovery; critical integrity/safety failures still stop and consume the attempt. No patch/deployment to operational F00, restart/control/flight or automatic retry. Stop after local commit for PD review; no push.
