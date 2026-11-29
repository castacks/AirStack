# M02-R34 native readback capture and restoration

2026-11-29 UTC; branch `ore_proj`; starting baseline `b36beeb09cf01d5431de58789f9fb72b74bd0431`. One approved simulation-only native diagnostic deployment and one eight-second trace were completed. **Observed admission cause: the native GetParameters future timed out, causing verification to be cleared and READBACK_UNVERIFIED.** The deeper reason the responses did not reach that future in time remains unmeasured.

**Original binary restoration succeeded, but restored readiness did not:** original plugin process **105537/start ticks156283256** reports **STARTUP_NOT_VERIFIED**, ready=false. Its monitor and MAVROS remain observable and safe in the bounded post-restoration snapshot. No reset, repair, retry, truth activation or flight was performed. Do not attempt a stationary-truth admission in this state.

## Prerequisites and deployment identity

Authenticated OSMO query at20:44:37–39 confirms workflow `airstack-live-replan-ore-proj-one-gpu-5`, workspace task RUNNING, UUID731047909eaa4a4c97f9d98b432c4248, matching pod731047909eaa4a4c-9518aac32121470f. Scoped Docker identities are associated with that authenticated pod; an unrelated local daemon was not substituted.

| Component | Identity / unchanged configuration |
|---|---|
| Robot | container94640be7feed29a3ada874b675317b58ff8b621fe8bd37f937502773a00080de; image sha256:d3580be0c6e27fbf0933ed41ac6ccf079074de842c3b834fa881b7822c5b544f |
| Simulator | container0520ce17bc8e2f1a6734dcf189e5c2c98d45666b62780ba97f13a2a91ffda574; image sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf; Pegasus Python93582/start155896269 |
| Active FC | PX4 SITL94240/start155898464, px4_sitl_default, instance1; simulator's truth directory env empty |
| MAVROS | PID72464/start154999163; UDP `:14541@172.31.0.200:14581`, target system2/component1, v2.0 |
| ROS | Jazzy, domain1, robot_1, interface namespace/robot_1/interface |
| Original native | PID72465/start154999163, same original executable/remaps/use_sim_time/params file preserved |
| Instrumented native | PID105163/start156282107; isolated plugin prefix selected only through AMENT_PREFIX_PATH/LD_LIBRARY_PATH; RRM_GUARD_TRACE=1, diagnostic delay0 |
| Restored native | PID105537/start156283256; original prefix/environment restored, diagnostic flags absent; same original executable/argv/params |

Selected FCU is the identified internal simulator/SITL chain, not a serial/physical flight controller; connected/disarmed/ON_GROUND messages substantiate no active flight on the selected vehicle. No recorder is selected by the simulator environment, and pinned original simulator/observer/safety source fingerprints match R20. This is the accepted lightweight preflight, not a claim of global hardware isolation from privileged containers or absence of every possible external writer. Five task channels remained silent; this does not prove task authority absent or every task inactive. Independent physical stationarity and monitor physical_stop remain UNVERIFIED and are not prerequisites for this passive metadata trace.

The initial1.691s snapshot reported READBACK_UNVERIFIED; immediately before restart the new passive snapshot reported READY. Both are dated observations of the original instance, not a continuous history. MAVROS connected/disarmed/ON_GROUND and monitor healthy/no escalation were checked immediately before the authorized native restart. Diagnostic READY was not required circularly as an admission prerequisite.

R33 source/build qualification is reused:29native differential and8collector cases passed; exact original control-token projection is unchanged after removal of marked diagnostics/temporary normalization. Fresh full-package comparison found only `include/mavros_interface/px4_actuation_guard.hpp` changed and `readback_trace.hpp` added. Candidate source and binary hashes match R33. No timeout, value, readiness predicate, safety transition, original operational source file or installed library was edited.

| Artifact | SHA256 |
|---|---|
| Original installed AND rollback-copy plugin | `5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b` |
| R33 candidate staged plugin | `fd5cf2ddc7d844529701296558d2301a0ed6c4e3020f0deca22bc526d32ba537` |
| Original launch params `/tmp/launch_params_z6me9qep` | `8b6c16fbc6c8b8fca6bc1459144a9c02acc46dc75710c0f405943ed0119d3082` |
| Installed PX4 profile | `74ea843ca1949dc7244e91e8beb3cf4116f87d9587d90c518ea21f8536b2f60c` |

Original binary copy and original launch/parameter identity are preserved in robot-container `/tmp/rrm-r34-native-diagnostic-20261129`. The installed original library was never overwritten. Candidate is `/tmp/rrm-r33-offline-20261129/plugin-install/lib/libmavros_interface.so`; `/proc/maps` confirms actual loading. Launch source has no native respawn setting. Only the exact native instance was stopped with SIGINT and re-executed; original ROS launch parent remains but no longer supervises this replacement child. **The restored native is a detached Docker-exec process**, whose identity is recorded; process supervision topology and private startup state are not claimed identical to the predeployment epoch. MAVROS/PX4/simulator/workflow were never restarted.

The fixed512event ring never waits for its atomic record lock and does no allocation/formatting/I/O in guard callbacks. One separate callback group drains≤8events/200ms and shares the original4thread executor. There is no new synchronous sink/guard-lock dependency. This does not prove zero observer effect or a hard scheduling guarantee. Source configures reliable/transient-local history513; exact-topic discovery found one expected native std_msgs/String publisher with a16byteGID. RMW introspection reported history UNKNOWN/depth0 rather than exposing the configured history depth; the complete finite trace and source bounds, not that unavailable QoS field, establish observed capture bounds.

One preliminary file-only prerequisite inspection used an unavailable RRM path inside the robot mount and stopped before deployment; the corrected check compares pinned header hashes directly. This was not a live capture retry or safety-stop recovery. Both inspection outcomes are retained.

## Exact operational sequence

All timestamps below are host UTC event times with raw nanoseconds and steady-clock stamps retained in deployment-record.json.

| Time UTC | Event |
|---|---|
|20:47:50.230879|Immediate safe-state prerequisites verified, original native READY|
|20:47:50.231249–50.411163|Original native72465 SIGINT and exit confirmed|
|20:47:50.470179–50.714015|Candidate105163 started and exact staged plugin mapping/hash verified|
|20:47:51.697618|Native log reports startup VERIFIED (normal original initializer)|
|20:47:59.418228|One bounded trace and concurrent safety observers complete|
|20:48:01.665234|One expected diagnostic publisher/type/GID confirmed; candidate hash rechecked|
|20:48:01.666120–01.894950|Candidate SIGINT and exit confirmed|
|20:48:01.951433–02.196068|Original-plugin native105537 started and original mapping/hash verified|
|20:48:03.823630|Restored original logs NOT_READY (restart required)|
|20:48:05.150859|Restored READY/status/monitor/MAVROS interfaces all observable; STARTUP_NOT_VERIFIED|

Each restart repeats the **existing guard's own** safe startup Set/Get initializer; no diagnostic caller made a parameter write or repair. A restart changes private guard state and can affect the transient condition. The final startup failure is a new epoch, distinct from initialized READBACK_UNVERIFIED.

## Native attempts and admission decisions

Raw trace.jsonl contains283records/98,763bytes, including208diagnostic events and one final summary. Summary: captured208, sent208, dropped0, publish_failed0, last_started34, last_completed34. Collector validates complete captured attempts with no unresolved boundary request, loss or malformed event. Diagnostic one-shot is8s; first-to-last recorded event span7.606186988s. Startup before the first readback includes four NOT_INITIALIZED decisions, not a parameter mismatch.

| Observation | Result |
|---|---|
|Native requests begun/completed|34/34|
|Service available, request submitted|34/34|
|Future ready + exactly one PARAMETER_DOUBLE(3), finite1.0|27|
|Own future timeout → NULL_RESPONSE → NEVER_VERIFIED|7: requests11–14 and22–24|
|Successful future observation after async_send returned|0.865115–46.567697ms, mean11.696958ms|
|Timeout observation after async_send returned|250.064808–250.654767ms, mean250.209862ms|
|Verification age at27actual READY decisions|4,436–202,336ns; mean16,067ns|
|Service unavailable / exception / wrong count/type/value / nonfinite / stale verification / lock-busy|0 witnessed events|
|Admission service/control actions|None invoked; no admit() event; timer readiness only|

Every failed attempt has BEGIN→SERVICE_AVAILABLE→REQUEST_SENT→RESPONSE_TIMEOUT→NULL_RESPONSE→NEVER_VERIFIED. initialized remains true, verified_ns becomes0, age unavailable, native ready=false. Later successful attempts refresh verification and yield READY. The emitted status transitions were WAITING_FOR_SAFE_STARTUP→READY→READBACK_UNVERIFIED→READY→READBACK_UNVERIFIED→READY. This establishes nonterminal verification loss/recovery **in this diagnostic instance**, not recovery of R20's historical STARTUP_DEADLINE latch.

For requests11 and22, the preceding successful verification was only446.938019ms and443.418357ms old when the failed readback cleared it—both below the500msdeadline. Thus a native timeout invalidates even previously still-fresh evidence under the original policy; expiry alone did not cause these two failures. This is observed policy, not a proposal to change it. Subsequent burst failures extend beyond500ms, but still explicitly clear verification and emit NEVER_VERIFIED, not STALE_VERIFICATION. No genuine returned-value mismatch was observed on failed attempts because no accepted response value was available.

Steady timestamp ordering and fresh-deadline arithmetic are consistent for all emitted events. Native and observer processes use the same captured kernel time namespace and zero time-namespace offsets; C++ steady_clock and Python monotonic observations are treated as the host Linux monotonic domain for within-run alignment. Wall receipts and simulated MAVROS header stamps remain separate domains. RESPONSE_READY is when the native future was observed ready, not network/server arrival; REQUEST_SENT is after async_send returns. These latencies do not measure server processing alone. A250mswait can be observed slightly later due to scheduling; no new acceptance limit was fabricated.

The preactivation **external** Get found the service available but did not obtain a response within250ms on this run. Its native-node parameter Get separately returned startup timeout10.0 and default config empty string. Earlier R31/R32external successes remain historical. External outcomes do not certify native reception, and this external request was not concurrent with or equated to the traced native attempts.

## Concurrent safety and coverage limits

The bounded safety observer ran8.003677s and checked194callbacks:37ready,37status,26ExtendedState,5State,23timeout flags,22health reasons,22escalation flags,22intervention statuses. It retained first/latest per channel and counts, not every payload; original every-callback checks plus added nonhealthy/active-intervention rejection reported no stop. Observed MAVROS remained connected/disarmed/ON_GROUND, monitor healthy/timeout=false/escalation=false, intervention active=false/deadline_exceeded=false. These are sampled statements, not proof between messages or independent stationarity. The observer's final status is READBACK_UNVERIFIED from after the finite diagnostic recording window; it does not contradict the trace's final earlier READY.

Earliest concurrent safety receipt steady1562821836221635 follows the first diagnostic event1562821433103386 by403.118249ms. Immediate predeployment evidence covers the preceding observed safe state, but no continuous no-gap safety claim spans the restart/discovery interval. Native events persisted transient-locally, so early diagnostic history is complete despite subscriber discovery. All task channels were silent; task authority remains UNVERIFIED. Owned collectors exited0, reaped their children, removed owned groups and reported no overflow/stop. No motion-dependent measurement or stationarity waiver was attempted.

## Restoration outcome and remaining dependency

Binary/configuration restoration is verified: original installed/mapped plugin hash, original argv/params, trace flags absent; simulator93582, SITL94240 and MAVROS72464 retain original start ticks. Operational source/profile fingerprints remain unchanged. Restored snapshot has readiness=false/STARTUP_NOT_VERIFIED, connected/disarmed/ON_GROUND, healthy monitor/no timeout or escalation. The original log reports startup NOT_READY. Its uninstrumented short-circuit initializer does not reveal whether Set result, Get, or safe_to_configure failed. **Do not label this a proved parameter mismatch or successful readiness restoration.** The failure is latched by attempted_=true; original source requires a new process epoch to reattempt. No additional restart/reset/parameter repair is authorized or performed. No critical capture stop occurred, and no automatic retry was issued.

This run confirms the exact native failure branch for its own seven observed failures. It is consistent with R30/R32 but cannot retroactively identify those unlogged requests. Persistent global wrong configuration, terminal latch, pure verification expiry, transport exception, callback lock failure and response reordering are not supported as the cause of these seven events. **Server response delay, DDS/transport delivery delay and native response-callback scheduling delay remain unresolved** because this trace has no server-side/request-sequence-correlated response timestamps. No specific middleware/executor defect is proven; shared-executor diagnostic observer effect is unquantified.

Smallest justified corrective action now is to retain fail-closed behavior and obtain the missing matched client/server timing evidence before choosing a scheduling/service fix. A timeout increase, cached-success grace period or parameter repair would change the safety contract and is not justified by these data. The next executable engineering work is offline inspection of the deployed MAVROS parameter-service callback/executor path against the native future/response path; a live discriminating test must correlate native request sequence, server receive/response dispatch and native response-callback completion without artificial delay. If that needs instrumentation/restart, present that narrowly scoped change for separate PD approval. Restoring READY now also requires separate approval for a single original-native recovery restart, including its existing safe initializer, and fresh readback admission; do not use a reset or value change. A later PhysX stationary-truth activation remains separately authorized and cannot proceed while this restored native is not READY.

## Requirement disposition

The append-only29row REQUIREMENT_DISPOSITION.csv preserves every previous field and acceptance criterion. **0PASS / 0FAIL /28INCOMPLETE-BLOCKED /1preserved exclusion (MAP-027).** No original row is closed merely by native health/availability or this diagnostic timeout. In particular MAP-018 independent recorder-supervisor acceptance, MAP-021 full-run telemetry completeness, MAP-022 kit-monitor/integrated behavior and MAP-023 full configuration/package identity still lack their original acceptance evidence. M01-SF01 remains unchanged. Diagnostic stream integrity is not an F00flight/REC-01 requirement verdict. Historical source and all mappings are preserved.
