# M02-R35 matched readback timing diagnosis

2026-11-29 UTC; `ore_proj`; baseline `7288783b970178bc2ca8856c4cc64a2f997f4c8b`. **All seven R34 failures are localized to the native future not becoming ready within its wait; existing evidence cannot split that interval into server, DDS and executor portions.** No request-keyed server timing exists in the inspected sources. No server non-arrival, slow callback, dropped response or specific scheduler defect is established. No functional correction or operational change is justified or performed.

**Restored original guard105537 remains ready=false/STARTUP_NOT_VERIFIED**, same process epoch as R34 restoration. Its normal timer no longer performs readback after this startup latch. No recovery, reset, restart, parameter write, truth activation, flight, fault stimulus or push occurred.

## Evidence and bounded read-only work

Authenticated OSMO query confirms current `airstack-live-replan-ore-proj-one-gpu-5/workspace` RUNNING and matching pod731047909eaa4a4c-9518aac32121470f. Lightweight identity/source validation matches the selected remote simulation chain; current container/image and process identities match R34 restoration:

| Component | PID / kernel start ticks |
|---|---|
|Isaac/Pegasus|93582 /155896269|
|PX4 SITL instance1|94240 /155898464|
|MAVROS|72464 /154999163|
|Original native guard|105537 /156283256|

Robot container94640be7feed29a3ada874b675317b58ff8b621fe8bd37f937502773a00080de; simulator container0520ce17bc8e2f1a6734dcf189e5c2c98d45666b62780ba97f13a2a91ffda574. Jazzy/domain1/robot_1, original UDP FCU and namespace unchanged. Native loaded plugin hash remains5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b. Original source-manifest hashes match R20 and unrelated roadmap bytes match their pretask hash. No comprehensive image requalification was repeated.

One early-exit passive snapshot obtained all8required state channels in1.876707s:50callbacks, connected/disarmed/ON_GROUND, monitor healthy/no timeout/escalation, STARTUP_NOT_VERIFIED/false. Counts and first/latest/raw clock metadata are preserved; this does not establish continuous safety between messages or independent stationarity. No stationarity-dependent measurement was attempted.

Read full bound MAVROS log27,980bytes and restored guard log119bytes; original raw bytes, paths, hashes and selected inspections retained. Exact graph inspection2.024s found the expected setpoint_raw Get/Set parameter services and native clients. The Get/Set `_service_event` topics, native diagnostic topic and `/statistics` have zero discovered publishers. This is a current bounded metadata result, not a historical absence claim. Ordinary `/diagnostics` has2MAVROS/router publishers;2messages collected in1.411s. Existing LTTng `list` returns 'No session daemon is available'; no session/probe/debugger was created or enabled.

Inspected installed headers with hashes/line excerpts, package versions and exported symbols. Relevant installed packages: rclcpp28.1.23, rcl9.2.11, rmw_fastrtps_cpp8.4.5, MAVROS2.16.0, tracetools8.2.6; full Debian revisions in evidence. Actual shared mappings include Fast DDS2.14.7/rmw_fastrtps. Selected DDS statistics opt-in is unset. The actual file under each process root is1346bytes/SHA25670561d8b76dad39595298057dff5febdf8fd4ea703f3565561ebcc78f2fc941c and declares default UDPv4 custom UdpTransport/useBuiltinTransports=false. The checkout counterpart is empty: using that file would misrepresent the runtime. Runtime profile bytes are preserved; live participant application/delivery latency is not traced, and R34did not hash this profile, so neither a new change nor historical byte identity is asserted. No profile/statistics setting was changed. This does not prove every vendor facility absent. Headers/private declarations and symbol availability are not full implementation-source-to-binary reconstruction; complete MAVROS/rclcpp .cpp source is absent from the scoped source roots inspected. No upstream revision is silently substituted for installed code.

## All34attempts and seven individual timeouts

`evidence/F00-SIL-M02-R35/ALL_ATTEMPTS.csv` reconstructs every attempt's BEGIN, service-availability marker, send marker, inferred wait/deadline interval, future outcome, validation/invalidation bounds, actual guard decision and status-order association. `TIMEOUTS.csv` and [TIMEOUT_TABLE.md](TIMEOUT_TABLE.md) identify requests **11,12,13,14,22,23,24** individually. R34 input manifest and raw trace hash were verified without altering historical files.

All34requests observed SERVICE_AVAILABLE and REQUEST_SENT. Availability-marker elapsed time from BEGIN is0.320884–1.853247ms (includes source/marker overhead, not a server execution time).27observed ready futures validated exactly one finite PARAMETER_DOUBLE1.0. Seven emitted RESPONSE_TIMEOUT→NULL_RESPONSE→NEVER_VERIFIED, with initialized=true, verified timestamp cleared to0 and READYfalse. Requests11/22 transition READY→READBACK_UNVERIFIED; the other5remain in READBACK_UNVERIFIED. Requests15/25restore READY in the **R34diagnostic process**, not the current restored process and not R20's historical startup latch.

For each of the seven, server-reached, execution-start, execution-end, response-send and client-response-take are **UNKNOWN**. Native outcome confidence HIGH; server/transport/scheduling attribution UNKNOWN. No actual wire sequence or client GUID was recorded in R34, so its local request numbers cannot be joined to unkeyed server log lines even if timestamps are close.27successful responses prove acceptance by those futures, not the timing of individual server phases.

R34retained208events and one final summary, no loss/publish failures,34complete native attempts. The reconstruction validates per-topic READY/status ordering and counts against all34decisions. Status strings themselves carry no request ID or source publication stamp, so that alignment is **order/count consistent**, not an independently keyed per-attempt status association. Guard trace decision events are the authoritative per-attempt outcomes.

## Timestamp domains and quantified uncertainty

R34 `REQUEST_SENT` is sampled **after** async_send_request returns; it is not the transport-send instant. The actual rcl_send_request lies between SERVICE_AVAILABLE and REQUEST_SENT under the retained source ordering. The actual wait begins later than REQUEST_SENT. R34did not instrument wait entry, native response take, promise fulfillment or remove_pending_request's Boolean result.

For a timed-out attempt let A=post-send marker, B=post-wait timeout marker, W=actual wait entry, D=W+250,000,000ns. Conditional on the original monotonic wait semantics, A≤W≤B−250ms and **D∈[A+250ms,B]**. The seven interval widths are:

|Local request|Deadline interval width µs|Observed post-send→timeout ms|
|---|---:|---:|
|11|64.808|250.064808|
|12|75.712|250.075712|
|13|129.275|250.129275|
|14|402.396|250.402396|
|22|72.569|250.072569|
|23|654.767|250.654767|
|24|69.504|250.069504|

These bounds combine unmeasured record overhead, scheduling before wait entry and after return. They are not measured deadline overruns or evidence the250msconstant should change. NULL_RESPONSE captures invalidation after timeout/removal; the actual cleared-timestamp assignment lies between the timeout marker and NULL_RESPONSE validation marker. Future-ready timestamps are observation upper bounds on fulfillment, not network arrival. Successful27future observations span0.865115–46.567697ms after the post-send marker; actual callback readiness could be earlier.

Native and collector timestamps are host Linux steady/monotonic in the same robot time namespace, with zero recorded offsets. The outer OSMO host has a **different namespace identifier**, also with zero offsets; do not claim all namespace identities are equal. Observer receipt wall−monotonic offsets range1794422449436122402–1794422449436124034ns: observed spread1,632ns. Sequential wall/monotonic reads were not bracketed, so this spread is **not a certified absolute UTC error bound**. No cross-domain submicrosecond causal claim or direct subtraction of simulated MAVROS stamps is made. Kernel start times have10msquantization at100Hz. The simulator was about3859.56s (64.33min) old at R34's first Get, with no R34simulator restart.

## Server evidence and latency mechanisms

The full MAVROS log contains no transaction-keyed parameter request/response, callback start/end or native sequence record. It does retain startup 'UAS Executor started, threads:4', old version-request timeouts and opaque FCU events around R34restoration; none identifies an R34Get. Absence of parameter logs does not establish non-arrival. The server log's FCU events at1795985283.166... occur during the separate restoration epoch and have no readback request keys; their meaning/cause is not inferred.

Existing diagnostics cover FCU heartbeat/system/GPS/battery/time-sync and MAVLink routing. No parameter-service latency histogram, callback queue age, executor utilization or DDS service transaction timestamp is exposed. `CPU Load (%)=7.5` is an FCU system field, not MAVROS Linux/executor CPU. MAVLink drop/error counters do not prove DDS request reliability. Time Sync reports0events/0RTT/offset0 with 'No events recorded', which is unavailable synchronization evidence, not a valid zero-delay calibration. MAVROS System reports ERROR 'Sensor health'/RC receiver Fail; Mount reports targeting-mode warning. These are distinct from the healthy drone safety-monitor indicators and are not hidden or promoted to an F00failure; no evidence links them to an individual Get timeout.

|Hypothesis|What evidence supports / does not establish|
|---|---|
|MAVROS processing delay|Possible. No server receipt/callback/send timestamps exist; no long callback is demonstrated.|
|DDS request/response delay|Possible. Service presence and prior valid responses do not timestamp a particular delivery; no packet/history/DDS sample identity exists for these requests.|
|Native executor/response handling delay|Possible. Original4thread executor and reentrant client group avoid a demonstrated same-mutually-exclusive-group wait deadlock, but do not prove scheduling timeliness.|
|Server executor/callback-group contention|Possible. '4threads' and83total process threads are not utilization/queue evidence; exact callback occupancy is unrecorded.|
|Simulator startup contention|No contemporaneous simulator process start/restart: the process was64.33minold; in-process scene/load events are unrecorded. Ongoing simulator/host contention or the new native's own startup/discovery load remains unmeasured.|
|Client timeout despite eventual server completion|Possible, not observed. R34does not record late responses or remove_pending_request result; no eventual completion can be asserted.|
|Wrong value/type or verification expiry|Not the observed seven branches. Missing native response cleared verification; requests11/22cleared still-under500msprior evidence.|

This endpoint reads the ROS setpoint_raw node's thrust_scaling parameter; it is distinct from a MAVLink FCU parameter-pull transaction. FCU link/heartbeat timing cannot stand in for service execution timing.

### Important installed-client race, not a proved defect

Installed `Client::handle_response()` first calls get_and_erase_pending_request(sequence), which removes the entry under its mutex; only afterward does it set the promise value. remove_pending_request returns false if the entry was already removed. Therefore at timeout, these cases are all consistent with R34:

1. No response has been taken/handled; timeout removal succeeds; a later response may be ignored.
2. Response handling has removed the entry but has not yet fulfilled the promise; timeout removal returns false; later fulfillment does not alter the guard's already-returned null result.
3. A response races immediately after wait_for reports timeout; guard still follows its original fail-closed return.

The trace records neither take/handle timestamps nor removal result, so it cannot choose between them. **R34's call to remove_pending_request is established; successful pending-table removal is not.** The current assignment of verification to epoch is correct under the unchanged policy after that null return. No race fix or altered admission policy is justified merely from the existence of this code path.

## Current STARTUP_NOT_VERIFIED assessment

The native process/clock instance and119bytelog are unchanged from R34restoration. The sole event is `[1795985283.823629752] PX4 actuation startup: NOT_READY (restart required)`. R34pre-exec wall stamp was1795985282.029821315, about1.794s earlier; this is wall chronology, not a measured guard-construction acceptance interval.

Under the pinned original source, this exact status follows entering the safe initialization attempt (config valid, attempted=true) and a false short-circuit expression:

`Set response exists && one result && successful && readback() && safe_to_configure()`.

A missing/failed/rejected Set result, failed Get if reached, or final safety-freshness check can therefore produce it. Logs expose none of those terms; no parameter mismatch is established. Get may never have executed if an earlier Set term failed. Current disarmed/grounded receipts cannot reconstruct those past native private freshness fields.

This is a new startup episode relative to R34diagnostic105163 and the old72465, and the **same** failed epoch that R34left in105537. It is not a new R35episode or READBACK_UNVERIFIED recovery. Source's attempted=true/initialized=false state skips both initial attempt and initialized readback branches; admit() also returns before readback. Thus native periodic/admission readback is not occurring **as a source/state deduction**, not a measured zero-request-rate verdict. Existing client endpoints remain present and do not contradict this. No external Get was added in R35 merely to substitute for native verification.

STARTUP_DEADLINE is a separate pre-attempt branch; no log/status here establishes it. The10sstartup setting is not a newly adopted original F00acceptance criterion. The existing latch is fail-closed and does not retry; no guard reset, parameter repair or recovery restart was attempted.

## Correction, qualification and next action

No demonstrated functional defect ⇒ **no functional correction/regression claim**. R35adds offline causal-attribution/reconstruction only:15fixtures PASS, covering missing events, wrong client/epoch, mixed clocks, reordered exports, invalid order, duplicate phases, long server callback, pre-take versus transport ambiguity and post-take future delay. A remote-take-before-sender-return fixture prevents a false global-order assumption. Actual R34replay accounts for34/34attempts and all7timeouts;0server matches are honestly retained. Compile-only ABI check PASS against installed headers; benign warn-unused-result attribute/template warnings retained. It neither links nor loads an interposer.

One concrete next action: implement/qualify the narrowly specified matched RCL boundary capture and native wire/wait/removal markers in [MINIMUM_INSTRUMENTATION.md](MINIMUM_INSTRUMENTATION.md), then seek PD approval for one matched run. Exact hook/export signatures, scope, candidate file/env changes, bounds, observer-effect qualifications, safe initialization implications, required MAVROS/native starts and rollback are documented there. It needs an approved MAVROS restart as well as native diagnostic start/restoration; R35does not authorize either. Existing standard service-introspection metadata is a possible API capability, not already available evidence or an activated alternative. No broad deployment qualification, threshold increase, simulator restart or general profiling milestone is proposed.

All29mapping identities/criteria/prior fields, MAP-027exclusion, M01-SF01 and protected history remain unchanged. New append-only R35contributions retain **0PASS/0FAIL/28INCOMPLETE-BLOCKED/1exclusion**; diagnostic timing evidence satisfies no complete original flight, recorder-supervisor, telemetry-completeness or integrated safety acceptance criterion. Roadmap edit untouched/unstaged; commit locally only.
