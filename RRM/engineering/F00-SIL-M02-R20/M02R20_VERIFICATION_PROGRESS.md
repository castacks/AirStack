# M02-R20 — requirement-focused safety-state evidence

2026-11-29 UTC; ore_proj; baseline333a4406d187593eaf2f4bcd6ab9e8f5e7f08157.

**New actual evidence:** native actuation readiness is false with STARTUP_DEADLINE; monitor timeout/escalation indicators are false and health reports healthy; MAVROS reports connected/disarmed/ON_GROUND. No task-status message arrived. A separately scoped odometry sample then stopped immediately on MOTION_UNRESOLVED at reported speed0.020002168953214335m/s. All diagnostic cleanupPASS, no retries or live operations after motion stop. No original F00 requirement has sufficient new acceptance evidence: **0PASS/0FAIL/28blocked-not-tested/1preserved exclusion**.

## 1. Exact scope, identity and resource evidence

Fresh bounded target metadata verifies workspace bd3136cd8e5e432f-f0ef8a08b1784733; running/unpaused/not-restarting robot389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb and Isaac8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524. Images remain robot sha256:77e4cfc05630e9897b4146b50b8230bc0bd34efe9b363271e812e19dfedc5c33 and Isaac sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf. Selected MAVROS66505/domain1/robot_1/Jazzy/FCU udp://:14541@172.31.0.200:14581, native66506, Isaac38162 and PX4 SITL67413 instance1 remain consistent. Full source/build/plugin/frozen-equivalence and universal privileged-container physical/network exclusion remain unestablished. OSMO workflow airstack-live-replan-ore-proj-one-gpu-4/workspace uses PD-designated current host/container continuity, not a fresh submitted workflow/spec attestation.

The unchanged corrected exact-topic client queried20topics and2known service owners without enumerating the graph. It observed21publisher endpoints across16topics; four topics had no endpoint in that1s-settled snapshot: MAVROS State/ExtendedState and navigate/exploration status. Both expected service types were observed. **MAVROS State/ExtendedState subsequently delivered messages**, so snapshot non-observation is demonstrably not evidence of persistent absence. The other3task statuses had endpoints but delivered no status payloads. Missing/raced discovery stays an explicit limitation, not an automatic retry or false PASS.

Before use, the new sampled preflight was tested offline. It injects verbatim original unsafe() and callback_metadata() functions plus the unchanged observer's topic bindings; source/predicate hashes are in sample-manifest.json. It creates no publishers/clients or parameter/control requests. Two explicit scopes were declared before execution:13safety/task/MAVROS channels, then only if clean a separate2odometry-channel measurement. Neither is a full SIL observation or an authorization to bypass stationarity. Every received payload is validated/safety-checked; **only first/latest per channel with callback counts are retained**. This is bounded sampling, not a lossless recorder.

Each scope uses a nominal8s cooperative polling loop,4096callback cap,32action-status entries,4KiB message/49,152byte serialized result caps, unchanged64KiB stdout/16KiB stderr/10s owned-child supervisor/16s transport. The original4MiB maximum and256topic/8per-topic/64total endpoint limits were not increased. Safety scope measured8.005336547037587s due to the existing .025s cooperative spin/check pattern; do not assert exact8.000s coverage or invent an acceptance tolerance. Its supervisor completed8.382169604068622s within the10s bound. Odometry scope elapsed0.1269789938814938s, supervisor0.4724452360533178s. All bounds, actual timestamps, commands/source/raw-output hashes and exit codes retained. No additional live probe after the odometry stop.

## 2. Actual guard, monitor, task and MAVROS observations

Raw safety-state.stdout.txt/odometry-state.stdout.txt, M02R20_OBSERVATIONS.csv and execution-summary.json preserve values, original frames/covariances/headers, wall/steady receipts and optional middleware metadata. Safety sampler counted240callbacks across8of13channels, retaining16first/latest records; task channels supplied no messages. Counts are callbacks received by this tool, not publisher/source counts or transport-loss measurements.

| Channel | Callback count | First/latest observed value and meaning |
|---|---:|---|
| interface/actuation_ready |39 |false / false; native readiness not forced |
| interface/actuation_status |39 |STARTUP_DEADLINE / STARTUP_DEADLINE; current readiness fault status re-observed |
| monitor/state_estimate_timed_out |32 |false / false; any true received value would have stopped this scope |
| monitor/state_health_reason |32 |healthy / healthy; string health does not establish actuation readiness or all F00 safety requirements |
| monitor/pause_escalation_required |32 |false / false; no escalation fault received |
| monitor/pause_intervention_status |32 |Same monitor instance, generation2, active=false, escalation_required=false, deadline_exceeded=false; sequence186149→186180 |
| MAVROS ExtendedState |28 |landed_state1 (ON_GROUND), vtol_state0 at retained endpoints; unsafe non-grounded values would stop |
| MAVROS State |6 |connected=true, armed=false, guided=true, manual_input=false, AUTO.LOITER, system_status3 at retained endpoints |
| takeoff/land/fixed_trajectory/navigate/exploration action status |0each |**NOT OBSERVED**; no active goal observed, but task activity and exclusive control authority UNVERIFIED |

Monitor prefix is /robot_1/behavior/drone_safety_monitor/. Its retained intervention JSON also reports pause_submission_attempts1, pause_response_timeouts0, pause_rejections0, last_pause_result=accepted, pause_acknowledged=true, operator_outcome_unresolved=false, elapsed_wall_s0.250698 and acceptance_budget_wall_s3, authority_scope=monitor_local_requests_only, physical_stop=UNVERIFIED. These are reported monitor-local transaction/history fields; the accepted result cannot be timed as a new R20 transaction from this sample. A pause acknowledgement is not independently verified physical stopping. The reported3s budget is not an invented F00 end-to-end startup requirement or stationarity criterion. Codex sent no pause or task request. Source/middleware/receipt timestamps and monitor sequence are retained separately.

Native STARTUP_DEADLINE plus monitor healthy is not necessarily contradictory: the native startup readiness latch and state-estimate monitor describe different conditions. Historical M03 source/timeline/correction evidence remains in engineering/F00-STARTUP-M03; R20 provides current status, **not a startup reconstruction or proof the proposed startup correction was deployed**. No current init-to-connection/deadline interval or native typed parameter transaction was measured. Correct fail-closed rejection of an unready system is not automatically a F00 requirement FAIL.

State headers progress from38064.319149196 to38069.239149086 at retained first/latest samples; ExtendedState from38063.719149209 to38069.089149089. Header frame IDs are empty. Source-to-wall mappings/reset continuity/freshness thresholds are not calibrated, so no latency, real-time-factor or exact disarmed-time integral is inferred. These are newly received MAVROS/PX4 reports, not independent ground/contact truth. Native and monitor String/Bool channels have no source headers. Callback GID is unavailable and explicit null/reason fields are retained; graph-to-message source attribution cannot be silently assumed.

## 3. Odometry measurement and preserved motion stop

After safety sampling ended without a stop, the separate affected-measurement probe subscribed to the two existing odometry channels. The first message was converted odometry, followed by the unchanged intended stop:

| Field | Actual retained value |
|---|---|
| Topic/type |/robot_1/odometry_conversion/odometry, nav_msgs/msg/Odometry |
| Header / frames |sec38082,nanosec349148793; map / base_link |
| Position m |(-0.002146010985597968,0.008859269320964813,-0.0329742431640625) |
| Linear velocity m/s |(-0.010233993697657531,0.015300150510994127,-0.00782671899138863) |
| Derived norm |0.020002168953214335m/s |
| Covariances |Pose and twist each36zero entries; not calibrated zero uncertainty |
| Outcome |1message, MOTION_UNRESOLVED, child10; stderr empty, no observer exception |

Original unsafe() stores the first position then rejects any nonzero linear component or subsequent changed position. The initial-position equality branch is not the trigger; velocity is. Raw quaternion/angular velocity and receipt/middleware stamps remain in the observation evidence. There is no second independent pose or same-instant truth. The preceding safety state is a separate interval, not a synchronized companion record to this odometry message. Do not merge R13/R19/R20 snapshots into a continuous stationary or landing test, compare map z to ground, or classify the value as noise/true simulator motion without truth.

The direct MAVROS odometry channel was not sampled before the stop. Child10 is the intended diagnostic safety result; supervisor/transport0, cleanupPASS, reaped/proc/group absent, no timeout/overflow/signals. The generic outer wrapper reports its nonzero-child assertion, but the actual child had no exception and emitted the stop record. This is not evidence-capture/cleanup failure, automatic F00 FAIL or REC-01 failure of the frozen independent recorder set. No retry or further live inspection occurred.

## 4. Requirement-level decisions

All29 prior row fields/acceptance criteria and historical evidence are preserved in M02R20_REQUIREMENT_ASSESSMENT.csv, with **one specific supported subclaim and exact missing acceptance evidence for every row**. The29-row source is unchanged in meaning;28NOT TESTED/blocked and MAP-027 historical exclusion. Partial subclaims are not new frozen requirements or additions to the PASS count.

| Original requirement IDs / mappings | Supported R20 subclaim | Why no original PASS/FAIL |
|---|---|---|
| AUT17-K1..K6 / MAP-001..006 |Status endpoints; newly received disarmed/ON_GROUND reports and one odometry sample |No takeoff/result/hover/climb/timing or landing transition, registered AGL/truth or independent disarm proof |
| AUT16-T1..T5 / MAP-007..011 |One estimated pose/velocity/quaternion and grounded reports |No planned route, tracking/altitude/speed/tilt acceptance interval, completed trajectory or independent landing verification |
| Tasking §6 GPS/battery/offboard loss / MAP-012..014 |Monitor endpoints healthy/no received timeout/escalation; connected/armed/mode reports |No authorized fault stimulus/response/independent landing evidence; no fault test performed |
| UAV-09 / MAP-015 |No qualification trial claim |Required trial population/confidence authority still unresolved |
| Tasking §6 watchdog/stop / MAP-016 |Native false readiness/STARTUP_DEADLINE; monitor flags false; diagnostic motion stop ran |No approved stale-source/watchdog stimulus or exact frozen stop-gate evaluation; tool stop is not F00 functional acceptance |
| UAV-08 / MAP-017 |No flight/position command by Codex |No registered whole-flight fence/truth evidence |
| F00-01/REC-01 / MAP-018 |All diagnostic exits/cleanup captured, including intended child10 |Not frozen independent recorder/executor-failure-survival/crash qualification; sampled tool is not a substitute |
| Horizontal/vertical F00-02 fences / MAP-019..020 |No boundary actuation |No registered trigger/recovery/envelope/AGL/truth case; frozen zero-margin limitation preserved |
| R11 C2 / MAP-021 |Raw first/latest/status counts and one stopped odom sample retained |No declared end-to-end zero-loss/source-count/clock-mapped full capture; sampled retention is explicitly lossy |
| R11 C3/C4/C-C / MAP-022 |Current monitor health/intervention reports, physical_stopUNVERIFIED; MAVROS disarmed reports |Exact frozen definitions/windows/independent disarmed-time scoring and functional stimulus missing |
| Tasking §3/§9/XC-04 / MAP-023 |Selected runtime/configuration fingerprints, protected-file preservation and approved RRM deltas |Loaded executable/plugins/source/frozen equivalence and complete configuration identity remain gaps |
| UAV-10 / MAP-024..027 |No physical test; rung4exclusion retained |Physical/RTK/trial evidence absent, separate authority required |
| UAV-11 / MAP-028 |No model reidentification result |No registered sim-to-real trajectory/truth dataset |
| UAV-12/SAFE-02/03 / MAP-029 |Simulator disarmed/ON_GROUND preflight context |No physical compliance/RemoteID/checklist/TRR/flight-stage evidence |

Historical M01-SF01 remains OPEN: current disarmed/ON_GROUND reports do not prove an authorized landing transition or independent disarm/contact verification. M02R13-SF01 remains OPEN with new estimator sample but no motion/noise resolution. No original requirement is failed solely because the guard refuses readiness, task data is silent or the diagnostic stops safely. No original requirement is passed from endpoint discovery/current health alone. Native10s deadline, experimental180s budget, frozen/source-build equivalence, source-clock/truth, REC-01/zero-loss, physical/HIL/flight and independent qualification limits remain unchanged.

## 5. Independent-truth decision and next executable test

No already-active independent rigid-body pose/velocity output has been established. R20 process evidence still has empty ISAAC_SIM_TRUTH_DIR; prior R19 exact simulator-owner query was not observed. This is a precise interface availability gap, not exhaustive global absence proof. M02R20_TRUTH_RECORDING_PROPOSAL.md specifies the existing PhysX getter/file path, candidate /World/base_link/body binding, source fields, initialization-time restart dependency, explicit8s/128records/3MiB recorder budget plus reserved metadata, read-only getter proof and required future qualification. **No proposal change was applied.** Existing defaults64MiB/300s are not silently treated as acceptable8s/4MiB limits.

PD decision: identify an already-active exact-run rigid-body output, or approve isolated qualification and subsequent controlled-startup enablement of the existing opt-in recorder with the small resource-constructor change. No new ROS publisher/control path is proposed. Truth enablement alone would not waive strict estimator-motion stops; any paired acquisition policy still requires evidence-based review. Operational restart, workflow/image/configuration changes and command channels remain unauthorized.

Smallest next **read-only** SIL activity that does not depend on stationarity: qualify and capture a bounded native/monitor status continuity sample on these same publishers with receipt/source sequences, preserving the false-readiness and health distinction; optionally query **exact known task-owner service metadata** from existing source configuration to investigate status silence without goal/control requests. Missing task messages must remain unknown. This can advance startup/readiness and observable authority subclaims while the truth decision is pending; it cannot recover or reset native guard state, prove actuation safety, require a new broad infrastructure milestone or score independent stationary acceptance. Do not automatically repeat the affected odometry measurement after its critical stop. The stopped R20 run is closed with evidence preserved.

## Validation and preservation

125offline tests PASS:10new safety/task/strict-motion tests,4pure-Python existing-recorder getter/no-request/time/record/byte-cap tests and111retained observer/metadata/pairing/stationarity/current-state/cleanup tests. No simulator import/run, hardware or ROS runtime was used by those fixtures. Runtime operations were the3metadata inspections and2explicitly scoped samples only; all5cleanupPASS. Raw source/request/argv/hash/timestamp/exit artifacts retained under evidence/F00-SIL-M02-R20; no retry/live command after the odometry stop.1871protected paths/modes/links, all29 original fields, history, M01-SF01 and7unrelated untracked files preserved. No push or protected/operational software modification. Local commit and PD handoff only.
