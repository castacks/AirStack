# M02-R19 live verification progress

2026-11-29 UTC; ore_proj; baseline5a3f4c7f086d6c2afded948e4581fc36b7c48d5a.

**Live targeted discovery and minimal current-state acquisition succeeded.** All20 configured topics have expected-type publisher metadata (26 endpoints total), both configured service-owner nodes expose the expected service metadata, and MAVROS reported connected/disarmed/ON_GROUND. Independent simulator truth/stationarity remains unresolved, so no full SIL-02/03/04 observation was admitted. Original requirement classifications remain0 verified,0 failed,28 blocked/not tested,1 preserved exclusion.

## Current target and provenance

Fresh bounded target inspection verifies host bd3136cd8e5e432f-f0ef8a08b1784733; robot389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb and Isaac8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524 running/unpaused/not restarting. Images remain robot sha256:77e4cfc05630e9897b4146b50b8230bc0bd34efe9b363271e812e19dfedc5c33, Isaac sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf. Raw mounts/configuration/state preserved in target.stdout.txt.

MAVROS66505 retains Jazzy/domain1/robot_1, use_sim_time and FCU udp://:14541@172.31.0.200:14581; native66506, Isaac38162 single-PX4 Pegasus launcher and PX4 SITL67413 instance1 remain consistent. This is the selected simulated chain, not a universal physical/network-isolation claim. OSMO workflow airstack-live-replan-ore-proj-one-gpu-4/task workspace remains PD-designated with current host/container continuity. No fresh OSMO run-record/spec attestation was obtained; Docker image/container metadata is not substituted for submitted workflow identity or loaded-source equivalence.

Executed corrected R18 child SHA256 **5d06218ee62bfc83240cf04d7477c10b0ae70a85ef37d82563bc4ab5754584a6**, module40948e764700958c82103718de0ceccddaf1f6ed15b1f6f7cf878915a0173865, verified against retained offline-tested manifest. It includes16/24byte GIDs. The historical R18 disabled manifest and failed source remain unchanged; current R19 authority is recorded separately in execution-budget.json/source-identity.json. One primary targeted attempt;0 compatibility retries,0 critical stops.

## Actual endpoint availability

M02R19_ENDPOINT_INVENTORY.csv and raw targeted-endpoints.stdout.txt retain every returned topic/type/publisher node/namespace/GID, duplicate marker and count. Snapshot fields are metadata, not proof of message delivery or exclusive control.

| Configured endpoints | Publishers | Result |
|---|---:|---|
| MAVROS State, ExtendedState, local_position/odom |1 each |Expected mavros_msgs/State, ExtendedState, nav_msgs/Odometry metadata |
| Converted odometry |2 |nav_msgs/Odometry; native conversion node plus bareDDS identity, not assumed one source |
| Native actuation_ready/status |1 each |Expected Bool/String metadata; values not sampled in R19 |
| /clock |1 |Clock publisher named _World_base_link_PX4MultirotorGraph_robot_1_ROS2PublishClock in /; no R19 clock payload |
|5task action-status channels |1 each |GoalStatusArray metadata; no current goal status sampled or authority exclusivity proved |
|4safety-monitor status channels |1 each |Expected Bool/String metadata; no current monitor values sampled |
| Raw lidar |1 |PointCloud2 metadata; prior missing-publisher observations are not persistent absence proof |
| Left camera |2 |Image metadata, simulator writer plus bareDDS identity; no frame timestamp/payload captured |
| /tf, /tf_static |4,2 |TFMessage metadata; actual transform chain/time registration not measured |

The exact service-node queries returned `/robot_1/interface/robot_command` as airstack_msgs/srv/RobotCommand from robot_interface in /robot_1/interface, and `/robot_1/trajectory_controller/set_trajectory_mode` as airstack_msgs/srv/TrajectoryMode from trajectory_control_node in /robot_1/trajectory_controller. Metadata only: **no service client/request/parameter transaction**.

Some graph identities are `_NODE_NAME_UNKNOWN_`/`_NODE_NAMESPACE_UNKNOWN_` and `_CREATED_BY_BARE_DDS_APP_`; raw placeholders and GIDs are preserved rather than invented ROS node identities. Converted odometry native endpoint GID010f4bc8494f5f6a0000000000001603 and bareDDS GID010f4bc8564fa47f0000000000000103 are distinct. This is multiple observed data publishers, not proof of competing vehicle controllers, duplicate payloads or operational fault. DDS routing may account for a bare endpoint, but attribution is unverified; do not silently select one as the only source. Callback metadata below lacks GID, so graph-to-sample attribution is not established.

No whole ROS graph was enumerated.20topics are below unchanged256bound; per-topic8/total64endpoints,2service owners/32services per owner, bounded identities/types/serialization maintained. One1s discovery settling window,5s cooperative query deadline,10s owned-child parent/16s transport. Raw result10,566bytes, parent1.3915132770780474s. Child/supervisor/transport0, cleanupPASS/reaped/process/group absent. This resolves the targeted diagnostic's selected live compatibility defects without upgrading F00 requirements.

## Independent-truth findings

Running Isaac environment still reports ISAAC_SIM_TRUTH_DIR="". Checked-in pegasus_app.py initializes existing PhysicalTruthCapture only for a nonempty directory; the recorder additionally requires an enabled capture request. This supports source-disabled opt-in recording in this environment, not a direct observation of imported object state or a global file-absence claim. No variable/request was written, recorder activated or publisher added.

One separate bounded **source-bound candidate** query checked `simulator_vehicle_1` in namespace `/`, domain1, derived from ROS2Backend's create_node name and single vehicle_id1 source. Typed NodeNameNonExistentError was recorded as NODE_NOT_OBSERVED with query/raw identity/exception; it is an expected discovery limitation, not a critical stop. No repeated query. Other domains/names/alternative producers were not exhaustively scanned. ROS2Backend source can publish pose/world/body velocity, but class availability does not establish instantiation. Source OGN PX4 node supplies PX4MavlinkBackend and NodeBase installs that backend; no active independent physics-state publisher is established.

Current20-topic channels are estimator/control/sensor/clock/TF metadata, not independent rigid-body truth. MAVROS local_position/odom is PX4-derived; conversion defaults to republishing that estimate. Camera/lidar messages and TF are not independently registered vehicle pose/velocity/contact truth merely because they originate in the simulator. No HIL_STATE_QUATERNION stream or exact-run ULog/truth series was sampled. Loaded-source/firmware equivalence limitations remain.

## Actual current vehicle-state evidence

A separately scoped **two-channel initial-state preflight**, not a full SIL observation, subscribed only to the now-discovered State/ExtendedState endpoints. This is the initial state acquisition authorized by R19 Task2/standing read-only scope; it neither tests motion nor bypasses a full observer stop. The unchanged reviewed observer's unsafe() and callback_metadata() functions were extracted verbatim, hashed and injected into the disposable client. No operational observer/source changed. State acquisition can return reports without declaring stationarity or admitting full telemetry; all other channels remain unmeasured, not deemed safe.

The preflight allows maximum8s,16messages,4KiB per encoded message/49,152byte result, same10s parent/16s transport and64KiB/16KiB output caps. It terminates on first unsafe/disconnected/armed/non-grounded/malformed/oversized record and when both state channels are acquired. No commands/clients/publishers; no retry. Source/state-scope.json retain full identity, bounds and predicate hashes. Offline fake-ROS tests covered safe/missing/armed/non-grounded/malformed/oversized cases and cleanup before use.

Actual raw initial-state.stdout.txt retains4messages/2,821bytes:3 ExtendedState and1 State. Recorder elapsed1.5881186770275235s, supervisor2.0848869460169226s, stop_reasons empty/missing_topics empty; cleanupPASS, child/supervisor0, reaped/proc/group absent. This is not an8s stationary dwell, full SIL run, calibrated source freshness check or lossless recorder.

| Field | Recorded report |
|---|---|
| MAVROS State |connected=true, armed=false, guided=true, manual_input=false, mode=AUTO.LOITER, system_status=3 |
| State header |sec37522,nanosec279161311; empty frame_id |
| State observer receipt |wall1795931106267166066ns, monotonic1504968844844606ns |
| ExtendedState |landed_state=1 (ON_GROUND), vtol_state=0 in3messages |
| ExtendedState header sequence |37521.679161325 →37521.859161321 →37522.039161317 |
| Optional callback identity |GID null/UNAVAILABLE/missing_or_null, not fabricated |
| Middleware timestamps |Source/received retained per record; domain not equated to source headers |

These are newly received consistent MAVROS connected/disarmed/ON_GROUND reports, not independent rigid-body contact or mathematical zero motion. Source headers progress across the3landed reports; source-to-wall epoch/offset/freshness tolerance is unqualified and no latency or real-time-factor verdict is derived. State and ExtendedState are asynchronous reports from the same MAVROS/PX4 chain, not independent truth. AUTO.LOITER/guided do not by themselves establish an active goal, permission to actuate or competing authority. No goal cancellation/mode/ARM/DISARM/LAND request occurred.

## Measurement admission and requirement-level verdicts

**No full SIL-02/03/04 observation was admitted.** Independent truth/frame/clock/ground/uncertainty and stationary interval remain unavailable. The R13 single estimator speed0.004513189009753985m/s remains unresolved between actual simulated motion and estimator error; current disarmed/ON_GROUND reports do not resolve it. No arbitrary velocity threshold/dwell/clock tolerance introduced. Strict unchanged observer still stops on nonzero estimator velocity/changed position, armed/disconnected/non-grounded/task/monitor/integrity faults. Native readiness, guard/monitor status, odometry, task status, sensor stamps and TF payloads were not sampled in this R19 initial-state preflight.

| Original evidence area | R19 contribution | Verdict / still missing |
|---|---|---|
| SIL-01 configuration identity |Fresh selected host/container/image/process/domain/FCU evidence |Partial; loaded binary/plugins/params/frozen source equivalence not established |
| SIL-02 interfaces |20expected topic types/26publisher endpoints;2expected services; actual State/ExtendedState delivery |Partial interface/connectivity evidence; no original task/action/control-service functionality acceptance |
| SIL-03 / MAP-021 |Clock/sensor/TF endpoints exist; raw State/ExtendedState source and receipt timestamps retained |Original completeness/timing/truth/zero-loss criteria NOT TESTED; no paired time/TF/odom/sensor series |
| SIL-04 / MAP-011,016,022 safety/landing contexts |New connected/disarmed/ON_GROUND reports and diagnostic cleanup |Grounded preflight context only; no independent stationary truth, exclusive authority, readiness/monitor or interlock stimulus/landing sequence |
| All other original mappings |No qualifying trajectory/fault/performance/physical test |Unchanged NOT TESTED or historical exclusion |

M02R19_REQUIREMENT_ASSESSMENT.csv preserves all prior original fields/criteria and adds evidence contribution/missing data/verdict. Counts remain0verified/0failed/28blocked-not-tested/1preserved exclusion (MAP-027). Blocked is an execution overlay, not a second population. A pre-existing frozen acceptance criterion is not passed solely by diagnostic success or a single state acquisition.

M01-SF01 remains OPEN: current disarmed and ON_GROUND reports do not demonstrate the future landing transition, independent disarm verification or ground/contact truth. M02R13-SF01 remains OPEN. Native STARTUP_DEADLINE/unchanged10s guard/experimental180s startup budget, REC-01/zero-loss, source/build/frozen equivalence, physical/HIL/flight, registered independent truth and independent qualification limitations remain. No prior failed release or evidence was reinterpreted retroactively.

## Next smallest executable activity / operational decision

The meaningful R19 milestone is achieved: corrected discovery validated live and previously missing current vehicle-state evidence acquired. No broad diagnostic infrastructure work is needed next. Under standing read-only authority, the smallest further substantive preflight is a similarly bounded guard/safety-monitor/task-status sample using already-verified endpoints, retaining exact unsafe predicates; it can characterize readiness/observable authority but **cannot** establish stationarity or admit a full run by itself. This is a recommendation, not an automatic second full capture or flight release.

For stationarity specifically, the missing dependency is an **already-active exact-run independent rigid-body pose/world-velocity output for robot_1**, including producer/prim, units/frames/ground and simulation-time association. If an existing output can be identified by the operator, read it with bounded paired odometry/state capture after qualification. Otherwise PD must decide whether to authorize qualification/enablement of the already-existing PhysX recorder at a controlled future startup. That would be a separate operational configuration/capture change; R19 does not perform it or assume approval. Do not replace truth with PX4 estimates, label the small R13 velocity noise, drop motion monitoring, or turn on a simulator publisher under read-only scope.

All111 offline tests PASS (6initial-state tests plus105existing targeted/metadata/pairing/stationarity/observer/callback/discovery/cleanup tests). All5bounded runtime diagnostics cleanupPASS; no retries or critical stops, no F00 changes, workflow actions, physical actuation, flight/control-service calls or push. All29 mappings,1871 protected paths, history and7unrelated untracked files preserved. Raw commands/source hashes/timestamps/exit codes and SHA256SUMS retained in evidence/F00-SIL-M02-R19. Local commit and return this live progress milestone for PD review.
