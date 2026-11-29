# M02-R14 — odometry interpretation and stationarity proposal

2026-11-29 UTC. Branch ore_proj; baseline 72c4e98ea3166f937e63cba6513471223f8321b0. Offline source/retained-evidence review only. No runtime query, live observation, simulator/container action or operational source change.

**Decision: actual motion versus estimator error remains UNRESOLVED.** R13 establishes nonzero estimator-reported velocity, not displacement or simulator motion. It is unsupported to label this noise. A defensible conditional stationarity method is prepared, but numerical operating limits and independent contemporaneous truth are not qualified. A complete SIL-02/03/04 observation remains BLOCKED; no repeat is released.

## Retained R13 measurement

Original telemetry/end/supervisor remain unchanged. Full-precision extraction, both 36-element covariance arrays, orientation, timestamps and SHA-256 are in RRM/evidence/F00-SIL-M02-R14/r13-extraction.json. Source is RRM/evidence/F00-SIL-M02-R13/telemetry.jsonl.

| Quantity | Recorded value / interpretation |
|---|---|
| Channel/type | /robot_1/odometry_conversion/odometry; nav_msgs/msg/Odometry |
| Position m | (-0.0029962880071252584, 0.0033496066462248564, -0.05281829833984375) |
| Linear velocity m/s | (0.0028906998593310022, 0.0031236045437304924, 0.001501940083829611) |
| Derived velocity norm | 0.004513189009753985 m/s; rotation preserves norm if the frame transform is valid |
| Frames | header map; child base_link. Labels alone do not register the simulator world/body or ground |
| Source header | sec31706/nanosec809291297, domain not independently aligned |
| Middleware source/receive ns | 1795923089984796278 / 1795923089984937251 |
| Observer wall/steady receipt ns | 1795923090014223692 / 1496952591901883 |
| Pose/twist covariance | Both 36 zero entries; not a calibrated uncertainty bound or proof of noiseless estimation |
| Coverage | One message; recorder ended after0.21070130006410182s, not an8s stationary window |

unsafe() in RRM/scripts/f00_sil_observer.py:116-135 records initial position then rejects changed position OR any nonzero linear component, with nonfinite values independently fatal. In this first sample initial position equals itself; the nonzero velocity branch is the precise MOTION_UNRESOLVED trigger. Position z is not AGL. There is no second pose, independent rigid-body sample, fresh armed/landed status or contact record. Integrating this single speed across8s would assume persistence and is not a displacement measurement.

The source interface.launch.py:48-51 defaults its input to /robot_1/interface/mavros/local_position/odom; lines115-135 configure conversion OVERWRITE/map/base_link/restamp_now_post=false. odometry_conversion.cpp:104-156 copies the input, supports TF or frame overwrite, applies configured orientation rotations and optional restamping, then republishes. OVERWRITE changes labels rather than establishing a physical frame transform. This is a source-derived prospective chain, not proof of R13's loaded conversion configuration or upstream estimator covariance. No noise model, uncertainty, stationary dwell or bias distribution follows from the one sample.

R13 child10 is the intended diagnostic stop, not an observer exception. Independent supervisor cleanupPASS/reaped/process-group absent remains valid. This attempt never reached the graph-worker trigger. No new F00 software defect or original requirement PASS/FAIL is established.

## Independent-truth availability

Source hashes are in source-manifest.json, at the declared baseline. These are checkout identities, not loaded-code equivalence. Retained R9/R11 partial sensor/clock/TF observations and R13 single odometry observation contain no paired rigid-body truth window. No matching R13 ULog/vehicle-local-position series is supplied. Historical startup or another run's pose cannot fill this gap.

| Candidate | Source evidence | Availability / limitations |
|---|---|---|
| Direct simulator rigid body | Pegasus vehicle.py:365-404 reads body pose and world linear velocity from dynamic-control/PhysX; state.position/linear_velocity derive from these | Independent of PX4 estimation in source; R13 values, exact prim, units/world registration and effective loaded source UNVERIFIED |
| Existing opt-in truth files | launch_scripts/physical_truth.py body_record:14-31 and sample:261-313 retain rigid-body pose/velocity, sensor state, sim_time_s, wall/steady receipts, backend clocks, recorder hash/sequence | Existing source can supply the needed pair if already enabled and recording the exact vehicle/run. Not established for R13. No contact/landed field; sensor_state is the same physics path, not a second independent truth source |
| Truth enablement | pegasus_app.py:339-351 requires ISAAC_SIM_TRUTH_DIR at initialization, then samples after world.step around744-758. Recorder uses explicit request/capture controls | Do not set env, write trigger/request files, inject code or restart under R14. A source feature is not an active read-only endpoint |
| Pegasus ROS state | ros2_backend.py:138-144 publishes PoseStamped/TwistStamped with namespace+vehicle-id+configured suffix; update_state:218-260 uses state.position and body/world velocity | Exact names must be discovered from existing configuration, never guessed as /robot_1/state/*. pub_state and individual publish flags may disable them. NodeBase.create_multirotor:198 installs the supplied backend; PX4 node supplies PX4MavlinkBackend, so ROS2 backend existence is not guaranteed by its class being present |
| PX4 local position / MAVROS odometry | interface launch source defaults to MAVROS local_position/odom; existing observer also subscribes that channel | Estimator cross-check, NOT independent truth from the simulator. Retained valid ULog can be read offline if supplied, including validity/reset/time fields; no PX4 console or subscription commands issued here |
| MAVLink truth helper | px4_mavlink_backend.py:830+ defines send_ground_truth/HIL_STATE_QUATERNION | Method definition is not evidence of invocation or a passive recorded stream. Not an instruction to request/enable messages; simulated truth shares physics provenance |
| Ground / contact | No paired contact truth in R13; fresh MAVROS State/ExtendedState required alongside independent world/ground registration | ON_GROUND alone is an estimator/state report, not independent contact or zero motion. No universal ground-z constant assumed |

Clock registration must retain simulator time, physics/backend counters if available, source headers, receipt steady/wall, and reset/sequence identities. ROS state stamps use node.get_clock(); backend _current_utime increments from dt. Receipt proximity and similar timestamp magnitudes do not establish common epochs or freshness. Match the same vehicle and interval; establish mapping/offset/drift/reset behavior and conservative alignment error before comparison. MAVROS local-position time may be converted from FCU time; do not subtract R13 header from Unix receipts as latency. No source timestamp tolerance is invented here.

## Proposed stationarity criterion — for PD review

This is a measurement/admission contract, not a new frozen F00 requirement and not an observer policy patch. The original29 mappings do not establish an applicable numerical estimator-at-rest velocity tolerance, simulator stationary resolution, max sample gap or clock-alignment budget. Existing flight/trajectory performance limits and synthetic test values cannot be repurposed for stationarity. Review of the preserved29-row requirements/criteria does not establish a qualified numerical tolerance for this estimator stationarity gate. Existing trajectory-performance limits are not stationary-estimator limits and cannot be substituted. All numerical operating limits below remain UNSET pending supporting evidence and PD review.

1. Bind independent truth to the exact simulator run/vehicle rigid body, world scale, body offset and registered frames. Obtain at least two progressing independent poses with direct velocities across the whole requested observation interval. For a future8s capture require coverage of that8s interval, bounded sampling gaps and no pause/reset. Two endpoints alone cannot rule out excursion/return; retain intermediate samples and establish sample-rate/dynamics coverage. This proposal verifies sampled stationarity only, not unobserved continuous behavior.
2. Require fresh connected=true, armed=false, landed_state=ON_GROUND, registered ground/contact evidence as available, plus consistent source/header/receipt domains and explicit maximum age, gap and alignment error. Missing/unsafe/contradictory evidence stays UNRESOLVED and denies admission. No task/authority or other release condition is waived by stationarity.
3. Select displacement limit D and speed limit V from a cited governing criterion or an explicitly approved engineering admission contract. Derive conservative norm-error bounds ep and ev from simulator precision/resolution, frame/ground registration, clock skew and dynamics, and measurement validation. Zero covariance is not ep=ev=0. Timestamp skew contributes position error through bounded motion; velocity skew needs a justified acceleration bound. Establish estimator bias/noise from paired time series, not one sample or an arbitrary sigma multiplier. Where distributions or bounds are absent leave the contract unset.
4. For each truth sample i, evaluate di=norm(pi-p0), vi=norm(velocity_i). A conservative displacement error is ep_i+ep_0; velocity error is ev_i including registration/time effects. STATIONARY_WITHIN_CONTRACT requires di+ep_i+ep_0<=D AND vi+ev_i<=V for every sample and all entry evidence. A lower bound max(0,di-ep_i-ep_0)>D or max(0,vi-ev_i)>V supports MOTION_SUPPORTED relative to this contract. Overlap yields UNRESOLVED. Registration/clock/state contradictions deny admission even if some bounds suggest movement. These are interval claims with qualified inputs, not exact mathematical zero motion or system acceptance.
5. Compare estimator pose/velocity against truth after proper body/world conversion and time alignment. If independent truth supports stationarity while estimator retains a residual, report estimator-level discrepancy. Calling it noise additionally requires repeat/time-series/statistical support and exclusion of bias, frame/time conversion and real micro-motion. If truth supports motion, quantify it. R13 cannot be classified under either branch without the missing independent evidence.

stationarity_reference.py is an OFFLINE executable proposal for the truth-bound portion of this contract. It consumes pre-registered inputs and externally justified budgets; provenance flags are explicit assumptions, not evidence verification. It does not derive uncertainty, register clocks/frames, validate ground geometry, estimate noise or provide a runtime release. It always reports runtime_release=false/observer_policy_changed=false and is never imported by the observer. Only synthetic fixtures have numerical budgets.

## Safety policy and next executable measurement

**Existing observer unchanged.** Even a STATIONARY_WITHIN_CONTRACT offline result cannot stop its strict any-nonzero-velocity/changed-position safety gate firing. Therefore the existing observer cannot presently be relied on to complete8s with R13-like odometry. A stationarity analysis and any future safety-policy correction need separate PD review, scoped implementation and regression validation. Do not silently drop odometry, disable a stop, suppress contradictory data or treat a measurement authorization as a full SIL release.

Smallest next action: inspect only already-existing exact-run truth outputs/configuration or verified existing passive pose+world-velocity publisher bindings. If no such source is already active, the material blocker is **no identified, contemporaneous independent rigid-body truth endpoint/file for robot_1**. Request the exact active truth file path/producer and vehicle prim or publisher configuration; do not assume activation is read-only. If it requires instrumentation or restart, report that need for separate authorization rather than implementing infrastructure.

Once an existing truth source is verified, propose one separately released bounded paired characterization: maximum8s/4MiB using reviewed owned-child cleanup; read only truth pose+velocity, matching odometry, MAVROS State/ExtendedState and clock/header/receipt metadata. No command/service calls, parameter requests, capture activation or simulator changes. Require exact target/source identity, current simulation path/authority/intervention and output bounds. If accessing existing truth requires a different client, qualify its bounds/cleanup offline first. At least two truth samples are needed to identify displacement; full interval samples are needed to support sampled stationarity. This paired measurement needs its own reviewed diagnostic scope because the current observer stops on the first nonzero estimate. It is NOT a released repeat and cannot be represented as complete SIL-02/03/04.

After paired evidence and an approved numerical contract, decide whether the estimator discrepancy justifies a separately reviewed observer policy amendment. Retain immediate stops for armed/non-grounded/disconnected/active-task/monitor faults, actual/uncertain motion, corrupt/nonfinite data, bounds or cleanup failure. No arbitrary velocity tolerance proposed.

## Gates, traceability and limits

| Gate | Disposition | Evidence / reason |
|---|---|---|
| R13 extraction and exact stop reproduction | PASS | Immutable original record; offline unsafe() regression |
| Truth source design trace | PASS (source inspection only) | Source manifest and paths above |
| Exact-run independent truth / registration | BLOCKED | No paired truth, ground or clock mapping |
| R13 actual motion versus noise decision | INCONCLUSIVE | One estimator sample, covariance unqualified |
| Criterion implementation/offline regressions | PASS:72 tests across6 suites | Synthetic bounds only, no operating-limit approval |
| Operational numerical stationarity contract | BLOCKED | D/V/uncertainty/time/gap justification unset |
| Complete next SIL-02/03/04 observation | BLOCKED | Truth/admission issue; unchanged strict observer; separate release required |
| M02B flight / HIL / independent qualification | BLOCKED | Unchanged authorization and qualification limitations |

M02R13-SF01 remains OPEN: measurement/admission unresolved, no F00 defect inferred. Historical M01-SF01 landing remains OPEN with future independent disarm+ON_GROUND verification, untouched. R14 overlay preserves every original field of29 R13 requirement rows (28 NOT TESTED, one original exclusion), adding only evidence/limits; no new requirement PASS/FAIL. MAP-021 truth/frames/timing, MAP-016/022/029 safe-state/monitor/grounded evidence receive characterization context, not acceptance. Native STARTUP_DEADLINE/10s, experimental180s startup budget, source/binary/frozen equivalence, zero-loss/REC-01, physical isolation, flight/HIL and independent review limitations remain unchanged. No data from separate attempts is combined into a complete observation.

All72 offline tests passed (14 new criterion/stop tests;58 unchanged observer, metadata, graph, discovery and supervisor tests). Raw offline test commands, stdout/stderr, exit codes and SHA256SUMS are retained under RRM/evidence/F00-SIL-M02-R14. Tests include exact R13 stop, stationary/moving/missing/stale/contradictory truth, uncertainty, bad state, malformed inputs, existing output/default-deny/discovery/callback/cleanup regressions. No original evidence, protected source or unrelated untracked input is changed. Local commit only; stop for PD review, no live repeat or push.
