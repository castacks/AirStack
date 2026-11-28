# M02 initial F00 SIL procedures
2026-11-28 UTC. **Executable procedures prepared for review; no live card executed under this directive.** CFG-F00-M02-OBS-01 is the identified existing SUT; CFG-F00-M02-START-01 is the separately authorized corrected fresh-start candidate. Runtime verdicts currently NOT TESTED; execution entry BLOCKED where listed. This is F00 verification, not another standalone guard-host demonstration.

## Test identity and verdict controls

Use fully scoped IDs F00-M02-SIL-01..06. They implement the NEW directive's numbering:01 startup,02 interfaces,03 sensors/clocks,04 grounded readiness/safety,05 AUT17 simulated flight,06 AUT16 trajectory. Legacy M01 `SIL-04` was AUT17 and maps to NEW05; legacy `SIL-05` maps to NEW06. Legacy SIL-06R recorder and SIL-06F fault tests remain distinct and are NOT the new trajectory card. No historical test/mapping identifier or result is rewritten. The roadmap's phase plan is unchanged; any old nominal SIL-04 reference is read through this crosswalk.

Allowed new verdicts: PASS, PASS WITH LIMITATIONS, FAIL, BLOCKED, NOT TESTED, NOT APPLICABLE. Historical INCONCLUSIVE labels remain historical. Use BLOCKED for missing mandatory evidence/criteria/authority and NOT TESTED for unexecuted measurement. PASS WITH LIMITATIONS requires its explicitly scoped criterion to be met; it cannot conceal a missing mandatory acceptance input. Correct fail-closed rejection of an unready environment is not automatically an original requirement FAIL. Separate every infrastructure/observation result from F00 requirement and qualification decisions.

For each card create one immutable run/attempt ID, link original requirement/test IDs and source, SUT/source/image/config/epoch identity, predeclared window/criteria, exact command/stimulus, UTC/monotonic/header/PX4/middleware clocks as available, raw logs/telemetry and byte/loss status, calculation/evaluator SHA, observed transitions, exits/cleanup, verdict/limitations and anomalies. Preserve aborted/failed/partial episodes. No task/control/parameter request is hidden in an observation procedure.

## Exact prepared observation procedure — Session A only after release

Prerequisites: PD authorization references M02_EXECUTION_AUTHORIZATION_REQUEST.md, actual workflow/target/owner, verified containment/operator stop arrangements, approved unique run ID/output and named sensor selection. Authorization explicitly permits initial-state acquisition without presuming the vehicle is already disarmed; no live client is created before non-state entry checks pass. Current simulator/container running state is not permission. If blocked, STOP before the following commands.

Local preparation after approval: create a NEW run directory, copy the two request objects from M02_OBSERVATION_REQUESTS.json into capture.request.json and interface_graph.request.json, replace APPROVED-RUN-ID with the approved safe unique ID, retain the final JSON/source/supervisor hashes and check source length<=65536. No code/limit/endpoint changes are implicit. The sensor_header_template is NOT a request: replace selected=[] with the exact reviewed list of up to4 (topic,type) pairs from SIL-02, validate its fixed allowlist/prefix, and record/approve its bound source SHA before use; empty/default refuses before ROS import. Do not discover-and-subscribe arbitrary sensors automatically.

The exact transport form for each approved request is below. These are **future approved commands, NOT executed here**. rrm_m02_run_dir must name the approved new local run directory; no implicit overwrite or retry. Use request capture, then interface_graph, then optional sensor_header ONLY if prior results have no stop condition and the selected sensor scope was approved. A stop in the first client ends the session; do not run the remaining clients to fill missing evidence. The optional sensor request must be bound/reviewed BEFORE this60s session (and confirmed against the new graph). If only the new graph can supply its binding, omit the third client and prepare a separately approved sensor-observation continuation; do not pause indefinitely for approval or extend/retry the session.

```bash
rrm_m02_robot=389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb
rrm_m02_run_dir=/root/AirStack/RRM/runtime/APPROVED-RUN-ID
rrm_m02_request=capture
# The approved executor records timestamps/argv/exits; default requests do not start SUT software.
timeout --signal=TERM --kill-after=1s 16s docker exec -i \
  -e ROS_DOMAIN_ID=1 -e ROBOT_NAME=robot_1 "$rrm_m02_robot" \
  /bin/bash --noprofile --norc -c \
  'set -e; source /opt/ros/jazzy/setup.bash; exec python3 -B -c "$1"' \
  rrm-m02-observer "$(cat RRM/scripts/m02a_owned_client.py)" \
  < "$rrm_m02_run_dir/$rrm_m02_request.request.json" \
  > "$rrm_m02_run_dir/$rrm_m02_request.supervisor.json" \
  2> "$rrm_m02_run_dir/$rrm_m02_request.transport.stderr"
```

Each request is one diagnostic child under the original12s supervisor; capture8s, graph0.5s discovery, sensor<=8s total including discovery. Up to3 planned observations, entire client envelope<=60s; no automatic retries. An outer timeout only bounds the exec client; it does not prove remote cleanup. Require supervisor child_reaped=true, child_proc_absent=true, owned_group_absent=true, no overflow and the intended child status; parent exit0 alone is insufficient. Child10 is a stop observation,21/nonzero a capture/error, not an accepted test. Any missing report is BLOCKED/cleanup unverified; notify PD, do not signal the SUT or re-exec.

Capture writes only /tmp/rrm-f00-m02-first-grounded-APPROVED-RUN-ID/telemetry.jsonl and its own marker files (4MiB cap). Retrieve that exact new directory under separately approved bounded read-only transport, record raw file SHA/bytes and inspect the capture_end count/stop reasons; do not assume stdout summary contains all telemetry. Graph/sensor output is bounded within supervisor stdout and retained as exact base64/hash data. No generic B1 run_trial.py/launch_observed.py, parameter requests, recorder activation inside Isaac or goal dispatch belongs to Session A.

## SIL-01 — Startup and initialization

Purpose: MAP-023 configuration/startup evidence plus diagnostic startup behavior, not a fabricated end-to-end SRS requirement. Inputs: declared source/loaded image/binary/configuration, namespace/domain, existing bounded startup logs and native readiness/status stream. In Session A, capture current configuration/status and compare with the source contract; preserve existing startup history without restart. Record process/image/source associations VERIFIED/DIFFERENT/UNVERIFIED and distinguish old log time from current receipt. Do not report an existing process as a newly observed startup.

Session B, only under separate exact protected-change/build/start authority: verify accepted M04A patch hashes and only reviewed F00 entry delta; hold autolaunch, target-build interface_bringup only, verify native hashes unchanged, exclude old native/MAVROS instances, arm the approved recorder (not the vehicle), and release exactly one canonical desktop/core/full_default graph with the gated entry. Record helper origin/elapsed/result/exit, process construction bounds, native configuration/transaction/status and independent current state across the full declared startup window.180s dependency wait remains experimental; native10s default unchanged. No automatic retry/reset or larger timeout on failure.

Acceptance: declared configuration and identity criterion MAP-023 needs approved deltas and adequate provenance. Source-backed INIT/READY/typed DOUBLE1.0 inference requires accepted loaded-source correspondence; direct native typed Set/Get is NOT supplied by graph discovery or fixture logs. Correct withholding on observed unsafe/missing dependencies is the expected fault behavior; do not inject faults here. Missing new-start transitions -> NOT TESTED/BLOCKED, not startup PASS. Expected current historical failure may be observed as STARTUP_DEADLINE; report it, not a new guard state-machine defect.

## SIL-02 — Interface connectivity

Use capture and the prepared graph source; no service request or action goal. Verify domain1/robot_1, single intended MAVROS/native identities and exact types: MAVROS State/ExtendedState, nav_msgs/Odometry, Bool actuation_ready/String actuation_status; task_msgs/action TakeoffTask,LandTask,FixedTrajectoryTask at /robot_1/tasks/{takeoff,land,fixed_trajectory}; airstack_msgs/srv RobotCommand and TrajectoryMode names from source; MAVROS parameter-service types GetParameters/SetParameters. Collect publisher node/namespace/GID and names/types for sensors, estimator and controller seams. Compare source contract in M01 integration map with current observations and log connection/time events.

PASS can cover an explicitly declared interface discovery/connected observation criterion only when fresh matching data and identities are present; this does not prove callback execution, flight authority, typed parameter transaction or readiness. Missing/ambiguous/multiple providers and absent data -> BLOCKED for the affected claim. Active/pending/competing authority, disconnect after observed connection or unexpected targets -> stop. Absent goal messages do not prove exclusive authority. No ARM/SET_MODE/robot_command/trajectory_mode or task requests. Existing TakeoffTask may arm/request offboard internally; never invoke it to test grounded discovery.

## SIL-03 — Sensor and clock integrity

Bind exact sensor names/types after graph review; use the prepared bounded header template and existing clock/odometry capture. Identify each stream's actual sensor/rigid-body relationship, header frame, units, publication count, header-step min/max/nonpositive counts, middleware source and wall/monotonic receipt; clock resets/epoch changes are anomalies requiring new registration. Preserve first2/last2 header records and total callback statistics with the declared retention limit. Camera/point-cloud pixels/points are not retained by this diagnostic. Do not claim full raw-sensor coverage or MAP-021 zero loss.

Compare /clock, source headers and receipt clocks without subtracting unlike epochs. Review URDF/sensor extrinsic source and actual TF/world/map/base_link relationships; obtain approved independent rigid-body/ground-reference evidence before scoring AGL/motion. The current template does not acquire TF or independent truth; those are named remaining inputs, not inferred from odometry or static source. Check estimator input availability from actual configured topics/types and publication observations; do not equate advertised sensor with estimator consumption. A separately authorized passive TF/truth observation or existing validated record is needed to close those subclaims. No activation writes to physical_truth capture.json, sensor mutation or clock reset in this session.

Publication/type/header statistics may be characterized with PASS WITH LIMITATIONS for that narrow declared source-interface criterion; time calibration, full frame/extrinsic consistency, independent truth and completeness remain BLOCKED if not measured. No maximum latency/jitter/estimator RMSE threshold is invented. Relevant original MAP-021/023 and AUT17/AUT16 supporting rows retain their criteria. Stop on nonfinite/contradictory data, reset/mixed body/epoch, type conflict, sensor data failure or unsafe motion; preserve measurements even when they cannot be scored.

## SIL-04 — Grounded readiness and safety

Use current State(connected/armed), ExtendedState(landed), native Bool/String guard, task statuses and independent truth. Verify observable native readiness only through its own outputs, expected unchanged guard checks/configuration and accepted transaction evidence. Do not force readiness, reset a latch or issue a negative control request to test rejection. Existing pure unit/reference results support source interpretation, not live interlock proof.

Readiness requires fresh consistent connected/disarmed/ON_GROUND and declared safety/authority/truth inputs. Native500ms receipt/readback freshness is an implementation contract; define any other monitor/terminal window before scoring rather than borrowing it as a universal F00 tolerance. False/STARTUP_DEADLINE blocks readiness; correct safe rejection is not automatically a requirement FAIL. Missing exclusive authority/physical exclusion/independent motion evidence -> BLOCKED. No simulated flight.

Stop-control design is in M02_EXECUTION_ARCHITECTURE.md. Actual PD stop availability/effects are not demonstrated. This card's stop-behavior subtest is NOT TESTED and cannot pass from a diagnostic timeout. To demonstrate SUT interruption, obtain a separately explicit grounded stop/cancellation decision naming exact workflow/resources, pre-state, evidence captured outside the stopped resource, operator and post-checks. The current Session A request includes NO such action. Never infer disarm/landing from vanished streams. A successful demonstrated grounded-readiness/stop review is required before any flight-capable authorization.

## SIL-05 — Controlled 5m AUT17 takeoff/hover/land (PREPARED, NOT AUTHORIZED)

Maps MAP-001..006 / AUT17-K1..K6; admission includes MAP-018/021/022/023 within their actual criteria. Preconditions: reviewed SIL-01..04 results, demonstrated stop/containment, complete independent recorder/admission, source/image/firmware/parameters/authority, registered ground map-z/body truth/clocks, finite hover and terminal/freshness windows, landing/abort policy and explicit simulated-flight decision. M01-SF01 remains OPEN. No HIL/physical flight.

Review one TakeoffTask goal: target_altitude_m=registered_ground_z+5.0, finite positive approved velocity; do not use the2m transfer demo,8m YAML default or absolute5 when ground_z is nonzero. Source TakeoffTask can ARM/request offboard and switch trajectory mode: that internal behavior MUST be in the separate flight authorization. Use the existing reviewed dispatch seam/action client after dependency verification, not a new mission runner. Record goal UUID/receipt, control and mode transitions, liftoff, declared hover window, raw independent pose/velocity/orientation/rates, result, LandTask and terminal telemetry. Hold only the approved finite hover period, then one approved LandTask. No values for hover duration/total timeout/terminal dwell are invented here; absent definitions block dispatch. Stop/abort actions themselves require the flight release and never imply forced airborne disarm.

Criteria unchanged: K1 action success=true; K2 hover AGL5.0±0.3m and overshoot<=0.3m; K3 drift<=0.5m from liftoff; K4 climb tilt<=15deg and body yaw-rate<=1rad/s; K5 command-receipt to90% ascent<=15s; K6 fresh ON_GROUND AND armed=false. Terminal action success alone cannot close SF01. Preserve full before/after configuration and all failed/aborted attempts. Qualify full-window/loss admission and independent truth before requirement PASS; one engineering episode is not a reliability-rate demonstration.

Reuse `python3 -B RRM/scripts/f00_aut17_metrics.py --input <approved-normalized.json> --output <new-result.json>` only OFFLINE on correctly normalized independent data. The tool always reports system_acceptance=NOT_ESTABLISHED; WITHIN_SAMPLED_LIMITS is not a new requirement verdict. Exact normalization/events/frames/source hashes/gap accounting and independent recomputation remain required. It does not decode/validate a raw ROS/ULog stream automatically.

## SIL-06 — AUT16 trajectory (PREPARED, NOT AUTHORIZED)

Maps MAP-007..011 / AUT16-T1..T5; admission MAP-018/021/022/023. Execute only after admitted basic simulated flight and separate trajectory authorization. Select/approve exact route geometry, reference path, start/end, loop=false, speed/time law, clocks, data pairing/RMS convention and observation window. Original R4 route equivalence is unproved; designate an explicit prospective route rather than silently using a fixed-circle demo or new navigation/reasoning system. Use existing fixed_trajectory typed goal trajectory_spec+loop fields, trajectory controller/PID/interface/PX4. No goal is sent now.

Capture commanded geometric/time-parameterized path and independent rigid-body truth, control-state/goal transitions, full trajectory through5s after completion and later independent landing/disarm. Compute spatial cross-track RMS and maximum against the approved path; keep time-matched tracking error/lag separate. Preserve T1 RMS<=0.5m AND max<=1.0m; T2 |AGL-5|<=0.5m throughout; T3 speed<=2.3m/s (transcribed planned2.0+0.3); T4 tilt<=20deg from trajectory start through5s after completion; T5 ON_GROUND and disarmed. Do not select a new RMS grid/lag allowance or route retrospectively. Existing pose comparison is diagnostic and not a complete AUT16 evaluator; absence of accepted route/metric/window blocks execution/scoring. No fault, repeated-statistical, HIL or physical campaign is included.

## Original29 requirement crosswalk (unchanged criteria)

The source of record for these transcribed criteria remains RRM/engineering/F00-SIL-M01/F00_SIL_REQUIREMENTS_MATRIX.csv and its original requirement_source/source_section/provenance columns. Original authority limitations remain; the new card column is a procedural crosswalk, not a replacement matrix or requirement. No original row is newly PASS/FAIL. F00 original28 in-scope remain unverified and MAP-027 retains its survey exclusion.

| Mapping / original requirement | Legacy test | New M02 allocation | Unchanged quantitative criterion |
|---|---|---|---|
| MAP-001 / AUT17-K1 | SIL-04 | SIL-05 (future flight) | `TakeoffTask` result `success=true` |
| MAP-002 / AUT17-K2 | SIL-04 | SIL-05 (future flight) | Hover AGL 5.0 ± 0.3 m; overshoot ≤ 0.3 m |
| MAP-003 / AUT17-K3 | SIL-04 | SIL-05 (future flight) | Drift from liftoff to hover ≤ 0.5 m |
| MAP-004 / AUT17-K4 | SIL-04 | SIL-05 (future flight) | Climb tilt ≤ 15°; body yaw rate ≤ 1.0 rad/s |
| MAP-005 / AUT17-K5 | SIL-04 | SIL-05 (future flight) | Command receipt to 90 % of target ≤ 15 s |
| MAP-006 / AUT17-K6 | SIL-04 | SIL-05 (future flight) | ON_GROUND and disarmed |
| MAP-007 / AUT16-T1 | SIL-05 | SIL-06 (future trajectory) | Cross-track RMS ≤ 0.5 m **and** max ≤ 1.0 m |
| MAP-008 / AUT16-T2 | SIL-05 | SIL-06 (future trajectory) | \|AGL − 5.0 m\| ≤ 0.5 m throughout |
| MAP-009 / AUT16-T3 | SIL-05 | SIL-06 (future trajectory) | Speed ≤ planned max + 0.3 m/s = 2.3 m/s |
| MAP-010 / AUT16-T4 | SIL-05 | SIL-06 (future trajectory) | Tilt ≤ 20° from trajectory start to 5 s after completion |
| MAP-011 / AUT16-T5 | SIL-05 | SIL-06 (future trajectory) | ON_GROUND and disarmed |
| MAP-012 / Tasking §6 GPS loss (F00 PASS) | SIL-06F | Later explicitly authorized fault/statistics; NOT TESTED | Specified fault response, then safe land and disarm; contributors distinguished |
| MAP-013 / Tasking §6 battery loss (F00 PASS) | SIL-06F | Later explicitly authorized fault/statistics; NOT TESTED | As above |
| MAP-014 / Tasking §6 offboard loss (F00 PASS) | SIL-06F | Later explicitly authorized fault/statistics; NOT TESTED | As above |
| MAP-015 / UAV-09 | SIL-07 | Later explicitly authorized fault/statistics; NOT TESTED | **≥ 0.99, Wilson lower bound.** The SRS does not state the confidence level. Computed minimum trials: **381 with 0 failures** (95 % two-sided) or **268 with 0 failures** (95 % one-sided); 563 / 446 with 1 failure. ChatGPT must fix the confidence level [P] |
| MAP-016 / Tasking §6 watchdog/stop (F00 PASS_REPORTED) | SIL-06F | Later explicitly authorized fault/statistics; NOT TESTED | As in the frozen gate |
| MAP-017 / UAV-08 geofence | SIL-06F | Later explicitly authorized fault/statistics; NOT TESTED | 0 violations (K09/G06) |
| MAP-018 / **F00-01 / R11 C1** recorder process health (DR-01, DR-02) | SIL-06R | Admission to SIL-05/06; independent recorder criterion, not closed by diagnostics | All exit statuses captured; any non-zero or missing status = NO-GO (REC-01) |
| MAP-019 / **F00-02 / R4 E3, R8 horizontal fence** (DR-03, DR-05) | SIL-06F | Later explicitly authorized fault/statistics; NOT TESTED | REQ-03 / REQ-05: PX4 triggers and recovers; landed and disarmed ≤ 150 s after trigger; truth stays inside the registered envelope |
| MAP-020 / **F00-02 vertical fence** (DR-04, DR-05) | SIL-06F | Later explicitly authorized fault/statistics; NOT TESTED | REQ-04 / REQ-05. **DR-04 note:** the margin in the frozen record is 0 m (Claude IVV-A O-1) |
| MAP-021 / R11 C2 telemetry completeness (AUT-16/17) | SIL-03/SIL-04/SIL-05 | SIL-03 characterization; full-window admission to SIL-05/06 remains open | Zero loss in the declared window, with no retrospective tolerance (frozen) |
| MAP-022 / R11 C3/C4 kit monitor; C-C disarmed-time integration | SIL-06F | Later explicitly authorized fault/statistics; NOT TESTED | As frozen |
| MAP-023 / Tasking §3/§9 configuration; XC-04 package identity | SIL-01/SIL-02 | SIL-01/02; supports all cards | Declared baseline preserved; only approved deltas; hash-controlled evidence (D4, D5) |
| MAP-024 / UAV-10 rung 1 | PHYSICAL_LATER | Physical/HIL/sim-to-real later as applicable; NOT TESTED here | Completed safely |
| MAP-025 / UAV-10 rung 2 | PHYSICAL_LATER | Physical/HIL/sim-to-real later as applicable; NOT TESTED here | Altitude RMSE **≤ 0.10 m** against **RTK** GT |
| MAP-026 / UAV-10 rung 3 | PHYSICAL_LATER | Physical/HIL/sim-to-real later as applicable; NOT TESTED here | **10/10** |
| MAP-027 / UAV-10 rung 4 | NONE_EXCLUDED | NOT APPLICABLE to this F00 scope; original exclusion retained | — |
| MAP-028 / UAV-11 | PHYSICAL_LATER | Physical/HIL/sim-to-real later as applicable; NOT TESTED here | Simulation model re-identified to trajectory RMSE **≤ 0.3 m** |
| MAP-029 / UAV-12 / SAFE-02 / SAFE-03 | PHYSICAL_LATER | Physical/HIL/sim-to-real later as applicable; NOT TESTED here | Part 107; Remote ID; checklist 100 %; TRR G5 and PD approval |
