# Controlled SIL procedures — prepared, NOT RELEASED

Use existing M02_INITIAL_TEST_PROCEDURES.md numbering: SIL-01 startup,02 interfaces,03 clocks/truth,04 grounded safety,05 AUT17 takeoff/hover/land,06 AUT16 trajectory; legacy SIL-06R recorder and SIL-06F fault are distinct. R26 is preparation authority only. Commands below are future authorized test steps, never executed by this package.

## Common entry and abort contract

Bind exact simulation-only workflow/pod/container/domain1/robot_1 through LIGHTWEIGHT_WORKFLOW_PREFLIGHT.md; pin prospective image/source/config delta and unique run/attempt/recorders. No physical FC/device target. Require current independently observed connected/disarmed/ON_GROUND, READY, fresh healthy monitor, no pending goals and exclusive test authority (status silence insufficient). Register truth/ground/clock/reset epoch and all evidence budgets. Qualify REC-01 independent recorder supervision, full declared-window source/loss accounting and exact monitor windows before acceptance. R24/R25 are not substitutes.

PD must bind finite hover duration, command/result/landing/terminal observation windows, reference altitude/ground, route and metric conventions, finite full-flight recorder budgets, operator, intervention method and response bounds BEFORE dispatch. No source provides these missing values authoritatively; absence is a concrete dispatch block. The8s diagnostic observer is never reused as the flight recorder. Readiness/state/authority stale, unsafe motion before admission, unregistered frame/clock reset, missing recorder/byte cap/exit, fence violation, source-defined task abort or monitor escalation stops the test and prevents the next normal goal. Operator executes only the specifically approved PAUSE/LAND/intervention action; no improvised airborne disarm or workflow restart. Ending a CLI process does not stop an airborne vehicle. Abort outcomes/data retained separately.

## Passive cards — authorized now

P1 startup/event evidence: read existing named process log prefixes and bounded simulator log interval; retain coverage/producer clock/source identity. Success is a sourced event chronology with explicit missing origin, not a timing PASS. R26 executed this card.

P2 contract/evidence audit: inspect existing recorder process trees/exit manifests and boundary definitions/raw datasets; success means each acceptance input has an authenticated source or explicit missing item. R26 finds diagnostic supervision lacks executor-independent survival proof; boundary full REQ01..06/C1..C3 and applicable trigger/recovery/truth records remain unavailable. Do not provoke a recorder crash or fence stimulus in the SUT.

P3 task publication: R25 already inspected endpoint QoS/source and explicitly matched task liveliness; no generic repeat requested. State-change publication is supported; no-active-task cannot be established from silence. Further read-only source inspection is justified only if it resolves a particular active-goal/authority admission question.

## Truth-dependent card SIL-03

After separate truth activation approval and isolated instrument qualification, one finite stationary registration capture pairs physical body/ground/world/clock with estimator and MAVROS state. No controls, goals or moving-vehicle command. Existing stationarity admission remains in force; if estimator motion predicate prevents paired acquisition, obtain a specific evidence-based diagnostic policy before acquisition. Success: registered exact-run raw independent truth and characterized capture completeness/overhead; no retrospective tolerance/noise threshold. See TRUTH_DECISION.md.

## SIL-05: one AUT17 sequence (MAP001..006;017/018/021/022/023 shared)

Initial common entry is disarmed/grounded. Existing TakeoffTask itself requests ARM and REQUEST_CONTROL: the single goal requires explicit flight authority, even if a user command contains no separate arm call. Use one approved typed goal with target_altitude_m = registered map-ground-z +5.0m (absolute map z), velocity_m_s = preapproved finite value. R4/task-version semantics must be confirmed; no map z=5 assumption without ground registration.

Future command form, in the already verified robot container and sourced Jazzy workspace:

```bash
: "${RRM_APPROVED_TAKEOFF_JSON:?PD-bound JSON goal file required}"
ros2 action send_goal /robot_1/tasks/takeoff task_msgs/action/TakeoffTask "$(cat -- "$RRM_APPROVED_TAKEOFF_JSON")" --feedback
```

Goal JSON schema: {"target_altitude_m": <approved absolute map height>, "velocity_m_s": <approved velocity>}. These placeholders are deliberately non-dispatchable until bound. Record goalUUID, command receipt, acceptance, feedback, all state/truth/attitude/control/clock/recorder events and task result. After task success and the preapproved finite hover interval, issue exactly one separately approved land goal:

```bash
: "${RRM_APPROVED_LAND_JSON:?PD-bound JSON goal file required}"
ros2 action send_goal /robot_1/tasks/land task_msgs/action/LandTask "$(cat -- "$RRM_APPROVED_LAND_JSON")" --feedback
```

Land JSON {"velocity_m_s": <approved velocity>}; zero uses implementation default and is allowed only if that default is explicitly reviewed. Observe fresh independent terminal ground/disarmed for the approved interval; M01-SF01 means action success alone is insufficient. Any abort interrupts this normal sequence and invokes only the approved contingency.

Score original K1success=true; K2AGL5±0.3m/overshoot≤0.3m; K3liftoff-to-hover drift≤0.5m; K4climb tilt≤15deg/body yawrate≤1rad/s; K5command receipt to90%height≤15s; K6terminal ON_GROUND AND disarmed. Existing f00_aut17_metrics.py is an offline sampled evaluator, not full data admission/system acceptance. Do not add interpolation or gap tolerances retrospectively.

## SIL-06: one approved AUT16 trajectory (MAP007..011; shared017/018/021/022/023)

Requires successful admitted basic flight, separate trajectory release, exact original/prospective route definition and independent truth. After approved takeoff/entry to registered5mAGL, send only the reviewed fixed trajectory goal; supported types are Figure8/Circle/Racetrack/Line/Point/Lawnmower, not permission to select a convenient demo. Bind exact attributes/time-law/reference path and loop=false. Planned speed is2.0m/s where the original2.3m/s criterion applies.

```bash
: "${RRM_APPROVED_TRAJECTORY_JSON:?PD-bound route JSON required}"
ros2 action send_goal /robot_1/tasks/fixed_trajectory task_msgs/action/FixedTrajectoryTask "$(cat -- "$RRM_APPROVED_TRAJECTORY_JSON")" --feedback
```

Goal schema {"trajectory_spec":{"type":<approved type>,"attributes":[{"key":<generator attribute>,"value":<approved string value>},...]},"loop":false}. Validate every generator-required attribute against the pinned source before dispatch; no incomplete default goal. Record actual approved geometric/time reference, UUID/start/completion and independent full trajectory through5safter completion, then approved landing and terminal verification. Score cross-track RMS≤0.5m AND max≤1m; |AGL−5|≤0.5m throughout; speed≤2.3m/s; tilt≤20deg start through5saftercompletion; terminalground/disarmed. Fix sample grid/RMS/clock matching conventions in advance; no lag allowance or retrospective route adjustment.

## Fault/recorder/boundary cards — separately released later

REC-01 qualification must demonstrate independent capture of EVERY recorder exit surviving executor failure; missing/nonzero is NO-GO. First use isolated diagnostic fixtures under separately scoped preparation/qualification, not a SUT kill. Real flight acceptance also requires declared full-window zero loss; sampled tool counts cannot pass MAP021.

GPS/battery/offboard/watchdog: start from admitted controlled flight/recorders/truth, inject only the named approved simulator fault once, capture exact trigger, source freshness, original required response, recovery, ground/disarm and all control contributors. Trigger interface/values and exact frozen watchdog/response definitions must be supplied/reviewed before an executable command is bound. No generic PX4 parameter change or network disruption is authorized.

Horizontal/vertical boundary: require full REQ01..06/C1..C3, registered home/AGL/envelope/margins and approved reversible trigger. Capture PX4 enforcement/recovery and independent truth within envelope, ground/disarm≤150saftertrigger for horizontal; vertical exactREQ04/05 and frozen0margin limitation remain. Do not invent a corrective margin or claim raw bound crossing proves enforcement. Command payloads remain unbound because those safety-relevant definitions are missing; do not call these cards execution-ready until resolved.

Physical rows024–026/028/029 and Wilson trials015 are outside these single SIL cards. Retain027exclusion; no simulation procedure substitutes RTK/physical/compliance or approved statistical population.
