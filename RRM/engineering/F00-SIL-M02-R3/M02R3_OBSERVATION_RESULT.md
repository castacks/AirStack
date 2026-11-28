# M02-R3 observation result — NOT EXECUTED

2026-11-28 UTC; source parent e460e19be7e4adaffbae11aad1bb3591c8c2fe0a; ore_proj. Outcome B: preflight blocked, not successful SIL verification. See M02R3_PREFLIGHT_RESULT.md.

| Measurement | Result |
|---|---|
| ROS observation sessions | 0; no subscriber/discovery/client created |
| Observation start/end/duration | NOT APPLICABLE — not executed |
| ROS/PX4/Isaac telemetry bytes | 0; no telemetry.jsonl, vehicle-state sample or simulator observation manufactured |
| Actual OSMO run/task/workspace | UNVERIFIED; metadata CLI login prerequisite failed |
| Selected workflow document | RRM/inputs/osmo/airstack-live-replan-ore-proj-one-gpu.yaml, supplied PD text preserved; SHA-256 in evidence manifest. No submitted-run equivalence asserted |
| Current container/source/PX4/Isaac/domain identities | NOT VERIFIED in R3; expected robot_1/domain1 and retained IDs are historical/source-derived only |
| Metadata attempt | One CLI invocation, exit2,1.024395190179348s, stdout72 bytes/stderr0 bytes; captured separately from observation measurements |
| Observer/transport exit status | NOT APPLICABLE; no observer/transport launched |
| Timeout/overflow/retry | None; metadata client reaped normally; no automatic retry or login |

| Selected test | Requirement/interface support | Expected behavior observed? | Completeness / acceptance / next execution |
|---|---|---|---|
| SIL-02 | Named ROS endpoints, MAVROS State/ExtendedState, control-service advertisement; configuration context MAP-023 | NOT TESTED | No current interface evidence. No functional/compliance/qualification conclusion. Requires admitted bounded observation |
| SIL-03 | Sensor headers, /clock, odometry, TF registration; MAP-021 completeness/MAP-023 context | NOT TESTED | No timestamps/frames/truth collected. No timing/calibration/zero-loss conclusion. Same admitted observation, with existing limitations |
| Selected grounded SIL-04 | Guard/readiness, armed/landed, motion, tasks and monitor; MAP-016/022/029 context | NOT TESTED | No current safety/authority evidence. No guard rejection or safe-state PASS/FAIL measured. Same admitted observation after preflight |
| SIL-01 full startup | Startup chronology and existing co-start finding | NOT TESTED | Current metadata failure adds no startup data. Full chronology still needs a separate complete startup window |
| SIL-05/06 | AUT17/AUT16 flight/trajectory | NOT TESTED / NOT AUTHORIZED | No flight/control stimulus or software change permitted |

M02R3_REQUIREMENT_ASSESSMENT.csv preserves all29 original mappings and exact criterion fields, adding R3-specific verdict/evidence/limitations.28 in-scope rows remain NOT TESTED with blocked execution entry; MAP-027 remains OUT_OF_SCOPE. No new requirement PASS or FAIL, no failed requirement inferred from absence of measurements. Existing source findings and frozen-equivalence, REC-01, zero-loss and independent qualification limitations carry forward.

Confirmed new access anomaly: this executor's OSMO CLI requires authentication before returning identification. No new F00 software defect is established. Historical startup ordering/STARTUP_DEADLINE finding and M01-SF01 remain OPEN and unmodified; prior disarmed/ON_GROUND snapshots are not current state. Future landing must independently verify successful disarm and fresh ON_GROUND, not action-result success.

Recommended next test remains exactly the R2 existing-SUT8s/4MiB observation for SIL-02/03/selected04, after actual run access/identity and simulation-only/control/evidence entries are resolved and PD continues the task. No software correction, retry, restart, workflow change, fault injection, HIL or flight follows from this blocked attempt.
