# M02A-R1: target verified; stop procedures ready for PD review
2026-11-28 UTC. Entry HEAD `3a5dfec59f69526d5b9f9632d71bdd30531c7317`, ore_proj, castacks/AirStack; clean entry. **One live ROS probe authorized; zero executed.** PD is now explicitly the responsible host-level operator and emergency executor. The proposed stop procedure still requires PD review/approval before ROS; client termination/reaping also remains technically unverified. No flight authority.

| Requested area | Result | Evidence / limit |
|---|---|---|
| Exact host/containers | PASS | Same Unix socket, daemon ID bc770f74-0ca2-4549-a83c-40047b7ed256 and robot/Isaac/GCS IDs/images as M02A; no target substitution |
| robot_1/domain | PASS | Seven running process environments report robot_1, ROS_DOMAIN_ID=1, Jazzy and full_default/stack; actual argv remaps retained |
| Loaded executable association | Partial verified evidence | Five `/proc/<pid>/exe` hashes match M02A installed candidates; odometry also matches host file; MAVROS loaded hash recorded. Shared-library/plugin, reproducible source/build and PX4 configuration equivalence remain unverified |
| Current vehicle state | INCONCLUSIVE | No ROS State/ExtendedState/odometry/truth/guard sample acquired; old startup is not current state |
| Control authority | INCONCLUSIVE | No R1 current task/goal observation. No R1 competing authority detected, but exclusive authority remains unverified |
| Diagnostic client termination | INCONCLUSIVE | One pre-clarification non-ROS timeout test returned137 in2.053s; follow-up found its proc entry present. Execution/zombie/reuse state not determined. Exit-code-only PASS superseded; no retry/cleanup signal |
| Operator | PASS, designation only | PD explicitly designated; emergency actions PD only unless delegated. Codex diagnostic execution only. PD actual account/permissions/availability not inferred from Codex access |
| Host/client stop procedure | BLOCKED pending review | Exact concrete proposals and passive review complete; no procedure approved, emergency-tested or qualified. Privileged shared profile not assumed isolated |
| SIL-01/02/03 | BLOCKED | No live observations admitted |
| M02B flight | BLOCKED | Grounded characterization incomplete; separate PD decision required |

## Observations and chronology
Evidence is under `RRM/evidence/F00-SIL-M02A-R1/`. Three8s-bounded metadata commands confirm context/daemon and exact container IDs; one bounded robot process listing plus passive proc reads establishes effective domain/namespace and seven loaded executable hashes. Source identities and selected ROS environment keys are retained without full environment disclosure. Five previously indexed executable content associations are verified; they do not prove loaded plugins or source equivalence.

Before the PD clarification arrived, one disposable non-ROS worker in the exact existing robot container tested a client-only timeout wrapper. Its only operations were setting its own TERM handler, printing its PID and sleeping. It issued no ROS, vehicle/device/network or file operation. GNU timeout targeted that new group, not any SUT process. Exit137 alone was insufficient: the single follow-up `/proc/37776/root/proc/21297` check still found an entry. This does not prove continued execution, and complete termination/reaping is INCONCLUSIVE. No further client-state query, retry, cleanup signal or new test followed. The live ROS probe remains unused.

The PD reply initially described an undesignated operator, then explicitly designated PD. The later designation governs. Since that clarification, work has been passive only: selected stop/init/restart configuration, two process topology listings, Docker client `--help` and source review. **No emergency shutdown, diagnostic termination test or stop command was executed after that clarification.** No ROS query or SUT control action has been performed at any point in R1.

The identified containers remain running in the passive stop configuration snapshot. Each has RestartPolicy=no, Init=null and no explicit StopSignal/StopTimeout; they are privileged on a shared bridge. Their process trees use sleep/tmux, with PX4 under Isaac Python and GCS action relay under ROS launch. This does not establish a graceful signal/cleanup contract. Source cleanup can zero rotor references/close PX4 when the normal method executes; pause/kill need not execute that method.

## Concrete proposals for approval
`R1_PD_STOP_PROPOSAL.md` provides exact endpoint/container IDs, activation conditions, PD access/availability requirements, proposed pause-first intervention, alternative bounded graceful shutdown, optional explicitly approved forced termination, effects/limits and per-target post-checks. No automatic retry, resume, generic daemon shutdown, Compose removal or OSMO action is proposed. Container suspension/termination is not immediate disarm or safe landing. No mechanism is emergency-qualified by this review.

`R1_DIAGNOSTIC_CLIENT_TERMINATION.md` separately proposes a parent that retains ownership of only its new observer child, sends bounded TERM/KILL to that child group and waits/reaps it. The parent must survive until cleanup; the unsuccessful exit-code-only check is not repeated. Actual observer code and revised supervisor are unimplemented/unexecuted pending prerequisites. No prior worker PID is reused as a signal target.

## Preserved scope and next step
All29 requirement identities/criteria and the survey exclusion remain unchanged in `R1_REQUIREMENTS_MATRIX.csv`. M01-SF01 remains OPEN with the M02A independent future ON_GROUND/disarmed verification method; protected source unchanged. `R1-TERM01` tracks the client finding. `R1-OP01` records that designation is resolved but procedure approval/access confirmation remains open.

The PD must review the concrete procedures, select permitted emergency options and confirm actual host/account access and availability. Only after approval and technical client prerequisites may the existing single-probe authorization be used; no duplicate generic authorization is requested. Even a satisfactory state probe does not automatically establish exclusivity or admit further grounded tests. Historical G0 is not the blocker. No ARM/mode/takeoff/land/trajectory/cancel/fault, restart/build/install/pull, DDS reconfiguration, OSMO or protected-code modification occurred. The package records a pre-ROS stop and review proposal, not completed grounded characterization or system acceptance.
