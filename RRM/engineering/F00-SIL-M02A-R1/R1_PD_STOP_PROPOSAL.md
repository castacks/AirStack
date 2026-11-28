# Proposed PD-only SIL stop procedure — approval required
2026-11-28 UTC. Prepared under the PD's later operator-designation clarification. **PROPOSED; NOT APPROVED, EXECUTED OR EMERGENCY-QUALIFIED.** PD is the responsible host-level operator and intervention authority. Emergency-stop execution is PD only unless separately delegated. Codex is limited to explicitly authorized diagnostic work. No ROS query may resume before PD review/approval and remaining R1 entry checks.

## Exact scope and ownership
Docker endpoint: `unix:///var/run/docker.sock`. Observer/daemon name: `bd3136cd8e5e432f-f0ef8a08b1784733`. Daemon ID: `bc770f74-0ca2-4549-a83c-40047b7ed256`. This identifies the observed Docker host/context, not an independently authenticated physical chassis or cloud tenancy. No remote host, OSMO workflow or different context is included.

| Target | Exact container ID | Snapshot init PID / role |
|---|---|---|
| Isaac + embedded PX4 SITL | 8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524 |37260; tmux/Python simulator and PX4 child |
| Robot |389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb |37776; MAVROS, interface, task/control/planning/watchdog |
| GCS |e47c2d184327135730ef94631b499d4fc415c9ddd26c21210859304b0b8c9b08 |36990; Foxglove, action relay and DDS router |

Passive inspect confirms all three running, unpaused, RestartPolicy=no, Init=null, no explicit StopSignal/StopTimeout, AutoRemove=false, privileged and on a shared bridge. Process metadata previously shows long-lived `sleep`/tmux launch trees; there is no verified init/signal-forwarding contract. These are snapshot PIDs, not signal targets. Full container IDs are the proposed intervention targets; revalidate them before use. Do not substitute names, selectors, other containers or a changed SUT.

## Activation and pre-use confirmation
Proposed activation conditions for PD judgment: unexpected armed state or motion, unapproved/competing task or control activity, failed diagnostic containment, or a diagnosed SUT anomaly requiring simulation suspension. An observation-client timeout alone first invokes only the separate client-termination procedure. A changed/unknown target blocks blindly executing this procedure; PD must identify the actual approved target. No software automatically activates emergency stop or retries.

PD must confirm their actual host/login/terminal, access to this exact Unix Docker daemon, authorization/permission for the selected pause/stop/kill operations and availability while diagnostics run. Codex's successful read-only Docker access does not verify PD's login or effective write permissions. Record operator name/role, account/host, time, confirmed IDs, chosen action and approval receipt. Only passive permission/configuration review is performed here; no write operation is used as a permission test.

Proposed read-only pre-use identity check, for PD after review:
```bash
docker --host unix:///var/run/docker.sock info --format '{{json .Name}} {{json .ID}}'
docker --host unix:///var/run/docker.sock inspect --format '{{json .Id}} {{json .Name}} {{json .State}}' 8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524 389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb e47c2d184327135730ef94631b499d4fc415c9ddd26c21210859304b0b8c9b08
```

## Proposed intervention options — PD executes only after approval
**Preferred first intervention for this simulation: pause the three named containers, simulator first.** This requests process suspension of simulator/PX4, then robot and GCS. Multi-container suspension is not atomic and no maximum stop latency has been established. Physics/GPU/transport behavior and any external endpoint are not physically qualified by a pause request. Buffered commands and armed state can persist; there is no automatic resume.
```bash
# PROPOSED PD-ONLY ACTION; NOT EXECUTED IN R1
docker --host unix:///var/run/docker.sock container pause 8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524 389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb e47c2d184327135730ef94631b499d4fc415c9ddd26c21210859304b0b8c9b08
```
Expected API outcome: all three State.Paused=true; State.Running may remain true and PIDs remain allocated. This is a frozen simulation, not a verified landed/disarmed vehicle. Do not call unpause/restart, send LAND/disarm or reinterpret stopped telemetry as healthy. Preserve state for PD review.

**Alternative deliberate shutdown of running, unpaused targets:** PD may approve a bounded graceful-stop request instead of pause. Proposed5s grace is a review parameter, not a measured safe-stop bound or F00 criterion. No verified init/forwarding means graceful application/PX4 cleanup cannot be assumed.
```bash
# ALTERNATIVE PROPOSAL; DO NOT RUN AUTOMATICALLY AFTER PAUSE
docker --host unix:///var/run/docker.sock container stop --signal SIGTERM --timeout 5 8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524 389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb e47c2d184327135730ef94631b499d4fc415c9ddd26c21210859304b0b8c9b08
```
Docker may escalate after the grace period; no immediate disarm/safe landing, durable recorder flush or independent stop latency is established. Stopping the companion alone can leave PX4/physics running; stopping GCS alone leaves robot/simulator control intact. Therefore no single-container stop is proposed as a complete SUT stop.

**Destructive escalation option, only if PD explicitly approves it:** if PD determines process termination is required and pause/graceful stop failed or is inappropriate, PD may choose SIGKILL for these exact targets. No automatic escalation/retry, daemon shutdown, Compose down, host reboot or OSMO action is included. Evidence buffers may be lost. Prior success of diagnostic client timeout says nothing about this SUT action.
```bash
# OPTIONAL PD-ONLY ESCALATION PROPOSAL; NOT EXECUTED OR PREAPPROVED
docker --host unix:///var/run/docker.sock container kill --signal SIGKILL 8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524 389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb e47c2d184327135730ef94631b499d4fc415c9ddd26c21210859304b0b8c9b08
```

## Post-action verification and recovery hold
PD records each command/start/end/exit/stderr and independently inspects the exact IDs using the pre-use inspect command. Pause requires all Paused=true; shutdown requires all Running=false, with exit/error/finished/OOM state retained. Unexpected target disappearance, partial result, timeout or a still-running target is a failed/inconclusive intervention, not permission for an automatic retry. Preserve per-target results and escalate to PD judgment. A stopped container's ROS stream disappearing does not prove vehicle disarm, landing or external hardware safety. Default no-restart metadata does not prove no outside actor can recreate/restart a container. No resume/cleanup/removal/startup is approved by this proposal.

Evidence before/after, independent truth/vehicle-state identity if available, all failed attempts and any evidence loss must remain associated with the exact run. Obtain a new PD recovery decision before unpause/restart/reconfiguration. This proposal is limited to the identified SIL environment and is not a physical-aircraft emergency procedure.

## Passive verification and approval requested
Reviewed actual Docker client help for pause/stop/kill/inspect (help only), selected container stop/init/restart metadata, launch commands, and Pegasus cleanup source. Pegasus `px4_mavlink_backend.py::stop` zeroes rotor references/closes connection/kills auto-launched PX4 when that method runs; `pegasus_app.py` calls timeline/app close on its normal exit path. Container pause/kill need not execute either path. No emergency stop was executed/tested. Raw selected metadata/help/source hashes are under R1 evidence.

PD review must select/modify the pause-first option, approve or reject the two shutdown alternatives, confirm actual operator access/availability, and specify any required escalation/verification changes. **Approval is outstanding.** Client termination remains separate and unqualified as an emergency stop; see `R1_DIAGNOSTIC_CLIENT_TERMINATION.md`.
