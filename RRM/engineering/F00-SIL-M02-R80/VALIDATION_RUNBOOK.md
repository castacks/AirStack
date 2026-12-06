# RRM-C001-F00 — M02-SIL-R80 controlled validation runbook

**2026-12-06 UTC · Hold at Stage A.** This package authorizes no live operation. A configuration mismatch, missing evidence or missing separate release is a stop.

R81 adds the independently authorized Stage D boundary below. The R80 fingerprint remains the historical held reference. An actual R81 trial requires its own verified workflow, render, reviewed fingerprint, episode and approved timing. The commands showing the R80 bindings are not an R81 release. [R81 protocol](../F00-SIL-M02-R81/RELEASE_PROTOCOL.md)

R82 adds an offline stop-selection and receipt policy. Establish independent monitor and recorder coverage before any operational simulator or robot release. **STOP BOUND UNVERIFIED.** No operational stop adapter or approval is available. [R82 containment and evidence protocol](../F00-SIL-M02-R82/CONTAINMENT_AND_EVIDENCE.md)

R83 exercised scoped signals, independent PID/cgroup observation and a post-absence monitor receipt on the held daemon with inert, isolated targets. Admit operational containment only after the target and external evidence path are reviewed and an operational bound and contingency are approved. [R83 target qualification](../F00-SIL-M02-R83/TARGET_CONTAINMENT.md)

R84 prepares the paused simulator and an opt-in Stage C robot profile. **BLOCKED — EXTERNAL RECORDER.** Use the R84 admission checklist and its Stage B/C sequence for any later PD decision. An external recorder, target binding, independent monitor readiness, approved hazard-based limits and contingency are required before startup. Stage D remains prohibited for this validation. [R84 admission](../F00-SIL-M02-R84/ADMISSION.md) · [R84 Stage B/C procedure](../F00-SIL-M02-R84/STAGE_B_C_PROCEDURE.md)

## Stage A — current held verification

From `/root/AirStack`, run only:

```bash
python3 -B RRM/engineering/F00-SIL-M02-R80/verify.py
python3 -B RRM/engineering/F00-SIL-M02-R80/test_offline.py -v
docker ps -a --format '{{.ID}} {{.Names}} {{.Status}}'
```

The fingerprint binds the held daemon and GPU UUID, pinned Isaac and R70 images, complete retained install fingerprints, selected executable/overlay/scene/staged alias hashes, command-link inventory, ownership, held Compose render and R74 launch hashes. R72, R74, R78 and R79 Compose definitions apply in that order. The rendered configuration has UID/GID 1234 and no added capabilities in the simulator, a single named GPU request, separate robot and monitor containers, the isolated internal bridge, no published ports, and read-only retained underlay, scene and M04A binds. The only simulator writable host bind is the trial-local PX4 bin mount with its nested read-only executable. `robot_1` uses domain 1, robot `172.31.0.201:14541`, simulator `172.31.0.200:14581`, target system 2 and monitor `172.31.0.202`. Its stack is `f00_m04b` with the generated R74 interlock.

Use the fingerprint as a held reference, not as an authority or a claim of physical isolation. The provisional R73 observer values are captured solely for deterministic rendering. The runbook requires a PD-bound workflow/task, daemon ID, exact reviewed execution render and fresh episode identity before any start. If paths, pins, approved bounds or episode state change, require revised comparison evidence and approval. Never regenerate the reference to explain away an unreviewed difference. No unexpected containers are permitted before execution. Effective devices and routes are runtime evidence.

## Stage B — simulator-only, conditional on a separate decision

The first permissible live proposal is a **paused simulator-only** validation after Stage A admission, including an independently observed monitor process and recurring heartbeat before any operational graph, an approved outside recorder, no-PX4 verification, and a target-specific stop plan for this limited scope. Monitor heartbeat while waiting for pose is distinct from operational health. Missing/changed monitor ownership or escalation means no release. The held Compose render has `PLAY_SIM_ON_START=true`; a separately reviewed Stage B execution fingerprint must bind the explicit paused override below. Review the supported timeline release and process ownership separately before Stage C. Verify that the exact image, scene and device boundaries work with the timeline held. If the timeline advances, a PX4 descendant appears or an unapproved route/device is visible, stop the stage under its expressly approved contingency.

The following launch example retains the R80 reference. For a later R84 decision, use its reviewed R81/R84 overlay bindings and monitoring sequence with the pinned foreground launcher body below. The R84 overlay sets `PLAY_SIM_ON_START=false` in the service configuration. [R84 configuration](../F00-SIL-M02-R84/compose.paused.yaml) · [R84 Stage B procedure](../F00-SIL-M02-R84/STAGE_B_C_PROCEDURE.md#stage-b--simulator-only)

```bash
r80_fingerprint=RRM/engineering/F00-SIL-M02-R80/held-fingerprint.json
r80_compose=(docker compose
  -f RRM/engineering/F00-SIL-M02-R72/compose.yaml
  -f RRM/engineering/F00-SIL-M02-R74/compose.yaml
  -f RRM/engineering/F00-SIL-M02-R78/compose.identity.yaml
  -f RRM/engineering/F00-SIL-M02-R79/compose.alias.yaml)
mapfile -d '' -t r80_env < <(python3 -c '
import json,sys
for k,v in json.load(open(sys.argv[1]))["bindings"].items():
    sys.stdout.write(k+"="+v+"\0")
' "$r80_fingerprint")
env "${r80_env[@]}" "${r80_compose[@]}" up -d --no-deps --no-build --pull never simulator
```

Before releasing the simulator process, the independent operator must inspect the full container ID, image, user/device/capability/mount assignments, network membership and no external or physical path. Do not release any process on a mismatch. After that checkpoint, the proposed foreground command for the approved paused substage is:

```bash
env "${r80_env[@]}" "${r80_compose[@]}" exec -T -e PLAY_SIM_ON_START=false simulator \
  /bin/bash --noprofile --norc -c '
    set -eo pipefail
    test -s /rrm/scene/scene.usd
    source /opt/ros/jazzy/setup.bash
    source /isaac-sim/jazzy_ws/install/setup.bash
    PYTHONPATH=$(printf "%s" "${PYTHONPATH:-}" | tr ":" "\n" | sed "\|lib/python3.12/site-packages|d" | paste -sd ":" -)
    export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/isaac-sim/exts/isaacsim.ros2.bridge/jazzy/rclpy"
    exec /isaac-sim/python.sh \
      /isaac-sim/AirStack/simulation/isaac-sim/launch_scripts/example_one_px4_pegasus_launch_script.py \
      --ext-folder /isaac-sim/.local/share/ov/data/documents/Kit/shared/exts
  '
```

Capture foreground output, effective route/device metadata, process generations, stage load and material diagnostics to an operator-owned log directory outside component containers. The observer must demonstrate that the paused simulator has no PX4, MAVROS or native process. The normal launcher starts PX4 from the Pegasus backend on Play. A supported, independently observed paused-to-Play transition is still unbound. No Stage B execution now and no automatic transition to Stage C.

## Stages C and D — R81 controlled release boundary

The independent R72 monitor can be launched separately in configuration using `/bin/bash /root/AirStack/stacks/full_default/launch/candidate_r74.sh monitor`. This provides separate ownership, not established healthy pre-operational coverage. Its watchdog can latch PAUSE and escalate while awaiting odometry and the trajectory controller. Before proceeding, establish the actual monitor process/container generation, status GIDs, independent receipt collection and valid coverage throughout that interval. Do not ignore waiting-state escalation or lengthen the watchdog.

R81 supplies a dependency-only Stage C entry. Continue to withhold the R74 full robot entry. For a separately admitted R81 target, generate the R81 launch directory and use the R81 Compose override and reviewed fingerprint. The only candidate Stage C command is `/bin/bash /root/AirStack/stacks/full_default/launch/candidate_r81.sh robot` within the explicitly released robot service. It starts a bounded watcher and the dependency-only graph, with the original M04A wrapper and native withheld. Stage C readiness writes evidence and supplies no automatic admission.

C requires one confined PX4↔MAVROS pair, fresh connected/disarmed/grounded state, independently identified monitor and observer, exclusive command authority, no unexpected endpoint, and independent proof that no gate or native executable loaded. Before D, require verified Stage C isolation, independent monitor coverage, a target-bound approved stop procedure, a technically justified acceptance bound, an independent recorder capable of witnessing containment and explicit restoration inhibition. Until each is proven, prohibit Stage D authorization even if the watcher is healthy. A future PD must authorize the separate signed publication described in R81, tied to this same episode and reviewed fingerprint. After signature and consumption, require the exact typed service discovery and fresh watcher evidence, then one gate and at most one native spawn. Observe the native 10-second startup and 250 ms readback limits under the existing approved observer bounds. Stop on unsafe/stale evidence, PAUSE escalation, loss of observer, wrong epoch, unverified readback, unexpected arming/motion, duplicate release or routing drift. No valid live release or stop bound exists in this package.

## Stage E — containment and restoration

**STOP BOUND UNVERIFIED.** A normal controlled stop under future release needs a named out-of-band operator, exact project/service/container/process/cgroup generations, independent monitor and recorder outside the stop target, and positive recursive descendant absence. R83 demonstrated the observation path on inert targets. The live stop signal, escalation, time budget and workspace-loss contingency still require approval. [R83 stop timing and acceptance](../F00-SIL-M02-R83/TARGET_CONTAINMENT.md#stop-timing-and-acceptance)

The missing operational measurement is request-to-acknowledgment and last-descendant exit, on one monotonic clock, alongside independently received monitor heartbeat from before the request through verified absence. The actual no-fault planned stop can be measured only with a prior safe, independently enforced containment path, intervention/telemetry constraints and an approved bound justified against those constraints. If those cannot be established, withhold even a measurement trial.

The outside observer must retain raw monotonic stop request, positively observed mechanism acknowledgment, process/cgroup snapshots and positive absence, and monitor receipts. `python3 -B RRM/engineering/F00-SIL-M02-R80/review_stop.py <reviewed-receipts.json>` classifies the reviewed receipt fields. It never treats a stop request, PAUSE response, command exit, overdue disappearance or lost monitor as successful containment. It does not authenticate the recorder or execute a stop. On missing evidence, overrun or observer loss, freeze progression, call the assigned operator and use only the preapproved external contingency. Retain pending process identities. No automatic retry, restart, restoration or whole-stack teardown. Restoration requires separate explicit PD release and fresh original-artifact and safe-state verification.

R82 narrows routine targets to the exact approved simulator generation during B and the exact robot plus simulator generations during C/D. The independent monitor is excluded. The outside stop owner must publish the durable R81 veto and persist the requested episode before any approved stop. Retain three separately labeled records for the request, the mechanism's reported action and the independently observed outcome. Per-target acknowledgment and positive recursive descendant absence must be accompanied by an independent monitor receipt at or after the absence and still within the approved bound. R83 recorded these events on disposable targets. [R82 contract](../F00-SIL-M02-R82/CONTAINMENT_AND_EVIDENCE.md)

Before any operational launch, bind the reviewed workflow and episode to the exact daemon, Compose identities and image IDs. Admit the monitor and recorder first. Verify the monitor generation, fresh ongoing receives, distinct PID/cgroup scope, and the recorder's independently durable receipt path without Docker control authority. Verify capture outside the workspace failure domain and the approved operator's access to the contingency. Record the live process generations and cgroup roots before any stop and reject mismatches, shared, nested or unknown scope. A normal stop selects robot first when present, then simulator, with the monitor and recorder excluded.

On scope drift, monitor or recorder failure, missing or partial acknowledgment, surviving or unknown descendants, failed veto or overdue completion, record critical hold and invoke the separately approved operator contingency. Preserve durable veto and evidence across supervisor restart. A subsequent acknowledgment remains late and does not clear the hold. Keep Stage D prohibited until live safety, external recording, stop approval and the acceptance bound are established and a fresh PD decision is made. Restoration after a stop requires independently confirmed absence and safe state, verified artifacts, and separate explicit PD approval. The fixture deliberately has no operational control path.

## Evidence and acceptance matrix

| Criterion and scope | Observation source and expected result | Failure and abort | Required artifact |
|---|---|---|---|
| Configuration identity, static | Held fingerprint matches daemon/GPU, exact inputs, render and initial episode; actual workflow/task binding still required. | Any mismatch or unknown target means no service creation. | Fingerprint, verifier output, signed target record |
| R84 paused profile, static verified | Default render selects idle simulator and monitor; the robot is present only in the explicit Stage C profile and retains the R81 selector. | Any extra service, unpaused setting or drift from reviewed isolation means no release. | R84 static render comparison and phase execution fingerprints |
| Scene/material, live | Exact local stage and three textures load through Kit; authored MDL resolves without external fetch. | Missing shader, substituted asset or egress requirement means stop simulator stage. | Kit stage/material log and scene hash |
| GPU/device isolation, live | Effective simulator inspection shows sole allowed GPU; no actuator device, host access path or extra capability. | Any extra access or unknown mapping means no process release. | Container/device/mount/route inventory |
| SITL/DDS isolation, live | Positive socket owners and packet endpoints match the sole pair; graph publishers and command servers stay in the private domain. | Unexpected peer, route or service means no gate release and approved stop if active. | Time-bounded socket/packet and graph receipts |
| Monitor startup, live | Independent process and exact publisher GIDs are observed before operational B/C/D and across startup dependency loss by an outside recorder. | Missing, stale or escalated monitor means no release and invoke approved contingency if active. | Process/GID map, raw monitor receipts and recorder identity |
| R81 Stage C inhibit, offline-qualified and live result pending | Dependency-only entry leaves M04A/native withheld after healthy watcher evidence. Verify exclusive Stage C routing and actual node/monitor ownership. | Any M04A/native evidence before a distinct PD release is critical hold. | C-selector digest, episode/readiness receipts, independent graph and process trace |
| R84 B-to-C action, blocked | Review a supported observed transition for the same paused Isaac instance after B and separately authorize C with verified monitor GIDs and deadlines. | Unbound action, expired B cutoff or lost coverage means stop in B under its approved plan. | Authorized transition, timeline/PX4 generation records and signed C decision |
| R81 Stage D ordering, offline-qualified and live result pending | Independently reviewed C prerequisites and external PD signature bind the exact live episode/fingerprint. Durable release and consumption precede sealed wrapper, gate and one independently observed native spawn. | Missing/mismatched/expired authorization, drift, abort, missing recorder, unverified stop bound or lost coverage means no release; unexpected spawn requires critical hold. | External signed envelope, release/consumption records, monotonic launch trace |
| Native deadlines, live | Existing 10 s startup, 250 ms readback and fresh concurrent MAVROS/monitor evidence. | Deadline, unsafe state or unverifiable readback means stop progression. | Native/MAVROS/watch logs and effective parameter record |
| Stop acknowledgment, live | Outside operator selects only admitted target generations, publishes R81 veto and retains distinct request, reported command result and independently observed per-generation acknowledgment plus recursive absence within the approved bound. | Missing bound, late acknowledgment, live/unknown descendant or wrong generation means critical hold. | Raw receipts and reviewed stop JSON |
| R83 scoped control and independent receipt path, synthetic-qualified | On the held daemon the unprivileged recorder receives the request, binds isolated fixture cgroups, observes init exit and recursive absence, then verifies a fresh post-absence monitor reply. | Mismatch, partial result, lost recorder or monitor, or expired wait leaves the fixture veto and critical hold in place. | Actual-target synthetic controller and independent receipts |
| External evidence and operational stop bound, pending | Bind approved persistent capture outside OSMO and a named stop/contingency owner; justify the elapsed limit from the stage hazard and validate loaded operational scope in separately approved work. | Any missing or unverified prerequisite holds progression and prohibits Stage D. | Outside sink/owner, hazard allocation, contingency and independently timed live evidence |
| R84 external recorder and hazard approval, blocked | Qualify a named recorder outside OSMO, scoped read-only transport, loss alert and durable independent storage. Approve B/C hazard budgets, timers and alternate exact-workflow stop path. | No startup without both. Evidence loss during an active phase calls the approved contingency and latches hold. | Independent resource/permission and storage proof, signed hazard allocation and contingency |
| Monitor survival, live | Monitor excluded from stop scope; independent heartbeat remains continuous through verified absence and a subsequent positive receipt inside the approved deadline. | Silence, stale receipts or termination means critical hold; no successful containment verdict. | External observer trace spanning stop |
| Fail-closed state, live | No new launch after critical stop; guard and workload state positively observed where available. | Retry, unknown command state or unexpectedly active process triggers contingency. | Episode marker, launch and operator records |
| Restoration inhibition, procedural and live | No restoration until new PD approval after confirmed absence and original configuration/state checks. | Early restore or missing positive evidence means withhold progression. | PD decision and verified restoration receipts |

**Proposed PD scope once unblocked:** one named, disarmed, grounded simulation-only trial with separately gated B, C and containment decisions, passive evidence collection, and Stage D prohibited. Restoration requires a separate decision. No live authorization is requested by this package.
