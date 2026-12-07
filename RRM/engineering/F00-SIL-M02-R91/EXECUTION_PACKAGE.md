# RRM-C001-F00 — M02-SIL-R91

## F00-SIL-EXP-001 execution package

**NO-GO for Kit release today.** Predecessor PD-R90-DECISION at `f98f31b95`. The held configuration and artifacts match. The specific open safety controls are effective device/route isolation in the idle container and a named secondary with a verified recovery and observation path if primary Docker access is lost. Workflow lifecycle and expiry remain PD-managed. Record available workflow/task/retry labels for log attribution when supplied. No UUID was visible locally and no control-plane request was made. [Passive preflight](../../evidence/F00-SIL-M02-R91/passive-preflight.txt)

The render is byte-identical to R89, with one paused simulator and zero robot, monitor or Stage C/D services. The original scene, three textures and R79 executable, alias and symlink digest match. NVIDIA reports the designated GPU on the workspace. Effective container GPU access and absence of actuation interfaces remain live pre-Kit checks. The workspace itself has a USB bus directory. The simulator render grants no physical-device mappings and retains only the GPU request. R81 remains held by scope and absence of any release. R70, its underlay and M04A are deferred. [R79 handoff](../../handoffs/F00_SIL_M02_R79_HANDOFF.md) · [R81 release protocol](../F00-SIL-M02-R81/RELEASE_PROTOCOL.md) · [R88 simulator projection](../F00-SIL-M02-R88/compose.exp001.yaml)

### Exact commands after PD release

Use Bash from `/root/AirStack`. The first block creates only the idle simulator. It also fixes the expected render hash and retains the full container ID for later inspection and shutdown. The second block is a separate Kit checkpoint.

```bash
set -euo pipefail
umask 077
unset COMPOSE_FILE COMPOSE_PROFILES COMPOSE_PROJECT_NAME DOCKER_CONTEXT DOCKER_HOST
export EXP001_SCENE=/root/rrm-r87-scene.mlrFPUR9
export EXP001_PX4_STAGE=/root/rrm-r79-px4-uy49pz9p
d=(docker --host unix:///var/run/docker.sock)
c=("${d[@]}" compose --env-file /dev/null -f RRM/engineering/F00-SIL-M02-R88/compose.exp001.yaml)
run_dir=$(mktemp -d /osmo/data/output/f00-sil-exp-001.XXXXXXXX)
test "$("${d[@]}" info --format '{{.ID}}')" = f9258f7e-68d7-41df-88f7-80b9872afa4d
test -z "$("${d[@]}" ps -aq)"
"${c[@]}" config --format json > "$run_dir/compose.json"
test "$(sha256sum "$run_dir/compose.json" | cut -d' ' -f1)" = \
  6ed504be03067310e9a89bd8726f4f5fd3730a1d297e658e232f5a0cccf9b483
"${c[@]}" up -d --no-deps --no-build --pull never simulator
id=$("${c[@]}" ps -q simulator)
[[ "$id" =~ ^[a-f0-9]{64}$ ]]
printf '%s\n' "$id" > "$run_dir/simulator.id"
"${d[@]}" inspect "$id" > "$run_dir/idle-inspect.json"
"${d[@]}" top "$id" -eo pid,ppid,comm > "$run_dir/idle-processes.txt"
"${d[@]}" network inspect rrm-f00-sil-exp-001_sitl > "$run_dir/network.json"
"${d[@]}" exec "$id" /bin/sh -ec '
  nvidia-smi -L
  grep -E "^Cap(Eff|Prm|Bnd):|^NoNewPrivs:" /proc/self/status
  find /dev -maxdepth 3 -print
  cat /proc/net/route /proc/net/ipv6_route
  cat /proc/self/mountinfo
' > "$run_dir/idle-isolation.txt"
```

The observer must bind the init PID/start ticks, cgroup and container identity. Confirm the sole approved GPU, zero capabilities, no exposed serial/USB/CAN or host control path, private internal route and expected mounts and peers. Check device policy in addition to enumerating nodes. Confirm a reachable recovery path before any service creation. Abort on missing or contradictory evidence. Only after the idle checkpoint passes, stream the run-local probe through the existing R88 foreground launcher. The probe makes no protected source or Compose change.

```bash
"${d[@]}" exec -i -e PLAY_SIM_ON_START=false "$id" /bin/bash --noprofile --norc -c '
  set -eo pipefail
  test -s /rrm/scene/scene.usd
  source /opt/ros/jazzy/setup.bash
  source /isaac-sim/jazzy_ws/install/setup.bash
  PYTHONPATH=$(printf "%s" "${PYTHONPATH:-}" | tr ":" "\n" | sed "\|lib/python3.12/site-packages|d" | paste -sd ":" -)
  export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/isaac-sim/exts/isaacsim.ros2.bridge/jazzy/rclpy"
  exec /isaac-sim/python.sh -u - --ext-folder /isaac-sim/.local/share/ov/data/documents/Kit/shared/exts
' < RRM/engineering/F00-SIL-M02-R91/pause_probe.py 2>&1 | tee "$run_dir/kit-foreground.log"
```

### Evidence and acceptance

- **Initialization and scene.** Log the pinned simulator generation and usable GPU initialization. Require the requested local USD, successful load and a valid `/World/stage`. The probe reports the enclosing stage root separately from the requested reference. Match the exact R87 USD and texture hashes and confirm the runtime used all three local textures and resolved the authored OmniPBR material without unapproved egress. Preserve positive Kit/renderer evidence for those assets and any resolver errors. Offline OpenUSD and packaged MDL hashes provide provenance. If Kit diagnostics cannot establish material resolution, mark it indeterminate even if scene load succeeds.
- **Positive pause.** The probe attaches to Kit's timeline as soon as `SimulationApp` returns, before Pegasus setup. It records PLAY events and samples timeline state/time, physics time/step and world identity after each world update. Reports are emitted on change or at roughly one-second intervals. Require an initially stopped timeline, zero PLAY events, the same world and unchanged times/index for at least 10 seconds, with no receipt gap over two seconds. Capture both endpoints. Coverage begins at subscription and physics samples begin after world setup. Cover earlier startup separately through process/initialization observation. Unknown API behavior, no subscription/sample, gaps, a world reset, advancing values or any Play event require abort. Probe syntax was checked statically. Its Kit APIs and output have yet to be exercised on the pinned runtime.
- **Excluded activity.** Collect generation-bound container/cgroup process observations before Kit, through initialization and the pause window, and through shutdown. Inspect executable identities and command lines for the expected simulator and exclude PX4, MAVROS, robot launch or native guard. An idle snapshot alone cannot exclude transient startup. Abort on an unexpected process or incomplete observation.
- **Shutdown.** The PD is the proposed primary. A separate observer/stop owner remains unnamed. Revalidate the full recorded ID and its generation, record monotonic stop intent and UTC, and issue the approved command from a separate session. Keep mechanism response, container `FinishedAt`, original init/descendant exit and final container inventory as distinct records. Require recursive `populated 0` in the original cgroup or equivalent positive generation-bound absence and no replacement. Capture the Kit foreground exit and close diagnostics. Report orderly Kit shutdown only when positively observed. Process absence can still establish containment after forced termination.

```bash
# After independent generation and ownership revalidation
date -u +%FT%TZ
python3 -c 'import time; print("stop_request_monotonic_ns", time.monotonic_ns())'
"${d[@]}" container stop --signal SIGTERM --timeout 5 "$id"
"${d[@]}" inspect --format '{{json .State}}' "$id"
"${d[@]}" ps -a --no-trunc
```

Export raw OSMO task logs and events using the existing authenticated client, selecting the task and retry when available, alongside the foreground tee, inspection records and checksums. Distinguish diagnostic timestamps from the observer's monotonic stop and absence receipts. [Existing collection procedure](../F00-SIL-M02-R88/EXP_001_PREPARATION.md#proposed-shutdown-and-evidence-export)

### Stop decision and traceability

The local Docker read path and installed stop flags are available. R83 supports the scoped selector, generation and descendant-observation method, so another inert stop is unnecessary for that evidence. R83 did not exercise this loaded Kit process or prove recovery independently of this workflow. Keep **5 s grace / 15 s primary / 60 s total** as planning targets only. Before release, the PD must accept a finite initialization cutoff and exposure window and name a secondary with a verified outside path to recover and observe the target if Docker is lost. Owner-side OSMO control is a candidate. Its permissions, reachability and teardown observation remain unverified, and cancellation has no authorization here. Loss of a path, observation, isolation, or any cutoff invokes only the approved scoped stop/fallback. Unknown or late absence retains the hold. [R83 synthetic evidence](../F00-SIL-M02-R83/TARGET_CONTAINMENT.md) · [R89 hazard and control record](../F00-SIL-M02-R89/ADMISSION_EVIDENCE.md)

EXP-001 supplies M02 simulator admission evidence for the observed image, scene, materials, pause, process exclusion and shutdown. It closes no AUT-16 trajectory, AUT-17 takeoff/hover, physical SAFE-03, M04A/guard, HIL or flight requirement. Preserve the original F00 matrix and disposition. [F00 roadmap](../../ROADMAP_MANDATE.md) · [Requirements reconciliation](../../verification/matrices/M00_REQUIREMENTS_RECONCILIATION.csv)
