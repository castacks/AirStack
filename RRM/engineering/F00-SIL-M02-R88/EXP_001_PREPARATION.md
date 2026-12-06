# RRM-C001-F00 — M02-SIL-R88

## F00-SIL-EXP-001 preparation directive

**BLOCKED — EXPERIMENT SAFETY.** Prepared for a separate PD decision. This directive grants no launch, stop, or Stage C/D authority. Predecessor [R87](../../handoffs/F00_SIL_M02_R87_HANDOFF.md) at `1790b897e`.

### Dependency determination

| Operation | Required scope |
|---|---|
| Create the idle container and initialize paused Kit | Pinned Isaac Sim image, NVIDIA runtime and bound GPU, existing launcher, Pegasus extension and image-local Jazzy/bridge setup. The launcher creates a Pegasus Iris OmniGraph while stopped. The declared setup has no dependency on a robot container, R70 underlay, or M04A installation. |
| Load the original scene | The read-only R87 Grid USD and three textures, along with the pinned image and checked-out launcher and scene utilities. |
| Resolve scene materials | Kit's MDL search registration, local module and import closure in the pinned image, and the local textures. R87 OpenUSD resolved all textures and verified the packaged OmniPBR bytes. Kit material compilation and rendered resolution remain live observations. |
| Observe initialization | Foreground Kit output, OSMO task diagnostics, and approved passive simulator/process observation. The integrated R84 monitor is a distinct safety service built on the R70 environment. The EXP-001 manifest omits that service and requires an explicitly approved simulator-scope observation and stop arrangement before Kit. |
| Stop and inspect | Exact container/process/cgroup generation, approved stop authority and fallback, Docker metadata and foreground log, plus an independent post-stop observation. No robot ROS services are used. |

The selected launcher keeps the timeline stopped during setup and in the run loop with `PLAY_SIM_ON_START=false`. The Pegasus compute node returns before backend initialization when the timeline is stopped. Preserve the R79 bin correction in the exact R84 simulator projection, including the read-only PX4 executable. No Play operation is in scope. R70, its underlay and M04A remain deferred for EXP-001 and blocked for later integrated validation. No artifact replacement or rebuild was needed in R88. [Launcher](../../../simulation/isaac-sim/launch_scripts/pegasus_app.py) · [Pegasus node](../../../simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/ogn/python/nodes/OgnPegasusMultirotorNodeBase.py) · [R87 artifact matrix](../../evidence/F00-SIL-M02-R87/artifacts.md)

### Configuration and read-only preflight

Use only [compose.exp001.yaml](compose.exp001.yaml). It projects the R84 simulator and isolated bridge into a one-service project. It fixes UID/GID 1234, idle sleep, headless and non-livestream mode, one named GPU, zero added capabilities, no physical device bindings or ports, no restart, and the original read-only scene. Stage C/D have no service, profile, episode, authorization inbox, or grant in scope.

From `/root/AirStack`, use Bash and a protected workspace output directory. The paths below identify the existing staged artifacts. For a future attempt, stage a fresh untouched R79 directory using the existing verifier if the recorded one has been used or altered. Recheck all hashes against R78/R79 before adopting it.

```bash
set -euo pipefail
umask 077
unset COMPOSE_FILE COMPOSE_PROFILES COMPOSE_PROJECT_NAME DOCKER_CONTEXT DOCKER_HOST
export EXP001_SCENE=/root/rrm-r87-scene.mlrFPUR9
export EXP001_PX4_STAGE=/root/rrm-r79-px4-uy49pz9p
run_dir=$(mktemp -d /osmo/data/output/f00-sil-exp-001.XXXXXXXX)
d=(docker --host unix:///var/run/docker.sock)
c=("${d[@]}" compose --env-file /dev/null -f RRM/engineering/F00-SIL-M02-R88/compose.exp001.yaml)
git status --short --branch
git rev-parse HEAD
tr '\0' '\n' </proc/1/environ | grep -Fx 'OSMO_AIRSTACK_UP=false'
"${d[@]}" info --format '{{.ID}} {{.DockerRootDir}} {{.DefaultRuntime}}'
test -z "$("${d[@]}" ps -aq)"
nvidia-smi -L
"${c[@]}" config --format json > "$run_dir/compose.json"
test "$("${c[@]}" config --services)" = simulator
image=$("${c[@]}" config --images)
test "$("${d[@]}" image inspect --format '{{.Id}} {{.Os}}/{{.Architecture}}' "$image")" = \
  'sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf linux/amd64'
sha256sum "$run_dir/compose.json" "$EXP001_SCENE"/{default_environment,scene}.usd \
  "$EXP001_SCENE"/Materials/Textures/*.png "$EXP001_PX4_STAGE"/bin/{px4,px4-alias.sh}
find "$EXP001_PX4_STAGE/bin" -maxdepth 1 -type l -printf '%f\t%l\n' | LC_ALL=C sort | sha256sum
```

Compare against the recorded scene, executable, alias and link hashes. Freeze the reviewed render, exact launch and extension inputs, workflow/task attempt, workspace/daemon, GPU, and roles. Check for existing simulator or robot processes and network/subnet conflicts. The signed execution decision must provide a positive timeline/physics observation method, a finite initialization cutoff and maximum trial duration, a named independent observer and stop/fallback owner, a hazard-based elapsed stop limit and a grace interval that fits inside it. Verify the fallback is reachable if the daemon or workspace disappears. Effective GPU/device, network and mount isolation must be inspected before Kit. Existing OSMO logs are diagnostic evidence. The required independent observation and stop acceptance are pending. [R79 verifier](../F00-SIL-M02-R79/stage_px4_bin.py) · [R82 stop contract](../F00-SIL-M02-R82/CONTAINMENT_AND_EVIDENCE.md)

### Proposed startup and observations

Only after written release and with an observer already collecting evidence, create the idle simulator, capture its full ID, and inspect the actual settings. Bind the generation by image ID, init PID/start ticks, cgroup root and start timestamp. Check effective GPU and capability assignments, device nodes, no host or physical actuator access, expected read-only mounts and isolated network, and no unexplained containers or peers. Hold before Kit on any mismatch.

```bash
"${c[@]}" up -d --no-deps --no-build --pull never simulator
id=$("${c[@]}" ps -q simulator)
test -n "$id"
"${d[@]}" inspect "$id" > "$run_dir/idle-inspect.json"
"${d[@]}" top "$id" -eo pid,ppid,comm > "$run_dir/idle-processes.txt"
"${d[@]}" network inspect rrm-f00-sil-exp-001_sitl > "$run_dir/network.json"
```

After the live isolation checkpoint passes, use the existing R80 foreground launcher from a dedicated operator terminal. Keep its output and status. The stop owner uses a separate session.

```bash
"${c[@]}" exec -T -e PLAY_SIM_ON_START=false simulator \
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
  ' 2>&1 | tee "$run_dir/kit-foreground.log"
```

Expect headless GPU initialization, original USD and texture/material resolution without egress, a stopped timeline with unchanged physics time, and positive absence of PX4, MAVROS, robot launch and native guard processes. Static source review and quiet logs alone cannot prove the live state. Treat missing positive timeline, material or process evidence by its cutoff as an abort. Also abort for route, device or mount drift, missing dependencies, egress, unexpected processes, Play/physics advance, observer loss, or expiry. If active, use the approved stop path and latch hold. No automatic retry.

### Proposed shutdown and evidence export

At the approved cutoff or earlier on abort, the stop owner revalidates the recorded full container ID and generation. The proposed routine operation is `docker --host unix:///var/run/docker.sock stop --time "$approved_grace_seconds" "$recorded_full_container_id"`. The signed decision must explicitly approve this operation, grace and escalation behavior before any startup. Record monotonic dispatch and mechanism result separately from the independent observation. If the scope is uncertain or the stop fails, exceeds its bound, or leaves unknown survivors, use only the approved fallback and retain critical hold.

Capture `docker inspect "$recorded_full_container_id"`, scoped Docker events for the attempt, foreground exit and output, and container main PID/start identity and recursive cgroup/process observations from before the stop through positive absence. Require timely independent confirmation of the exit and last descendant absence, with no simulator, PX4, MAVROS, robot graph or native guard left. A command exit or disconnected log stream is insufficient. Retain the stopped container until evidence is reviewed. No restart or whole-project teardown.

From the authenticated OSMO client, capture the exact bound task using `osmo workflow logs "$workflow" -t "$task" -n 500 2>&1 | tee "$task_log"` before launch and through post-stop, then end the stream with Ctrl-C. Verify the task/attempt and initial timestamp coverage. Export the protected workspace evidence directory using the existing OSMO SSH connection, for example `scp -r -P "$forwarded_port" "$workspace_user@localhost:$run_dir" "$evidence_dir/"`. Keep the raw task export alongside the workspace files, produce checksums, and record gaps. SSH exec output is captured by the foreground tee and may be absent from task stdout. No new recording infrastructure is proposed. [Existing OSMO CLI log procedure](../../../docs/tutorials/airstack_on_osmo.md)

### F00 traceability and claim limits

EXP-001 is M02 environment and SIL entry evidence. Its permissible observations concern the specific image, scene, materials, paused state, isolation and shutdown of the admitted simulator generation. It supplies no arming, takeoff/hover (AUT-17), trajectory tracking (AUT-16), MAVROS/guard readback, physical SAFE-03, HIL or flight evidence. Preparation alone adds no pass to the F00 verification matrix and changes no frozen requirement or disposition. [Roadmap](../../ROADMAP_MANDATE.md) · [F00 reconciliation matrix](../../verification/matrices/M00_REQUIREMENTS_RECONCILIATION.csv)
