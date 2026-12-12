# T69-G5 Isaac Sim lifecycle and DNS handoff

**CONDITIONALLY VERIFIED** · 12 December 2026 UTC · branch `ore-ms-orb-development` · inspected HEAD `01844fa637685d10ed1cf0278cad198a188089cf`.

## Lifecycle architecture

| Component | Current deployment evidence | Consequence for the handoff |
|---|---|---|
| OSMO workspace | PID 1 is `osmo_exec`. Nested Docker uses `/osmo/run/docker`. | Keep the outer workspace and Docker daemon running. |
| Isaac | Compose service and container are both `isaac-sim-livestream`. Its startup command creates tmux session `isaac`, runs the single-PX4 Pegasus launch script and leaves PID 1 in `sleep infinity`. Pane `%0` held the Python launcher and Kit Python in the foreground process group. | Ctrl-C targets the foreground job. The container and idle pane should survive. Verify this after release. |
| PX4 | One SITL process, instance 1, was a child of Kit with its own session and process group. The simulator link was established on loopback TCP 4561. | Terminal Ctrl-C does not directly reach PX4. Pegasus teardown targets the PX4 process group with TERM and a two-second KILL fallback. The application loop calls timeline stop and close on normal exit, with no enclosing finally for Ctrl-C. Reaping on this path requires observation. |
| GCS, Foxglove and DDS | Separate GCS container owns ROS launch, Foxglove bridge, visualizers and DDS Router. Foxglove listens on TCP 8765. Foxglove Studio processes were defunct. GCS discovery found its nodes, but `/clock` had zero publishers from that vantage point. | Keep the GCS container and processes up. Validate message delivery separately. Robot-side ROS, MAVROS and any client GUI have no verified healthy baseline. |
| Robot and replay | Robot desktop container was up with Xvfb and SSH but no active robot ROS bringup in its process list. No replay worker was identified in nested Docker or the local process inventory. A separate OSMO task is outside that inventory. | Record the operator-provided replay task identity and baseline if one exists. Current evidence cannot attest to replay continuity. |
| Livestream users | No attached Isaac tmux client. A loopback TCP signaling connection on 49100 was present. It could be forwarded. | Session ownership, experiment status and remote viewers are unresolved. Consult the operator before releasing the recording. |

AirStack documents Ctrl-C in the Isaac tmux session and the standard launch via `airstack up isaac-sim`. This deployment uses the distinct livestream Compose service and an already-running, sleeping container. Use the same-pane launch below. A generic up command could select a different service or leave the existing pane idle. The live settings were headless and livestream enabled, `PLAY_SIM_ON_START=true`, and empty `ISAAC_SIM_SCENE`. The scene launcher constructs a fresh world and automatically starts fresh PX4 SITL when the timeline plays. No running-state checkpoint or restore path was found. A saved USD represents scene data. A ULog records telemetry. Neither restores the current coupled session.

Sources: [AirStack container workflow](https://docs.theairlab.org/0.20/docs/simulation/isaac_sim/container_workflows/#via-tmux-session), [Compose](../../../../simulation/isaac-sim/docker/docker-compose.yaml), [launcher](../../../../simulation/isaac-sim/launch_scripts/example_one_px4_pegasus_launch_script.py), [Pegasus app](../../../../simulation/isaac-sim/launch_scripts/pegasus_app.py), [PX4 launcher and cleanup](../../../../simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/logic/backends/tools/px4_launch_tool.py).

## ULog assessment

The open writer was fd 9 of container PID 981, pointing to `/tmp/tmpk7s7iu2f/log/2026-12-12/17_34_34.ulg`. The logger reported active full file logging, 221.93 MiB written and no dropouts since its prior status query. `SDLOG_MODE=1` means boot until disarm. The directory belongs to Pegasus's TemporaryDirectory and has no persistent bind mount. Even an intact container does not protect it from cleanup. A live copy is possible but can end at an incomplete record and omit buffered data. Treat it as a provisional snapshot only.

The in-image PX4 sources show a registered logger shutdown hook. Logger exit stops the full and mission logs, requests file writer shutdown and joins it. The writer drains buffered data, periodically fsyncs and reports closure. Pegasus's TERM-to-KILL deadline and temporary-directory removal make Ctrl-C alone insufficient as a preservation procedure. Finalize the logger explicitly and verify a persistent copy while Kit and PX4 are still up. Source evidence: `/isaac-sim/PX4-Autopilot/src/modules/logger/{logger.cpp,log_writer_file.cpp}` in the live image, and [PX4 logging modes and commands](https://docs.px4.io/v1.16/en/dev_log/logging).

## Runbook for a later authorized window

Run from the outer OSMO shell in Bash. Execute each stage separately and stop at any failed gate. All logger changes, Isaac shutdown and recovery below require explicit PD release. DNS requires separate PD execution authority and confirmation that the existing allocation permits it. During G5 only the read-only probes were used.

### 1. Release and baseline

Obtain the session owner's approval, confirm mission inactivity, safe vehicle state and no viewer, controller or experiment dependency. Accept that restart creates a new session. Confirm the intended client, ROS domains and stream expectations, DDS peer identity, and replay worker identity or documented absence. Establish baseline functional checks from the actual client and ROS subscriber contexts. A missing or unhealthy baseline must be explained and accepted before stopping. Confirm rollback coverage and enough allocation time to finish or abort DNS and restore Isaac.

```bash
sim=isaac-sim-livestream
robot=airstack-robot-desktop-1
gcs=airstack-gcs-1
pxbin=/isaac-sim/PX4-Autopilot/build/px4_sitl_default/bin
identity() {
  docker inspect -f '{{.Name}} {{.Id}} {{.State.Pid}} {{.State.StartedAt}} {{.RestartCount}} {{.State.Running}} {{.Image}}' "$sim" "$robot" "$gcs"
  ps -p 1 -o pid,lstart,comm
}
identity
docker exec "$sim" tmux list-panes -a -F '#{session_name} #{pane_id} #{pane_tty} #{pane_pid}'
docker exec "$sim" tmux list-clients
docker exec "$sim" ps -eo pid,ppid,pgid,tpgid,tty,comm
docker top "$gcs" -eo pid,ppid,comm
docker top "$robot" -eo pid,ppid,comm
docker exec "$sim" awk '$2 ~ /:BFCC$/ && $4=="01"' /proc/net/tcp
nvidia-smi
pxpid=$(docker exec "$sim" pgrep -x px4)
[[ "$pxpid" =~ ^[0-9]+$ ]] || return 1 2>/dev/null || exit 1
px4cmd() {
  docker exec "$sim" sh -c 'cd "/proc/$1/cwd" && shift && exec timeout 10 "$@"' sh "$pxpid" "$@"
}
px4cmd "$pxbin/px4-logger" --instance 1 status
docker exec "$sim" ls -l "/proc/$pxpid/fd"
```

Record IDs, start times, process identities, assigned GPU UUID, pane, current ULog path and all open companions. Look for TCP 49100 clients, UDP streaming and users via the owning operator. Socket observations alone cannot clear release. Before proceeding, validate an existing local `ulog_info` installation with a known-good log and designate a private durable archive path outside the container and git. Confirm the storage retention terms with the owner.

### 2. Preserve and finalize before touching Isaac

Assign `archive_root` to that approved absolute path and `ulog` to the freshly observed absolute ULog path. Repeat the copy and checks for any companion ULogs. Preserve earlier completed logs required by the owner. If an interim safety copy is needed, use `docker cp "$sim:$ulog" "$archive/live-prefix.ulg"` after creating the directory below and label it provisional. It is optional and does not interrupt logging.

```bash
umask 077
archive=$(mktemp -d "${archive_root:?Select approved persistent storage}/t69-g5-XXXXXXXX")
identity > "$archive/identity-before.txt"
docker exec "$sim" stat -- "${ulog:?Set exact observed ULog path}"
# PD release required from this line.
px4cmd "$pxbin/px4-logger" --instance 1 stop
docker exec "$sim" ls -l "/proc/$pxpid/fd"
docker exec "$sim" tmux capture-pane -t isaac -p -S -150 | tail -80
```

Confirm the close receipt and byte count, that the ULog file descriptors are closed, no new logger file has opened, and the source still exists with stable size and timestamp. If stop times out or status is ambiguous, inspect before any retry. Keep Isaac running. Once closure is confirmed, copy and verify with the following Bash subshell, which exits on error.

```bash
(
  set -euo pipefail
  name=${ulog##*/}
  before=$(docker exec "$sim" stat -c '%s %Y' -- "$ulog")
  docker exec "$sim" sha256sum -- "$ulog" > "$archive/source.sha256"
  docker cp "$sim:$ulog" "$archive/$name.partial"
  after=$(docker exec "$sim" stat -c '%s %Y' -- "$ulog")
  [[ "$before" == "$after" ]]
  [[ $(stat -c %s -- "$archive/$name.partial") == "${before%% *}" ]]
  read -r expected _ < "$archive/source.sha256"
  printf '%s  %s\n' "$expected" "$archive/$name.partial" | sha256sum --check
  ulog_info "$archive/$name.partial" > "$archive/ulog-info.txt" 2> "$archive/ulog-errors.txt"
  [[ ! -s "$archive/ulog-errors.txt" ]]
  mv -- "$archive/$name.partial" "$archive/$name"
  (cd "$archive" && sha256sum -- "$name" > SHA256SUMS && sha256sum --check SHA256SUMS)
  sync -f "$archive"
)
```

Review the parser output for corruption, expected session duration, timestamps, message content and dropout count. Compare the copy size with the logger close receipt. A parse or integrity discrepancy blocks stopping Isaac. Preserve originals and partial copies for diagnosis.

### 3. Stop Isaac and verify isolation

Recheck the pane and foreground process with the commands above. The documented interactive equivalent is `docker exec -it "$sim" tmux attach -t isaac` followed by Ctrl-C in the Isaac pane. Use exactly one Ctrl-C. The command below sends it to the observed pane; change the target only after re-identification.

```bash
docker exec "$sim" tmux send-keys -t %0 C-c
# After the pane returns to a shell, check both process namespaces and GPU usage.
docker exec "$sim" tmux capture-pane -t %0 -p -S -100
docker top "$sim" -eo pid,ppid,pgid,sid,comm
docker exec "$sim" pgrep -a -x px4
identity
docker top "$gcs" -eo pid,ppid,comm
docker top "$robot" -eo pid,ppid,comm
nvidia-smi
```

Require Kit and its launcher to be absent, PX4 lookup to return status 1, no orphaned simulator GPU process, and unchanged workspace and container identities, start times and restart counts. Compare GCS bridge/router and any replay worker process identities and liveness against baseline. Simulator-fed data will pause. Require unrelated functions to remain live. If a process remains after a bounded observation window (60 seconds), capture process and pane details and hold DNS. Any targeted remediation requires separate PD authority. Avoid Docker restarts or group-wide teardown.

### 4. Admit DNS only after all gates clear

```bash
nvidia-smi --query-gpu=uuid,memory.total,memory.free --format=csv,noheader
nvidia-smi
df -B1 -- "${dns_scratch:?Set approved private scratch path}"
stat -c '%a %U %n' -- "$dns_scratch"
findmnt -T "$dns_scratch"
```

Require the authorized outer UUID only, at least 18432 MiB free, no unexpected GPU consumers, and at least 80000000000 usable bytes of private scratch per history after quotas, retention and headroom for the ULog and outputs. The observed free space is shared filesystem capacity. Confirm reservation, cgroup/device placement, remaining allocation and artifact/output paths. Use the separately authorized hash-pinned T69 execution procedure, binding the assigned UUID in the **outer** workspace. Enforce six hours wall time per attempt and eight hours overall across attempts, plus any earlier allocation expiration. Record the UTC deadline before the first attempt. Preserve the last verified artifacts and failure receipt on abort. Verify the DNS process tree has exited and its GPU context cleared before restarting Isaac. G5 issues no DNS command.

### 5. Restore Isaac and verify recovery

With the original container, idle pane and no old Isaac/PX4 instance, attach to the idle pane and enter the launch command below once. It inherits the original container environment and mirrors the Compose service command.

```bash
docker exec -it "$sim" tmux attach -t isaac
```

```bash
PYTHONPATH="$ISAAC_SIM_PYTHONPATH" /isaac-sim/python.sh /isaac-sim/AirStack/simulation/isaac-sim/launch_scripts/example_one_px4_pegasus_launch_script.py --ext-folder ~/.local/share/ov/data/documents/Kit/shared/exts --/app/livestream/enabled=true
```

Detach with Ctrl-b d. Run `identity`, the prior Docker process checks and `nvidia-smi`. Require new Kit and exactly one new PX4 instance 1, confirmed new boot and working MAVLink simulator link on TCP 4561, fresh ULog root/file, and Kit on the assigned GPU. Review `docker exec "$sim" tmux capture-pane -t isaac -p -S -150` for startup errors.

Run the baseline ROS checks in the simulator's publishing domain and in each expected consumer domain. This GCS-side probe is a starting point. Select the saved consumer topic and domain where needed.

```bash
docker exec "$gcs" bash -c 'source /opt/ros/jazzy/setup.bash && source /root/AirStack/gcs/ros_ws/install/setup.bash && timeout 10 ros2 node list --no-daemon --spin-time 2 && timeout 10 ros2 topic info /clock --no-daemon --spin-time 2'
```

Require live clock and at least two samples with advancing timestamps from each required sensor at the designated subscriber. Confirm expected PX4/MAVROS telemetry, DDS peer and sample delivery across the expected route, and the GCS client receiving fresh telemetry through Foxglove TCP 8765. Confirm the normal livestream client decodes fresh frames over TCP 49100 and UDP 49099. Confirm operator access, ready and safe vehicle state, and unrelated GCS, replay and workspace continuity. A listening port or ROS topic name alone does not clear recovery. Do not arm for this check.

On missing PX4, failed DDS delivery or failed startup, capture pane output, process/GPU inventory and client and ROS diagnostics. Avoid launching a duplicate. If the logger was closed and release is canceled before Isaac stops, coordinate with PD and the operator on starting a new recording segment and verify a new file. A finalized segment cannot be reopened as a seamless continuation. If the container or pane has unexpectedly vanished, obtain an approved same-profile recovery with the recorded mounts, image and network settings. The outer workspace, unrelated services and preserved artifacts stay in place. Record recovery as incomplete until the functional checks pass.

## T69 readiness matrix

| Gate | Disposition |
|---|---|
| Sequential device use | Avoids simultaneous workspace/replay GPU contention and dependence on the failed two-GPU isolation boundary, provided DNS stays in the outer workspace after Kit exits. The outer inventory exposed one UUID and the privileged inner Isaac container enumerated four. This approach does not repair the device boundary. Compare against [T43 evidence](../palm-replay-live/T43_GPU_ISOLATION_REMEDIATION.md). |
| Permission to use allocation and DNS authorization | Outstanding. Confirm approved task, remaining run time and permission to run DNS inside this allocation. |
| Safe release and recovery | Outstanding. Obtain owner and PD release, preserve the finalized ULog, resolve remote viewer and replay status, and qualify the expected ROS/DDS consumer path. The stop and restart are still unexercised. |
| 18 GiB free VRAM | Observed 45739 MiB free on the outer assigned RTX PRO 5000 Blackwell with Kit active. Recheck on the same UUID after release. |
| 80 GB private scratch | Observed 4.219 TB free on the backing filesystem. Private path, quota and retention are outstanding. |
| Frozen native-time export | Outstanding evidence. No T69-G0 receipt or exact cadence was located in the inspected checkout. Require the frozen hash, actual schedule, output cursor and dry-run receipt before launch. |
| Attempt and overall ceilings | Apply six hours per attempt and eight hours overall per G5, superseding the earlier proposed 12-hour total in the pilot entry note for this handoff. Admission requires demonstrated enforcement and restoration time within allocation. |
| Numerical qualification | Reuse T67/T68 and the referenced T69-G0 qualification. G5 ran no numerical workload. Bind the exact qualified executable, config and artifacts before DNS. |

## Independent evidence review

Cross-check completed against three evidence sources with different failure modes: official AirStack workflow, repository service and teardown definitions, and live read-only process, logger, socket, ROS graph and GPU receipts. The documented Ctrl-C mechanism matches the foreground tmux topology. Repository inspection exposes the separate PX4 process group and temporary-directory cleanup, while live inspection independently confirms both. Therefore the copy-and-verify gate must precede Ctrl-C. The observed GCS and Docker process boundaries support independence from the Isaac pane. They do not establish post-stop continuity or a healthy sensor-to-GCS path. Replay worker status, logger finalization, post-stop reaping and recovery remain unverified. This was a source cross-check by the execution agent. No separate reviewer signed off.

No services were stopped, restarted or reconfigured. The active recording was left running.
