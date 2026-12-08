# M11-SIL-T44 single-GPU PALM verification readiness

8 December 2026 UTC · ORE-MS-EXP-PER-001 · Phase IV · M11/WP05 and WP06 ·
predecessor `35cdb517e` · branch `ore-ms-orb-development`.

**BLOCKED — SPECIFIC TECHNICAL PREREQUISITE.** Obtain an end-to-end decoded-frame
baseline from the normal Isaac Sim WebRTC client on the current OSMO connection
before stopping Isaac. T44 verified the Kit signaling listener, the pod port
bindings and a TCP connection. No normal client was available to demonstrate
decoding through the OSMO route or to serve as the restoration witness. The
workspace GPU path passed stopped configuration and restricted runtime checks.
Actual GPU release, PALM startup and operational restoration remain unobserved.
[Sealed T38 experiment](README.md) · [T37 launcher](../palm-replay-adapter/live.sh)

## Session baseline

| Check | Observation |
|---|---|
| Active OSMO allocation | `airstack-dev-354` (`e3624af589794caebce9f9470d3c69d3`), pool `airstack`, started 18:18 UTC, 3 h execution timeout. The submitted spec and scheduler roster show **two RUNNING tasks** in the same node `kube-dzonh-default-worker-sqqdp-jvz67-j62sp`. Privileged `workspace` task `ca754597433e41e3bde5a5407756c18b` matches this hostname and its bound pod. `palm-replay-worker` task `f5e23129cb564d1abee8aef62b6a9970` occupies a separate pod. Each requests one GPU on `rtxpro5000`, 10 CPUs and 48 GiB RAM. Workspace and worker request 500 GiB and 100 GiB storage respectively. The OSMO roster binds tasks to pods and the node, with UUIDs established by in-task NVML. Kubernetes pod GET returned HTTP 403. |
| Workspace GPU and other users | Workspace NVML showed one RTX PRO 5000 Blackwell, `GPU-ac1e0f30-a545-f937-d2f4-d3d85e2adc5e` at PCI `00000000:00:07.0`, driver `580.126.20` and CUDA compatibility `13.0`. Reported 48,935 MiB total, 45,217 MiB free and 3,185 MiB used. Its sole listed PID was Kit `3932`, at 3,149 MiB, verified by `docker top`. Robot desktop and GCS each request one NVIDIA device, with no active GPU process attributed to either in the sample. The separate worker reported only `GPU-17194e29-090d-757c-9af0-2b3687c5fee8` at `00000000:00:06.0`, with no process listed in its own PID namespace. Privileged Isaac enumerated all four node GPUs, including the peer's. Keep the peer out of the procedure and confirm GPU ownership again at each gate. T44 establishes no parallel-isolation result. |
| Isaac container | `dd420365995263ab941b06770a3c40f65375e8af7724ce4661911f9b635f470b`, running since `18:24:42Z`, restart count 0, policy `no`, automatic removal false. Pinned amd64 image digest `sha256:ba2402ec4f389fad6552d79e87871131c587d090963d1d894539016904f3e697`, config ID `sha256:b45a696338c10c984487b9b91a215b20c579afabc1f00a216dc43dacfb76bacd`. Writable binds include the AirStack checkout, Pegasus extension and Isaac user configuration, and workspace cache, compute cache, logs, config, package and data directories under `/root/docker/isaac-sim`. It uses `airstack_airstack_network` and publishes TCP 49100 and UDP 49099. |
| Other services | `airstack-robot-desktop-1` (`7102b19916ed…`) and `airstack-gcs-1` (`462418f19227…`) running on the same bridge since 18:24:42 UTC with zero restarts. The before and after snapshots matched across IDs, image IDs, start times, restart counts and statuses. |
| ROS 2 transport | A 30 s domain-1 capture received 1,320 advancing `/clock` samples, 1,260/1,280 left/right RGB messages with 1,224 exact stereo stamp pairs, 1,321 CameraInfo messages per side, 1,249 depth messages per side and 441 raw Ouster clouds. All sensor streams had advancing stamps. Sampled `32FC1` depth was 46.325% finite positive on each side and sampled Ouster XYZ was 100% finite. The original R1 probe subscribed to `point_cloud`; this profile publishes `point_cloud_raw`. The repeat used the actual topic and added left depth. Timestamp-specific `map` TF remained unavailable in the nominal probe and the downstream disparity, odometry and map topics were quiet. Raw transport is demonstrated and full autonomy readiness remains unqualified. |
| WebRTC | Kit PID `3932` listens on TCP 49100 inside the container. The startup log records `omni.kit.livestream.webrtc-7.0.0` and `Streaming server started.` Docker publishes TCP 49100 and UDP 49099, and local TCP 49100 connects. The capture contains no client-side decoded frames or media-path evidence. |

## Lifecycle and execution checks

`docker stop isaac-sim-livestream` and `docker start isaac-sim-livestream`
target the existing container. The checked-out Compose definition extends
Isaac with the livestream command and has no service lifecycle dependency
that stops the robot desktop or GCS. Their actual dependency labels are empty.
The workspace entrypoint launches Compose, then sleeps independently.
OSMO supervises the workspace task. `airstack.sh down isaac-sim-livestream`
still dispatches Compose **down**, which can remove the container rather than
preserve it for restart. Use direct Docker lifecycle commands with the recorded
ID. Note that Isaac's PID 1 is `sleep` and Kit runs under tmux. Docker's stop
does not establish graceful Kit shutdown or preserve the in-memory scene.
[Actual CLI implementation](../../../../airstack.sh#L1957) · [Livestream Compose](../../../../simulation/isaac-sim/docker/docker-compose.yaml#L145) · [Workspace entrypoint](../../../../osmo/workspace/entrypoint.sh#L246)

While Isaac is stopped its `/clock`, RGB, CameraInfo, depth, raw LiDAR and
WebRTC feeds should cease. Sim-time consumers may stall on their last clock.
DDS discovery and traffic among the other services can continue on the existing
bridge. Restart recreates Kit, the scene and its publishing endpoints in the
same container. It can reset simulation time and invalidate cached sensor
samples or TF. Verify a new advancing epoch and DDS rediscovery. Treat stale
messages and a TCP listener alone as insufficient restoration evidence.

- **Runtime.** Docker matched the sealed amd64 image ID and an installed NVIDIA
  runtime. The unchanged launcher passed stopped preflight in this workspace
  and removed the stopped object. Inspection matched the exact assigned UUID,
  private IPC, no network, read-only root, restricted capabilities, UID/GID 1234
  and the two exact binds. A separate disposable inventory process under those
  runtime restrictions reached NVML and listed only the workspace UUID. NVML
  printed driver initialization warnings before the successful listing.
  Packaged Python returned Landlock ABI 4 (the seal requires ≥3). The probe
  loaded no Kit or replay code. The stopped configuration check must be repeated
  after GPU release to catch drift.
- **Inputs.** All 11 frozen files passed the T37 seal
  `07e6ac2738c236826e1ee9e2ce7f0241a4bc31707cec5aabc430d33e64074bcc`.
  The fixture contains the three frozen native-field revisions. Launcher staging
  copies the checkout's file modes, and this workspace's tracked inputs are
  mode 0600. The archive staging below keeps bytes identical and provides
  read access to UID/GID 1234. Verified by reading permission checks on
  staged files and the launcher's staged hash pass.
- **Resources.** The runner requests single-GPU headless Kit, no viewport
  updates, an isolated stage and eight witnessed updates. It needs no ROS,
  external assets, or peer task. Peak replay VRAM and RAM remain unmeasured.
  Use the operational Kit's 3,149 MiB GPU and approximately 13 GiB Docker
  working-set observations as reference points only. The frozen worker permits
  6 GiB tmpfs plus 2 GiB shared memory. Check actual memory pressure and
  reclaimable cache at launch. The outer workspace has a 48 GiB cgroup cap
  and its reported usage included about 41 GiB of inactive file cache. Inner
  Docker cgroups were observed under `/docker` with no configured cap there.
  Check both the inner docker and workspace cgroups, host available RAM and
  OOM counters. Remaining services can contend for CPU/RAM or open GPU
  contexts later despite their idle GPU sample.
- **Storage.** Fresh scratch under `/osmo/run` is on the workspace pod's local
  volume. `df` showed about 4.0 TiB free on its backing filesystem. The sealed
  launcher checks fsynced trace output, a digest marker and the independent
  audit. The pod volume is ephemeral. Box project listing passed and folder
  metadata reports `can_upload=true` and `can_download=true`. End-to-end upload
  and readback remain untested. Preserve sealed scratch, failure logs and the
  restoration record before workflow expiry. Transfer a hash-manifested bundle
  to the project Box with the later run's authorization and verify readback.

## Bounded procedure for a separately authorized execution

1. **Baseline.** Allow at least 20 minutes before workflow expiry. Reconfirm
   the same workspace and assigned UUID, sole Kit GPU PID, no active peer
   experiment, exact container IDs and mount sources, original scene/profile,
   and the two other services' start times and restart counts. Have the normal
   WebRTC client on the existing route record new decoded frames within 60 s.
   From robot desktop collect a 30 s domain-1 ROS window with the same probe
   used for restoration. Require advancing `/clock`, an exact stereo pair, at
   least two messages with advancing stamps on each required stream, readable
   depth with positive finite samples and raw LiDAR with finite XYZ. Use the
   [nominal probe](../../isaac-readiness/nominal-perception/README.md) with the
   actual `point_cloud_raw` topic and a left-depth subscription as in T44.
   Use its raw stream subresults and preserve its TF failures separately.
   Abort before shutdown on any missing required functional baseline. Prepare
   a workspace terminal with Docker access and arm steps 6–8 in an exit
   handler before issuing stop. Route TERM and INT through that handler. Keep
   the recorded container ID and run IDs available from a second session so
   restoration can resume if the supervising terminal is lost.
2. **Stop Isaac.** Record timestamp and execute
   `timeout 45s docker stop --time 30 "$isaac_id"`. Check `docker inspect` for
   the same container in exited state and zero Isaac processes, plus unchanged
   robot/GCS snapshots. An ambiguous stop result requires daemon reconciliation
   and restoration before any replay startup. Record the simulator clock and
   sensor feed cessation and any remaining DDS endpoint traffic.
3. **Verify release.** Within 30 s, sample NVML at least twice on the assigned
   UUID. Require the Kit PID gone, no other GPU process, and free memory
   recovering by approximately the recorded Kit allocation (3,149 MiB here,
   allowing up to 150 MiB inventory drift). Abort on an unexpected context,
   missing UUID, abnormal memory pressure or unexpectedly low headroom for the
   pinned headless runtime. Check remaining services and cgroup OOM counters.
4. **Stopped-worker preflight.** Run the staged sealed launcher with
   `--live-preflight` and a fresh scratch path, with a 30 s outer deadline.
   Require all input and image pins, exact UUID, restricted binds, removal and
   an unchanged snapshot of the remaining services. If it times out,
   reconcile and remove only its labeled scratch worker before restoration.
5. **One replay.** With the separate approval identifier, invoke `--live` once,
   in a second fresh scratch path. The launcher bounds attached execution to
   295 s plus 5 s kill grace. Use a 330 s outer watchdog with a further 10 s
   TERM grace for launcher cleanup. Monitor assigned GPU ownership, other
   services and time remaining. Fail on unexpected use, timeout, missing
   witnesses, a bad receipt, hash or audit, or an unclean exit. Preserve output
   on every outcome and do not retry or bypass the seal.
6. **End the worker.** Always enter restoration cleanup on success, failure,
   timeout or interrupt. Within 30 s verify the exact scratch worker exited
   and was removed, and that its GPU context disappeared. If the launcher
   was interrupted and left it behind, validate the ID and run label from
   `container-id.txt` (or reconcile the exact deterministic name and
   `ore-ms.task=M11-SIL-T37` if the ID was never written); force-remove only
   that worker. Recheck the assigned GPU and robot/GCS snapshots. If the
   daemon is unreachable or the context persists, report restoration blocked
   and recover access/ownership before attempting a competing GPU context.
7. **Restart Isaac.** Once the replay GPU context is gone, attempt
   `timeout 30s docker start "$isaac_id"` even if replay failed. Inspect the
   same ID for a fresh start timestamp, original config/mounts, new Kit PID on
   the assigned GPU and unchanged robot/GCS snapshots. If start errors or
   times out, inspect before retrying. Make at most one targeted start retry
   if still stopped and the GPU is clear. Preserve logs on failure. Leave
   an already-running Isaac up and avoid a stack restart or recreation.
8. **Validate restoration.** Allow up to 240 s after start for Kit/scene
   readiness, then within 60 s reconnect the same WebRTC client and require
   newly decoded frames. Repeat the 30 s ROS baseline checks on the new epoch
   and compare subscriptions and data counts. Capture both the replay and
   restoration outcomes. If the client or any required stream fails, collect
   logs, endpoint counts and GPU ownership and label restoration incomplete.
   Archive the results after restoration.

Use a fresh archive export when preparing either launcher invocation. This
preserves the seal and accounts for the checkout's restrictive modes.

```sh
cd /root/AirStack
seal_source=35cdb517e940ea8ba38a8f64a13de5746bc9fb45
replay_root=ore-ms/ore-ms-research/physics-sil
scratch_base=$(mktemp -d /osmo/run/t44-run.XXXXXXXX)
printf '%s\n' "$seal_source" > "$scratch_base/sealed-source.txt"
git archive "$seal_source" "$replay_root/palm-replay-adapter" \
  "$replay_root/palm-replay-readiness/fixture.json" | tar -x -C "$scratch_base"
adapter="$scratch_base/$replay_root/palm-replay-adapter"
(cd "$adapter" && sha256sum --strict -c INPUT_SHA256SUMS.txt)
git_dir=$(git rev-parse --absolute-git-dir)

# After steps 1–3, using the reverified workspace GPU UUID.
GIT_DIR="$git_dir" timeout --kill-after=5s 30s "$adapter/live.sh" \
  --live-preflight t44-preflight "$gpu_uuid" "$scratch_base/preflight"

# Step 5, only under separate approval and with restoration already armed.
GIT_DIR="$git_dir" timeout --kill-after=10s 330s "$adapter/live.sh" \
  --live "$approval" t44-live "$gpu_uuid" "$scratch_base/run"
```

For the ROS baseline and restoration, run the retained `transport-probe.py`
from the workspace using the following invocation. The probe exits 1 when
map TF fails and still writes stream evidence. Evaluate the T44 transport
conditions in the JSON rather than promoting that result to an R1 pass.

```sh
timeout 45s docker exec -i airstack-robot-desktop-1 bash -c '
  source /opt/ros/jazzy/setup.bash
  export ROS_DOMAIN_ID=1 FASTRTPS_DEFAULT_PROFILES_FILE=/root/AirStack/robot/ros_ws/src/fastdds.xml
  python3 - --seconds 30 --source-commit "$1"
' bash "$(git rev-parse HEAD)" < /root/ore-ms-artifacts/t44/transport-probe.py
```

## Evidence and scope

Read-only records, both ROS captures, Box metadata, the stopped-worker
inspection, restricted runtime output and service snapshots are held outside
Git under `/root/ore-ms-artifacts/t44/`. The checked evidence manifest SHA-256
is `e74e287804840d193c7c73b8bb34a08b512e14044b3fe07d78dbb8be97d72aef`.
Both operational snapshots have SHA-256
`01f3db8c34e451707877ce44e027d6e60bdae0ba5d047228734c731e2d66c6df`.
The existing services stayed running during T44. Zero live PALM replays ran. T34 remains **HOLD**, the T35
forecast route stays closed, M11-R1 retains conditional acceptance, V09/V11
remain **INCONCLUSIVE**, R4 cadence remains **FAIL**, and INT-17 remains
**OPEN/HOLD**. [M11 scientific status](../../M11_SCIENTIFIC_STATUS.md)
