# RRM-C001-F00 — PD-R91-DECISION

**2026-12-07 UTC · HOLD BEFORE CREATE.** Predecessor R91 at `9445e1c00`. This card prepares one idle simulator preflight and one scoped stop. It requires a separate PD execution release. Kit and Stage C/D remain **NO-GO**. [R91 package](../F00-SIL-M02-R91/EXECUTION_PACKAGE.md)

## Before-create conditions

| Condition | Current evidence and disposition |
|---|---|
| Intended target | **Verified statically.** Daemon `f9258f7e-68d7-41df-88f7-80b9872afa4d`, pod UID `bedae0dc-8136-4052-a2bf-32cfed5c8f24`. R88 renders one service, `rrm-f00-sil-exp-001/simulator`, at SHA-256 `6ed504be03067310e9a89bd8726f4f5fd3730a1d297e658e232f5a0cccf9b483`. The pinned Linux/amd64 image ID is `sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf`. No render drift observed. |
| Automatic Kit launch | **Verified statically.** The only service has `/bin/sleep infinity`, a disabled health check, no restart and paused settings. Creation and start are separate so the actual command can be checked before the first process runs. No Kit exec is in scope. |
| Stop scope | **Verified statically.** The daemon was empty and had only the three default networks. Scope the stop to the full ID from the exact Compose service and verify its labels and bound PID/cgroup generation. The installed stop CLI advertises `--signal` and `--timeout`. |
| Primary session | **Partially verified.** Local root could read Docker through `/var/run/docker.sock`, mode 0660, owner `root:docker`. The Program Director is the proposed primary. Confirm their actual session and effective control permission before release. |
| Secondary and recovery | **Open.** Confirm a separate named observer with a reachable stop path if the primary session drops. Show their authenticated session independently reaches the bound daemon and can observe the target. The unchanged idle command has no self-expiry. If the daemon or workspace fails, identify the authorized owner-side fallback and positive teardown observation. OSMO cancellation needs separate authorization. No secondary or independent recovery path is confirmed. |

Set a finite observation window and stop cutoff in the release. Preserve the 5 s signal grace, 15 s primary and 60 s total numbers as planning targets. Their use here supplies no loaded Kit stop bound.

## After separate PD release only

Run from `/root/AirStack` in Bash. Inspect the actual created configuration before running `start`. Hold on drift or if scope, operators, recovery or the deadline have become uncertain.

```bash
set -euo pipefail
umask 077
unset COMPOSE_FILE COMPOSE_PROFILES COMPOSE_PROJECT_NAME DOCKER_CONTEXT DOCKER_HOST
export EXP001_SCENE=/root/rrm-r87-scene.mlrFPUR9
export EXP001_PX4_STAGE=/root/rrm-r79-px4-uy49pz9p
d=(docker --host unix:///var/run/docker.sock)
c=("${d[@]}" compose --env-file /dev/null -f RRM/engineering/F00-SIL-M02-R88/compose.exp001.yaml)
run_dir=$(mktemp -d /osmo/data/output/exp001-idle.XXXXXXXX)
test "$("${d[@]}" info --format '{{.ID}}')" = f9258f7e-68d7-41df-88f7-80b9872afa4d
test -z "$("${d[@]}" ps -aq)"
test "$("${c[@]}" config --services)" = simulator
"${c[@]}" config --format json > "$run_dir/compose.json"
test "$(sha256sum "$run_dir/compose.json" | cut -d' ' -f1)" = \
  6ed504be03067310e9a89bd8726f4f5fd3730a1d297e658e232f5a0cccf9b483
"${c[@]}" create --no-build --pull never simulator
id=$("${c[@]}" ps --all --quiet simulator)
[[ "$id" =~ ^[a-f0-9]{64}$ ]]
"${d[@]}" inspect "$id" > "$run_dir/created.json"
jq -e --arg id "$id" '.[0] | .Id==$id and .State.Status=="created" and
  .Config.Labels["com.docker.compose.project"]=="rrm-f00-sil-exp-001" and
  .Config.Labels["com.docker.compose.service"]=="simulator" and
  .Image=="sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf" and
  .Path=="/bin/sleep" and .Args==["infinity"] and
  .Config.Healthcheck.Test==["NONE"] and .HostConfig.RestartPolicy.Name=="no"' \
  "$run_dir/created.json"
# Start only after reviewing the rest of created.json against the render.
"${d[@]}" start "$id"
"${d[@]}" inspect "$id" > "$run_dir/running.json"
"${d[@]}" top "$id" -eo pid,ppid,comm,args > "$run_dir/processes.txt"
"${d[@]}" network inspect rrm-f00-sil-exp-001_sitl > "$run_dir/network.json"
"${d[@]}" exec "$id" /bin/sh -ec '
  nvidia-smi -L
  grep -E "^(Cap(Inh|Prm|Eff|Bnd|Amb)|NoNewPrivs):" /proc/self/status
  find /dev -maxdepth 3 -print
  cat /proc/self/mountinfo /proc/net/route /proc/net/ipv6_route
' > "$run_dir/isolation.txt" 2>&1
"${d[@]}" top "$id" -eo pid,ppid,comm,args > "$run_dir/processes-after-inspection.txt"
```

Require the sole designated GPU UUID, zero capabilities and no-new-privileges, isolated bridge membership with no unintended external route or peer, and exact expected mounts. Inspect the effective device scope for USB, serial, CAN, host control sockets and other actuation paths. The workspace has a USB bus directory, so its exclusion must be demonstrated at the container. Require only init/sleep at rest and no Kit, PX4, MAVROS, native guard or robot process. If an inspection fails or the cutoff arrives, use the approved scoped stop without trying to repair the running target.

Before stop, the observer binds the init PID/start ticks and recursive cgroup scope. Record UTC and monotonic dispatch and then separately record the mechanism result and first positive absence. Revalidate full ID and generation immediately before dispatch.

```bash
date -u +%FT%TZ
python3 -c 'import time; print(time.monotonic_ns())'
"${d[@]}" container stop --signal SIGTERM --timeout 5 "$id"
"${d[@]}" inspect "$id" > "$run_dir/stopped.json"
"${d[@]}" ps -a --no-trunc > "$run_dir/final-containers.txt"
"${d[@]}" logs --timestamps "$id" > "$run_dir/container.log" 2>&1
```

Require stopped state and timestamp, bound init exit, recursive cgroup `populated 0` or positive equivalent descendant evidence, and no replacement running container. A retained stopped object is evidence. Preserve the actual device, mount and route findings, discrepancies, time records, and available OSMO logs and event attribution. Export the evidence via the existing OSMO access path. On stop failure or unavailable observation, record an indeterminate result and use only the specifically approved recovery path. No bulk teardown or cancellation is part of this release.

**Current recommendation.** Hold before creation pending operator/session confirmation, independent recovery confirmation and a separate written release. Effective isolation and post-stop evidence are pending. A successful idle preflight can support a later paused Kit decision for the same bound configuration.
