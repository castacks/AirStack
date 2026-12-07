# RRM-C001-F00 — M02-SIL-R98

## F00-SIL-EXP-002 orderly Kit close

**Prepared for separate PD release.** Predecessor R97 at `027f4b61f`. EXP-001's seven scene-only criteria are accepted and closed at experiment level. F00 requirement status remains unchanged. [R97 result](../F00-SIL-M02-R97/EXECUTION_RESULT.md)

### R97 exit 137

The scoped stop requested SIGTERM. The recovered Docker events show signal **15** at `18:17:38.850814797 UTC`, foreground exec exit **137** at `18:17:39.305587729 UTC`, and container die **143** at `18:17:40.064038739 UTC` on the daemon event clock. Docker state separately gives `FinishedAt=18:17:39.645362555 UTC`. The container and exec have separate statuses. The exec ended less than 0.46 s after SIGTERM, well inside the configured 5 s escalation threshold. No signal-9 escalation event was recorded in the scoped event window, and Docker reported `OOMKilled=false`. There is no leaf signal or OOM trace proving the exact mechanism. The evidence is most consistent with foreground exec termination during container teardown: Docker signaled init, whose child was sleep, while Kit ran in a separate exec session. No application-close request or shutdown-complete record exists. R97 proves containment, with the exact signal source for the foreground exec unresolved. [Docker events](../../evidence/F00-SIL-M02-R98/r97-docker-events.txt) · [Container state](../../evidence/F00-SIL-M02-R97/stopped-state.json) · [Docker stop semantics](https://docs.docker.com/reference/cli/docker/container/stop/)

### Application close and offline validation

Use the installed 5.1 `SimulationApp.close()` path. Pegasus's existing run loop exits on `stop_sim`, stops its timeline, and calls `SIMULATION_APP.close()` with defaults equivalent to `wait_for_replicator=True, skip_cleanup=False`. The run-local [close hook](orderly_close.py) observes one fresh request file after an existing pause sample and sets that flag. It uses the R97 scene-only stack and sets the supported `fast_shutdown=False` startup option so Kit tears down extensions. The existing headless option, real scene and isolated Compose configuration remain intact. The request is local to the target container and adds no mount, service or network endpoint. Offline inspection confirmed both options in the pinned image. A mock observed no stop before request and a normal loop-exit flag after the next sample. No live close was attempted. [Installed API reference](https://docs.isaacsim.omniverse.nvidia.com/5.1.0/py/source/extensions/isaacsim.simulation_app/docs/index.html) · [Offline checks](../../evidence/F00-SIL-M02-R98/offline.txt)

### Exact procedure after PD release

Use Bash on the bound R97 workspace. Confirm remaining time and the PD's website fallback. Recheck the approved image, R96 manifest, identity and isolation as in R97. Require the sole R97 object to be stopped with effective entrypoint `/bin/sleep 120`, no restart and no health check. No live reuse is authorized on a changed workflow or changed asset or service configuration.

```bash
set -euo pipefail
umask 077
d=(docker --host unix:///var/run/docker.sock)
id=075d116707895fa755e04818a1080f39152d5d6fe8bc2da6e32b6d115470a968
root=/root/rrm-r87-scene.mlrFPUR9/isaac-5.1
test "$("${d[@]}" ps -aq --no-trunc)" = "$id"
test -z "$("${d[@]}" ps -q)"
(cd "$root" && sha256sum -c /root/AirStack/RRM/evidence/F00-SIL-M02-R96/ASSET_SHA256SUMS)
run_dir=$(mktemp -d /osmo/data/output/f00-sil-exp-002.XXXXXXXX)
token=$(python3 -c 'import secrets; print(secrets.token_hex(16))')
request=/tmp/rrm-exp002-$token.close
stamp() { python3 -c 'import datetime as d,time; print(d.datetime.now(d.timezone.utc).isoformat(),time.monotonic_ns())'; }
stamp > "$run_dir/start-request.txt"
"${d[@]}" start "$id"
"${d[@]}" inspect "$id" > "$run_dir/idle-inspect.json"
"${d[@]}" top "$id" -eo pid,ppid,comm,args > "$run_dir/idle-processes.txt"
```

Complete the idle GPU, devices, mounts, capabilities and routes checkpoint and bind the init PID/start ticks/cgroup per R91 and R97. Dispatch within 20 s of start. The exact Kit pipeline follows. Keep the shell available to issue the close request and containment stop.

```bash
kit_input=(
  RRM/engineering/F00-SIL-M02-R95/local_asset_root.py
  RRM/engineering/F00-SIL-M02-R96/scene_only.py
  RRM/evidence/F00-SIL-M02-R97/material-diagnostic.py
  RRM/engineering/F00-SIL-M02-R98/orderly_close.py
  RRM/engineering/F00-SIL-M02-R91/pause_probe.py
)
cat "${kit_input[@]}" > "$run_dir/probe-stdin.py"
(
  set +e
  "${d[@]}" exec -i -e PLAY_SIM_ON_START=false -e "RRM_CLOSE_TOKEN=$token" \
    -e RRM_ISAAC_ASSET_ROOT=/rrm/scene/isaac-5.1 "$id" /bin/bash --noprofile --norc -c '
      set -eo pipefail
      test -s /rrm/scene/scene.usd
      source /opt/ros/jazzy/setup.bash
      source /isaac-sim/jazzy_ws/install/setup.bash
      PYTHONPATH=$(printf "%s" "${PYTHONPATH:-}" | tr ":" "\n" | sed "\|lib/python3.12/site-packages|d" | paste -sd ":" -)
      export PYTHONPATH="${PYTHONPATH:+$PYTHONPATH:}/isaac-sim/exts/isaacsim.ros2.bridge/jazzy/rclpy"
      exec /isaac-sim/python.sh -u - --ext-folder /isaac-sim/.local/share/ov/data/documents/Kit/shared/exts
    ' < "$run_dir/probe-stdin.py" > "$run_dir/kit.log" 2>&1
  printf '%s\n' "$?" > "$run_dir/foreground-exit.txt"
  stamp > "$run_dir/foreground-exit-observed.txt"
) &
```

Require scene and material success plus the R97 10 s pause/physics window before requesting close. Reject a startup failure, Play, motion, unexpected workload, access or evidence gap. Request by **75 s from container start**. Allow up to **15 s from request** for orderly closure, with containment dispatch by **90 s from container start**, leaving 30 s of the idle lifetime. These are trial cutoffs and require PD acceptance. Record the full ID and generations of init, sleep, Kit Python and exec wrapper. Record each PID's start ticks with `cat /proc/PID/stat` and its cgroup with `cat /proc/PID/cgroup` while present. Collect lifecycle observations through the same scoped cgroup and PID generations.

```bash
"${d[@]}" top "$id" -eo pid,ppid,comm,args > "$run_dir/before-close-processes.txt"
stamp > "$run_dir/orderly-close-request.txt"
"${d[@]}" exec "$id" /bin/sh -ec 'umask 077; set -C; : > "$1"' sh "$request"
```

Pass orderly close only with the `EXP002 close_accepted` receipt, Kit close/stage shutdown diagnostics, foreground exit 0, and positive original Kit and exec-wrapper absence while init/sleep are still running. Exit 0 alone is insufficient. Record the residual identity with `docker top` and recursive membership under the bound cgroup. Reuse the R97 pidfd/cgroup observation method, keeping the pre-stop generation records. Then stop the idle wrapper. On abort before closure or at the close cutoff, call the same stop once as containment and record orderly close as failed or incomplete according to the receipts. The PD-operated workflow termination fallback remains available if scoped control fails.

```bash
"${d[@]}" top "$id" -eo pid,ppid,comm,args > "$run_dir/before-container-stop.txt"
stamp > "$run_dir/container-stop-request.txt"
"${d[@]}" container stop --signal SIGTERM --timeout 5 "$id" > "$run_dir/stop-command.txt" 2>&1
stamp > "$run_dir/container-stop-return.txt"
"${d[@]}" inspect --format '{{json .State}}' "$id" > "$run_dir/stopped-state.json"
"${d[@]}" ps -a --no-trunc > "$run_dir/final-inventory.txt"
"${d[@]}" logs --timestamps --since "$(cut -d' ' -f1 "$run_dir/start-request.txt")" "$id" > "$run_dir/container.log" 2>&1
```

Require positive init/sleep exit and recursive `populated 0` or pinned member exit plus bound cgroup removal. Export scoped Docker events, OSMO task diagnostics when available, foreground exit, observation timestamps, final inventory and errors. Finish with `(cd "$run_dir"; sha256sum -- *.txt *.json *.log *.py > SHA256SUMS)` after the required files are saved. Report Kit close and container stop separately. No timeout from this single trial qualifies an operational bound.
