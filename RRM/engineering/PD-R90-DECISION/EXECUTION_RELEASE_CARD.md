# RRM-C001-F00 — PD-R90-DECISION

**2026-12-07 UTC · Awaiting separate PD execution release.** R90 at `e543da12c` is accepted as preparation. EXP-001 remains **NO-GO**. This card covers one inert fixture and one Docker stop.

## Target and passive preflight

| Item | Verified or proposed identity |
|---|---|
| Target | Workspace `1b9e448c51d846f9-89f244f57bd24a25`, pod UID `bedae0dc-8136-4052-a2bf-32cfed5c8f24`, Docker socket `/var/run/docker.sock`, daemon `f9258f7e-68d7-41df-88f7-80b9872afa4d`. |
| Fixture | Name `rrm-exp001-pd-r90-inert`, label `rrm.trial=PD-R90-DECISION`, Linux/amd64 image ID `sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf`. The image is already local and declares no volumes or health check. The overridden entrypoint runs only a shell waiting for one finite sleep child. The full container ID can be assigned only after approved creation. |
| Passive checks | Clean `ore_proj` at the R90 predecessor, empty Docker inventory, reserved fixture name unused, cgroup v2 readable at the filesystem root, runc installed, and installed Docker CLI exposes `--timeout` and `--signal`. No fixture was created. |
| Owner record | Workflow UUID, task ID, retry/attempt and expiry remain unbound. The OSMO owner must supply a read-only export or view tying those fields to the pod UID above. No authenticated OSMO session or owner record was available. R89's denied endpoint was not retried. |

## Exact commands for the release

After written release, run in Bash as the PD-designated primary. Recheck the target pod, input identities, empty inventory and observation session first. Save the create ID and inspect JSON in the approved evidence location.

```bash
set -euo pipefail
d=(docker --host unix:///var/run/docker.sock)
name=rrm-exp001-pd-r90-inert
image=sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf
fixture='/bin/sleep 45 & wait "$!"'
test "$("${d[@]}" info --format '{{.ID}}')" = f9258f7e-68d7-41df-88f7-80b9872afa4d
test -z "$("${d[@]}" ps -aq)"
id=$("${d[@]}" create --name "$name" --label rrm.trial=PD-R90-DECISION \
  --platform linux/amd64 --pull never --runtime runc --network none \
  --ipc private --cgroupns private --user 1234:1234 --workdir / \
  --read-only --cap-drop ALL --security-opt no-new-privileges \
  --restart no --no-healthcheck --init --pids-limit 16 --memory 64m \
  --entrypoint /bin/sh "$image" -c "$fixture")
[[ "$id" =~ ^[0-9a-f]{64}$ ]]
"${d[@]}" inspect "$id" | jq -e --arg id "$id" --arg image "$image" \
  --arg name "/$name" --arg fixture "$fixture" '
    .[0] | .Id==$id and .Name==$name and .Image==$image and
    .Config.Labels["rrm.trial"]=="PD-R90-DECISION" and
    .Path=="/bin/sh" and .Args==["-c",$fixture] and .Config.User=="1234:1234" and
    .State.Status=="created" and .HostConfig.Runtime=="runc" and
    .HostConfig.NetworkMode=="none" and .HostConfig.IpcMode=="private" and
    .HostConfig.CgroupnsMode=="private" and (.HostConfig.PidMode // "")=="" and
    .HostConfig.ReadonlyRootfs and (.HostConfig.Privileged|not) and
    .HostConfig.CapDrop==["ALL"] and
    any(.HostConfig.SecurityOpt[]; startswith("no-new-privileges")) and
    .HostConfig.RestartPolicy.Name=="no" and
    .HostConfig.Init and .HostConfig.PidsLimit==16 and .HostConfig.Memory==67108864 and
    ([.Mounts,.HostConfig.Binds,.HostConfig.Devices,.HostConfig.DeviceRequests,
      .HostConfig.DeviceCgroupRules,.HostConfig.CapAdd,.HostConfig.PortBindings]
      | all(length==0))'
"${d[@]}" start "$id"
```

Before dispatch, the observer binds the full ID to the init PID/start ticks and cgroup, positively sees the sleep child, and checks effective capability and device scope. Dispatch within 20 seconds of fixture startup with the child still present. Record stop intent before dispatch. Run this command exactly once in the same primary shell, with the retained ID from create. Use neither a name lookup nor a container selection filter at dispatch.

```bash
"${d[@]}" container stop --signal SIGTERM --timeout 5 "$id"
```

## Recovery, evidence, and abort criteria

- **Primary** is the Program Director, proposed by the PD decision. **Independent secondary** remains pending nomination and confirmation of authority. Before release, name the observer, prove a separate read-only session can reach the bound daemon and cgroup view, and confirm that the observer can record exit even if the primary session disconnects. No OSMO cancellation authority is presumed.
- **Bounded recovery design.** With the exact shell command above, the child expires after 45 seconds from its start and the waiting shell returns without a Docker request or an interactive session. There is no restart policy. This covers primary-session or Docker-control loss while the kernel and fixture continue scheduling. Reachability of the local management endpoint was observed passively. Actual process expiry and independent observation remain untested. Kernel/worker failure or loss of both observation paths leaves closure unverified. The candidate for those cases is owner-side OSMO containment, pending exact binding, permission, reachability, and separate authorization.
- **Expected evidence.** Keep UTC and observer-monotonic records for start, observed child, stop intent and command response. Independently record init exit, original cgroup recursive `populated 0` or equivalent positive absence, Docker stopped state and no replacement generation. Keep 5 s Docker grace, 15 s for primary closure, and 60 s for positive total closure. Use the bounded expiry path if primary closure is missed. Natural expiry may demonstrate recovery while the primary rehearsal fails. These times remain proposed, with no loaded or operational qualification.
- **Abort before start** for identity drift, failed inspect assertions, unbound attempt, missing observer access/approval or an expiry that cannot accommodate the test. **Abort after start** for unexpected workload or access, missing generation/child evidence, missed dispatch window, loss of observation or deadline overrun. On failed or ambiguous stop, do not dispatch another Docker stop. Record the failure and observe bounded expiry. Escalate to the OSMO owner if an unauthorized workload persists or positive absence cannot be obtained by 60 s. Any cancellation requires a separate decision. Retain the fixture record and evidence for review.

[Accepted R90 closure plan](../F00-SIL-M02-R90/CLOSURE_PLAN.md)
