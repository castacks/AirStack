# RRM-C001-F00 — M02-SIL-R62

**2026-12-05 UTC · BLOCKED — PRE-START INTEGRATION**

Predecessor: RRM-C001-F00 — M02-SIL-R61, `c36949cbbce65909b6316bc4527fbc01ad049a68`, verified as starting HEAD on clean `ore_proj`. [R61 handoff](F00_SIL_M02_R61_HANDOFF.md)

## Pre-autolaunch path

The normal workflow invokes the workspace image's baked `/usr/local/bin/entrypoint.sh`. On an empty workspace it clones `ore_proj`, then calls `airstack up` and runs clock-epoch reconciliation before returning to its idle shell. A workspace with an existing checkout skips cloning. The robot Compose service dispatches `autolaunch` through tmux when `AUTOLAUNCH=true`. This runs `bws`, sources the resulting install and launches the selected stack. Post-entrypoint changes do not govern a launch already dispatched. [Workflow template](../../osmo/workflows/airstack-live-replan-ore-proj.yaml) · [Entrypoint](../../osmo/workspace/entrypoint.sh) · [Robot autolaunch](../../robot/docker/.bashrc)

`AIRSTACK_STACK_ENTRY=f00_m04b` is the correct selector **after** the existing wrapper is available at `/root/AirStack/stacks/full_default/launch/f00_m04b.launch.xml` and the robot resolves the reviewed M04A `interface_bringup` package and executable helper. The wrapper forwards `interface_defer_until_mavros_ready:=true` and `interface_startup_dependency_timeout_s:=180.0` to the existing full stack. The 180-second budget is the existing experimental proposal and requires scoped approval. The checked-out normal launch path contains neither the wrapper at its dispatch location nor the gate in its operational package. Selecting the entry alone leaves an unresolved launch file. Selecting another robot image alone does not provide the host-mounted stack wrapper or control the source build of the host-mounted workspace. The M04A install archive is development evidence, with a generated shell setup tied to its development prefix and no accepted deployment binding. The recorded M04B staged source path calls for an interface-package build, which is outside R62 authority. [Existing wrapper](../engineering/F00-STARTUP-M04B-0/proposal/stacks/full_default/launch/f00_m04b.launch.xml) · [Robot mounts and selector](../../robot/docker/robot-base-docker-compose.yaml) · [M04A artifact limits](../engineering/F00-STARTUP-M04A/DEPLOYMENT_ROLLBACK_MANIFEST.md) · [M04B staging](../engineering/F00-STARTUP-M04B-1/SINGLE_TRIAL_PROCEDURE.md)

## Minimal PD-side change and sequence

In the PD's submitted YAML for a **fresh held workspace**, the single required change is to add the following key to the existing `workspace` task's `environment` mapping. Keep the existing image, branch, robot count and livestream settings.

```yaml
OSMO_AIRSTACK_UP: "false"
```

1. This holds the workspace entrypoint before any Compose startup or automatic epoch reconciliation. It creates a staging opportunity and does not enable M04A. For subsequent staged Compose use, retain `AUTOLAUNCH=false` and `AIRSTACK_NO_IMAGE_BUILD=1` as in M04B. Verify the separate Isaac livestream hold before creating that service because its command dispatches Pegasus independently of robot `AUTOLAUNCH`.
2. The missing pre-start input is an approved, deployment-ready copy of the existing M04A package and wrapper, delivered so the actual mounted robot workspace resolves both before ROS launch, without a rebuild. No such prepared deployment or supported no-build activation hook was identified in the current workflow. Stop with bringup held. A future prepared workspace must bind the exact installed helper, launch, package index and unchanged native artifacts before applying `AIRSTACK_STACK_ENTRY=f00_m04b`. Use the recorded staged one-launch path only after that check and separate release. [Existing staged startup](../engineering/F00-STARTUP-M04B-0/STARTUP_PATH_AND_DEPLOYMENT.md)
3. For a **subsequent fresh original launch**, use the original image and reviewed checkout/robot artifacts, remove the staging hold key or restore `OSMO_AIRSTACK_UP=true`, retain `AUTOLAUNCH=true`, and unset the trial entry selector or set `AIRSTACK_STACK_ENTRY=stack`. Use the original package/overlay and verify no trial mount or arguments carry forward. If the image ships a preexisting checkout, verify its actual SHA and original artifact identities before release. This returns to the original configuration and may reproduce R59's startup deadline. It neither modifies the current processes nor establishes containment or disposal of any future trial.

## Safety and verification

R60 established the unchanged native 10-second startup and 250 ms readback limits, predicates and fail-closed path. M04A waits for fresh connected, disarmed and grounded MAVROS state and exact typed service discovery. On gate failure it withholds the native process without retry. The full stack includes the safety monitor separately. Before a future trial, verify live monitor coverage and intervention readiness, target ownership, isolated DDS and exclusive routing to the intended PX4 SITL with no physical actuation path. R61's containment and restoration limitations still apply to stopping a trial workspace. Fresh-start rollback changes the next workspace configuration only. [R60 qualification](F00_SIL_M02_R60_HANDOFF.md) · [R61 lifecycle](F00_SIL_M02_R61_HANDOFF.md)

Focused static checks passed for checkout/hold order, selector and wrapper forwarding, mounted build inputs, archive layout, livestream dispatch and shell syntax. No existing suite was repeated. [Offline checks](../evidence/F00-SIL-M02-R62/pre-autolaunch-checks.txt)

**PD recommendation:** Keep the current workspace untouched. Use the single hold key only if a fresh staging workspace is needed, and withhold startup release until the existing M04A package and wrapper are available through an approved pre-launch deployment path. No live action, rebuild, remote YAML change, or new F00 verdict. All original mappings, M01-SF01, history, protected files and the roadmap were preserved.
