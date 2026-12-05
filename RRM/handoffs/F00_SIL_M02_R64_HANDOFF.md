# RRM-C001-F00 — M02-SIL-R64

**2026-12-05 UTC · BLOCKED — STAGING DEPENDENCY**

Predecessor RRM-C001-F00 — M02-SIL-R63 at `1f543e626b603b28c2989be9db82e2be6fe83e3a`, verified at the start on clean `ore_proj`. The qualified image is absent from the inspected daemon and the original robot underlay is absent from the mounted checkout. The overlay was not installed. [Inspection evidence](../evidence/F00-SIL-M02-R64/pre-bringup-checks.txt) · [R63 handoff](F00_SIL_M02_R63_HANDOFF.md)

## Held workspace and staging integrity

The local `osmo_exec` PID 1 environment contains `OSMO_AIRSTACK_UP=false`. The entrypoint source takes the skip path at that value, and the default local daemon had zero containers and zero images. Process-name inspection found no matching stack processes. The submitted workflow identity and skip log were unavailable, so this establishes the local observed hold state without authenticating the exact workflow or launch history.

All eight sealed package files matched. The wrapper, Compose override, and staging script match R63. The static render selected `f00_m04b`, held robot `AUTOLAUNCH=false`, and rendered read-only binds for the alternate stack and overlay. The installed helper, wrapper mount and ament prefix could not be verified operationally. The earlier M04A candidate install archive is retained development evidence with embedded build paths. R63's staged install requires the exact Jazzy image and compatible original underlay. [Artifact manifest](../engineering/F00-STARTUP-M04A/DEPLOYMENT_ROLLBACK_MANIFEST.md)

The unchanged native source retains the 10-second startup default, 250 ms service and response bounds, and 500 ms freshness checks. The M04A dependency gate requires fresh connected, disarmed and `ON_GROUND` MAVROS state and exact typed parameter service discovery. It makes no service calls and withholds native startup on failure without retry. R63's delayed and missing-service fixtures document those launch outcomes with a symbolic process. Effective installed behavior and actual native transactions remain live-only. [R60 applicability](F00_SIL_M02_R60_HANDOFF.md) · [R63 qualification](../evidence/F00-SIL-M02-R63/qualification.txt)

## Pre-bringup safety assessment

| Check | Evidence and remaining target check |
|---|---|
| Simulation-only isolation | The local daemon was empty. Before release, bind the actual workflow, private daemon, project, rendered device mounts, DDS domain and FCU endpoints to the sole intended PX4 SITL. Establish that no physical actuator or unrelated control path is reachable. |
| Independent monitoring | The stock graph includes the safety monitor separately from the interface. Confirm monitor and passive observer availability, operator visibility and independent coverage through dependency loss and teardown on the identified target. |
| Hold and fail-closed startup | PID 1 hold and empty daemon observed. Robot hold and overlay selection rendered offline. R63 supplies the dependency-withholding fixture evidence. The Isaac livestream service starts Pegasus independently of robot autolaunch and must remain uncreated while held. |
| Stop and containment | R61's target-bound shutdown, bounded descendant containment, monitor continuity during a MAVROS stop overrun and verified original restoration remain open. A new workspace and empty daemon supply no proof of that lifecycle. |
| Unrelated workflows | Only local reads and a Compose configuration render were performed. Before release, verify ownership and isolation of the exact daemon, project, service and process generations and scope intervention to those identities. |

## Proposed sequence after staging dependencies are available

1. Keep the workspace held. Bind the submitted workflow, private daemon and clean checkout to the reviewed R63 revision. Verify the exact R63 robot image and compatible original underlay with original binaries, plugin and configuration identified. Stop on missing or mismatched inputs or any existing stack. Use the R63 staging procedure and exact image ID with a new staging directory. [Exact staging commands](F00_SIL_M02_R63_HANDOFF.md)
2. Render the R63 overlay for `robot-desktop` with `AUTOLAUNCH=false` and `AIRSTACK_STACK_ENTRY=f00_m04b`. Verify mount sources and bytes, executable mode and package index. In the target environment, source Jazzy, original robot `install/local_setup.bash`, then `/rrm-m04a/install/local_setup.bash`. Require `ros2 pkg prefix interface_bringup` to return `/rrm-m04a/install/interface_bringup` and the wrapper to resolve at `/root/AirStack/stacks/full_default/launch/f00_m04b.launch.xml`. Stop on any mismatch.
3. Before requesting separate PD release for one startup, establish the isolation, monitoring and target-scoped containment checks above and obtain approval for the wrapper's 180-second dependency budget. Stop with bringup held if any check remains open. [R61 lifecycle requirements](F00_SIL_M02_R61_HANDOFF.md)
4. Only under that separate release, start the reviewed Isaac/Pegasus service first using its pinned image. Confirm exactly one intended PX4 SITL, exclusive FCU routing and monitor/observer readiness for the one robot launch. Start only the held robot service with the reviewed overlay, verify the effective mounts, prefix and selector, then issue one manual `ros2 launch desktop_bringup robot.launch.xml` in the sourced environment. Capture actual MAVROS, gate, native and monitor identities and status. Require fresh connected/disarmed/grounded and healthy monitor receipts and actual native readiness/readback. Withhold further progression on expiry, unsafe or stale receipts, unexpected routing or process identity, missing monitoring, duplicate starts, or unverified native readback. Preserve the attempt and use only the prevalidated, target-scoped containment procedure under its release. No automatic retry.

R64 changed only its evidence, handoff and project status. The 29 F00 mappings, M01-SF01, historical evidence, RRM-transfer and protected SUT files were preserved. No operational actions or new F00 verdicts.
