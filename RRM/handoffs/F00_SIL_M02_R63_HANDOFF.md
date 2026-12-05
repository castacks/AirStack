# RRM-C001-F00 — M02-SIL-R63

**2026-12-05 UTC · READY FOR HELD-WORKSPACE STAGING**

Predecessor: RRM-C001-F00 — M02-SIL-R62 at `b4a7ea0ec4843c2af28b49bf3dbe52498b425f2a`, verified on clean `ore_proj`. This decision covers package staging. [R62 handoff](F00_SIL_M02_R62_HANDOFF.md)

## Integration and qualification

The operational package lacks the qualified launch changes, the `wait_for_mavros.py` executable, its CMake install rule, and the `rclpy` and `mavros_msgs` execution declarations. The gate also uses `rcl_interfaces` service types supplied by Jazzy. The standard `full_default` stack has no `f00_m04b` entry. The overlay builds the sealed M04A package unchanged with ament/colcon into `/rrm-m04a/install/interface_bringup`. It stages the existing wrapper at the container-visible path `/root/AirStack/stacks/full_default/launch/f00_m04b.launch.xml`. Compose binds the alternate stacks and install prefix read-only and holds robot autolaunch. The stock package and stack are untouched. The explicit selector `AIRSTACK_STACK_ENTRY=f00_m04b` chooses the wrapper, which enables the gate with the existing 180-second experimental dependency budget. The native 10-second startup window, 250 ms readback deadline and readiness predicates are unchanged. [Staging script](../engineering/F00-SIL-M02-R63/stage_overlay.sh) · [Compose overlay](../engineering/F00-SIL-M02-R63/compose.m04a.yaml)

The build passed in the local Jazzy robot image `sha256:68e3c5506708dbbf027577bfa603299cd074f779382d26bf8d00a4164f01177d` with network disabled, no capabilities, no device passthrough, and the production entrypoint bypassed. The script verified sealed source hashes, required ROS imports, installed package resolution, executable mode, and launch/helper byte identity. Compose rendering confirmed both mounts and the unchanged stock `stack`/autolaunch defaults. Canonical bringup and wrapper `--show-args` checks passed. Two existing ROS fixture cases loaded the installed package. Delayed dependencies produced exactly one symbolic native start. Missing service discovery timed out explicitly and withheld native startup. Both made zero service calls. The initial fixture harness import used a shallow bind path and failed before testing. After correcting the mount depth, both cases passed. No actual AirStack graph was started. [Build and check output](../evidence/F00-SIL-M02-R63/qualification.txt)

## Exact held-workspace staging

1. The PD adds `OSMO_AIRSTACK_UP: "false"` to the fresh workspace task environment. Verify the entrypoint reports skipped bringup, identify the fresh private daemon and checkout, and confirm that no Compose services have started. The Isaac livestream service launches independently of robot `AUTOLAUNCH`, so do not create it while staging.
2. Pin the reviewed `ore_proj` baseline and the approved R63 revision. In a fresh clean checkout, verify `git rev-parse HEAD` against the reviewed SHA. If the R63 local commit is unavailable on the remote, transfer the reviewed commit through an approved channel and verify its identity before checkout. Record the actual workspace and local robot image identities. Keep the original package/stack and artifacts available, and confirm the target has the compatible original robot workspace underlay. The overlay contains only `interface_bringup`. If the fresh workspace lacks that underlay or the reviewed Jazzy image, keep bringup held until the approved baseline is staged.
3. From the repository root in the held workspace, build into a new directory. Use the exact qualified local image ID below. A different image requires dependency and package-path checks before release.

   ```bash
   export RRM_M04A_STAGE=/root/rrm-m04a-stage
   bash RRM/engineering/F00-SIL-M02-R63/stage_overlay.sh "$RRM_M04A_STAGE" \
     sha256:68e3c5506708dbbf027577bfa603299cd074f779382d26bf8d00a4164f01177d
   cmp RRM/engineering/F00-STARTUP-M04B-0/proposal/stacks/full_default/launch/f00_m04b.launch.xml \
     "$RRM_M04A_STAGE/stacks/full_default/launch/f00_m04b.launch.xml"
   export AIRSTACK_STACK_ENTRY=f00_m04b
   docker compose -f docker-compose.yaml \
     -f RRM/engineering/F00-SIL-M02-R63/compose.m04a.yaml \
     config --quiet robot-desktop
   ```

4. Review the rendered robot environment and mounts against the qualified configuration. Before any later manual ROS launch, source Jazzy, the original robot workspace's `install/local_setup.bash`, and then `/rrm-m04a/install/local_setup.bash` in that order. Require the selected stack entry to be `f00_m04b`, the mounted wrapper and helper to match the reviewed bytes, and `ros2 pkg prefix interface_bringup` to return exactly `/rrm-m04a/install/interface_bringup`. Stop on any missing input or wrong prefix. The Compose override leaves robot autolaunch off to prevent a stock launch before this verification.
5. Before requesting bringup release, verify isolated DDS and exclusive FCU routing to the intended PX4 SITL, absence of any physical actuation path, current target ownership and supported intervention, and safety-monitor and passive observer coverage. R61 still governs containment and restoration. Submit these checks and the staged identities for separate PD authorization for one simulation-only startup. Keep the workspace held in R63. For a subsequent original fresh workspace, omit the override, select `stack`, and use the original underlay. [R61 lifecycle](F00_SIL_M02_R61_HANDOFF.md)

**PD recommendation:** Approve staging only in the next fresh held workspace. Release requires verified target-specific admission and a separate execution decision. No workflow, Compose service, or operational process was started or changed. All 29 mappings, M01-SF01, historical evidence, protected SUT files, and `RRM-transfer/` were preserved.
