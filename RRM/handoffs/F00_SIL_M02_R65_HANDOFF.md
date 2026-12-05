# RRM-C001-F00 — M02-SIL-R65

**2026-12-05 UTC · BLOCKED — IMAGE ACCESS**

Predecessor RRM-C001-F00 — M02-SIL-R64 at `bc305aeb352e3cf186568c7895509b464c4d4cce`, verified at the start on clean `ore_proj`. The held workspace still has an empty Docker daemon. [R64 handoff](F00_SIL_M02_R64_HANDOFF.md) · [R65 access evidence](../evidence/F00-SIL-M02-R65/image-access.txt)

## Image identity and recovery result

R63 pins the local Docker image config ID `sha256:68e3c5506708dbbf027577bfa603299cd074f779382d26bf8d00a4164f01177d`. No registry manifest digest or transferable archive is recorded for that ID. The configured `robot-desktop` reference is `airlab-docker.andrew.cmu.edu/airstack/airstack:v0.20.8_robot-x86-64_dev`. The AirLab registry responded to manifest queries and returned artifact not found for the versioned tag. The current amd64 cache config starts with `83d9c8b9`, and the recorded R43 registry cache config starts with `36d4ab8c`. Both differ from R63. The historical R43 robot export also has a different config ID and is absent at its recorded locations. [R63 identity](F00_SIL_M02_R63_HANDOFF.md) · [R43 delivery record](../engineering/F00-SIL-M02-R43/IMAGE_DELIVERY.md)

Recovery requires an authorized immutable registry manifest whose Linux/amd64 config matches the R63 ID, or a verified export of that exact image. No matching candidate was available to pull or load. The manifest results establish identity and availability for the queried references. Registry-wide coverage and layer pull access remain untested.

## Underlay and staging disposition

Compose bind-mounts the checkout's `robot/ros_ws` at `/root/AirStack/robot/ros_ws`. Recovery also requires the original compatible installed workspace closure at that mount, including `install/local_setup.bash`, the original `robot_interface_node`, the MAVROS interface plugin, and the stock bringup packages and configuration. R43 records the original native executable and plugin identities. Its retained restoration archive covers a subset, and its full frozen workspace payload is absent at the recorded paths. Image delivery alone leaves the mounted underlay missing. [Robot mount](../../robot/docker/robot-base-docker-compose.yaml) · [Original artifact manifest](../evidence/F00-SIL-M02-R43/original-native-restoration.json)

With both inputs present, verify `/opt/ros/jazzy/setup.bash` and the original workspace setup before applying the existing R63 overlay. The expected operational package prefix is `/rrm-m04a/install/interface_bringup`, with the installed launch at `share/interface_bringup/launch/interface.launch.py`, executable gate at `lib/interface_bringup/wait_for_mavros.py`, and wrapper at `/root/AirStack/stacks/full_default/launch/f00_m04b.launch.xml`. R64 verified the sealed source and rendered `AIRSTACK_STACK_ENTRY=f00_m04b` with `AUTOLAUNCH=false` and both binds read-only. The original native safety predicates and 10-second startup and 250 ms readback limits carry forward from R63/R64. Installed paths and underlay compatibility remain unverified. [R64 checks](../evidence/F00-SIL-M02-R64/pre-bringup-checks.txt)

## Remaining safety admission

Before any separate PD startup release, bind the actual workflow and private daemon to the intended SITL-only DDS and FCU routes, establish independent monitor and observer coverage, and demonstrate bounded target-scoped containment and verified restoration through a MAVROS stop overrun. The hold remains effective locally. No operational services, qualification fixtures or builds were run. All 29 F00 mappings, M01-SF01, historical evidence, protected files and RRM-transfer were preserved. [R61 lifecycle](F00_SIL_M02_R61_HANDOFF.md)
