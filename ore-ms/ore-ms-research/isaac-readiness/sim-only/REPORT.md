# M11 R4 simulation-only AirStack startup

```yaml
milestone: M11
phase: IV
iteration: R4
task_ids: [INT-17]
starting_commit: 395a6d8b6850d787c10b29af727b129bd9f80d96
static_validation: PASS
runtime_isolation: UNVERIFIED
startup: NO-GO
```

30 November 2026 UTC. The opt-in overlay resolved on Compose 5.1.3 at the reference baseline. The local inner daemon has none of the three resolved images, the local scene is absent, and runtime containment and GPU behavior remain unverified. No services were started. [Overlay](../../../../overrides/ore-ms-m11-sim.compose.yaml) · [Resolved configuration and image evidence](resolved.json)

## Resolved configuration

| Service | Startup and network | Access and scientific impact |
| --- | --- | --- |
| `isaac-sim-livestream` | The existing Pegasus launch command starts one simulated robot at `172.31.0.200`. Playback starts paused. The existing bridge, PX4 SITL and sensor launch paths remain available for verification. | One NVIDIA GPU reservation. Read-only launch scripts, Pegasus extension, configuration, and offline asset mount. The livestream extension remains inside the isolated network. WebRTC ports are no longer published. |
| `robot-desktop` | One `full_default` desktop robot at `172.31.0.201`, ROS domain 1. The FCU URL binds MAVROS UDP port 14541 on the robot and fixes its destination to simulated PX4 at `172.31.0.200:14581`, system ID 2. | Starts a local Xvfb and the existing desktop bringup. The display server has TCP disabled and the command omits SSH. The robot retains a GPU for its default planner and a writable ROS workspace for colcon. Other source and config binds are read-only. |
| `gcs` | An idle service with Docker networking disabled. | Runs `sleep infinity` with no device reservations or mounts. Foxglove, GCS action relay, GCS gossip bridge and external command ingress are unavailable. The M11 writer and clock experiments require the Isaac runtime and observed ROS clock, with no dependency on GCS. |

There are no Compose service dependencies or published ports. All services resolve as unprivileged with private IPC, no added capabilities, all capabilities dropped, and `no-new-privileges`. There are no physical device or Docker-socket binds. Isaac and the desktop robot alone join the project-specific internal IPv4 bridge using Docker's isolated gateway mode. ROS participants use subnet discovery with no configured static peers. The stock robot stack can still create local DDS router and gossip participants on domains 0 and 99. The bridge boundary contains those processes along with domain 1 traffic. Effective containment still requires a runtime review. [Default robot stack](../../../../stacks/full_default/launch/stack.launch.xml) · [MAVROS launch](../../../../robot/ros_ws/src/interface/interface_bringup/launch/interface.launch.py)

The stock Nucleus credential injection is removed. Isaac requires a local, reviewed scene entry at `${ORE_MS_SIM_ASSETS:-$HOME/ore-ms-sim-assets}/scene.usd`, plus the complete local assets needed by that scene, Pegasus, the drone, and the enabled sensors. The frozen geometry fixture does not define the desktop simulation scene. Asset closure and simulator startup with no external route remain unverified.

## Image provisioning plan

| Service | Current resolved reference in the AirLab `airstack/airstack` repository | Approval pin |
| --- | --- | --- |
| Isaac | `sha256:ba2402ec4f389fad6552d79e87871131c587d090963d1d894539016904f3e697` | Expected config `sha256:b45a696338c10c984487b9b91a215b20c579afabc1f00a216dc43dacfb76bacd`. The digest is already fixed by the overlay. |
| Robot | `v0.20.8_robot-x86-64_dev` | Resolve and approve its Linux/amd64 manifest digest and config ID. Supply `ORE_MS_ROBOT_IMAGE` and `ORE_MS_ROBOT_CONFIG_ID`. |
| GCS | `v0.20.8_gcs` | Resolve and approve its Linux/amd64 manifest digest and config ID. Supply `ORE_MS_GCS_IMAGE` and `ORE_MS_GCS_CONFIG_ID`. |

1. Under separate registry authorization, use the existing AirLab Docker login in the task. If refresh is needed, use the existing `AIRLAB_REGISTRY_USER` and `AIRLAB_REGISTRY_PASS` through `docker login --password-stdin` with shell tracing disabled. Keep credentials out of evidence and command output. [Existing credential handling](../../../../osmo/workspace/entrypoint.sh#L228)
2. Use `docker buildx imagetools inspect "$reference"` for manifest metadata. For an index, select its Linux/amd64 child. Inspect the approved child with `docker buildx imagetools inspect "$repository@$manifest" --raw` and record `.config.digest` and the manifest SHA-256. Verify the platform from the descriptor or image config. Treat a missing tag or unavailable credential as unresolved. An earlier robot image reuse finding covers a different release. [Prior registry evidence](../robot-image-reuse/ORE_PROJ_REUSE_REPORT.md)
3. Once image provisioning is authorized, provision only the approved digest references on the inner daemon. An explicitly approved registry pull would use `docker pull --platform linux/amd64 "$repository@$manifest"`. Verify the exact reference, OS/architecture and image ID with `docker image inspect`. Export the approved robot and GCS references and config IDs and run the validator with `--require-pins`. No registry requests or image transfers were performed for this report.

## Startup procedure and runtime gates

The AirStack CLI adds the root Compose file itself. Pass the override as a single additional `-f` with project name `ore-ms-m11-sim`. Keep `OSMO_AIRSTACK_UP=false` in the existing workflow. The CLI dry-run validated the launch configuration, selected the expected images from the overlay and exited before startup. Its general preflight logs a simulator-profile warning because its classifier omits `isaac-sim-livestream`. The resolved Compose configuration includes that service. [Startup script](../../../../airstack.sh) · [OSMO startup switch](../../../../osmo/workspace/entrypoint.sh#L263)

The command below is the candidate for a separately authorized boot after provisioning. It requires the approved image and asset variables above in the calling environment. Omitting the overlay and project arguments restores the standard startup path.

```bash
cd /root/AirStack
unset FLEET_CONFIG_FILE
export COMPOSE_PROFILES=desktop,isaac-sim-livestream NUM_ROBOTS=1 AUTOLAUNCH=true DISPLAY=
export AIRSTACK_NO_IMAGE_BUILD=1 AIRSTACK_REGISTRY_CACHE=0 AIRSTACK_NO_MODULE_COMPOSE=1
export ISAAC_SIM_SCRIPT_NAME=example_one_px4_pegasus_launch_script.py
export ISAAC_SIM_IMAGE=airlab-docker.andrew.cmu.edu/airstack/airstack@sha256:ba2402ec4f389fad6552d79e87871131c587d090963d1d894539016904f3e697
python3 ore-ms/ore-ms-research/isaac-readiness/sim-only/validate.py --require-pins &&
  ./airstack.sh up -p ore-ms-m11-sim -f overrides/ore-ms-m11-sim.compose.yaml --no-play --pull never
```

Each of the following is **UNVERIFIED** and requires runtime evidence before scientific use.

- **Network and routes.** Inspect the created network and containers. Require the internal isolated gateway option, only the two pinned bridge members, no route to the pod or physical networks, no published bindings, and no GCS network. Check for a subnet conflict before creation. Confirm denied off-bridge access with a controlled test endpoint and inspect the packet boundary for egress.
- **DDS and ingress.** Inventory active participants and subscriptions on domains 1, 0, and 99 from within the isolated simulation. Check that the Isaac and robot endpoints see one another as intended and that a test observer on a separate task-facing network cannot discover them. Confirm GCS is idle, robot SSH is absent, Xvfb listens only locally, and no Foxglove or other external command listener is published.
- **MAVLink and hardware.** Inspect device mappings and mounts and verify the processes lack physical serial, USB, and host hardware interfaces beyond the allowed GPU runtime devices. Inspect socket endpoints and sample blocked or cross-interface traffic. Require the selected MAVROS peer to be the simulated PX4 process in Isaac at the pinned address and port. Check this using simulated heartbeat evidence without arming or sending actuator commands.
- **Runtime and assets.** Verify GPU access inside Isaac and the desktop robot, then check that Kit, Pegasus, ROS bridge, and PX4 SITL load from the provisioned image and local asset closure. Confirm robot colcon, DDS transport, and private IPC work with these privileges and mounts. Stop if assets require external network access or a required process needs privilege escalation.
- **Scientific readiness.** Once independently authorized, verify native step and ROS clock observability before a bounded writer test. A valid cadence or geometry receipt still requires the unchanged exact 21-epoch and native association gates. [Cadence worker qualification](../../STATIC_ISAAC_CLOCK_CADENCE_R4.md) · [Sealed producer qualification](../../STATIC_ISAAC_SEALED_GEOMETRY_CAPTURE_R4.md)

## Static checks performed

`validate.py` read the fully merged Compose JSON, checked the service and network inventory, and saved a credential-free projection of the inspected fields. Seven mutations were rejected, covering privilege, published ports, serial devices, host networking, GCS launch, serial MAVROS, and a remote DDS peer. `--require-pins` rejected the unresolved local image set. The AirStack CLI dry-run exited before boot, and the Docker container list remained empty. The M05–M08 package and experiment-plan checksums passed. [Static validator](validate.py) · [Resolved evidence](resolved.json)
