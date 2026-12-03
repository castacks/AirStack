# Project AirSim

[Project AirSim](https://github.com/iamaisim/ProjectAirSim) is the maintained successor to Microsoft AirSim, developed by IAMAI Simulations on Unreal Engine 5. AirStack runs it with PX4 SITL in lockstep and a C++ ROS 2 bridge. The bridge publishes the same sensor topics as the other simulators, plus a 3D LiDAR. That LiDAR means the default MIGHTY stack (`full_default`) runs on Project AirSim; Microsoft AirSim (legacy) has no LiDAR and runs only the stereo-based DROAN stacks.

<video controls muted loop playsinline preload="metadata" poster="../../assets/media/project_airsim_demo_poster.jpg" style="max-width: 100%;">
  <source src="../../assets/media/project_airsim_demo.mp4" type="video/mp4">
</video>
*The default MIGHTY stack (`full_default`) flying a 100 m street route on Project AirSim's LiDAR in the Neighborhood environment, followed by the optional chase camera, with the onboard left stereo camera inset (`airstack up --sim projectairsim --scene neighborhood`, 3× speed).*

## Overview

What Project AirSim provides in AirStack:

- **PX4 SITL in lockstep.** PX4 v1.16.1 connects over HIL TCP on a steppable 3 ms clock. MAVROS in the robot container talks to PX4 exactly as it does on hardware.
- **Stereo + depth + 3D LiDAR.** Front stereo RGB, ground-truth depth, and a GPU-rendered Ouster-style LiDAR on the same topics Isaac Sim uses.
- **Headless rendering.** Cameras render in `--headless` mode, so camera-dependent CI tests run without a display.
- **Packaged UE5 environments.** Blocks, Neighborhood, LandscapeMountains and CityEnviron, downloaded on first use. No Omniverse account is required.
- **Selectable vehicle dynamics.** Built-in fast-physics (the default) or JSBSim.

**Trade-offs vs Isaac Sim:**

- Lighter: no Nucleus, about 8 GB image, environments of 0.9–3.3 GB, and the stack is flight-ready in under a minute (see [Compute cost](#compute-cost)).
- Fewer environments and assets; scenes come as packaged binaries, not editable USD.
- The LiDAR is sparser than Isaac's OS1-128 model (about 10k points per sweep).

## Quick Start

### 1. Launch

```bash
airstack up --sim projectairsim            # aliases: --sim pas, --sim project-airsim
airstack up --sim projectairsim --headless # no GUI; cameras still render
```

(Equivalently: `airstack up --env-file overrides/project-airsim.env`.)

The first launch downloads the Blocks environment (about 870 MB) into `simulation/project-airsim/assets/envs/`; progress shows in the container's `pas` tmux window. Wait until the stack is flight-ready:

```bash
airstack ready
```

### 2. Pick an environment

```bash
airstack up --sim projectairsim --scene neighborhood
```

| `--scene` | Environment | Download | Spawn |
|---|---|---|---|
| `default`, `blocks` | Blocks | 0.9 GB | surveyed |
| `neighborhood` | Neighborhood | 2.0 GB | surveyed |
| `landscape-mountains` | LandscapeMountains | 0.9 GB | world origin — set `PROJECT_AIRSIM_SPAWN_ORIGIN` |
| `city-environ` | CityEnviron | 3.3 GB | world origin — set `PROJECT_AIRSIM_SPAWN_ORIGIN` |

Environments come from the Project AirSim GitHub release named by `PROJECT_AIRSIM_RELEASE` (default `v1.1.0`). Each download is checked against the SHA-256 GitHub publishes for it. See [Spawn origins](#spawn-origins) for why some environments need a spawn point.

### 3. Pick the physics model

```bash
airstack up --sim projectairsim --physics jsbsim
```

See [Choosing a physics model](#choosing-a-physics-model).

### 4. Connect

```bash
airstack connect project-airsim
```

The tmux session `project-airsim` has these windows:

| Window | Process |
|---|---|
| `pas` | The packaged UE5 environment |
| `loader` | One-shot scene loader (idle afterwards) |
| `robot_<i>_px4` | PX4 SITL shell for robot *i* (`pxh>`; try `commander status`) |
| `bridge` | The ROS 2 bridge: rates per stream every 10 s |

## Architecture

```mermaid
flowchart LR
  subgraph PAS["project-airsim container (172.31.0.200)"]
    UE["Packaged UE5 environment<br/>topics :8989 · services :8990"]
    LOAD["pas_scene_loader<br/>(loads the generated scene, exits)"]
    BR["pas_ros_bridge (C++)<br/>one process, one DDS domain per robot"]
    PX["PX4 SITL × N<br/>HIL TCP 4560+i (lockstep)"]
    LOAD -- services --> UE
    BR -- topics --> UE
    PX -- TCP --> UE
  end
  subgraph R["robot container robot_i (ROS_DOMAIN_ID = i)"]
    MAV["MAVROS"]
    STACK["autonomy stack"]
  end
  MAV <-- "MAVLink UDP 14580+i ↔ 14540+i" --> PX
  BR -- "/clock, sensors, ground truth" --> STACK
```

Startup order (`simulation/project-airsim/docker/entrypoint.sh`). The order matters because PX4 must start after the scene exists:

1. `config/generate_scene.py` writes one scene file (every robot's config inlined) and `airstack_meta.json`, the bridge's topic map.
2. `colcon build` of `ros_ws` (the bridge, linked against the pinned C++ client in `/opt/projectairsim`).
3. The UE5 environment starts; the entrypoint waits for its services port.
4. `pas_scene_loader` loads the scene and exits.
5. After `PROJECT_AIRSIM_PX4_START_DELAY` seconds, one PX4 SITL instance per robot starts (`-i <i>`).
6. `pas_ros_bridge` starts.

**One bridge process for all robots.** Project AirSim's topic socket accepts exactly one client. The bridge holds it and fans data out to one ROS 2 context per robot, each on that robot's `ROS_DOMAIN_ID`. Any other tool that connects to the topics port (8989) while AirStack runs disconnects the bridge. Tools that only need services (such as `createVoxelGrid` or ground-truth kinematics) can use the services port (8990) freely.

**PX4 ports for robot *i*:**

| Link | Port | Notes |
|---|---|---|
| HIL lockstep | TCP 4560+i | Project AirSim listens; PX4 connects |
| MAVROS (offboard) | UDP 14580+i ↔ 14540+i | Same as Isaac Sim and hardware |
| Project AirSim control link | UDP 24540+i | Deliberately unused. Project AirSim's default (14540) would take MAVROS's port. |

Because Project AirSim's own control link is parked on an unused port, its parameter push never reaches PX4. PX4 parameters are therefore set PX4-side, through `PX4_PARAM_*` environment variables in the entrypoint.

## Choosing a physics model

| | `fast-physics` (default) | `jsbsim` |
|---|---|---|
| Model | Project AirSim's rigid-body quad: point-mass rotors, box drag | Auterion's `quadrotor_x` JSBSim flight-dynamics model |
| Status | Validated: liveliness, sensors, takeoff/hover/land, fixed trajectories, MIGHTY waypoint flight, two robots | Validated: liveliness, takeoff/hover/land (0.5–2 m/s), one robot |
| Use for | All AirStack testing | Flight-dynamics fidelity: JSBSim's aerodynamics, propulsion and landing gear |

Selection, first match wins:

1. `airstack up --physics jsbsim` (or `PROJECT_AIRSIM_PHYSICS`), for every robot
2. fleet file `robots.<name>.physics`, for one robot
3. fleet file `sim.physics`, for the whole fleet
4. vehicle manifest `project_airsim.physics` (`config/vehicles/<vehicle>/vehicle.yaml`)
5. `fast-physics`

A mixed fleet, for example:

```yaml
robots:
  robot_1: {spawn: [0, 0, 0]}
  robot_2: {spawn: [0, 3, 0], physics: jsbsim}
sim:
  physics: fast-physics
```

Both variants carry identical sensors and PX4 settings; only the dynamics differ. The choice per robot is printed in the container log (`generate_scene: robot_1: physics=...`).

JSBSim integrates in 1 ms substeps, three per 3 ms simulator tick. At the tick itself, `quadrotor_x`'s landing-gear friction solves unstably: the vehicle chatters on the ground (IMU spikes near 50 m/s²) and PX4 takes about 90 s to pass preflight. With 1 ms substeps it is at rest and ready in seconds, at no measurable CPU or real-time-factor cost.

The system tests take the same choice: `airstack test ... --sim projectairsim --physics jsbsim`.

## Spawn origins

Project AirSim places `0 0 0` at the Unreal world origin, not at a player start. In the packaged Blocks environment that origin lies inside a block and below the ground surface. A drone spawned there is pushed out of the geometry every few seconds, which looks like it teleports to the ground mid-flight. Each environment therefore has a **spawn origin** (NED metres, world frame), and fleet `spawn:` offsets apply relative to it:

| Environment | Spawn origin (NED) | How it was chosen |
|---|---|---|
| `blocks` | (−38, 0, −1.24) | Nearest point with a clear 40 m × 40 m area ahead and to the left; 5 cm above the measured ground |
| `neighborhood` | (0, 0, −1.24) | The world origin is open street (an east–west road); 5 cm above the measured ground |
| others | (0, 0, 0) | Not surveyed; the container log warns |

Override it with `PROJECT_AIRSIM_SPAWN_ORIGIN=x,y,z` (NED). To survey an environment:

1. Query occupancy with the `createVoxelGrid` service. Its grid axes come back in (y, up, x) order.
2. Pick a point above ground whose surroundings are clear.
3. Refine the height by landing a drone there: its landed height is the ground top.

Indoors, check the spawn with a camera frame before flying. In a packaged supermarket, the voxel survey missed a shelf deck over the world origin (takeoff stalled at 0.6 m) and wall freezers at a "clear" point. A frame from the chase camera (`PROJECT_AIRSIM_CHASE_CAM=true`) shows either at once.

Ground truth (`/robot_i/odom_ground_truth`) is reported relative to each robot's own spawn, matching MAVROS's local origin.

**Home geo point.** The default home (`PROJECT_AIRSIM_HOME_LAT/LON/ALT`) is Project AirSim's reference location (47.641468, −122.140165, 122 m). Project AirSim's magnetometer uses a dipole approximation whose inclination roughly matches the World Magnetic Model only near that location. PX4's EKF2 checks against the World Magnetic Model, so at a distant home it refuses to arm with *heading estimate not stable*.

## Sensors and Topics

Published by `pas_ros_bridge` on robot *i*'s domain:

| Topic | Type | Rate (default) |
|---|---|---|
| `/robot_i/sensors/front_stereo/{left,right}/image_rect` | `sensor_msgs/Image` (`bgr8`) | ~19 Hz |
| `/robot_i/sensors/front_stereo/{left,right}/camera_info` | `sensor_msgs/CameraInfo` | per image; right P[0,3] = −fx·baseline |
| `/robot_i/sensors/front_stereo/{left,right}/depth_ground_truth` | `sensor_msgs/Image` (`32FC1` m, NaN = no return) | ~19 Hz |
| `/robot_i/sensors/ouster/point_cloud_raw` | `sensor_msgs/PointCloud2` (x, y, z, intensity) | 10 Hz sweeps |
| `/robot_i/odom_ground_truth` | `nav_msgs/Odometry` (ENU, spawn-relative) | 50 Hz |
| `/robot_i/pas_bridge/diagnostics` | `diagnostic_msgs/DiagnosticArray` | every 10 s |
| `/clock` | `rosgraph_msgs/Clock` | ~83 Hz |
| `/robot_i/sensors/chase/image` (+ `camera_info`) | `sensor_msgs/Image` | 30 Hz, only with `PROJECT_AIRSIM_CHASE_CAM=true` |

All sensor streams use RELIABLE, keep-last-2 QoS, which matches both reliable and best-effort subscribers. Streams with no subscriber are not decoded.

**Frames.** Images use `camera_left` / `camera_right` (optical frames) and the cloud uses `ouster`, all defined by `iris_stereo_lidar.project-airsim.urdf`. Project AirSim works in NED (world) and FRD (body); the bridge converts to ENU / FLU.

**LiDAR.** Project AirSim's GPU LiDAR renders a complete 360° ring every frame (about 40 Hz) at a coarse azimuth step. The bridge merges the rings of each sweep period into one cloud and drops exact repeats, producing one dense sweep at `PROJECT_AIRSIM_LIDAR_RATE`, as a spinning sensor does. The defaults approximate the OS1-128 that Isaac Sim models: 128 channels, ±22.5°, 100 m range, 10 Hz.

**Depth** arrives from the simulator as half-precision metres, so resolution coarsens with range (about 1 cm at 10 m and 6 cm at 100 m).

## Lumen and recording

Camera images use the lighting the packaged environment was built with. Blocks has no dynamic global illumination, so its shadowed faces render near-black. Neighborhood's lighting fills its shadows. The released environments are Shipping builds, which ignore console-variable overrides (command line, `-ini:` and user config files alike), so their lighting model cannot be changed from outside the package.

`PROJECT_AIRSIM_LUMEN=true` or `false` forces Lumen GI and reflections on or off per RGB capture, through Project AirSim's `lumen-gi-enabled` / `lumen-reflections-enabled` capture settings. Unset keeps the environment's own method. The settings arrived after `v1.1.0` (Project AirSim PR #181), so the released environments ignore them. To use Lumen, package your own environment with the plugin built from Project AirSim `main` (see [Custom environments](#custom-environments)).

![Lumen off (left) and on (right) in a packaged supermarket scene: onboard RGB (top) and chase camera (bottom)](../../assets/media/project_airsim_lumen_ab.jpg)

In that supermarket scene, Lumen lifts the onboard camera's darkest-30 % pixels from a mean of 2 to 16 (0–255). It costs about 6 % of the onboard camera rate (16.0 → 15.1 Hz), 11 % of the 720p chase camera rate, and 0.4–0.9 GB of VRAM on an RTX 5090.

`PROJECT_AIRSIM_CHASE_CAM=true` adds a third-person camera (1280×720 at 30 Hz, gimbal-levelled, 6 m behind and 2 m above the drone), published on `/robot_i/sensors/chase/image` for demos and recordings.

## Custom environments

Any Unreal project can become a Project AirSim environment by adding the plugin and packaging it (upstream guide: [Using the plugin in a custom environment](https://github.com/iamaisim/ProjectAirSim/blob/main/docs/use_plugin.md)). This is also the route to Lumen, until a release ships the Lumen capture settings.

1. **Build the plugin** from Project AirSim `main` with the Unreal Engine version your project uses (`build.sh` in the Project AirSim repository). The built `unreal/Blocks/Plugins/{ProjectAirSim,Drone,Rover}` folders are the plugin.
2. **Add it to your project:** copy those three folders into `<Project>/Plugins/` and enable them in the `.uproject`. In `Config/DefaultEngine.ini` set `GlobalDefaultGameMode=/Script/ProjectAirSim.ProjectAirSimGameMode` and `GameDefaultMap` to your map. A Blueprint-only project needs an (empty) C++ `Source` module to compile the plugin.
3. **Cook the plugin content:** in `Config/DefaultGame.ini`, under `[/Script/UnrealEd.ProjectPackagingSettings]`, add `+DirectoriesToAlwaysCook=(Path="/ProjectAirSim")` (and `/Drone`, `/Rover`), plus `+MapsToCook=` for your map.
4. **Package a Development build for Linux:**
   ```bash
   $UE_ROOT/Engine/Build/BatchFiles/RunUAT.sh BuildCookRun -project=<Project>.uproject \
     -nop4 -build -cook -compressed -pak -stage -archive -archivedirectory=<out> \
     -map=/Game/<Path>/<Map> -clientconfig=Development -utf8output
   ```
   Use Development rather than Shipping, because Shipping ignores every console-variable override.
5. **Run it:** put the package under `simulation/project-airsim/assets/envs/<Name>/`, then launch with `PROJECT_AIRSIM_BINARY_PATH=/project-airsim-env/<Name>/<Project>.sh` and a spawn origin for the map (`PROJECT_AIRSIM_SPAWN_ORIGIN=x,y,z`, see [Spawn origins](#spawn-origins)).

!!! note "Unreal Engine 5.8"
    Plugin sources up to Project AirSim `1281f03` don't compile against UE 5.8, because `FJsonObject` keys are now `UE::FSharedString`. In `PASSceneConnector.cpp`, copy each key into an `FString` (`const FString Key(*Pair.Key);`) before concatenating it.

The client the `project-airsim` image compiles is pinned to `v1.1.0`. Its wire protocol is unchanged on `main`, so it drives environments built from `main`.

## Compute cost

Measured on one workstation (RTF = real-time factor). The workload is one robot running the `full_default` stack, headless, hovering at 10 m. Sim-container figures are averaged over 60 s of hover.

| | Project AirSim (Blocks) | Microsoft AirSim legacy (Blocks) | Isaac Sim (default scene) |
|---|---|---|---|
| `airstack up` → flight-ready | **22 s** | 21 s | 105 s |
| Simulator CPU | 5.4 cores | 3.3 cores | 6.5 cores |
| Simulator RAM | 1.0 GB | 0.5 GB | 12.7 GB |
| GPU utilisation | 79 % | 63 % | 19 % |
| GPU memory | 2.0 GB | 0.7 GB | 4.1 GB |
| Real-time factor | 1.00 | 1.00 | 1.17 |
| Simulator image | 8.4 GB | 8.6 GB | 23.1 GB |
| Environment download | 0.9 GB (once) | 0.2 GB (once) | streamed from Nucleus |
| Sensors simulated | stereo + depth + GPU LiDAR | stereo + depth | stereo + depth + RTX LiDAR |

Test conditions: single RTX 5090, 30 hardware threads, one robot; workspaces already built and environments already downloaded. CPU and RAM are measured on the simulator container (`docker stats`); GPU figures are above the idle desktop baseline. The robot container runs the same stack in all three (about 3.5 cores; less on Microsoft AirSim, which has no LiDAR for MIGHTY's mapping to consume). Unreal renders uncapped in headless mode, which is why Project AirSim's GPU utilisation is high on an otherwise idle scene.

## Configuration

All variables are optional; set them in `.env`, an `--env-file`, or the shell.

| Variable | Default | Description |
|---|---|---|
| `PROJECT_AIRSIM_ENV` | `blocks` | Packaged environment (`fetch_env.sh` key). Set by `--scene`. |
| `PROJECT_AIRSIM_RELEASE` | `v1.1.0` | Release to download environments from. Must match the client the image compiles (`PROJECT_AIRSIM_REF` build argument). |
| `PROJECT_AIRSIM_ENV_DIR` | `simulation/project-airsim/assets/envs` | Host directory holding downloaded environments |
| `PROJECT_AIRSIM_BINARY_PATH` | — | Explicit environment launcher in the container; bypasses `PROJECT_AIRSIM_ENV` |
| `PROJECT_AIRSIM_HEADLESS` | `false` | `-RenderOffScreen`; cameras still render. Set by `--headless`. |
| `PROJECT_AIRSIM_RENDER` | `vulkan` | `null` disables rendering entirely (no cameras or LiDAR): GPU-free physics and PX4 only |
| `PROJECT_AIRSIM_PHYSICS` | — (`fast-physics`) | `fast-physics` or `jsbsim`, for every robot. Set by `--physics`. |
| `PROJECT_AIRSIM_LUMEN` | — | `true` / `false` / unset; see [Lumen and recording](#lumen-and-recording) |
| `PROJECT_AIRSIM_CHASE_CAM` | `false` | Third-person chase camera |
| `PROJECT_AIRSIM_SPAWN_ORIGIN` | per environment | `x,y,z` NED spawn origin; see [Spawn origins](#spawn-origins) |
| `PROJECT_AIRSIM_SPAWN_SPACING` | `3` | Metres between robots (along ENU x) when no fleet is used |
| `PROJECT_AIRSIM_PX4_START_DELAY` | `3` | Seconds between scene load and PX4 start (too short gives a bad EKF origin) |
| `PROJECT_AIRSIM_CAM_WIDTH` / `_HEIGHT` / `_FOV` / `_RATE` / `_PITCH` | 480 / 300 / 90° / 20 Hz / 0° | Stereo cameras; baseline 0.12 m |
| `PROJECT_AIRSIM_LIDAR` | `true` | `false` removes the LiDAR |
| `PROJECT_AIRSIM_LIDAR_CHANNELS` / `_COLUMNS` / `_RATE` / `_RANGE` | 128 / 512 / 10 Hz / 100 m | LiDAR model |
| `PROJECT_AIRSIM_HOME_LAT` / `_LON` / `_ALT` | 47.641468 / −122.140165 / 122 | Geo origin; see [Spawn origins](#spawn-origins) |
| `PROJECT_AIRSIM_START_LANDED` | `true` | Hold robots at their spawn until takeoff |

**Version pinning.** The image compiles Project AirSim's C++ client from a shallow, sparse clone of the tag `PROJECT_AIRSIM_REF`, and checks that the tag resolves to the commit `PROJECT_AIRSIM_SHA` (build arguments in `simulation/project-airsim/docker/Dockerfile`). No Project AirSim source is kept in the AirStack repository or the final image. When upgrading, bump the tag, the commit and `PROJECT_AIRSIM_RELEASE` together: the server has no version handshake, and the bridge logs the server build on connect.

## Troubleshooting

**The drone teleports to the ground, or `collision_info` reports constant contacts.** The spawn is inside geometry. Survey the environment and set `PROJECT_AIRSIM_SPAWN_ORIGIN` (see [Spawn origins](#spawn-origins)).

**PX4: *heading estimate not stable*.** The home geo point is far from Project AirSim's reference location; see [Spawn origins](#spawn-origins).

**The bridge window shows *topic never appeared* or no data.** The scene did not load (check the `loader` window), or another client took the topics port. Restart the bridge in its window; the scene does not need reloading.

**The bridge exits with *sim clock went backwards*.** The scene was reloaded, which resets the clock to zero. PX4 must restart too, so restart the container.

**No environment launches.** Check the `pas` window. The download is verified against GitHub's SHA-256, so a mismatch aborts. `PROJECT_AIRSIM_BINARY_PATH` must point at the environment's `<Name>.sh` inside the container.

## See Also

- [Simulation Overview](../index.md): choosing between simulators
- [Simulation Scenes](../scenes.md): the cross-simulator scene catalog
- [`pas_ros_bridge`](https://github.com/castacks/AirStack/blob/develop/simulation/project-airsim/ros_ws/src/pas_ros_bridge/README.md): bridge internals
- Upstream: [Project AirSim documentation](https://iamaisim.github.io/ProjectAirSim/)
