# UAV-ON with RAVEN and MIGHTY

This runner flies one [UAV-ON](https://github.com/iLearn-Lab/ACMMM25-UAV_ON) validation episode in Microsoft AirSim using PX4 SITL. The AirStack `uav_on` stack runs the interface, takeoff, MIGHTY v0.1.5, trajectory controller and PID. A separate RayFronts container runs [RAVEN](https://github.com/castacks/RAVEN) and InternVL3. Neither the AirStack RAVEN module nor DROAN is launched.

## Run locally

Use Linux x86-64, Python 3.11+, curl, Git, uv, Docker with NVIDIA support and access to the AirStack image registry. Windowed mode uses X11 and xauth. Install Foxglove Desktop and GNOME Terminal for the optional live views. Allow disk space for images, model weights, and both a compressed and extracted copy of each selected scene.

From an AirStack checkout on the UAV-ON branch, run

```bash
tool=simulation/ms-airsim/uavon/launch.sh
"$tool" prepare
"$tool" list
RAVEN_DIR="$HOME/RAVEN" SCENE=Barnyard EPISODE=0 "$tool" run
```

The first command builds the AirStack packages and prepares the separate RAVEN cache. By default the launcher uses a cloned RAVEN at `8b12b24`, with RayFronts `b59080c` and LVLM `7e5c652`. Set `RAVEN_DIR` to use a local checkout with matching initialized submodules. Only the two submodule directories are mounted from that checkout, both read-only. The native extension is built from the pinned RayFronts revision. A checkout with different C++ code needs a matching rebuild. The models share GPU 0 unless you set `LVLM_GPU=1` on a two-GPU host.

The list command enumerates 733 episodes across the ten recommended scenes. The four additional scenes with reported depth limitations can be selected explicitly. The runner fetches the selected annotation and scene, verifies the archive and upstream scorer, and caches them under `simulation/ms-airsim/assets/scenes/uavon`. Set `UAVON_CACHE` to an absolute directory to change this. The simulator renders a chase camera. Use `MS_AIRSIM_HEADLESS=true` for offscreen rendering.

The live log reports the current mode, voxel and ray softmax maxima, and the largest connected cluster for each target. For example, `cluster 4/5` means the largest group of voxels scoring above 0.70 contains four connected cells and the minimum is five.

Use a second terminal to inspect or stop the simulation

```bash
cache=${UAVON_CACHE:-simulation/ms-airsim/assets/scenes/uavon}
out=$(cat "$cache/last")
tail -F "$out/live.log"
# After the run, or to interrupt it
simulation/ms-airsim/uavon/launch.sh down
```

One stack can run at a time. The runner uses four Docker containers named `uavon-sim`, `uavon-robot`, `uavon-foxglove` and `uavon-rayfronts`. There is no bag recorder. The simulator and Foxglove bridge remain available after scoring until shutdown.

## Memory profile

The default for new launches adapts the [RayFronts low-memory preset](https://github.com/RayFronts/RayFronts/blob/main/experiments/preset_configs/low_mem.yaml). The mapper resizes RGB and depth to 224 × 224, projects at most 1,000 occupied and 3,000 empty samples per processed frame and integrates voxels every two frames. It samples up to 100 new rays per frame and bins them in 20° increments with mask erosion disabled. Ray accumulation and pruning run every four processed frames after an initial two-frame delay (updates 6, 10, 14 and so on). Ray tracing is disabled, so the mapper skips occlusion checks and discards rays when their frontier disappears. These settings can change coverage and scores. The AirSim sensors, LVLM feed and MIGHTY depth input remain at 448 × 448. The initial scan uses every second synchronized RGB-D and pose sample. After the scan the low-memory profile processes one in six samples. Set `RAVEN_FRAME_SKIP` to a nonnegative integer to override the search setting. A value of 0 processes every synchronized sample.

Keep the NARadio encoder, its native features and ROS visualization. The upstream PCA setting needs a fitted basis, and this RAVEN fork reads native feature vectors directly in its behavior checks. The profile leaves occupancy pruning and semantic pruning at this fork's defaults. Set `RAVEN_LOW_MEM=0` to reproduce the initial 448 × 448 mapper profile. Both profiles use 1 m voxels and write the resolved settings to `policy/config.yaml`.

The RayFronts depth limit defaults to 20 m. Beyond this planar camera depth the mapper samples semantic rays instead of placing occupied surface voxels. AirSim, MIGHTY and InternVL still receive their original sensor streams. To repeat the autonomous truck test with normalized RGB, run

```bash
RAVEN_DIR="$HOME/RAVEN" SCENE=Barnyard EPISODE=89 UAVON_INPUT=rgb-normalized RAVEN_DEPTH_LIMIT=20 RAVEN_FRAME_SKIP=5 simulation/ms-airsim/uavon/launch.sh run
```

Set `RAVEN_DEPTH_LIMIT=30` to repeat the longer-range comparison. The resolved cutoff is recorded in `policy/config.yaml`.

### Ray diagnostics

Set `UAVON_RAY_AUDIT=1` for a diagnostic search. Each line of `policy/ray_audit.jsonl` records the scores of the best incoming sample and mapped bin, query labels, and counts of removed and merged bins. The `events` list tracks changes to the previous peak and all bins previously above the ray threshold. Each event contains the bin key (mapper XYZ and two angles), action, previous weight and score, and new weight and score. Removed bins have null new values. A merge increases the weight of a surviving bin. Check for label changes before attributing a score change to a merge. With ray tracing enabled the sample buffer can include recast rays. This optional logging adds computation and can affect timing.

## Waypoint priority

The UAV-ON runner follows the [RAVEN behavior order](https://arxiv.org/pdf/2509.23563#page=8). Once a behavior supplies a valid path, its goal stays fixed even if scores fall or the underlying ray disappears. A higher-priority behavior with a valid route can take over immediately. Changing the target query also clears the lock. Lower-priority behaviors wait for arrival. The mapper still updates scores while the goal is locked.

| Priority, highest first | Arrival check |
| --- | --- |
| Voxel | Within 3 m of the approach pose. A visit requires a current overlapping detection. |
| Ray | Within 4 m of the first pose, 6 m along the selected ray. |
| LVLM | Within 4 m of the last pose. |
| Frontier | Within 5 m of the centroid. |

Arrival uses the same altitude bounds as MIGHTY. The runner republishes the locked route with fresh timestamps. The policy log includes each acquisition, preemption and release. There is no timeout on a locked waypoint, so an unreachable goal can hold the drone until a higher-priority goal or a query change.

## Flight and scoring

1. Start at the episode's horizontal position and heading. The local map origin is the settled launch point. Barnyard 0 uses measured terrain height. Other starts settle under gravity unless a file named `SCENE-ID.ground` in the cache supplies a ground spawn Z in world NED meters.
2. Load the models, fly the AirStack takeoff action and check the simulator position against the requested XYZ start. Require less than 0.75 m error and speed below 0.35 m/s for ten samples. Failed staging produces no score.
3. Start the evaluator, publish the category query and begin mapping. The first populated occupancy map starts one in-place yaw revolution at 12°/s. Both 30 seconds and 360° measured by AirSim must pass before RAVEN can publish a route. The evaluator includes elapsed time, collision checks and all XYZ drift during the scan. Pure rotation adds no artificial distance.
4. RAVEN resumes its configured frame skip after the scan. Its voxel, ray, LVLM-guided and frontier behaviors choose routes. The AirStack adapter bounds the Z of the copy sent to MIGHTY and faces the forward camera along the trajectory when MIGHTY supplies all-zero yaw. RayFronts consumes AirSim planar depth directly. MIGHTY receives XYZ points back-projected from the same depth using camera intrinsics.
5. The first RAVEN voxel visit is treated as a stop. A collision ends the episode. No action, update or mission-time limit applies. Sensor, policy or scan failures interrupt the trial and leave it unscored. An uncapped flight may continue indefinitely until stopped manually.

**Mapping settings.** RAVEN uses 1 m semantic and occupancy voxels. The frontier stride is one voxel because the release stride of five would create 5 m gaps outside the 2.7 m clustering radius. The launcher mounts read-only overrides for this process. The geometry override corrects initial ray aggregation in RayFronts `b59080c`. It applies each observation weight once, divides each bin’s summed features by its total weight and retains the weight for subsequent updates. Ray search needs a target softmax above 0.60. Voxel search needs at least five connected voxels above 0.70 with face, edge or corner adjacency. The source revision is checked against the expected threshold expressions before launch. MIGHTY keeps its own 0.2 m occupancy grid and 0.15 m planning resolution.

**Protocol difference.** This is a continuous-flight adaptation. The [upstream script](https://github.com/iLearn-Lab/ACMMM25-UAV_ON/blob/91068321ddb10fdab1db977777fa3d787466b0d1/scripts/eval_fixed.sh) budgets 150 discrete actions. Here the frame counter counts map updates, including the scan. Report continuous results separately. The upstream aggregate script infers a step-limit termination at exactly 150 frames, so use the per-trial stop and collision fields for termination analysis.

The evaluator records world NED positions and cumulative 3D distance. Success requires a stop within 20 m of an annotated target without collision. Oracle success uses the closest sampled approach without collision. The output directory contains `eval.log`, `samples.jsonl`, `versions.txt`, `logs/<scene>/.../task_<id>/result.json`, the trajectory JSONL and the upstream report in `metrics.txt`. Detailed flight counters are in `diagnostics.log`. The live log displays each target's maximum softmax over current voxels and current rays. Both values can decrease as features or labels change. A dash means no score is available.

## Inspect a known target

To investigate the encoder with a known location, run a separate unscored flight from the AirStack root.

```bash
UAVON_DIRECT=1 RAVEN_DIR="$HOME/RAVEN" SCENE=Barnyard EPISODE=89 simulation/ms-airsim/uavon/launch.sh run
```

After hover verification, the diagnostic turns the camera toward the annotated center and sends MIGHTY a route to a viewing point 8 m short of it horizontally. Actual hover position can vary with obstacles and planning tolerance. The diagnostic skips the panorama and disables autonomous route selection. It keeps the query and five background labels fixed. It stays active until shutdown. No benchmark result is written.

The terminal shows current softmax maxima, raw cosine at each peak, the strongest competing label, counts above threshold and largest connected component. The full label scores at each peak are in `policy/raven.log`. Use `/rayfronts/msg_serv/voxels_sim/q5_truck` with the `sim` field on Barnyard 89 and use `/rayfronts/queries/truck/rays` for query rays. The `/filtered_rays` arrows are only published by the autonomous ray behavior. Set the color range to 0 through 1. Background label indices can change across restarts.

The launcher defaults to the pinned encoder's original RGB preprocessing. Set `UAVON_INPUT=rgb-normalized` to keep RADIO's checkpoint input conditioner in the model. Both RGB options work for normal search and the diagnostic. The diagnostic also accepts `bgr` and `bgr-normalized` to deliberately reverse the camera channels for testing. Each trial should begin with an empty map to separate preprocessing effects from accumulated history.

## Foxglove

Connect to `ws://127.0.0.1:8765` and use a 3D panel with fixed frame `map`. The launcher exports the AirStack Iris USD as GLB for the bridge. Set `IRIS_GLB` to supply an existing export.

| Topic | Display |
| --- | --- |
| `/gcs/robot_markers` | Iris mesh, orange flown path and cyan trajectory |
| `/rayfronts/voxel_rgb` or `/gcs/payload/robot_1/rgb_voxels` | RGB cloud, color field `rgb`, 1 m cubes. Enable one copy. |
| `/uavon/ground_truth` or `/gcs/annotations/bboxes` | Magenta arrow and label at the annotated target center. Ground truth is for display and scoring only. |
| `/robot_1/global_plan` | Original RAVEN route |
| `/robot_1/uavon/bounded_plan` | Route sent to MIGHTY |
| `/robot_1/sensors/front_stereo/left/image_rect` | RGB camera |
| `/robot_1/sensors/front_stereo/left/depth_ground_truth` | 32-bit planar depth in meters |

For Barnyard 0 the target is a bus stop approximately 21 m east and 46 m south of takeoff. Zoom out far enough to see the annotation. The runner sequences takeoff and search automatically.
