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

The default for new launches adapts the [RayFronts low-memory preset](https://github.com/RayFronts/RayFronts/blob/main/experiments/preset_configs/low_mem.yaml). The mapper resizes RGB and depth to 224 × 224, projects at most 1,000 occupied and 3,000 empty samples per frame and integrates each frame immediately. It bins rays in 30° increments with ray tracing and mask erosion disabled. These settings can change coverage and scores. The AirSim sensors, LVLM feed and MIGHTY depth input remain at 448 × 448. The release already caps rays at 50 per frame.

Keep the NARadio encoder, its native features and ROS visualization. The upstream PCA setting needs a fitted basis, and this RAVEN fork reads native feature vectors directly in its behavior checks. The profile leaves occupancy pruning and semantic pruning at this fork's defaults. Set `RAVEN_LOW_MEM=0` to reproduce the initial 448 × 448 mapper profile. Both profiles use 2 m voxels and write the resolved settings to `policy/config.yaml`.

## Flight and scoring

1. Start at the episode's horizontal position and heading. The local map origin is the settled launch point. Barnyard 0 uses measured terrain height. Other starts settle under gravity unless a file named `SCENE-ID.ground` in the cache supplies a ground spawn Z in world NED meters.
2. Load the models, fly the AirStack takeoff action and check the simulator position against the requested XYZ start. Require less than 0.75 m error and speed below 0.35 m/s for ten samples. Failed staging produces no score.
3. Start the evaluator, publish the category query and begin mapping. The first populated occupancy map starts one in-place yaw revolution at 12°/s. Both 30 seconds and 360° measured by AirSim must pass before RAVEN can publish a route. The evaluator includes elapsed time, collision checks and all XYZ drift during the scan. Pure rotation adds no artificial distance.
4. RAVEN resumes its configured frame skip after the scan. Its voxel, ray, LVLM-guided and frontier behaviors choose routes. The AirStack adapter bounds the Z of the copy sent to MIGHTY and faces the forward camera along the trajectory when MIGHTY supplies all-zero yaw. RayFronts consumes AirSim planar depth directly. MIGHTY receives XYZ points back-projected from the same depth using camera intrinsics.
5. The first RAVEN voxel visit is treated as a stop. A collision ends the episode. No action, update or mission-time limit applies. Sensor, policy or scan failures interrupt the trial and leave it unscored. An uncapped flight may continue indefinitely until stopped manually.

**Mapping settings.** RAVEN uses 2 m semantic and occupancy voxels. The frontier stride is one voxel because the release stride of five would create 10 m gaps outside the 2.7 m clustering radius. Detection thresholds and the minimum voxel component size are unchanged. The latter covers a larger physical volume at this resolution. MIGHTY keeps its own 0.2 m occupancy grid and 0.15 m planning resolution.

**Protocol difference.** This is a continuous-flight adaptation. The [upstream script](https://github.com/iLearn-Lab/ACMMM25-UAV_ON/blob/91068321ddb10fdab1db977777fa3d787466b0d1/scripts/eval_fixed.sh) budgets 150 discrete actions. Here the frame counter counts map updates, including the scan. Report continuous results separately. The upstream aggregate script infers a step-limit termination at exactly 150 frames, so use the per-trial stop and collision fields for termination analysis.

The evaluator records world NED positions and cumulative 3D distance. Success requires a stop within 20 m of an annotated target without collision. Oracle success uses the closest sampled approach without collision. The output directory contains `eval.log`, `samples.jsonl`, `versions.txt`, `logs/<scene>/.../task_<id>/result.json`, the trajectory JSONL and the upstream report in `metrics.txt`. Detailed flight counters are in `diagnostics.log`. The live log displays each target's maximum softmax over current voxels and current rays. Both values can decrease as features or labels change. A dash means no score is available.

## Foxglove

Connect to `ws://127.0.0.1:8765` and use a 3D panel with fixed frame `map`. The launcher exports the AirStack Iris USD as GLB for the bridge. Set `IRIS_GLB` to supply an existing export.

| Topic | Display |
| --- | --- |
| `/gcs/robot_markers` | Iris mesh, orange flown path and cyan trajectory |
| `/rayfronts/voxel_rgb` or `/gcs/payload/robot_1/rgb_voxels` | RGB cloud, color field `rgb`, 2 m cubes. Enable one copy. |
| `/uavon/ground_truth` or `/gcs/annotations/bboxes` | Magenta arrow and label at the annotated target center. Ground truth is for display and scoring only. |
| `/robot_1/global_plan` | Original RAVEN route |
| `/robot_1/uavon/bounded_plan` | Route sent to MIGHTY |
| `/robot_1/sensors/front_stereo/left/image_rect` | RGB camera |
| `/robot_1/sensors/front_stereo/left/depth_ground_truth` | 32-bit planar depth in meters |

For Barnyard 0 the target is a bus stop approximately 21 m east and 46 m south of takeoff. Zoom out far enough to see the annotation. The runner sequences takeoff and search automatically.
