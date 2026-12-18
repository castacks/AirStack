# Static UAV-ON 1.0 on OSMO

Run from a pushed AirStack `UAV-ON` revision. Each workflow checks out that
revision and prepares one environment. It uses the RAVEN revision in
`simulation/ms-airsim/uavon/prepare_raven.sh` and its RayFronts and LVLM pins.

```bash
python3 osmo/uavon/workflow.py Barnyard >/tmp/barnyard.yaml
osmo workflow submit /tmp/barnyard.yaml --pool coasei --dry-run
osmo workflow submit /tmp/barnyard.yaml --pool coasei
```

The workspace pulls three images using the registry credential provided by
OSMO. Docker calls a registry-specific helper for each pull. The worker builds
the ROS packages and RayFronts extension once. The two GPUs share a workspace
with 16 CPUs and 96 GiB RAM. AirSim and InternVL run on the first GPU and
RayFronts on the second. The batch uses 0.5 m voxels and 20 m depth.

The UAV-ON build applies `mighty-tracking.patch` to a temporary copy of the
pinned MIGHTY source. This keeps the start of replanned trajectories close
to measured odometry during turns and braking. It also allows a valid
empty occupancy grid at startup in open terrain and clears stale obstacle
points when the sliding window empties. The search uses a 1 m/s
planner speed, 1.2 m obstacle inflation and a 1.5 m static clearance setting.
The tracking adapter faces the requested travel direction and limits PID
setpoints against the local occupied grid and recent front depth returns.
OSMO batch runs enable **lidar-assisted navigation**. MIGHTY maps a
simulated 360° AirSim lidar (32 channels, 25 m, 10 Hz) to detect obstacles
such as glass with collision geometry absent from camera depth. RAVEN and
the LVLM still receive the same camera inputs. This sensor suite differs
from an RGB-D-only evaluation. Keep results separate. Each attempt records
the mapping source in `planner_sensor.txt`. Set `UAVON_LIDAR=0` to reproduce
front-depth navigation or `UAVON_LIDAR=1` to enable lidar for a local run.

The evaluator corrects takeoff drift before scoring. It waits for a stable hover at the annotated pose. The 30 s scan
counts toward travel. The search ends on RAVEN's visit signal or when both
900 m of travel and 300 nonempty global plan publications have been measured.
The result distinguishes a stop within 20 m from a false positive and records
a separate oracle metric for passing within range.

Each pass defers collisions and incomplete attempts to the next pass with
a new seed. A second collision ends that episode. The workflow logs the ID
and uploads `final-collision.txt` with diagnostics only. When replacing a
worker before any valid bags are saved, pass `--prior-collisions` followed
by episode IDs that have already collided once. A second incomplete attempt leaves a
`final-incomplete.txt` report and lets the other episodes run. This applies to
setup, stall and recording failures independently of the collision counter. The cluster time limit applies to the whole environment.
Review the incomplete attempts and collision counts alongside the results
to avoid counting retries as independent episodes.

## Reading the output

OSMO logs show the workflow's NAS path under
`/volume4/dsta/raven-ablations/<workflow-id>`. Each `episode-<id>-attempt-<n>`
has flight logs, configuration and version information. Check for `BAG OK`
and `NAS verified` on the same attempt. Collisions and incomplete attempts
retain diagnostics only.

The MCAP allowlist lives in `simulation/ms-airsim/uavon/bag.py`. For each
`/rayfronts/msg_serv/voxels_sim/all` PointCloud2 use the matching
`/uavon/voxel_labels` string array in recording order. The point fields
are x, y, z and one sim_i per label index. The LVLM can change the array
during a run. Use `samples.jsonl` for post-hover time, NED position and yaw
and `eval.log` for measured travel, behavior and global plan counts.
