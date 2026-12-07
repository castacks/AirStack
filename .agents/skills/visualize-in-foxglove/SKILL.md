---
name: visualize-in-foxglove
description: Add visualization of a ROS 2 topic to Foxglove/GCS. Use when you want a new topic (path, markers, odometry, etc.) to appear in the Foxglove dashboard on the GCS. Covers DDS router bridging, foxglove_visualizer_node integration, and coordinate frame translation.
license: Apache-2.0
metadata:
  author: AirLab CMU
  repository: AirStack
---

# Skill: Visualize a Topic in Foxglove / GCS

## When to Use

You want a topic published by a robot container to be visible in the Foxglove dashboard
running in the GCS container.

## Architecture Overview

```
Robot container (domain: ROS_DOMAIN_ID)
  └─ publishes topics

DDS Router (onboard_all)
  └─ bridges allowlisted topics to GCS domain

GCS container (domain: 0)
  ├─ Foxglove bridge → streams to browser
  └─ foxglove_visualizer_node → transforms & republishes as /gcs/robot_markers MarkerArray
```

**Key insight:** A topic must appear in the DDS router allowlist AND be subscribed to
in the GCS before it will appear in Foxglove. Missing either step = nothing shows up.

---

## Step 1 — Bridge the Topic in DDS Router

**File:** `robot/ros_ws/src/autonomy_bringup/onboard_all/config/dds_router.yaml`

Add an entry to the `allowlist` for every topic you want on the GCS:

```yaml
allowlist:
  - name: "rt/$(env ROBOT_NAME)/your/topic/here"
```

**Rules:**
- All ROS 2 topics must be prefixed with `rt/` (ROS Topic).
- Services use `rq/` (request) and `rr/` (reply).
- The router runs per-robot (one instance per robot container), so `$(env ROBOT_NAME)`
  expands to `robot_1`, `robot_2`, etc. automatically.
- Topics are bidirectional by default.
- Without this entry the topic simply does not cross domain boundaries — the GCS node
  will never see it regardless of how it subscribes.

After editing this file, **restart the robot containers** for the change to take effect.

---

## Step 2 — Subscribe and Visualize on the GCS

There are two paths depending on what you want to display:

### Path A — Display the raw topic directly in Foxglove

If the topic message type is natively supported by Foxglove (e.g. `nav_msgs/Path`,
`sensor_msgs/PointCloud2`, `visualization_msgs/MarkerArray`), just bridge it and add
a panel in Foxglove pointing at the topic. No extra GCS code needed.

**Limitation:** The topic arrives in the robot's local odom frame (`map` frame origin =
drone boot position). If you need it georeferenced (aligned with GPS/ENU), you must
translate it — see Path B.

### Path B — Translate and republish via foxglove_visualizer_node

**File:** `gcs/ros_ws/src/gcs_visualizer/gcs_visualizer/foxglove_visualizer_node.py`

This node auto-discovers robot topics, applies a GPS boot offset to convert from the
robot's local odom frame to ENU (map frame), and republishes everything as a single
`/gcs/robot_markers` MarkerArray.

Sibling visualizer nodes in the same package, useful as additional reference points:
`payload_visualizer_node.py` (gossip payload rendering), `polygon_collector_node.py`,
`waypoint_collector_node.py`. Shared frame/color helpers live in `gcs_utils.py`.

**Coordinate frame context:**
- Robot odometry uses a local `map` frame whose origin is the drone's position at boot.
- GPS coordinates are converted to ENU relative to `ORIGIN_LAT/LON/ALT` (Lisbon by default).
- `_gps_boot[robot_name]` = ENU position of the odom origin = offset to add to all
  odom-frame coordinates.
- Trajectory and global plan markers are in odom frame → add boot offset to `points`.
- Do NOT also offset `pose.position` for LINE_STRIP/ARROW markers — their points are
  already in the header frame; double-offsetting the pose causes wrong positions.

**To add a new topic type, follow this pattern (shown for `nav_msgs/Path`):**

1. **Add suffix constant and regex pattern:**
```python
PLAN_SUFFIX = '/global_plan'
self._plan_pattern = re.compile(rf'^/({re.escape(self._prefix)}_\w+){re.escape(PLAN_SUFFIX)}$')
```

2. **Add state dicts and subscribed set:**
```python
self._global_plans    = {}   # robot_name -> latest nav_msgs/Path
self._subscribed_plan = set()
```

3. **Discover and subscribe in `_discover_robots`:**
```python
if topic not in self._subscribed_plan:
    m = self._plan_pattern.match(topic)
    if m and 'nav_msgs/msg/Path' in type_list:
        name = m.group(1)
        self.create_subscription(
            Path, topic,
            lambda msg, n=name: self._plan_callback(msg, n),
            10,   # use default RELIABLE QoS for planning topics
                  # use SENSOR_QOS for high-rate sensor streams
        )
        self._subscribed_plan.add(topic)
```

4. **Add callback:**
```python
def _plan_callback(self, msg: Path, robot_name: str):
    self._global_plans[robot_name] = msg
```

5. **Render in `_publish_markers` (skip silently if not yet received):**
```python
plan = self._global_plans.get(robot_name)
if plan is not None and boot is not None:
    line = Marker()
    line.header.frame_id = 'map'
    line.ns = f'{robot_name}_global_plan'
    line.type = Marker.LINE_STRIP
    ...
    for pose_stamped in plan.poses:
        p = pose_stamped.pose.position
        line.points.append(Point(x=p.x + bx, y=p.y + by, z=p.z + bz))
    array.markers.append(line)
```

**QoS guidance:**
- High-rate sensor/visualization streams (odom, trajectory_vis): use `SENSOR_QOS` (BEST_EFFORT)
- Infrequently-published planning topics (global_plan): use `10` (default RELIABLE)

---

## Recorded GCS bags

Inspect the MCAP channel summary before assuming a visualization stream was recorded.
`/gcs/sim_ground` is a flat, colored TRIANGLE_LIST at z=-0.01, generated from the
simulator overhead image by `_build_sim_ground_marker`; it is not environment mesh
geometry. Each image cell has six vertices and six copies of its color. Image row
zero maps to positive world Y. A replay can recover the raster from every sixth
color and the world bounds from the vertices without launching Isaac Sim.
`/gcs/annotations/bboxes` contains target annotations, not all building geometry.
Keep these distinctions visible when presenting a reconstructed 3D playback.

RGB voxels may be in `bags/robot_N/robot_N_0.mcap` even when absent from the GCS
bag. `/robot_N/rayfronts/voxel_rgb` already uses FLU coordinates, so do not apply
RDF-to-FLU rotation again. For a ground-relative annotation/trajectory view, add
spawn X/Y once and retain local Z, matching `RavenNav._local_to_world` in
`raven_nav_node.py`. This differs from the GCS ENU view's full GPS translation:
boot ENU Z includes the scene-versus-datum altitude gap and would lift this cloud
above the ground-relative GT and paths.

Recorded GCS payload markers can carry wall-clock header stamps while robot
odometry headers carry simulation time. Convert marker arrival times by
interpolating between the odometry messages' MCAP log times and header stamps.
For multi-robot interaction clips, preserve one common absolute simulation
timeline: subtracting each robot's distinct mission start independently can
misorder completion and revisit events. Per-robot search-window normalization
is appropriate for scoring, but is not a shared interaction clock.

## Step 3 — Verify

```bash
# Check topic is crossing the domain bridge
docker exec airstack-robot-desktop-1 bash -c "ros2 topic echo /robot_1/your_topic --once"

# Check GCS is receiving it
docker exec airstack-gcs-1 bash -c "ros2 topic echo /robot_1/your_topic --once"

# Check GCS node subscribed (look for log line)
docker logs airstack-gcs-1 2>&1 | grep "Subscribed to"

# Check the combined marker output
docker exec airstack-gcs-1 bash -c "ros2 topic echo /gcs/robot_markers --once"
```

---

## Common Pitfalls

| Symptom | Cause | Fix |
|---------|-------|-----|
| Topic visible on robot, not on GCS | Not in dds_router allowlist | Add `rt/$(env ROBOT_NAME)/topic` to allowlist |
| Topic on GCS but not in Foxglove | Not subscribed in foxglove_visualizer_node or Foxglove panel missing | Add subscription or add panel |
| Marker appears at wrong position | Missing boot GPS offset | Apply `bx, by, bz` from `_gps_boot` to all points |
| Marker double-offset | Added boot to both `pose.position` AND `points` | Only offset `points` for LINE_STRIP/ARROW markers |
| Planning topic missed after late publish | Using BEST_EFFORT QoS | Use `10` (RELIABLE) for planning topics |
| New robot not discovered | Topic appeared before discovery timer fired | Discovery runs every 5s; wait or trigger manually |
