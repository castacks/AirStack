# F00 software integration map
2026-11-28 UTC; source baseline `57a7e900959eb3a79b734ae5816425267be7dcfe`, `ore_proj`.

**Current implemented flight path identified; identity as the original frozen F00 deployment remains unresolved.** M00 reconciliation MAP-001 explicitly names the R4 TakeoffTask. R4/R5C runtime artifacts, original EXP-016/017 sources and frozen binary/configuration associations are absent. The current C++ task implements the matching public TakeoffTask interface; that establishes a prospective candidate, not exact historical identity. PD must designate this pinned current implementation for prospective F00 SIL or supply the precise R4/R5C deployment. No AirStack example, transfer reasoning benchmark or M00 guard-host application is silently designated F00.

## Components and allocation
Paths below are repository relative; exact inspected-source hashes are in `RRM/evidence/F00-SIL-M01/source-index.csv`.

| ID / role | Actual source / executable | Function and SIL allocation |
|---|---|---|
| SUT-01 candidate | `robot/ros_ws/src/local/planners/takeoff_landing_planner/src/takeoff_landing_task.cpp`; executable `takeoff_landing_task` | Takeoff/land action server, authority checks, trajectory generation, landing/disarm request; MAP-001..006/011. Positive current implementation identity; frozen R4 equivalence unresolved |
| SUT-02 candidate | `robot/ros_ws/src/local/controls/trajectory_controller/src/{fixed_trajectory_task,trajectory_controller}.cpp` | Fixed path action, tracking point and control modes; MAP-007..011. Selected AUT16 route must be approved; generic fixed-circle demo is not the original trajectory |
| SUT-03 candidate | `robot/ros_ws/src/local/controls/pid_controller/src/pid_controller.cpp` | Position/velocity feedback to roll/pitch/yaw-rate/thrust commands; nominal tracking and flight measurements |
| SUT-04 candidate | `robot/ros_ws/src/interface/robot_interface/src/{robot_interface,odometry_conversion}.cpp`; `interface/mavros_interface/src/mavros_interface.cpp` | Companion control/arming/mode seam, estimator output conversion, MAVROS plugin; MAP-001..017 as applicable |
| SUT-05 candidate | `robot/ros_ws/src/behavior/drone_safety_monitor/src/drone_safety_monitor.cpp` | State-estimate watchdog, PAUSE/reconciliation/escalation. MAP-016 only after original/prospective stop contract resolved; PAUSE is not automatic LAND |
| FC behavior under test / platform | PX4 SITL firmware inside Isaac image; Docker recipe `simulation/isaac-sim/docker/Dockerfile.isaac-ros` defaults PX4 v1.16.1 | Estimator, attitude/rate loop, failsafes and native fence participate in MAP-012..020. Recipe does not prove installed firmware identity; record actual hash/version/parameters before use |
| Conditional navigation | `robot/ros_ws/src/local/planners/droan_gl/`; global planners selected in `stacks/full_default/launch/stack.launch.xml` | Needed only if selected AUT16 route uses NavigateTask; not necessary to invent a new planner for the fixed-path test |
| Environment | `simulation/isaac-sim/launch_scripts/{example_one_px4_pegasus_launch_script,pegasus_app}.py`; Pegasus `logic/backends/px4_mavlink_backend.py` | Physics, vehicle/sensors, simulated MAVLink sensors/actuators, PX4 lifecycle; not the RRM reasoner. Single vehicle defaults domain/vehicle ID 1; camera and lidar graphs enabled |
| Instrumentation, not SUT | `RRM-transfer/rrm-9d26a58/scripts/{airstack_drone_dispatch,airstack_timing_capture,airstack_pose_compare}.py`; `simulation/isaac-sim/launch_scripts/{physical_truth,uav_contact_capture}.py` | Existing stimulus adapter, raw MAVLink/state capture, independent rigid-body truth/contact and offline comparison; require separately approved activation and evidence admission |
| Supporting diagnostics, not F00 | `RRM/engineering/M00-{G,H,I}/` | Static validators, journal, Python guard reference and standalone guard host. They do not implement takeoff/trajectory compliance or independent REC-01 supervision |

The protected transfer `rrm/loop.py`, semantic planner, reasoner and optional visual/model workers describe broader RRM research. No available F00 AUT16/17 requirement allocates learned reasoning, survey, perception scoring or a new motor policy to this campaign.

```mermaid
flowchart LR
  A[Approved task stimulus] --> B[Takeoff/Land or fixed trajectory task]
  B --> C[Trajectory controller]
  C --> D[PID controller]
  D --> E[Robot interface / MAVROS]
  E <-->|MAVLink| F[PX4 SITL]
  F <-->|Simulated sensors / actuators| G[Pegasus / Isaac physics]
  E --> H[Odometry conversion]
  H --> B
  H --> C
  H --> D
  H --> I[Safety monitor]
  I -->|TrajectoryMode| C
  G --> J[Independent rigid-body truth / contact recording]
```

## Exact interface and launch contract
`robot/ros_ws/src/autonomy_bringup/launch/robot.launch.xml` applies robot namespace/use_sim_time and selects `stacks/full_default/launch/stack.launch.xml`. Interface wrapper is `interface_bringup/launch/interface.launch.py`, including `mavros_px4.launch.xml`. Module launch files under each package declare endpoint remaps; do not use removed local_bringup or AUTONOMY_ROLE dispatch.

For robot_1, public `/robot_1/tasks/takeoff`, `/robot_1/tasks/land`, `/robot_1/tasks/fixed_trajectory` use `task_msgs/action/{TakeoffTask,LandTask,FixedTrajectoryTask}`. Takeoff goal fields are `target_altitude_m` (absolute map z) and `velocity_m_s`; land uses velocity. Fixed trajectory uses `airstack_msgs/FixedTrajectory` and loop flag. State input `/robot_1/odometry_conversion/odometry` is `nav_msgs/msg/Odometry`; interface `/is_armed`, `/has_control`, `/actuation_ready` are `std_msgs/msg/Bool`. `/robot_1/interface/mavros/{state,extended_state}` use MAVROS State/ExtendedState. Trajectory override is `airstack_msgs/msg/TrajectoryXYZVYaw`; tracking point is `airstack_msgs/msg/Odometry`. `/robot_1/trajectory_controller/set_trajectory_mode` is `airstack_msgs/srv/TrajectoryMode`; `/robot_1/interface/robot_command` is `airstack_msgs/srv/RobotCommand`. PID output is `mav_msgs/msg/RollPitchYawrateThrust` at `/robot_1/interface/cmd_roll_pitch_yawrate_thrust`.

MAVROS uses `mavros_msgs/srv/{SetMode,CommandBool}`, setpoint_raw attitude, local-position/odom and battery/fence plugins. The guard reads `rcl_interfaces/srv/GetParameters` / SetParameters at `/robot_1/interface/mavros/setpoint_raw/{get_parameters,set_parameters}`. Default FCU URL is `udp://:14541@172.31.0.200:14581` for domain 1, target system 2, unless FCU_URL/TGT_SYSTEM override. These are launch computations, not observed endpoints. PX4↔Pegasus MAVLink is distinct from PX4↔MAVROS. No uXRCE-DDS Agent/client launch is required or positively identified on this path; do not infer uXRCE use from ROS 2 presence.

Camera/lidar and simulator state are not independent estimator ground truth by themselves. Capture rigid-body pose separately, register ENU/map to PX4 NED and body rates explicitly, retain ROS/header/steady/source clocks and simulator reset epoch. Do not compare receipt stamps as acquisition latency.

## Source finding and existing tests
**M01-SF01:** `takeoff_landing_task.cpp:764–778` enters landing success on ON_GROUND, invokes `send_robot_command(DISARM)` without checking its Boolean return, then sets action success. This source path does not guarantee MAP-006/011 disarm. Fresh simultaneous vehicle state must independently establish ground/disarm. This is a source inspection finding, not a newly measured runtime failure; no protected correction was made. A focused future negative DISARM-response test and proposed protected diff require review.

Existing task `test/authority_check.cpp` checks a pure authority contract; task/monitor/controller `test/isolated_*.py` mostly run native ROS binaries and are outside M01 execution scope. The planner test launch is integration/runtime oriented. The pure authority header test could run without ROS, but c++/g++/gcc/clang++ are absent from host PATH; no compiler was installed. Transfer unit suites require Pydantic (optional UAV suites also NumPy/OpenCV/pytest); these are absent in the host interpreter, so no installation/full-suite launch was performed. M01 runs the available RRM offline dependencies and new metrics regressions instead; no production binary compatibility claim follows.
