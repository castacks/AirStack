# Prospective F00 SIL configuration
2026-11-28 UTC. Source snapshot65e10542f58ce69d74be6be85023e7733ec0175f, castacks/AirStack ore_proj. M02_IDENTITIES.json pins exact passive observation times, commands, current files/packages/processes and hashes. Historical R4/R5C equivalence is UNVERIFIED; no old frozen deployment is recreated by declaration.

## Configuration selection and role separation

**CFG-F00-M02-OBS-01** is the intended first observation configuration: the identified existing F00 task/control/interface/PX4 software and already-running simulator, unchanged. It is a prospective test configuration with known startup-readiness history, not a ready/accepted vehicle. No startup, deployment, build or control authority is implied by its selection.

**CFG-F00-M02-START-01** is the separate proposed corrected fresh-start configuration: same approved SUT/environment scope plus the accepted M04A four-file interface_bringup correction and reviewed f00_m04b entry. It requires explicit source/build/configuration/start authorization and exact installed identities before any use; it is NOT currently deployed. Its experimental dependency budget is180s and native guard default10s remains unchanged. Do not hot-launch it alongside the existing graph.

| Role | Exact implementation / responsibility |
|---|---|
| SUT: F00 task functions | robot/ros_ws/src/local/planners/takeoff_landing_planner/src/takeoff_landing_task.cpp; task_msgs TakeoffTask/LandTask public actions; MAP-001..006/011 |
| SUT: trajectory/control | local/controls/trajectory_controller/src/{fixed_trajectory_task,trajectory_controller}.cpp; pid_controller/src/pid_controller.cpp; fixed_trajectory action and PID tracking; MAP-007..011 |
| SUT: interface/safety | interface/robot_interface, interface/mavros_interface, odometry conversion and behavior/drone_safety_monitor. Native guard and safety monitor are actual F00 dependencies, not verification substitutes |
| SUT/platform behavior under test | PX4 SITL estimator/control/failsafe/fence; loaded binary and airframe/effective params must be distinguished from recipe version |
| Simulation environment | Isaac/Pegasus physics, Iris vehicle, simulated sensors/MAVLink actuator coupling. No real aerodynamics/HIL/physical-vehicle equivalence inferred |
| Verification infrastructure | Existing source/identity evidence, bounded owned-child diagnostics, observation templates, f00_aut17_metrics, optional future independent rigid-body/contact/timing capture and offline comparison. No standalone M00 guard host or model reasoner substituted for F00 |

## Passive identity snapshot — actual values, not OSMO workflow identifiers

| Item | Observed identity / classification |
|---|---|
| Docker host/context | daemon Name bd3136cd8e5e432f-f0ef8a08b1784733; ID bc770f74-0ca2-4549-a83c-40047b7ed256; root /osmo/run/docker. VERIFIED passive continuity; not submitted workflow ID |
| Robot |389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb; airstack-robot-desktop-1; running; image sha256:77e4cfc05630e9897b4146b50b8230bc0bd34efe9b363271e812e19dfedc5c33; registry digest absent |
| Isaac/PX4 environment |8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524; image sha256:dfe91c2ed7680c5bfc7ccfc1f4bc424fe96fd65790353cf07595f12baae849cf; declared registry digest3e08f31c208fb5fd4435d782761f105289903d30debc8bdfaca92349ddb4a49d |
| GCS/support |e47c2d184327135730ef94631b499d4fc415c9ddd26c21210859304b0b8c9b08; image identity in M02_IDENTITIES.json. Presence does not prove no pending/control dispatch |
| Native interface | Host PID66506, executable5badb2bb1c660e64012d88e09f695181e8ec7132fee91b9bdd9e85a7d34e52ab; mapped libmavros_interface.so5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b; installed paths under /root/AirStack/robot/ros_ws/install |
| MAVROS | Host PID66505; executablef9169b41f3759561205ca3443f9defbe5ee55203cc2e2aa71968e4f3e5c52c94; namespace /robot_1/interface; ROS_DOMAIN_ID1, ROBOT_NAMErobot_1; FastDDS profile /root/AirStack/robot/ros_ws/src/fastdds.xml |
| PX4 | Host PID67413; /isaac-sim/PX4-Autopilot/build/px4_sitl_default/bin/px4; hash8382c08cd06e2917e11c3d9bf22f1cd037b3ef8592f7e8caa6355f3e7a41504f; rcS ROMFS init and instance1. Firmware version/git build/loaded airframe/effective parameters UNVERIFIED; v1.16.1 recipe is not firmware evidence |
| ROS implementation | Package files report rclpy7.1.13,rclcpp28.1.23,MAVROS/mavros_msgs2.16.0,launch3.4.13,launch_ros0.26.13,nav_msgs5.3.8,rosgraph_msgs2.0.4. No ROS participant was created to obtain these |
| Current vehicle/guard state | NOT OBSERVED. R2 connected/disarmed/ON_GROUND and false/STARTUP_DEADLINE were earlier measurements, not current admission evidence |
| OSMO submitted record | Workflow ID, submitted specification revision and outer workspace image digest UNVERIFIED. Need authenticated PD export bound to this workspace/task; a template name/tag/host ID is not a substitute |

Source commit hashes identify files at inspection, not native compile inputs. Current executable/plugin hashes match retained B0 identities; authenticated native source/build correspondence remains unverified. The operational launch source is the original co-start configuration, not the accepted corrected package. RRM-only history since M01 does not prove which bytes were compiled into older native binaries.

## Launch, simulator, sensors and parameters

Actual source chain: OSMO workspace bash /usr/local/bin/entrypoint.sh (file matches repository) -> inner Docker/Compose -> robot tmux autolaunch -> bws/sws -> ros2 launch desktop_bringup robot.launch.xml -> autonomy_bringup (robot_1 namespace/use_sim_time) -> full_default/stack -> interface.launch.py/MAVROS. Current process environment selects stack, not f00_m04b. Existing compiled workspace is bind mounted; a cached image alone does not supply native build provenance.

.env declares standalone=true, example_one_px4_pegasus_launch_script.py, NUM_ROBOTS1, PLAY_SIM_ON_START=true, RECORD_BAGS=false and the pinned Isaac image. Passive process inspection finds wrapper PID38154 and Python PID38162 invoking that script; its current file hash matches host source. Selected process env has ISAAC_SIM_SCENE/ISAAC_SIM_STAGE_SCALE/ISAAC_SIM_TRUTH_DIR empty. **Initial scene selection is source-derived Default Environment/Grid/default_environment.usd with scale1.0, not established by the separate ISAAC_SIM_GUI simple_pegasus.scene.usd setting.** Actual loaded stage/physics state and any later edits still require live evidence/approved observation; no simulation API was queried.

Source creates domain/vehicle1 at /World/base_link (body rigid-body child), node PX4Multirotor, nominal spawn (0,0,0.07)m; Pegasus Iris iris.usd asset, camera enabled with offset(0.2,0,-0.05)m and zero rotation; RTX lidar ouster_os1/point_cloud_raw, offset(0,0,0.025)m, min-range0.75m. These are source defaults, not calibrated current sensor identity/rates/extrinsics. Resolve IMU/GNSS/camera/lidar ROS names/types, estimator inputs, actual rigid body, loaded stage and ground plane in SIL-02/03. Record configured physics/render rates from Pegasus params.py and measured clock progression separately; no FPS or latency criterion is invented. Empty truth-dir means independent truth capture is not established; enabling existing capture needs separate explicit runtime/instrumentation authority.

MAVROS transport source/prior config uses udp://:14541@172.31.0.200:14581, target system2, empty GCS URL. Current selected processes remain SITL/MAVROS with FD lists retained; no serial actuator FD observed. Privileged robot/Isaac, shared bridge/GCS/DDS links and possible external peers prevent a universal no-physical-actuation-path claim. Network/device/DDS endpoint review and operator containment acceptance remain entry conditions, not inferred from socket presence.

Relevant configuration is hash-pinned: .env; Compose/base and .bashrc; robot name/domain map and FastDDS profiles; desktop/core/full_default/interface launch; px4_config.yaml; native guard source; task/controller/PID/watchdog configs; scene/vehicle/sensor source and PX4 airframe/params. Selected files are in M02_IDENTITIES.json; all remaining loaded/effective settings require verification before the affected claim. Expected guard default10s,200ms timer and500ms freshness are implementation semantics, not new SRS limits. thrust_scaling must be native typed DOUBLE1.0; service advertisement/READY text without provenance is not direct Set/Get evidence.

Public contract: /robot_1/tasks/{takeoff,land,fixed_trajectory} use task_msgs/action/{TakeoffTask,LandTask,FixedTrajectoryTask}; odometry /robot_1/odometry_conversion/odometry is nav_msgs/msg/Odometry; MAVROS state/extended_state and interface actuation_ready/status use the expected MAVROS/Bool/String types. /robot_1/interface/robot_command and /robot_1/trajectory_controller/set_trajectory_mode are control services, so only their graph names/types may be observed in the first session. **TakeoffTask source can ARM and request offboard control internally; do not send a goal as a grounded interface probe.**

Historical differences include unproved R4/R5C source/binary/version equivalence, the declared current image/scene/sensors, unverified PX4 effective fence/home/estimator settings, and the optional startup gate not yet deployed. No historical equivalence class is upgraded. Do not build/pull, change resources, run a model worker or replace the selected baseline to fill a missing identity.
