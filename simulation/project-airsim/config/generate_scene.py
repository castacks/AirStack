#!/usr/bin/env python3
"""Generate the Project AirSim scene for AirStack.

Writes one fully merged scene file (robot configs inlined, so the loader needs
no sim_config directory) plus ``airstack_meta.json``, the per-robot facts the
entrypoint and the C++ bridge read (ports, physics, sensor geometry).

Robots come from the fleet file when ``FLEET_CONFIG_FILE`` is set (resolved
with tools/fleet/resolve_fleet.py from the mounted AirStack checkout), else
``robot_1..robot_NUM_ROBOTS``.

Conventions:
  * Project AirSim is NED world / FRD body; AirStack fleet spawns are ENU, so
    a spawn (x, y, z) ENU becomes origin (y, x, -z) NED.
  * Robot i (1-based) gets PX4 HIL TCP 4560+i (PX4 SITL instance -i i
    connects there) and a DECOY control link on UDP 24540+i: Project AirSim
    binds its own "GCS" link to PX4 on control-port, whose upstream default
    14540 collides with MAVROS. The decoy keeps 14540+i/14580+i for MAVROS.
  * Physics per robot resolves, first hit wins: PROJECT_AIRSIM_PHYSICS env >
    fleet robots.<name>.physics > fleet sim.physics > vehicle
    project_airsim.physics > fast-physics.
"""

from __future__ import annotations

import argparse
import json
import math
import os
import sys
from pathlib import Path

PHYSICS_CHOICES = ("fast-physics", "jsbsim")
# Largest JSBSim integration step. Project AirSim runs JSBSim in substeps of at
# most jsbsim-dt per clock tick. At the 3 ms tick, quadrotor_x's landing-gear
# friction (mu = 5) solves unstably: the vehicle chatters at rest (IMU spikes
# near 50 m/s^2) and PX4 needs ~90 s to align and pass preflight. 1 ms substeps
# remove the chatter (preflight in ~5 s) at no measurable CPU or RTF cost.
JSBSIM_MAX_DT_S = 0.001
DEFAULT_PHYSICS = "fast-physics"
SCENE_ID = "SceneAirStack"
HIL_TCP_BASE = 4560
DECOY_CONTROL_LOCAL_BASE = 24540
DECOY_CONTROL_REMOTE_BASE = 24580

# Iris-like quad X (Project AirSim sample geometry; rotor order matches PX4
# quad-x outputs FR, RL, FL, RR).
_ARM = 0.253
_ROTORS = (
    # name, x, y, turning direction, jsbsim esc index
    ("FL", _ARM, -_ARM, "clock-wise", 2),
    ("FR", _ARM, _ARM, "counter-clock-wise", 0),
    ("RL", -_ARM, -_ARM, "counter-clock-wise", 1),
    ("RR", -_ARM, _ARM, "clock-wise", 3),
)
_PX4_ACTUATOR_ORDER = ("FR", "RL", "FL", "RR")


# Where robot spawns are anchored in each packaged environment (NED metres,
# world frame). Project AirSim places "0 0 0" at the Unreal world origin, NOT
# at a PlayerStart, and that origin is not a safe spawn: in Blocks it lies
# INSIDE a 20 m x 11 m block, under a ground slab whose top is 1.19 m above
# the origin — a robot spawned there is resolved out of the geometry every few
# seconds (it "teleports" to the ground mid-flight). Surveyed with the
# createVoxelGrid service (1 m voxels) and refined by landing a drone (the
# landed height is the ground top); see the docs page for the procedure.
# `start-landed` holds a robot at its spawn height until takeoff, so a spawn
# above the ground floats there and lands lower than it started. Entries
# without a survey fall back to the origin and are flagged unverified.
ENV_SPAWN_ORIGIN_NED = {
    # Nearest spawn (1 m voxel survey) whose 40 m x 40 m box ahead (+x,
    # north) and to the left (-y, west) is clear with 5 m margins — the
    # default waypoint_flight route (30 m forward, 30 m left at +10 m) and
    # the fixed trajectories then fly open space, and robots spaced along
    # +y stay clear of the origin block (x >= -2). z = 5 cm above the 1.19 m
    # ground top.
    "blocks": (-38.0, 0.0, -1.24),
    # The world origin is open street (survey 2026-11-30): an east-west road
    # through the origin (x -2..+8 m), hedges and houses from x ~ +10 m.
    # Ground top 1.19 m up, as in Blocks.
    "neighborhood": (0.0, 0.0, -1.24),
}


class ConfigError(ValueError):
    """Invalid generator input (bad physics name, bad numbers, bad fleet)."""


# ── parameter parsing ────────────────────────────────────────────────────────

def _env_str(env, key, default):
    """String setting; empty counts as unset (compose passes ${VAR:-} as '')."""
    return env.get(key, "").strip() or default


def _env_tristate(env, key):
    """'' (unset) → None; true/false (and 1/0/yes/no/on/off) → bool."""
    raw = env.get(key, "").strip().lower()
    if raw == "":
        return None
    if raw in ("1", "true", "yes", "on"):
        return True
    if raw in ("0", "false", "no", "off"):
        return False
    raise ConfigError(f"{key}={raw!r} must be true, false, or unset")


def _env_float(env, key, default):
    raw = env.get(key, "")
    if raw == "":
        return float(default)
    try:
        return float(raw)
    except ValueError as exc:
        raise ConfigError(f"{key}={raw!r} is not a number") from exc


def _env_int(env, key, default):
    value = _env_float(env, key, default)
    if value != int(value):
        raise ConfigError(f"{key}={env.get(key)!r} must be an integer")
    return int(value)


def params_from_env(env):
    """Collect every tunable from the environment (defaults = docs defaults)."""
    channels = _env_int(env, "PROJECT_AIRSIM_LIDAR_CHANNELS", 128)
    columns = _env_int(env, "PROJECT_AIRSIM_LIDAR_COLUMNS", 512)
    lidar_hz = _env_float(env, "PROJECT_AIRSIM_LIDAR_RATE", 10)
    env_key = (env.get("PROJECT_AIRSIM_ENV", "") or "blocks").strip().lower()
    origin_raw = env.get("PROJECT_AIRSIM_SPAWN_ORIGIN", "").strip()
    if origin_raw:
        try:
            spawn_origin = tuple(float(v) for v in origin_raw.split(","))
        except ValueError as exc:
            raise ConfigError(f"PROJECT_AIRSIM_SPAWN_ORIGIN={origin_raw!r} is not 'x,y,z'") from exc
        if len(spawn_origin) != 3:
            raise ConfigError(f"PROJECT_AIRSIM_SPAWN_ORIGIN={origin_raw!r} is not 'x,y,z'")
        origin_source = "PROJECT_AIRSIM_SPAWN_ORIGIN"
    elif env_key in ENV_SPAWN_ORIGIN_NED:
        spawn_origin, origin_source = ENV_SPAWN_ORIGIN_NED[env_key], f"surveyed ({env_key})"
    else:
        spawn_origin, origin_source = (0.0, 0.0, 0.0), "unverified (world origin)"
    p = {
        "env": env_key,
        "spawn_origin_ned": [float(v) for v in spawn_origin],
        "spawn_origin_source": origin_source,
        "num_robots": _env_int(env, "NUM_ROBOTS", 1),
        # start-landed pins a robot at its spawn until takeoff (no drop-in).
        "start_landed": _env_str(env, "PROJECT_AIRSIM_START_LANDED", "true").lower()
        not in ("0", "false", "no", "off"),
        "physics_override": env.get("PROJECT_AIRSIM_PHYSICS", "").strip(),
        "spawn_spacing": _env_float(env, "PROJECT_AIRSIM_SPAWN_SPACING", 3),
        "cam_width": _env_int(env, "PROJECT_AIRSIM_CAM_WIDTH", 480),
        "cam_height": _env_int(env, "PROJECT_AIRSIM_CAM_HEIGHT", 300),
        "cam_fov": _env_float(env, "PROJECT_AIRSIM_CAM_FOV", 90),
        "cam_rate": _env_float(env, "PROJECT_AIRSIM_CAM_RATE", 20),
        "cam_x": _env_float(env, "PROJECT_AIRSIM_CAM_X", 0.4),
        "cam_y": _env_float(env, "PROJECT_AIRSIM_CAM_Y", 0.06),
        "cam_z": _env_float(env, "PROJECT_AIRSIM_CAM_Z", 0.0),
        "cam_pitch": _env_float(env, "PROJECT_AIRSIM_CAM_PITCH", 0.0),
        "lidar_enabled": _env_str(env, "PROJECT_AIRSIM_LIDAR", "true").lower() not in ("0", "false", "no", "off"),
        "lidar_channels": channels,
        "lidar_rate": lidar_hz,
        "lidar_points_per_second": _env_int(
            env, "PROJECT_AIRSIM_LIDAR_POINTS_PER_SECOND", channels * columns * lidar_hz),
        "lidar_range": _env_float(env, "PROJECT_AIRSIM_LIDAR_RANGE", 100),
        "lidar_vfov_upper": _env_float(env, "PROJECT_AIRSIM_LIDAR_VFOV_UPPER", 22.5),
        "lidar_vfov_lower": _env_float(env, "PROJECT_AIRSIM_LIDAR_VFOV_LOWER", -22.5),
        "lidar_z": _env_float(env, "PROJECT_AIRSIM_LIDAR_Z", 0.075),
        "lidar_type": _env_str(env, "PROJECT_AIRSIM_LIDAR_TYPE", "gpu_cylindrical"),
        # Home geo point: Project AirSim's reference location (its sample
        # scenes' home). PAS's magnetometer uses a dipole approximation
        # (inherited from legacy AirSim, core_sim earth_utils.hpp) whose
        # inclination only roughly matches the World Magnetic Model PX4's
        # EKF2 checks against near this point (~55 vs 69 deg here, accepted;
        # at PX4's Zurich default it is ~24 vs 63 deg and EKF2 refuses to arm
        # with "heading estimate not stable"). Move it only with that in mind.
        "home_lat": _env_float(env, "PROJECT_AIRSIM_HOME_LAT", 47.641468),
        "home_lon": _env_float(env, "PROJECT_AIRSIM_HOME_LON", -122.140165),
        "home_alt": _env_float(env, "PROJECT_AIRSIM_HOME_ALT", 122.0),
        "step_ns": _env_int(env, "PROJECT_AIRSIM_STEP_NS", 3_000_000),
        "jsbsim_model": _env_str(env, "PROJECT_AIRSIM_JSBSIM_MODEL", "quadrotor_x"),
        # Lumen GI + reflections on RGB captures: None = the packaged
        # project's own GI method; True/False force it per capture. Only
        # environments built with Project AirSim PR #181 (after v1.1.0)
        # honour the keys; older captures always use the project's method,
        # and Shipping builds ignore command-line / user-ini overrides.
        "lumen": _env_tristate(env, "PROJECT_AIRSIM_LUMEN"),
        # Optional third-person chase camera for demos / recording.
        "chase_cam": _env_tristate(env, "PROJECT_AIRSIM_CHASE_CAM") or False,
        "chase_width": _env_int(env, "PROJECT_AIRSIM_CHASE_WIDTH", 1280),
        "chase_height": _env_int(env, "PROJECT_AIRSIM_CHASE_HEIGHT", 720),
        "chase_fov": _env_float(env, "PROJECT_AIRSIM_CHASE_FOV", 90),
        "chase_rate": _env_float(env, "PROJECT_AIRSIM_CHASE_RATE", 30),
    }
    if p["num_robots"] < 1:
        raise ConfigError("NUM_ROBOTS must be >= 1")
    if not 5 <= p["cam_fov"] <= 170:
        raise ConfigError("PROJECT_AIRSIM_CAM_FOV must be in [5, 170] degrees")
    if p["cam_rate"] <= 0 or p["lidar_rate"] <= 0:
        raise ConfigError("camera / lidar rates must be > 0")
    return p


def validate_physics(value, source):
    if value not in PHYSICS_CHOICES:
        raise ConfigError(
            f"unknown physics {value!r} from {source} "
            f"(choose one of: {', '.join(PHYSICS_CHOICES)})")
    return value


def resolve_physics(env_value="", robot_value=None, fleet_value=None, vehicle_value=None):
    """Return (physics, source) — first non-empty wins, per the docs order."""
    for value, source in (
        (env_value, "PROJECT_AIRSIM_PHYSICS"),
        (robot_value, "fleet robots.<name>.physics"),
        (fleet_value, "fleet sim.physics"),
        (vehicle_value, "vehicle project_airsim.physics"),
    ):
        if value:
            return validate_physics(str(value).strip(), source), source
    return DEFAULT_PHYSICS, "default"


# ── robot list ───────────────────────────────────────────────────────────────

def robots_from_count(params):
    robots = []
    for i in range(1, params["num_robots"] + 1):
        physics, source = resolve_physics(params["physics_override"])
        robots.append({
            "name": f"robot_{i}",
            "index": i,
            # legacy convention (ms-airsim): spaced along ENU x
            "spawn_enu": [(i - 1) * params["spawn_spacing"], 0.0, 0.0],
            "physics": physics,
            "physics_source": source,
        })
    return robots


def robots_from_fleet(params, fleet_file, airstack_root):
    sys.path.insert(0, str(Path(airstack_root) / "tools" / "fleet"))
    import resolve_fleet  # noqa: E402  (mounted AirStack checkout)

    fleet_path = Path(fleet_file)
    if not fleet_path.is_absolute():
        fleet_path = Path(airstack_root) / fleet_path
    fleet = resolve_fleet.load_fleet(str(fleet_path))
    resolved = resolve_fleet.resolve_fleet(fleet, str(airstack_root))
    fleet_physics = (resolved.get("sim") or {}).get("physics")
    robots = []
    for r in resolved["robots"]:
        vehicle = resolve_fleet.load_vehicle(str(airstack_root), r["vehicle"])
        vehicle_physics = (vehicle.get("project_airsim") or {}).get("physics")
        physics, source = resolve_physics(
            params["physics_override"], r.get("physics"), fleet_physics, vehicle_physics)
        robots.append({
            "name": r["robot_name"],
            "index": r["index"],
            "spawn_enu": list(r["spawn"]),
            "physics": physics,
            "physics_source": source,
        })
    return robots


# ── config builders ──────────────────────────────────────────────────────────

def _xyz(x, y, z):
    return f"{x:g} {y:g} {z:g}"


def _origin(x, y, z, roll=0.0, pitch=0.0, yaw=0.0):
    return {"xyz": _xyz(x, y, z), "rpy-deg": _xyz(roll, pitch, yaw)}


def enu_to_ned(x, y, z):
    return y, x, -z


def _links():
    links = [{
        "name": "Frame",
        "inertial": {
            "mass": 1.0,
            "inertia": {"type": "geometry", "geometry": {"box": {"size": "0.180 0.110 0.040"}}},
            "aerodynamics": {"drag-coefficient": 0.325, "type": "geometry",
                             "geometry": {"box": {"size": "0.180 0.110 0.040"}}},
        },
        "collision": {"restitution": 0.1, "friction": 0.5},
        "visual": {"geometry": {"type": "unreal_mesh", "name": "/Drone/Quadrotor1"}},
    }]
    for name, x, y, _, _ in _ROTORS:
        origin = _origin(x, y, -0.01)
        links.append({
            "name": f"Prop_{name}",
            "inertial": {
                "origin": origin, "mass": 0.055, "inertia": {"type": "point-mass"},
                "aerodynamics": {"drag-coefficient": 0.325, "type": "geometry",
                                 "geometry": {"cylinder": {"radius": 0.1143, "length": 0.01}}},
            },
            "visual": {"origin": origin, "geometry": {
                "type": "unreal_mesh",
                "name": "/Drone/PropellerRed" if name.startswith("F") else "/Drone/PropellerWhite"}},
        })
    return links


def _joints():
    return [{"id": f"Frame_Prop_{n}", "type": "fixed", "parent-link": "Frame",
             "child-link": f"Prop_{n}", "axis": "0 0 1"} for n, *_ in _ROTORS]


def _actuators(physics):
    out = []
    for name, x, y, direction, esc in _ROTORS:
        rotor = {
            "turning-direction": direction, "normal-vector": "0.0 0.0 -1.0",
            "coeff-of-thrust": 0.109919, "coeff-of-torque": 0.040164,
            "max-rpm": 6396.667, "propeller-diameter": 0.2286, "smoothing-tc": 0.005,
        }
        if physics == "jsbsim":
            rotor["jsbsim-cmd"] = f"fcs/esc-cmd-norm[{esc}]"
            rotor["jsbsim-state"] = f"fcs/esc-out[{esc}]"
        out.append({
            "name": f"Prop_{name}_actuator", "type": "rotor", "enabled": True,
            "parent-link": "Frame", "child-link": f"Prop_{name}",
            "origin": _origin(x, y, -0.01), "rotor-settings": rotor,
        })
    return out


def _controller(index, params):
    return {
        "id": "PX4_Controller",
        "type": "px4-api",
        "px4-settings": {
            "lock-step": True,
            "use-serial": False,
            "use-tcp": True,
            "tcp-port": HIL_TCP_BASE + index,
            "local-host-ip": "127.0.0.1",
            "control-ip-address": "127.0.0.1",
            "control-port-local": DECOY_CONTROL_LOCAL_BASE + index,
            "control-port-remote": DECOY_CONTROL_REMOTE_BASE + index,
            "qgc-host-ip": "",
            # Best-effort only: pushed over the decoy control link, which PX4
            # never talks to. The entrypoint sets the real PX4 params.
            "parameters": {"NAV_RCL_ACT": 0, "NAV_DLL_ACT": 0, "COM_OBL_RC_ACT": 5,
                           "LPE_LAT": params["home_lat"], "LPE_LON": params["home_lon"]},
            "actuator-order": [{"id": f"Prop_{n}_actuator"} for n in _PX4_ACTUATOR_ORDER],
        },
    }


def stereo_geometry(params):
    """Body-FRD camera origins. AirStack URDF puts camera_left at FLU +y."""
    return {
        "front_left": (params["cam_x"], -params["cam_y"], -params["cam_z"]),
        "front_right": (params["cam_x"], params["cam_y"], -params["cam_z"]),
    }


def _lumen_keys(params):
    if params["lumen"] is None:
        return {}
    return {"lumen-gi-enabled": params["lumen"], "lumen-reflections-enabled": params["lumen"]}


def _camera(sensor_id, xyz_frd, params):
    capture = {"width": params["cam_width"], "height": params["cam_height"],
               "fov-degrees": params["cam_fov"], "capture-enabled": True,
               "streaming-enabled": False, "pixels-as-float": False, "compress": False}
    return {
        "id": sensor_id, "type": "camera", "enabled": True, "parent-link": "Frame",
        "capture-interval": round(1.0 / params["cam_rate"], 6),
        "capture-settings": [
            dict(capture, **{"image-type": 0, "target-gamma": 2.5}, **_lumen_keys(params)),  # RGB
            dict(capture, **{"image-type": 1}),                       # depth planar
        ],
        # Degrees, positive = nose up — same sign as the legacy settings.json
        # "Pitch" knob (Project AirSim's down-camera sample uses -90).
        "origin": _origin(*xyz_frd, 0.0, params["cam_pitch"], 0.0),
    }


def _lidar(params):
    return {
        "id": "ouster", "type": "lidar", "lidar-type": params["lidar_type"], "enabled": True,
        "parent-link": "Frame",
        "number-of-channels": params["lidar_channels"],
        "range": params["lidar_range"],
        "points-per-second": params["lidar_points_per_second"],
        "horizontal-rotation-frequency": params["lidar_rate"],
        "report-frequency": params["lidar_rate"],
        "horizontal-fov-start-deg": 0.0, "horizontal-fov-end-deg": 360.0,
        "vertical-fov-upper-deg": params["lidar_vfov_upper"],
        "vertical-fov-lower-deg": params["lidar_vfov_lower"],
        "disable-self-hits": True, "draw-debug-points": False,
        # URDF: base_link -> ouster at +z (FLU) with no rotation → FRD -z.
        "origin": _origin(0.0, 0.0, -params["lidar_z"]),
        "report-point-cloud": True,
        "report-azimuth-elevation-range": False,
        "report-no-return-points": False,
    }


def _chase_camera(params):
    """Third-person camera behind and above the drone (demo/recording only).
    Gimbal-locked in roll and pitch so the horizon stays level; follows yaw."""
    capture = {"image-type": 0, "width": params["chase_width"],
               "height": params["chase_height"], "fov-degrees": params["chase_fov"],
               "capture-enabled": True, "streaming-enabled": False,
               "pixels-as-float": False, "compress": False, "target-gamma": 2.5,
               "motion-blur-amount": 0.0}
    capture.update(_lumen_keys(params))
    return {
        "id": "chase", "type": "camera", "enabled": True, "parent-link": "Frame",
        "capture-interval": round(1.0 / params["chase_rate"], 6),
        "capture-settings": [capture],
        "gimbal": {"lock-roll": True, "lock-pitch": True, "lock-yaw": False},
        "origin": _origin(-6.0, 0.0, -2.0, 0.0, -15.0, 0.0),
    }


def _nav_sensors():
    return [
        {"id": "IMU1", "type": "imu", "enabled": True, "parent-link": "Frame",
         "accelerometer": {"velocity-random-walk": 2.353e-3, "tau": 800,
                           "bias-stability": 3.53e-4, "turn-on-bias": "0 0 0"},
         "gyroscope": {"angle-random-walk": 8.72644e-5, "tau": 500,
                       "bias-stability": 2.23014e-5, "turn-on-bias": "0 0 0"}},
        {"id": "GPS", "type": "gps", "enabled": True, "parent-link": "Frame"},
        {"id": "Barometer", "type": "barometer", "enabled": True, "parent-link": "Frame"},
        {"id": "Magnetometer", "type": "magnetometer", "enabled": True, "parent-link": "Frame"},
    ]


def build_robot_config(robot, params):
    physics = validate_physics(robot["physics"], f"robot {robot['name']}")
    cams = stereo_geometry(params)
    sensors = [_camera(cid, xyz, params) for cid, xyz in cams.items()]
    if params["lidar_enabled"]:
        sensors.append(_lidar(params))
    if params["chase_cam"]:
        sensors.append(_chase_camera(params))
    sensors += _nav_sensors()
    cfg = {}
    if physics == "jsbsim":
        cfg.update({
            "physics-type": "jsbsim-physics",
            "jsbsim-model": params["jsbsim_model"],
            # Resolved inside the packaged env's plugin dir
            # (Plugins/ProjectAirSim/SimLibs/jsbsim/models — verified in
            # Blocks-Linux-1.1.0).
            "jsbsim-root-path": "/SimLibs/jsbsim/models/",
            "jsbsim-aircraft-path": "aircraft",
            "jsbsim-engine-path": "engine",
            "jsbsim-systems-path": "systems",
            "jsbsim-dt": min(params["step_ns"] / 1e9, JSBSIM_MAX_DT_S),
        })
    else:
        cfg["physics-type"] = "fast-physics"
    cfg.update({
        "links": _links(),
        "joints": _joints(),
        "controller": _controller(robot["index"], params),
        "actuators": _actuators(physics),
        "sensors": sensors,
    })
    return cfg


def spawn_ned(robot, params):
    """World-frame NED spawn: env spawn origin + the robot's ENU offset."""
    dx, dy, dz = enu_to_ned(*robot["spawn_enu"])
    ox, oy, oz = params["spawn_origin_ned"]
    return [ox + dx, oy + dy, oz + dz]


def build_scene(robots, params):
    actors = []
    for r in robots:
        x, y, z = spawn_ned(r, params)
        actors.append({
            "type": "robot",
            "name": r["name"],
            "origin": _origin(x, y, z),
            "start-landed": params["start_landed"],
            "robot-config": build_robot_config(r, params),
        })
    return {
        "id": SCENE_ID,
        "actors": actors,
        "clock": {"type": "steppable", "step-ns": params["step_ns"],
                  "real-time-update-rate": params["step_ns"], "pause-on-start": False},
        "home-geo-point": {"latitude": params["home_lat"], "longitude": params["home_lon"],
                           "altitude": params["home_alt"]},
        "segmentation": {"initialize-ids": True, "ignore-existing": False, "use-owner-name": True},
        "scene-type": "UnrealNative",
    }


def intrinsics(params):
    """Pinhole intrinsics matching Project AirSim's camera model."""
    w, h = params["cam_width"], params["cam_height"]
    fx = w / (2.0 * math.tan(math.radians(params["cam_fov"]) / 2.0))
    return {"width": w, "height": h, "fx": fx, "fy": fx, "cx": w / 2.0, "cy": h / 2.0}


def robot_streams(name, params):
    """The bridge's topic map for one robot: Project AirSim topic → ROS topic.

    This is the ONLY place AirStack's sim-side topic contract is spelled out
    for Project AirSim (the same names ms_airsim_ros_bridge and Isaac
    publish), so the C++ bridge carries no topic strings of its own.
    """
    sensors = f"/Sim/{SCENE_ID}/robots/{name}/sensors"
    streams = []
    for side, sensor_id in (("left", "front_left"), ("right", "front_right")):
        ros = f"/{name}/sensors/front_stereo/{side}"
        streams.append({
            "kind": "image", "pas_topic": f"{sensors}/{sensor_id}/scene_camera",
            "ros_topic": f"{ros}/image_rect", "info_topic": f"{ros}/camera_info",
            "frame_id": f"camera_{side}", "right": side == "right",
        })
        streams.append({
            "kind": "depth", "pas_topic": f"{sensors}/{sensor_id}/depth_planar_camera",
            "ros_topic": f"{ros}/depth_ground_truth", "frame_id": f"camera_{side}",
        })
    if params["lidar_enabled"]:
        streams.append({
            "kind": "lidar", "pas_topic": f"{sensors}/ouster/lidar",
            "ros_topic": f"/{name}/sensors/ouster/point_cloud_raw", "frame_id": "ouster",
        })
    if params["chase_cam"]:
        streams.append({
            "kind": "image", "pas_topic": f"{sensors}/chase/scene_camera",
            "ros_topic": f"/{name}/sensors/chase/image",
            "info_topic": f"/{name}/sensors/chase/camera_info",
            "frame_id": "chase_camera", "right": False,
            # Own intrinsics (the stereo pair's are the default).
            "width": params["chase_width"], "height": params["chase_height"],
            "fov": params["chase_fov"],
        })
    return streams


def build_meta(robots, params):
    cams = stereo_geometry(params)
    baseline = abs(cams["front_right"][1] - cams["front_left"][1])
    return {
        "scene_id": SCENE_ID,
        "env": params["env"],
        "spawn_origin_ned": params["spawn_origin_ned"],
        "spawn_origin_source": params["spawn_origin_source"],
        "clock_topic": f"/Sim/{SCENE_ID}/clock",
        "camera": dict(intrinsics(params), baseline=baseline, rate=params["cam_rate"]),
        "lidar": {"enabled": params["lidar_enabled"], "rate": params["lidar_rate"]},
        "robots": [{
            "name": r["name"],
            "index": r["index"],
            "domain_id": r["index"],
            "physics": r["physics"],
            "physics_source": r["physics_source"],
            # Ground truth is published relative to this point (the robot's
            # own start), matching MAVROS's local origin and legacy AirSim.
            "spawn_ned": spawn_ned(r, params),
            "hil_tcp_port": HIL_TCP_BASE + r["index"],
            "decoy_control_port": DECOY_CONTROL_LOCAL_BASE + r["index"],
            "mavros_offboard_ports": [14540 + r["index"], 14580 + r["index"]],
            "kinematics_method": f"/Sim/{SCENE_ID}/robots/{r['name']}/GetGroundTruthKinematics",
            "odom_topic": f"/{r['name']}/odom_ground_truth",
            "odom_frame_id": f"{r['name']}/map",
            "odom_child_frame_id": f"{r['name']}/base_link",
            "streams": robot_streams(r["name"], params),
        } for r in robots],
    }


def generate(env, out_dir, airstack_root=None):
    params = params_from_env(env)
    fleet_file = env.get("FLEET_CONFIG_FILE", "").strip()
    if fleet_file:
        if not airstack_root:
            raise ConfigError("FLEET_CONFIG_FILE is set but no AirStack checkout is mounted")
        robots = robots_from_fleet(params, fleet_file, airstack_root)
    else:
        robots = robots_from_count(params)
    scene = build_scene(robots, params)
    meta = build_meta(robots, params)
    out = Path(out_dir)
    out.mkdir(parents=True, exist_ok=True)
    (out / "scene_airstack.jsonc").write_text(json.dumps(scene, indent=2) + "\n")
    (out / "airstack_meta.json").write_text(json.dumps(meta, indent=2) + "\n")
    return scene, meta


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", default=os.environ.get(
        "PROJECT_AIRSIM_GENERATED_DIR", "/root/project-airsim/generated"))
    ap.add_argument("--airstack-root", default=os.environ.get("AIRSTACK_ROOT", "/root/AirStack"))
    args = ap.parse_args(argv)
    try:
        _, meta = generate(os.environ, args.out, args.airstack_root)
    except ConfigError as exc:
        print(f"generate_scene: ERROR: {exc}", file=sys.stderr)
        return 2
    if meta["spawn_origin_source"].startswith("unverified"):
        print(f"generate_scene: WARNING: no surveyed spawn origin for env "
              f"'{meta['env']}' — spawning at the Unreal world origin, which may be "
              f"inside geometry. Set PROJECT_AIRSIM_SPAWN_ORIGIN=x,y,z (NED).", file=sys.stderr)
    print(f"generate_scene: env={meta['env']} spawn origin NED {meta['spawn_origin_ned']} "
          f"({meta['spawn_origin_source']})")
    for r in meta["robots"]:
        print(f"generate_scene: {r['name']}: physics={r['physics']} ({r['physics_source']}), "
              f"HIL tcp {r['hil_tcp_port']}, decoy control udp {r['decoy_control_port']}, "
              f"MAVROS udp {r['mavros_offboard_ports'][0]}<->{r['mavros_offboard_ports'][1]}")
    print(f"generate_scene: wrote {args.out}/scene_airstack.jsonc and airstack_meta.json")
    return 0


if __name__ == "__main__":
    sys.exit(main())
