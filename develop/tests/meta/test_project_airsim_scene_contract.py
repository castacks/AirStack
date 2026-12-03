# Copyright (c) 2026 Carnegie Mellon University
# SPDX-License-Identifier: BSD-3-Clause-Clear
"""Contract tests for the Project AirSim scene generator.

``simulation/project-airsim/config/generate_scene.py`` turns env knobs (and an
optional fleet file) into the one scene the sim loads plus
``airstack_meta.json`` for the entrypoint and the C++ bridge. Pins:

- **Port plan** — robot i gets PX4 HIL TCP 4560+i and a DECOY Project AirSim
  control link on UDP 24540+i; nothing in the sim binds MAVROS's 14540+i /
  14580+i (Project AirSim's upstream control-port default 14540 would steal
  robot_1's MAVROS link).
- **Physics selection** — fast-physics by default; jsbsim selectable; the
  resolution order is env > fleet robot > fleet sim > vehicle > default;
  unknown names are named errors; the two variants differ ONLY in dynamics
  (same sensors, same PX4 settings).
- **Geometry = URDF** — sensor origins in the scene (NED/FRD) equal the
  ``iris_stereo_lidar.project-airsim.urdf`` joints (FLU) the robot's
  robot_state_publisher broadcasts.
- **Meta** — intrinsics/baseline the bridge publishes in camera_info match the
  scene's camera settings.
"""
import importlib.util
import json
import math
import xml.etree.ElementTree as ET

import pytest
import yaml

from harness.discovery import repo_path

pytestmark = pytest.mark.unit

REPO = repo_path()
GEN_PATH = REPO / "simulation" / "project-airsim" / "config" / "generate_scene.py"
URDF = (REPO / "common" / "ros_packages" / "robot_descriptions" / "iris" / "urdf"
        / "iris_stereo_lidar.project-airsim.urdf")


@pytest.fixture(scope="module")
def gen():
    spec = importlib.util.spec_from_file_location("pas_generate_scene", GEN_PATH)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _generate(gen, tmp_path, **env):
    scene, meta = gen.generate({k: str(v) for k, v in env.items()}, tmp_path, str(REPO))
    # Files on disk are valid JSON and equal the returned objects.
    assert json.loads((tmp_path / "scene_airstack.jsonc").read_text()) == scene
    assert json.loads((tmp_path / "airstack_meta.json").read_text()) == meta
    return scene, meta


def _px4(actor):
    return actor["robot-config"]["controller"]["px4-settings"]


def _sensors(actor):
    return {s["id"]: s for s in actor["robot-config"]["sensors"]}


def _xyz(s):
    return tuple(float(v) for v in s.split())


def _list(s):
    return [float(v) for v in s.split()]


# ── port plan ────────────────────────────────────────────────────────────────

def test_single_robot_defaults(gen, tmp_path):
    scene, meta = _generate(gen, tmp_path)
    assert scene["clock"]["type"] == "steppable"
    (actor,) = scene["actors"]
    assert actor["name"] == "robot_1" and actor["start-landed"] is True
    # robot-config is inlined so the loader needs no sim_config directory
    assert isinstance(actor["robot-config"], dict)
    px4 = _px4(actor)
    assert px4["lock-step"] and px4["use-tcp"]
    assert px4["tcp-port"] == 4561
    assert px4["control-ip-address"] == "127.0.0.1"
    assert px4["control-port-local"] == 24541
    assert meta["robots"][0]["mavros_offboard_ports"] == [14541, 14581]
    assert actor["robot-config"]["physics-type"] == "fast-physics"


def test_multi_robot_ports_unique_and_never_mavros(gen, tmp_path):
    scene, meta = _generate(gen, tmp_path, NUM_ROBOTS=3)
    names = [a["name"] for a in scene["actors"]]
    assert names == ["robot_1", "robot_2", "robot_3"]
    used = []
    for i, actor in enumerate(scene["actors"], start=1):
        px4 = _px4(actor)
        assert px4["tcp-port"] == 4560 + i
        used += [px4["tcp-port"], px4["control-port-local"], px4["control-port-remote"]]
    assert len(used) == len(set(used))
    mavros = {p for r in meta["robots"] for p in r["mavros_offboard_ports"]}
    assert not mavros & set(used), "a sim-side port collides with MAVROS"
    assert [r["domain_id"] for r in meta["robots"]] == [1, 2, 3]


def test_spawns_follow_legacy_spacing_in_ned(gen, tmp_path):
    scene, meta = _generate(gen, tmp_path, NUM_ROBOTS=2, PROJECT_AIRSIM_SPAWN_SPACING=5,
                            PROJECT_AIRSIM_SPAWN_ORIGIN="0,0,0")
    # ENU x spacing → NED y (matches the legacy ms-airsim settings.json "Y").
    assert _xyz(scene["actors"][1]["origin"]["xyz"]) == (0.0, 5.0, -0.0)
    assert meta["robots"][1]["spawn_ned"] == [0.0, 5.0, -0.0]


def test_blocks_spawns_clear_of_the_origin_block(gen, tmp_path):
    """The Unreal world origin is inside geometry in Blocks (surveyed
    2026-11-30): the default env anchors spawns at the surveyed clear point,
    and ground truth is reported relative to each robot's own spawn."""
    scene, meta = _generate(gen, tmp_path, NUM_ROBOTS=3)
    assert meta["env"] == "blocks" and meta["spawn_origin_source"].startswith("surveyed")
    xs = {_xyz(a["origin"]["xyz"])[0] for a in scene["actors"]}
    # One line at x = -38: the route box ahead ends 1 m short of the origin
    # block (x >= -2).
    assert xs == {-38.0}
    assert [r["spawn_ned"] for r in meta["robots"]] == [
        _list(a["origin"]["xyz"]) for a in scene["actors"]]
    _, meta = _generate(gen, tmp_path, PROJECT_AIRSIM_ENV="neighborhood")
    assert meta["spawn_origin_source"] == "surveyed (neighborhood)"
    _, meta = _generate(gen, tmp_path, PROJECT_AIRSIM_ENV="cityenviron")
    assert meta["spawn_origin_source"].startswith("unverified")
    _, meta = _generate(gen, tmp_path, PROJECT_AIRSIM_SPAWN_ORIGIN="1,2,-3")
    assert meta["spawn_origin_ned"] == [1.0, 2.0, -3.0]
    with pytest.raises(gen.ConfigError, match="x,y,z"):
        _generate(gen, tmp_path, PROJECT_AIRSIM_SPAWN_ORIGIN="1,2")


# ── physics selection ────────────────────────────────────────────────────────

def test_physics_resolution_order(gen):
    r = gen.resolve_physics
    assert r() == ("fast-physics", "default")
    assert r("", None, None, "jsbsim")[0] == "jsbsim"
    assert r("", None, "jsbsim", "fast-physics")[0] == "jsbsim"
    assert r("", "fast-physics", "jsbsim", "jsbsim")[0] == "fast-physics"
    assert r("jsbsim", "fast-physics", "fast-physics", "fast-physics") == (
        "jsbsim", "PROJECT_AIRSIM_PHYSICS")


def test_unknown_physics_is_a_named_error(gen, tmp_path):
    with pytest.raises(gen.ConfigError, match="fast-physics, jsbsim"):
        _generate(gen, tmp_path, PROJECT_AIRSIM_PHYSICS="bullet")
    assert gen.main(["--out", str(tmp_path / "x")]) == 0  # sanity: defaults OK


def test_jsbsim_differs_only_in_dynamics(gen, tmp_path):
    fast, _ = _generate(gen, tmp_path / "fast")
    jsb, meta = _generate(gen, tmp_path / "jsb", PROJECT_AIRSIM_PHYSICS="jsbsim")
    f, j = fast["actors"][0]["robot-config"], jsb["actors"][0]["robot-config"]
    assert j["physics-type"] == "jsbsim-physics" and j["jsbsim-model"] == "quadrotor_x"
    assert j["jsbsim-root-path"] == "/SimLibs/jsbsim/models/"
    assert meta["robots"][0]["physics"] == "jsbsim"
    for act in j["actuators"]:
        assert act["rotor-settings"]["jsbsim-cmd"].startswith("fcs/esc-cmd-norm[")
    assert f["sensors"] == j["sensors"]
    assert f["controller"] == j["controller"]
    assert f["links"] == j["links"]
    # Every ESC index 0..3 is driven exactly once.
    escs = sorted(a["rotor-settings"]["jsbsim-cmd"] for a in j["actuators"])
    assert escs == [f"fcs/esc-cmd-norm[{k}]" for k in range(4)]


@pytest.mark.parametrize("step_ns, want_dt", [
    (None, 0.001),          # default 3 ms tick -> three 1 ms JSBSim substeps
    ("500000", 0.0005),     # a tick finer than the cap is used as-is
])
def test_jsbsim_substeps_at_most_1ms(gen, tmp_path, step_ns, want_dt):
    """quadrotor_x's gear friction chatters at a 3 ms step (IMU spikes ~50
    m/s^2, PX4 preflight ~90 s); jsbsim-dt is capped at 1 ms (016)."""
    env = {"PROJECT_AIRSIM_PHYSICS": "jsbsim"}
    if step_ns:
        env["PROJECT_AIRSIM_STEP_NS"] = step_ns
    scene, _ = _generate(gen, tmp_path, **env)
    dt = scene["actors"][0]["robot-config"]["jsbsim-dt"]
    assert dt == pytest.approx(want_dt)
    assert dt <= gen.JSBSIM_MAX_DT_S


def test_fleet_physics_per_robot(gen, tmp_path):
    fleet = {
        "defaults": {"vehicle": "quad_default", "stack": "stacks/full_default"},
        "robots": {"robot_1": {"spawn": [0, 0, 0]},
                   "robot_2": {"spawn": [4, 2, 0], "physics": "jsbsim"}},
        "sim": {"scene": "default", "physics": "fast-physics"},
    }
    path = tmp_path / "fleet.yaml"
    path.write_text(yaml.safe_dump(fleet))
    scene, meta = _generate(gen, tmp_path / "out", FLEET_CONFIG_FILE=path,
                            PROJECT_AIRSIM_SPAWN_ORIGIN="0,0,0")
    phys = {r["name"]: (r["physics"], r["physics_source"]) for r in meta["robots"]}
    assert phys == {"robot_1": ("fast-physics", "fleet sim.physics"),
                    "robot_2": ("jsbsim", "fleet robots.<name>.physics")}
    assert _xyz(scene["actors"][1]["origin"]["xyz"]) == (2.0, 4.0, -0.0)
    # Env override beats the fleet for every robot.
    _, meta = _generate(gen, tmp_path / "out2", FLEET_CONFIG_FILE=path,
                        PROJECT_AIRSIM_PHYSICS="jsbsim")
    assert {r["physics"] for r in meta["robots"]} == {"jsbsim"}


def test_bad_numbers_are_named_errors(gen, tmp_path):
    with pytest.raises(gen.ConfigError, match="PROJECT_AIRSIM_CAM_WIDTH"):
        _generate(gen, tmp_path, PROJECT_AIRSIM_CAM_WIDTH="wide")
    with pytest.raises(gen.ConfigError, match="NUM_ROBOTS"):
        _generate(gen, tmp_path, NUM_ROBOTS=0)


# ── geometry ─────────────────────────────────────────────────────────────────

def _urdf_joints():
    root = ET.parse(URDF).getroot()
    return {j.find("child").get("link"): _xyz(j.find("origin").get("xyz"))
            for j in root.findall("joint")}


def test_sensor_geometry_matches_urdf(gen, tmp_path):
    scene, _ = _generate(gen, tmp_path)
    sensors = _sensors(scene["actors"][0])
    joints = _urdf_joints()

    def flu(frd):  # body FRD → FLU
        x, y, z = frd
        return (x, -y, -z)

    for sensor_id, link in (("front_left", "camera_left"), ("front_right", "camera_right"),
                            ("ouster", "ouster")):
        got = flu(_xyz(sensors[sensor_id]["origin"]["xyz"]))
        assert got == pytest.approx(joints[link], abs=1e-9), sensor_id
    assert _xyz(sensors["ouster"]["origin"]["rpy-deg"]) == (0.0, 0.0, 0.0)


def test_cameras_capture_rgb_and_depth(gen, tmp_path):
    scene, _ = _generate(gen, tmp_path, PROJECT_AIRSIM_CAM_RATE=25)
    for cam in ("front_left", "front_right"):
        s = _sensors(scene["actors"][0])[cam]
        types = [c["image-type"] for c in s["capture-settings"]]
        assert types == [0, 1]  # scene + depth planar
        assert all(c["capture-enabled"] and not c["compress"] for c in s["capture-settings"])
        assert s["capture-interval"] == pytest.approx(0.04)


def test_lidar_defaults_match_isaac_os1_and_can_be_disabled(gen, tmp_path):
    scene, meta = _generate(gen, tmp_path)
    lidar = _sensors(scene["actors"][0])["ouster"]
    assert lidar["lidar-type"] == "gpu_cylindrical"
    assert lidar["number-of-channels"] == 128          # Isaac OS1_REV6_128ch10hz512res
    assert lidar["points-per-second"] == 128 * 512 * 10
    assert lidar["horizontal-rotation-frequency"] == 10
    scene, meta = _generate(gen, tmp_path, PROJECT_AIRSIM_LIDAR="false")
    assert "ouster" not in _sensors(scene["actors"][0])
    assert meta["lidar"]["enabled"] is False


def test_empty_compose_passthrough_means_default(gen, tmp_path):
    """docker compose passes an unset ``${VAR:-}`` as ''. An empty string knob
    must mean "default", not a literal '' (an empty lidar-type silently picks
    Project AirSim's CPU raycast LiDAR, which stalls dense scenes)."""
    scene, meta = _generate(gen, tmp_path, PROJECT_AIRSIM_LIDAR_TYPE="",
                            PROJECT_AIRSIM_LIDAR="", PROJECT_AIRSIM_START_LANDED="",
                            PROJECT_AIRSIM_JSBSIM_MODEL="")
    assert _sensors(scene["actors"][0])["ouster"]["lidar-type"] == "gpu_cylindrical"
    assert meta["lidar"]["enabled"] is True


def test_meta_intrinsics_and_baseline(gen, tmp_path):
    _, meta = _generate(gen, tmp_path, PROJECT_AIRSIM_CAM_WIDTH=640,
                        PROJECT_AIRSIM_CAM_HEIGHT=480, PROJECT_AIRSIM_CAM_FOV=90)
    cam = meta["camera"]
    assert cam["fx"] == pytest.approx(640 / (2 * math.tan(math.radians(45))))
    assert (cam["cx"], cam["cy"]) == (320.0, 240.0)
    assert cam["baseline"] == pytest.approx(0.12)


# ── bridge topic map ─────────────────────────────────────────────────────────

def test_stream_map_is_airstacks_sensor_contract(gen, tmp_path):
    """The bridge publishes exactly the topics the harness probes
    (tests/sensor_probes.py) and the stacks consume — nothing else."""
    from sensor_probes import ROBOT_LIDAR_TOPIC_TEMPLATES, STEREO_DEPTH_TOPIC_TEMPLATES

    scene, meta = _generate(gen, tmp_path, NUM_ROBOTS=2)
    sensors_by_robot = {a["name"]: _sensors(a) for a in scene["actors"]}
    for n, robot in enumerate(meta["robots"], start=1):
        ros = {s["ros_topic"] for s in robot["streams"]}
        expected = {t.replace("{N}", str(n)) for t in STEREO_DEPTH_TOPIC_TEMPLATES}
        # The bridge publishes the RAW cloud; lidar_point_cloud_filter makes
        # the filtered .../point_cloud the harness probes.
        expected |= {t.replace("{N}", str(n)) + "_raw" for t in ROBOT_LIDAR_TOPIC_TEMPLATES}
        assert ros == expected
        assert robot["odom_topic"] == f"/robot_{n}/odom_ground_truth"
        # Every PAS topic names a sensor that really exists on that robot.
        for s in robot["streams"]:
            parts = s["pas_topic"].split("/")
            assert parts[:5] == ["", "Sim", meta["scene_id"], "robots", robot["name"]]
            assert parts[6] in sensors_by_robot[robot["name"]]
    assert meta["clock_topic"] == f"/Sim/{meta['scene_id']}/clock"
    # Exactly one right camera per robot, used for the P[0,3] baseline term.
    assert [s["right"] for s in meta["robots"][0]["streams"] if s["kind"] == "image"] == [False, True]


def test_every_robot_urdf_survives_launch_ros_yaml_parse():
    """launch_ros YAML-parses robot_description: a URDF whose text reads as a
    YAML mapping (e.g. a comment containing 'word: word') aborts the whole
    robot launch with "Unable to parse the value of parameter
    robot_description as yaml". Every URDF must load as a plain string."""
    urdf_dir = URDF.parent
    for path in sorted(urdf_dir.glob("*.urdf")):
        assert isinstance(yaml.safe_load(path.read_text()), str), path.name


def test_lumen_and_chase_camera_knobs(gen, tmp_path):
    scene, meta = _generate(gen, tmp_path)
    s = _sensors(scene["actors"][0])
    assert "chase" not in s
    assert "lumen-gi-enabled" not in s["front_left"]["capture-settings"][0]  # project default
    scene, meta = _generate(gen, tmp_path, PROJECT_AIRSIM_LUMEN="true",
                            PROJECT_AIRSIM_CHASE_CAM="true")
    s = _sensors(scene["actors"][0])
    rgb, depth = s["front_left"]["capture-settings"]
    assert rgb["lumen-gi-enabled"] is True and rgb["lumen-reflections-enabled"] is True
    assert "lumen-gi-enabled" not in depth  # depth comes from a replacement material
    assert s["chase"]["gimbal"] == {"lock-roll": True, "lock-pitch": True, "lock-yaw": False}
    chase = [x for x in meta["robots"][0]["streams"] if x["ros_topic"].endswith("/chase/image")]
    assert chase and (chase[0]["width"], chase[0]["height"]) == (1280, 720)
    with pytest.raises(gen.ConfigError, match="PROJECT_AIRSIM_LUMEN"):
        _generate(gen, tmp_path, PROJECT_AIRSIM_LUMEN="maybe")


def test_every_knob_reaches_the_container():
    """Each PROJECT_AIRSIM_* variable the generator or entrypoint reads must be
    passed through the compose service, or setting it in .env silently does
    nothing (internal plumbing excepted)."""
    import re
    base = REPO / "simulation" / "project-airsim"
    read = set()
    for f in (base / "config" / "generate_scene.py", base / "docker" / "entrypoint.sh"):
        read |= set(re.findall(r"PROJECT_AIRSIM_[A-Z0-9_]+[A-Z0-9]", f.read_text()))
    compose = (base / "docker" / "docker-compose.yaml").read_text()
    internal = {"PROJECT_AIRSIM_GENERATED_DIR", "PROJECT_AIRSIM_TOPICS_PORT",
                "PROJECT_AIRSIM_SERVICES_PORT"}
    missing = sorted(v for v in read - internal if f"- {v}=" not in compose)
    assert not missing, f"read but not passed through compose: {missing}"
