"""Check the R84 proposal with Compose config only. All generated paths are temporary."""
from copy import deepcopy
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys
from tempfile import TemporaryDirectory

HERE = Path(__file__).resolve().parent
ENGINEERING = HERE.parent
REPO = HERE.parents[2]
sys.path.insert(0, str(ENGINEERING / "F00-SIL-M02-R81"))
from prepare_r81 import generate

DOCKER = ("docker", "--host", "unix:///var/run/docker.sock")
BASE = (
    "F00-SIL-M02-R72/compose.yaml",
    "F00-SIL-M02-R74/compose.yaml",
    "F00-SIL-M02-R78/compose.identity.yaml",
    "F00-SIL-M02-R79/compose.alias.yaml",
    "F00-SIL-M02-R81/compose.stage.yaml",
)
PAUSED = "F00-SIL-M02-R84/compose.paused.yaml"
FINGERPRINT = ENGINEERING / "F00-SIL-M02-R80/held-fingerprint.json"


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def docker(*args, env=None):
    return subprocess.check_output([*DOCKER, *args], env=env, cwd=REPO, text=True, timeout=20).strip()


def verify(condition, description):
    if not condition:
        raise SystemExit(f"HOLD: {description}")


def held(fingerprint):
    verify(b"OSMO_AIRSTACK_UP=false" in Path("/proc/1/environ").read_bytes().split(b"\0"),
           "PID 1 startup hold missing")
    verify(not docker("ps", "-aq"), "held daemon contains containers")
    verify(docker("info", "--format", "{{.ID}}") == fingerprint["daemon_id"], "unexpected daemon")


def render(files, env, *, stage_c=False):
    flags = [part for name in files for part in ("-f", str(ENGINEERING / name))]
    if stage_c:
        flags += ["--profile", "stage-c"]
    return json.loads(docker("compose", "--env-file", "/dev/null", *flags, "config",
                             "--format", "json", env=env))


def main():
    fingerprint = json.loads(FINGERPRINT.read_text())
    held(fingerprint)
    for name, expected in fingerprint["file_sha256"].items():
        verify(digest(Path(name)) == expected, f"tracked held input drift: {name}")

    with TemporaryDirectory(prefix="rrm-r84-static-") as scratch:
        work = Path(scratch)
        for name in ("review", "inbox", "episode"):
            (work / name).mkdir()
        stage = work / "launch"
        generate(Path(fingerprint["bindings"]["RRM_R72_CANDIDATE"]), stage)
        env = {
            "PATH": os.defpath,
            **fingerprint["bindings"],
            "RRM_R72_STACK": str(stage),
            "RRM_R74_EPISODE_DIR": str(work / "episode"),
            "RRM_R81_REVIEW_DIR": str(work / "review"),
            "RRM_R81_INBOX_DIR": str(work / "inbox"),
            "RRM_R81_CONFIG_SHA256": "0" * 64,
        }
        baseline = render(BASE, env)
        stage_b = render((*BASE, PAUSED), env)
        stage_c = render((*BASE, PAUSED), env, stage_c=True)
        expected = deepcopy(baseline)
        expected["services"]["simulator"]["environment"]["PLAY_SIM_ON_START"] = "false"
        expected["services"]["robot"]["profiles"] = ["stage-c"]
        verify(stage_c == expected, "R84 profile render differs beyond the two intended settings")
        del expected["services"]["robot"]
        verify(stage_b == expected, "Stage B must omit robot and preserve all other settings")
        verify(set(stage_b["services"]) == {"simulator", "monitor"}, "wrong Stage B scope")
        verify(set(stage_c["services"]) == {"simulator", "monitor", "robot"}, "wrong Stage C scope")
        for role, service in stage_c["services"].items():
            verify(not service.get("privileged") and service.get("cap_drop") == ["ALL"]
                   and not service.get("cap_add") and not service.get("devices")
                   and not service.get("device_cgroup_rules") and not service.get("ports")
                   and not service.get("network_mode") and not service.get("pid")
                   and not service.get("ipc") and service.get("restart") == "no"
                   and service.get("pull_policy") == "never"
                   and service.get("security_opt") == ["no-new-privileges:true"]
                   and set(service["networks"]) == {"sitl"}, f"unsafe static service scope: {role}")
        for configuration in (stage_b, stage_c):
            network = configuration["networks"]["sitl"]
            verify(network.get("driver") == "bridge" and network.get("internal")
                   and not network.get("enable_ipv6") and not network.get("external")
                   and network["driver_opts"] == {"com.docker.network.bridge.gateway_mode_ipv4": "isolated"},
                   "bridge isolation differs")
        sim, robot = (stage_c["services"][role] for role in ("simulator", "robot"))
        verify(sim["user"] == "1234:1234" and sim["platform"] == "linux/amd64"
               and sim["entrypoint"] == ["/bin/sleep"] and sim["command"] == ["infinity"]
               and sim["image"] == fingerprint["bindings"]["RRM_R72_SIM_IMAGE"]
               and sim["environment"]["PLAY_SIM_ON_START"] == "false", "simulator identity or idle hold differs")
        verify(robot["entrypoint"][-1].endswith("/candidate_r81.sh")
               and robot["command"] == ["hold"]
               and robot["environment"]["AIRSTACK_STACK_ENTRY"] == "f00_m04b",
               "Stage C does not select the R81 dependency-only graph")
        gpu = fingerprint["bindings"]["RRM_R72_GPU_ID"]
        for role, address in (("simulator", "200"), ("robot", "201"), ("monitor", "202")):
            service = stage_c["services"][role]
            devices = service.get("deploy", {}).get("resources", {}).get("reservations", {}).get("devices", [])
            expected_devices = [{"driver": "nvidia", "device_ids": [gpu], "capabilities": ["gpu"]}]
            verify(devices == (expected_devices if role == "simulator" else []),
                   f"GPU reservation differs for {role}")
            verify(service["networks"]["sitl"]["ipv4_address"] == f"172.31.0.{address}"
                   and service["environment"]["ROS_DOMAIN_ID"] == "1"
                   and service["environment"]["AUTOLAUNCH"] == "false",
                   f"configured address or ROS scope differs for {role}")
        verify(robot["environment"]["FCU_URL"] == "udp://172.31.0.201:14541@172.31.0.200:14581"
               and robot["environment"]["TGT_SYSTEM"] == "2", "configured SITL peer differs")
        px4 = "/isaac-sim/PX4-Autopilot/build/px4_sitl_default/bin"
        writable = [m for m in sim["volumes"] if not m.get("read_only")]
        verify(len(writable) == 1 and writable[0]["target"] == px4
               and writable[0]["source"] == fingerprint["bindings"]["RRM_R79_PX4_STAGE"] + "/bin",
               "simulator writable host bind differs")
        for service, targets in (
            (sim, ("/rrm/scene", px4 + "/px4")),
            (robot, ("/root/AirStack/robot/ros_ws", "/rrm-m04a/install")),
        ):
            read_only = {mount["target"] for mount in service["volumes"] if mount.get("read_only")}
            verify(set(targets) <= read_only, "required read-only bind missing")

        hashes = {}
        for name, configuration in (("stage_b", stage_b), ("stage_c_profile", stage_c)):
            normalized = json.dumps(configuration, sort_keys=True, separators=(",", ":"))
            normalized = normalized.replace(str(work), "<review-only-path>")
            hashes[name] = hashlib.sha256(normalized.encode()).hexdigest()
        result = {
            "task": "RRM-C001-F00 — M02-SIL-R84",
            "daemon": fingerprint["daemon_id"],
            "hold": "OSMO_AIRSTACK_UP=false",
            "stage_b_services": sorted(stage_b["services"]),
            "stage_c_profile_services": sorted(stage_c["services"]),
            "overlay_differences": ["PLAY_SIM_ON_START=false", "robot opt-in stage-c profile"],
            "compose_input_sha256": {name: digest(ENGINEERING / name) for name in (*BASE, PAUSED)},
            "generated_r81_sha256": {p.name: digest(p) for p in sorted(stage.iterdir())},
            "normalized_review_only_render_sha256": hashes,
            "approved_execution_fingerprint": None,
        }
    held(fingerprint)
    print(json.dumps(result, indent=2, sort_keys=True))


if __name__ == "__main__":
    main()
