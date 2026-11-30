"""Resolve and inspect the M11 simulation overlay. Never start or provision services."""
import argparse
import json
import os
from pathlib import Path
import re
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[4]
OVERLAY = "overrides/ore-ms-m11-sim.compose.yaml"
PROFILES = "desktop,isaac-sim-livestream"
PROJECT = "ore-ms-m11-sim"
BASELINE = "395a6d8b6850d787c10b29af727b129bd9f80d96"
REPOSITORY = "airlab-docker.andrew.cmu.edu/airstack/airstack"
ISAAC_IMAGE = REPOSITORY + "@sha256:ba2402ec4f389fad6552d79e87871131c587d090963d1d894539016904f3e697"
ISAAC_CONFIG = "sha256:b45a696338c10c984487b9b91a215b20c579afabc1f00a216dc43dacfb76bacd"
ISAAC_SCRIPT = "example_one_px4_pegasus_launch_script.py"
IPS = {"isaac-sim-livestream": "172.31.0.200", "robot-desktop": "172.31.0.201"}
GPU = {"driver": "nvidia", "count": 1, "capabilities": ["gpu"]}
FCU = "udp://172.31.0.201:14541@172.31.0.200:14581"
ENVIRONMENT_FIELDS = {
    "AUTOLAUNCH", "DISPLAY", "PLAY_SIM_ON_START", "ROS_DOMAIN_ID", "ROS_STATIC_PEERS",
    "ROS_AUTOMATIC_DISCOVERY_RANGE", "ROS_LOCALHOST_ONLY", "SIM_IP", "FCU_URL", "TGT_SYSTEM",
    "ROBOT_NAME", "FLEET_CONFIG_FILE", "ISAAC_SIM_SCENE", "ISAAC_SIM_STAGE_SCALE",
    "ISAAC_SIM_LIVESTREAM", "ISAAC_SIM_USE_STANDALONE", "AIRSTACK_STACK_DIR",
    "AIRSTACK_STACK_ENTRY", "RECORD_BAGS", "NUM_ROBOTS",
}
MOUNTS = {
    "isaac-sim-livestream": {
        "/isaac-sim/AirStack/simulation/isaac-sim/launch_scripts": "simulation/isaac-sim/launch_scripts",
        "/isaac-sim/.local/share/ov/data/documents/Kit/shared/exts/pegasus.simulator":
            "simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator",
        "/isaac-sim/.local/share/ov/data/Kit/Isaac-Sim Full/5.1/user.config.json":
            "simulation/isaac-sim/docker/user.config.json",
        "/isaac-sim/.bashrc": "simulation/isaac-sim/docker/.bashrc",
        "/isaac-sim/.tmux.conf": "common/.tmux.conf",
    },
    "robot-desktop": {
        "/root/.bashrc": "robot/docker/.bashrc",
        "/root/AirStack/robot/ros_ws": "robot/ros_ws",
        "/root/AirStack/robot/ros_ws/src/common": "common/ros_packages",
        "/root/AirStack/robot/ros_ws/src/fastdds.xml": "common/fastdds.xml",
        "/root/AirStack/stacks": "stacks",
        "/root/AirStack/config": "config",
    },
    "gcs": {},
}


def require(condition, message):
    if not condition:
        raise ValueError(message)


def docker(*args, env=None):
    return subprocess.run(["docker", *args], cwd=ROOT, env=env, text=True, capture_output=True)


def validate_service(name, service, assets):
    require(service.get("privileged", False) is False and service.get("ipc") == "private"
            and service.get("cap_drop") == ["ALL"] and service.get("security_opt") == ["no-new-privileges:true"]
            and service.get("platform") == "linux/amd64" and service.get("entrypoint") == []
            and service.get("pull_policy") == "never", f"{name}: insecure execution settings")
    for field in ("cap_add", "devices", "device_cgroup_rules", "gpus", "ports", "depends_on", "pid",
                  "uts", "links", "external_links", "extra_hosts", "volumes_from", "build", "dns"):
        require(not service.get(field), f"{name}: unexpected {field}")

    environment = service.get("environment", {})
    if name == "gcs":
        require(service.get("network_mode") == "none" and not service.get("networks")
                and not environment and service["command"] == ["sleep", "infinity"]
                and not service.get("deploy"), "gcs: expected a networkless idle service")
    else:
        require(not service.get("network_mode")
                and service["networks"] == {"airstack_network": {"ipv4_address": IPS[name]}},
                f"{name}: unexpected network membership")
        require(all(environment.get(key) == value for key, value in {
            "ROS_DOMAIN_ID": "1", "ROS_AUTOMATIC_DISCOVERY_RANGE": "SUBNET",
            "ROS_LOCALHOST_ONLY": "0", "ROS_STATIC_PEERS": "", "FLEET_CONFIG_FILE": "",
        }.items()), f"{name}: unexpected ROS discovery or fleet configuration")
        deploy = service["deploy"]
        require(deploy["resources"]["reservations"]["devices"] == [GPU] and deploy.get("replicas", 1) == 1,
                f"{name}: unexpected GPU or replica count")

    allowed = {target: ROOT / source for target, source in MOUNTS[name].items()}
    if name == "isaac-sim-livestream":
        allowed["/ore-ms-assets"] = assets
        require(service["image"] == ISAAC_IMAGE and environment.get("PLAY_SIM_ON_START") == "false"
                and environment.get("NUM_ROBOTS") == "1"
                and environment.get("ISAAC_SIM_SCENE") == "/ore-ms-assets/scene.usd"
                and ISAAC_SCRIPT in " ".join(service["command"])
                and not any(key.startswith("OMNI_") for key in environment),
                "Isaac: wrong image, scene, startup state or credentials")
    if name == "robot-desktop":
        require(all(environment.get(key) == value for key, value in {
            "FCU_URL": FCU, "TGT_SYSTEM": "2", "SIM_IP": IPS["isaac-sim-livestream"], "ROBOT_NAME": "robot_1",
            "AIRSTACK_STACK_DIR": "/root/AirStack/stacks/full_default", "AIRSTACK_STACK_ENTRY": "stack",
        }.items()) and "sshd" not in " ".join(service["command"])
                and "service ssh" not in " ".join(service["command"])
                and "-nolisten tcp" in " ".join(service["command"]),
                "robot: unexpected MAVLink, stack or command routing")

    mounts = service.get("volumes", [])
    require(len(mounts) == len(allowed), f"{name}: unexpected mount count")
    for item in mounts:
        target = item["target"]
        require(item["type"] == "bind" and target in allowed
                and Path(item["source"]).resolve() == allowed.pop(target).resolve()
                and item.get("read_only", False) == (target != "/root/AirStack/robot/ros_ws"),
                f"{name}: unexpected bind mount or access mode for {target}")
        if target == "/ore-ms-assets":
            require(item["bind"].get("create_host_path") is False, "Isaac: asset bind must already exist")


def image_evidence(reference):
    require(re.fullmatch(re.escape(REPOSITORY) + r"(?::[\w.-]+|@sha256:[0-9a-f]{64})", reference),
            "image reference is outside the AirLab repository")
    inspected = docker("image", "inspect", "--format", "{{.Id}} {{.Os}}/{{.Architecture}}", reference)
    config, platform = inspected.stdout.split() if inspected.returncode == 0 else (None, None)
    return {"reference": reference, "immutable": "@sha256:" in reference, "local_config_id": config,
            "local_platform": platform}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--require-pins", action="store_true",
                        help="require locally provisioned image digests, approved configs, and a local scene")
    args = parser.parse_args()
    environment = {key: value for key, value in os.environ.items() if not key.startswith("COMPOSE_")}
    environment.update(COMPOSE_PROFILES=PROFILES, DISPLAY="", NUM_ROBOTS="1", ISAAC_SIM_SCRIPT_NAME=ISAAC_SCRIPT)
    assets = Path(environment.get("ORE_MS_SIM_ASSETS") or (Path.home() / "ore-ms-sim-assets"))
    require(assets.is_absolute(), "ORE_MS_SIM_ASSETS must be an absolute directory")
    command = ("compose", "--env-file", ".env", "-f", "docker-compose.yaml", "-f", OVERLAY,
               "-p", PROJECT, "config", "--format", "json")
    resolved = docker(*command, env=environment)
    require(resolved.returncode == 0, "Compose resolution failed")
    config = json.loads(resolved.stdout)
    services = config["services"]
    require(services.keys() == {*IPS, "gcs"}, "unexpected active services")
    require(config["networks"] == {"airstack_network": {
        "name": f"{PROJECT}_airstack_network", "driver": "bridge",
        "internal": True, "enable_ipv6": False, "ipam": {"driver": "default", "config": [{"subnet": "172.31.0.0/24"}]},
        "driver_opts": {"com.docker.network.bridge.gateway_mode_ipv4": "isolated"},
    }}, "unexpected network, route policy or subnet")

    approved = {"isaac-sim-livestream": ISAAC_CONFIG, "robot-desktop": os.environ.get("ORE_MS_ROBOT_CONFIG_ID"),
                "gcs": os.environ.get("ORE_MS_GCS_CONFIG_ID")}
    result = {}
    for name, service in services.items():
        validate_service(name, service, assets)
        image = image_evidence(service["image"])
        image["approved_config_id"] = approved[name]
        result[name] = {
            "image": image, "profiles": service["profiles"], "command": service["command"],
            "entrypoint": service["entrypoint"], "pull_policy": service["pull_policy"],
            "platform": service["platform"], "build": service.get("build"),
            "depends_on": service.get("depends_on", {}), "network_mode": service.get("network_mode"),
            "networks": service.get("networks", {}), "ports": service.get("ports", []),
            "privileged": service.get("privileged", False), "ipc": service["ipc"], "pid": service.get("pid"),
            "cap_add": service.get("cap_add", []), "cap_drop": service["cap_drop"],
            "security_opt": service["security_opt"], "devices": service.get("devices", []),
            "gpu_requests": [GPU] if name in IPS else [], "mounts": service.get("volumes", []),
            "environment": {key: val for key, val in service.get("environment", {}).items()
                            if key in ENVIRONMENT_FIELDS},
        }

    scene = assets / "scene.usd"
    scene_present = scene.is_file() and scene.resolve().is_relative_to(assets.resolve())
    provisioned = all(service["image"]["immutable"] and approved[name]
                      and service["image"]["local_config_id"] == approved[name]
                      and service["image"]["local_platform"] == "linux/amd64"
                      for name, service in result.items())
    print(json.dumps({"milestone": "M11", "phase": "IV", "iteration": "R4", "task_ids": ["INT-17"],
                      "starting_commit": BASELINE, "startup_recommendation": "NO-GO",
                      "result": "PASS", "scope": "static_compose", "runtime_isolation": "UNVERIFIED",
                      "image_provisioning": "PASS" if provisioned else "PENDING",
                      "project": PROJECT, "profiles": PROFILES.split(","), "networks": config["networks"],
                      "local_scene_file_present": scene_present, "services": result},
                     indent=2, sort_keys=True))
    if args.require_pins:
        for name, service in result.items():
            image = service["image"]
            require(image["immutable"] and approved[name]
                    and image["local_config_id"] == approved[name] and image["local_platform"] == "linux/amd64",
                    f"{name}: approved digest and expected local image configuration required")
        require(scene_present, "local scene.usd is missing")
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except ValueError as error:
        sys.exit(str(error))
