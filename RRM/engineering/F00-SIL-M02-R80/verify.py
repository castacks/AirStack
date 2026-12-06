"""Read-only comparison of the held configuration fingerprint. Never starts a trial."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess

REPO = Path(__file__).resolve().parents[3]
HERE = Path(__file__).resolve().parent
BASE = HERE.parent
IMAGE_REFS = (
    "sha256:445a1f62e4e098552651ed86ca4d6db233b12053d69fb1648211de3136e2b625",
    "airlab-docker.andrew.cmu.edu/airstack/airstack@sha256:3e08f31c208fb5fd4435d782761f105289903d30debc8bdfaca92349ddb4a49d",
)
COMPOSE = (
    BASE / "F00-SIL-M02-R72/compose.yaml",
    BASE / "F00-SIL-M02-R74/compose.yaml",
    BASE / "F00-SIL-M02-R78/compose.identity.yaml",
    BASE / "F00-SIL-M02-R79/compose.alias.yaml",
)
ENV = {
    "RRM_R72_CANDIDATE": "/root/rrm-r70-candidate",
    "RRM_R72_STACK": "/root/rrm-r80-held/launch",
    "RRM_R72_SIM_IMAGE": IMAGE_REFS[1],
    "RRM_R72_SCENE_DIR": "/root/rrm-r78-token-scene.WUqWOfaf",
    "RRM_R72_GPU_ID": "GPU-71edb8ba-b842-8a6d-0d22-b0a134970d1c",
    "RRM_R79_PX4_STAGE": "/root/rrm-r79-px4-isu7z11p",
    "RRM_R74_EPISODE_DIR": "/root/rrm-r80-held/episode",
    # R73 proposal values for the held render only. No live approval.
    "RRM_R74_STARTUP_S": "2.5",
    "RRM_R74_FRESHNESS_S": "1",
    "RRM_R74_DURATION_S": "15",
    "RRM_R74_MONITOR_GIDS": "",
}
SOURCES = (
    BASE / "F00-SIL-M02-R72/monitor.launch.xml",
    BASE / "F00-SIL-M02-R73/startup_watch.py",
    BASE / "F00-SIL-M02-R74/interlock.py",
    REPO / "common/fastdds.xml",
    REPO / "simulation/isaac-sim/launch_scripts/example_one_px4_pegasus_launch_script.py",
    REPO / "simulation/isaac-sim/launch_scripts/pegasus_app.py",
    REPO / "simulation/isaac-sim/extensions/PegasusSimulator/extensions/pegasus.simulator/pegasus/simulator/logic/backends/tools/px4_launch_tool.py",
)


def output(*args, env=None):
    return subprocess.check_output(args, cwd=REPO, env=env, timeout=20, text=True).strip()


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def installs():
    script = """import hashlib,json,os
from pathlib import Path
record={}
for name in ('/root/AirStack/robot/ros_ws/install','/rrm-m04a/install'):
    root=Path(name)
    digest=hashlib.sha256()
    entries=0
    unresolved=[]
    for p in sorted(root.rglob('*')):
        entry=[str(p.relative_to(root)),oct(p.lstat().st_mode&0o7777)]
        if p.is_symlink():
            entry.append(os.readlink(p))
            if not p.exists(): unresolved.append(entry[0])
        if p.is_file():
            with p.open('rb') as f: entry.append(hashlib.file_digest(f,'sha256').hexdigest())
        digest.update((json.dumps(entry,separators=(',',':'))+'\\n').encode())
        entries+=1
    record[name]={'sha256':digest.hexdigest(),'entries':entries,'unresolved_symlinks':unresolved}
print(json.dumps(record))
"""
    candidate = ENV["RRM_R72_CANDIDATE"]
    found = json.loads(output(
        "docker", "run", "--rm", "--pull=never", "--runtime=runc", "--network=none",
        "--read-only", "--cap-drop=ALL", "--security-opt=no-new-privileges",
        "--entrypoint", "python3",
        "--mount", f"type=bind,source={candidate}/robot/ros_ws,target=/root/AirStack/robot/ros_ws,readonly",
        "--mount", f"type=bind,source={candidate}/common/ros_packages,target=/root/AirStack/robot/ros_ws/src/common,readonly",
        "--mount", f"type=bind,source={candidate}/m04a/install,target=/rrm-m04a/install,readonly",
        IMAGE_REFS[0], "-B", "-c", script,
    ))
    expected = json.loads(
        (REPO / "RRM/evidence/F00-SIL-M02-R70/install-identities.json").read_text()
    )
    if found != expected:
        raise ValueError("retained R70 install identities differ")
    return found


def observe():
    hold = b"OSMO_AIRSTACK_UP=false" in Path("/proc/1/environ").read_bytes().split(b"\0")
    if not hold or output("docker", "ps", "-aq"):
        raise ValueError("PID 1 hold absent or Docker daemon contains containers")
    episode = Path(ENV["RRM_R74_EPISODE_DIR"])
    if not episode.is_dir() or any(episode.iterdir()):
        raise ValueError("episode directory missing or already used")
    scene = Path(ENV["RRM_R72_SCENE_DIR"])
    px4 = Path(ENV["RRM_R79_PX4_STAGE"]) / "bin"
    workspace = Path(ENV["RRM_R72_CANDIDATE"]) / "robot/ros_ws"
    scripts = Path(ENV["RRM_R72_STACK"])
    assets = [scene / "scene.usd", *sorted((scene / "Materials/Textures").glob("*.png"))]
    if len(assets) != 4 or not workspace.joinpath("install/local_setup.bash").is_file():
        raise ValueError("scene inventory or underlay setup is incomplete")
    links = sorted((p.name, str(p.readlink()), p.lstat().st_uid)
                   for p in px4.iterdir() if p.is_symlink())
    if len(links) != 88 or len(list(px4.iterdir())) != 90:
        raise ValueError("PX4 staged bin inventory differs")
    native = workspace / "build/robot_interface/robot_interface_node"
    plugin = workspace / "install/mavros_interface/lib/libmavros_interface.so"
    overlay = Path(ENV["RRM_R72_CANDIDATE"]) / "m04a/install/interface_bringup"
    selected = (
        native, plugin, workspace / "install/local_setup.bash",
        overlay / "lib/interface_bringup/wait_for_mavros.py",
        overlay / "share/interface_bringup/launch/interface.launch.py",
        scripts / "candidate_r74.sh", scripts / "stack.launch.xml",
        scripts / "f00_m04b.launch.xml", scripts / "interface_r74.launch.py",
    )
    command = ["docker", "compose"]
    for file in COMPOSE:
        command.extend(("-f", str(file)))
    render = json.loads(output(*command, "config", "--format", "json",
                               env={"PATH": "/usr/local/bin:/usr/bin:/bin", **ENV}))
    canonical = json.dumps(render, sort_keys=True, separators=(",", ":")).encode()
    identities = [json.loads(output("docker", "image", "inspect", ref))[0]
                  for ref in IMAGE_REFS]
    return {
        "held": hold,
        "daemon_id": output("docker", "info", "--format", "{{.ID}}"),
        "gpu": output("nvidia-smi", "--query-gpu=uuid", "--format=csv,noheader"),
        "container_images": [{"id": row["Id"], "platform": f'{row["Os"]}/{row["Architecture"]}',
                              "repo_digests": row["RepoDigests"]} for row in identities],
        "render_sha256": hashlib.sha256(canonical).hexdigest(),
        "install_fingerprints": installs(),
        "bindings": ENV,
        "file_sha256": {str(p): digest(p) for p in (
            *COMPOSE, *SOURCES, *assets, px4 / "px4", px4 / "px4-alias.sh", *selected
        )},
        "px4_ownership": {p.name: [p.stat().st_uid, p.stat().st_gid, oct(p.stat().st_mode & 0o7777)]
                          for p in (px4, px4 / "px4", px4 / "px4-alias.sh")},
        "px4_links_sha256": hashlib.sha256(json.dumps(links).encode()).hexdigest(),
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--observe", action="store_true", help="emit observations without admitting anything")
    args = parser.parse_args()
    current = observe()
    if args.observe:
        print(json.dumps(current, sort_keys=True, indent=2))
        return
    expected = json.loads((HERE / "held-fingerprint.json").read_text())
    if current != expected:
        differences = sorted(k for k in current.keys() | expected.keys() if current.get(k) != expected.get(k))
        raise SystemExit(f"HOLD: configuration mismatch in {', '.join(differences)}")
    print("Held configuration matches R80 fingerprint. Startup remains blocked.")


if __name__ == "__main__":
    main()
