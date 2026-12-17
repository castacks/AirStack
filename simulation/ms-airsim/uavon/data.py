"""Resolve pinned UAV-ON 1.0 assets. Keep annotations outside policy containers."""

import argparse
import hashlib
import json
import math
import re
import subprocess
import tempfile
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
CHECKSUMS = json.loads((HERE / "checksums.json").read_text())
EXCLUDED = {"CityPark", "BrushifyRoad", "Slum", "DownTown"}
HF = "https://huggingface.co/datasets/Kyaren/UAV-ON-"
VAL = (
    HF + "dataset/resolve/401767d69eca1643adf6690ad86160f2a09275d7/UAV-ON-data/valset/"
)
ENV = HF + "envs-test/resolve/7b20a481d36fe6c0746d4e1acbb6ca9663b40a40/"
SCORER = "https://raw.githubusercontent.com/iLearn-Lab/ACMMM25-UAV_ON/91068321ddb10fdab1db977777fa3d787466b0d1/utils/classify_metric.py"


def fetch(base, path):
    if not path.exists():
        tmp = path.with_suffix(".part")
        subprocess.run(
            [
                "curl",
                "-fsSL",
                "--retry",
                "4",
                "--retry-all-errors",
                base,
                "-o",
                str(tmp),
            ],
            check=True,
        )
        tmp.replace(path)


def episode(rows, key):
    (row,) = [e for e in rows if str(e["episode_id"]) == str(key)]
    name = row["true_name"].strip()
    if not name:
        # Slum 25 omits the category. Require a unique name from an identical
        # target and description in the same scene, never the target pose.
        names = {
            r["true_name"].strip()
            for r in rows
            if row.get("object_name")
            and r.get("object_name") == row["object_name"]
            and r.get("description") == row.get("description")
            and r["true_name"].strip()
        }
        if len(names) != 1:
            raise ValueError("Missing or ambiguous UAV-ON category")
        name = names.pop()
        row = dict(row, query_source="same object and description")
    query = re.sub(r"(?<=[a-z])(?=[A-Z])", " ", name).replace("_", " ").lower()
    if not query:
        raise ValueError("Missing category in UAV-ON metadata")
    x, y, z, w = row["start_pose"]["start_quaternionr"]
    yaw = math.degrees(math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z)))
    return dict(row, query=query, yaw_deg=yaw)


def manifest(cache):
    cache.mkdir(parents=True, exist_ok=True)
    for scene in sorted(set(CHECKSUMS) - EXCLUDED):
        labels = cache / (scene + ".json")
        fetch(VAL + labels.name, labels)
        rows = json.loads(labels.read_text())
        for row in rows:
            key = row["episode_id"]
            yield scene, key, episode(rows, key)["query"]


def prepare(cache, scene, key, out):
    cache.mkdir(parents=True, exist_ok=True)
    out.mkdir(parents=True, exist_ok=True)
    fetch(SCORER, cache / "classify_metric.py")
    if (
        hashlib.sha256((cache / "classify_metric.py").read_bytes()).hexdigest()
        != "76224c49e3eacbaed8ec452e8beafd603b0135c173b0af6f25a488325cee2355"
    ):
        raise ValueError("Unexpected UAV-ON scorer checksum")
    labels = cache / (scene + ".json")
    fetch(VAL + labels.name, labels)
    task = episode(json.loads(labels.read_text()), key)
    task["scene"] = scene
    ground = cache / f"{scene}-{key}.ground"
    # Measured ground for the reference trial. Other starts settle under
    # gravity before origin calibration, or use a supplied NED ground fix.
    if (scene, key) == ("Barnyard", 0):
        task["ground_z"] = -0.54
    if ground.is_file():
        task["ground_z"] = float(ground.read_text())
    (out / "episode.json").write_text(json.dumps(task, indent=2))
    archive = cache / (scene + ".zip")
    fetch(ENV + archive.name, archive)
    with archive.open("rb") as f:
        if hashlib.file_digest(f, "sha256").hexdigest() != CHECKSUMS[scene]:
            raise ValueError(f"Archive checksum mismatch for {archive}")
    if not (cache / scene).is_dir():
        with (
            tempfile.TemporaryDirectory(dir=cache) as tmp,
            zipfile.ZipFile(archive) as z,
        ):
            folder = Path(tmp) / "env"
            z.extractall(folder)
            folder.rename(cache / scene)
    (launcher,) = [
        p
        for p in (cache / scene).rglob("*.sh")
        if list(p.parent.glob("*/Binaries/Linux/*Shipping"))
    ]
    for exe in launcher.parent.glob("*/Binaries/Linux/*"):
        if exe.is_file() and not exe.suffix:
            exe.chmod(0o755)
    launcher.chmod(0o755)
    (out / "launcher").write_text(str(launcher.relative_to(cache / scene)))
    print(
        scene,
        key,
        "query",
        task["query"],
        "spawn NED",
        task["start_pose"]["start_position"],
        "yaw",
        task["yaw_deg"],
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("cache", type=Path)
    p.add_argument("scene", choices=sorted(CHECKSUMS), nargs="?")
    p.add_argument("id", type=int, nargs="?")
    p.add_argument("out", type=Path, nargs="?")
    a = p.parse_args()
    if a.scene is None:
        for row in manifest(a.cache):
            print(*row, sep="\t")
    elif a.id is None or a.out is None:
        p.error("Scene selection requires an episode ID and output directory")
    else:
        prepare(a.cache, a.scene, a.id, a.out)
