"""Render a bounded contrast fixture and run the frozen M10 decision path."""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import sys

import numpy as np


HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parent
M10 = RESEARCH / "m10"
sys.path.extend(str(M10 / part) for part in ("preflight", "experiment"))
import baseline
import model

PLAN = json.loads((HERE / "plan.json").read_text())
METADATA = dict(zip(model.OBS[2:], ("2000", "2000", "1", "10", "1"), strict=True))
DECISIONS = ("id", "arm", "eligible_rgb", "eligible_lwir", "status", "proposal_x", "proposal_y",
             "support", "raw_score", "probability", "route", "reason", "warning", "rgb_weight")
REFERENCE = ("id", "scene", "size_px", "divisor", "control", "target_x", "target_y",
             "rendered_x", "rendered_y", "rgb_contrast_codes", "lwir_clear_contrast_codes",
             "lwir_rendered_contrast_codes")


def inclusive_draw(rng, key, **kwargs):
    low, high = PLAN[key]
    return rng.integers(low, high, endpoint=True, **kwargs)


def fixture(directory):
    """Create a separate geometric truth ledger. The policy never receives this file."""
    shape = (*PLAN["geometry_px"], 4)
    n = PLAN["scenes"] * len(PLAN["lwir_transmission_divisors"]) * len(PLAN["controls"])
    rng = np.random.default_rng(PLAN["scene_seed"])
    codes = np.empty((n, *shape), dtype=np.uint16)
    height, width = PLAN["geometry_px"]
    xx, yy = np.meshgrid(np.arange(width), np.arange(height))
    with (directory / "reference.csv").open("w", newline="") as reference, (
            directory / "frames.csv").open("w", newline="") as frames:
        truth = csv.writer(reference, lineterminator="\n")
        truth.writerow(REFERENCE)
        observations = csv.writer(frames, lineterminator="\n")
        observations.writerow(model.OBS)
        index = 0
        for scene in range(PLAN["scenes"]):
            x, y = rng.integers((10, 8), (20, 17)) + .5
            sizes = PLAN["target_sizes_px"]
            size = sizes[scene % len(sizes)]
            rgb = int(inclusive_draw(rng, "rgb_contrast_codes_inclusive"))
            lwir = int(inclusive_draw(rng, "lwir_contrast_codes_inclusive"))
            background = PLAN["background_code"] + inclusive_draw(rng, "jitter_codes_inclusive", size=shape)
            for divisor in PLAN["lwir_transmission_divisors"]:
                transmitted = round(lwir / divisor)
                for control in PLAN["controls"]:
                    present = control == "target"
                    rendered_x = x if present else x + PLAN["decoy_horizontal_shift_px"]
                    silhouette = (abs(xx - rendered_x) < size / 2) & (abs(yy - y) < size / 2)
                    frame = background.copy()
                    frame[..., :3] += silhouette[..., None] * rgb
                    frame[..., 3] += silhouette * transmitted
                    codes[index] = frame
                    observations.writerow((index, "holdout", *METADATA.values()))
                    truth.writerow((index, scene, size, divisor, control, x if present else "",
                                    y if present else "", rendered_x, y, rgb, lwir, transmitted))
                    index += 1
    np.save(directory / "codes.npy", codes, allow_pickle=False)
    np.save(directory / "masks.npy", np.ones(codes.shape, dtype=np.uint8), allow_pickle=False)


def frozen_decisions(directory, output):
    """Use the same five-arm decisions as M11-R1, without importing its challenge."""
    deployment = json.loads((M10 / "experiment/evidence/deployment.json").read_text())
    calibration = json.loads((M10 / "preflight/evidence/calibration.json").read_text())["calibration"]
    rules = {arm: {"cutoff": record["chosen"]["cutoff"], "mapping": record["mapping"]}
             for arm, record in calibration.items()}
    rules.update(deployment["qualification"])
    baseline_output = directory / "all_baselines.csv"
    baseline.run(directory, baseline_output)
    with (directory / "candidates.csv").open("w", newline="") as candidates:
        writer = csv.writer(candidates, lineterminator="\n")
        writer.writerow(model.FROZEN)
        legacy = model.table(baseline_output, model.FROZEN)
        writer.writerows(row.values() for row in legacy if row["arm"] != "B03")
    with output.open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(DECISIONS)
        for index, (key, eligible, pair) in enumerate(model.features(directory)):
            legacy_rows = legacy[3 * index:3 * index + 3]
            if [row["arm"] for row in legacy_rows] != PLAN["arms"][:3] or any(row["id"] != key for row in legacy_rows):
                raise ValueError("inconsistent baseline record order")
            proposals = {}
            for row in legacy_rows:
                x, y = (float(row[axis]) if row[axis] else "" for axis in ("x", "y"))
                proposals[row["arm"]] = (x, y, int(row["support"]), float(row["score"]), row["reason"], 0, "")
            adaptive = model.propose(pair, deployment["model"])
            for arm in PLAN["arms"][3:]:
                proposals[arm] = adaptive[arm]
            for arm in PLAN["arms"]:
                proposal = proposals[arm]
                status, _, _, probability, reason = model.qualified(proposal, rules[arm])
                writer.writerow((key, arm, *eligible, status, *proposal[:4], probability,
                                 proposal[4], reason, *proposal[5:]))


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(output):
    output.mkdir()
    directory = output / "observations"
    directory.mkdir()
    fixture(directory)
    (directory / "reference.csv").rename(output / "reference.csv")
    frozen_decisions(directory, output / "fusion_decisions.csv")
    dependencies = ("preflight/baseline.py", "preflight/config.json", "preflight/evidence/calibration.json",
                    "experiment/model.py", "experiment/protocol.json", "experiment/evidence/deployment.json")
    manifest = {
        "plan_sha256": digest(HERE / "plan.json"),
        "harness_sha256": digest(Path(__file__)),
        "python": sys.version.split()[0], "numpy": np.__version__,
        "frozen_inputs": {name: digest(M10 / name) for name in dependencies},
        "artifacts": {str(path.relative_to(output)): digest(path) for path in sorted(output.rglob("*")) if path.is_file()},
    }
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    run(parser.parse_args().output)
