"""Freeze method identity, render a new paired roster, and call the locked pipeline."""

import argparse
from itertools import product
import json
from pathlib import Path
import sys

import numpy as np

from renderer import digitize, integrate, project, sensor_grid

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "identity"))
from experiment import (METADATA, decide, frozen_decisions, model, provenance, sha256, write_rows)

PLAN = json.loads((HERE / "plan.json").read_text())
REFERENCE = ("id", "scene", "size_px", "divisor", "control", "decoy_type", "offset", "pose", "blur",
             "dx_px", "dy_px", "roll_deg", "target_x", "target_y", "object_x", "object_y",
             "rgb_contrast", "lwir_clear_contrast", "marker", "amplitude", "sigma_px", "mix")


def settings(prior):
    previous = json.loads(prior.read_text())
    if previous["provenance"] != provenance():
        raise ValueError("transferred A01 or cue differs from the original development lock")
    names = ("DESIGN.md", "plan.json", "renderer.py", "run_transfer.py", "assess.py")
    return {"code": {name: sha256(HERE / name) for name in names}, "original_method": previous["provenance"],
            "original_lock_sha256": sha256(prior),
            "original_holdout_manifest_sha256": sha256(HERE.parent / "identity/EVIDENCE_SHA256SUMS.txt")}


def freeze(destination, prior):
    with destination.open("x") as file:
        json.dump(settings(prior), file, indent=2, sort_keys=True)
        file.write("\n")


def draw(rng, scope):
    low, high = PLAN[scope]
    return int(rng.integers(low, high, endpoint=True))


def render(output):
    shape = tuple(PLAN["image_height_width"])
    samples = PLAN["samples_per_pixel_axis"]
    grid = sensor_grid(shape, samples)
    controls = ("target", "decoy")
    n = PLAN["scene_count"] * np.prod([len(PLAN[key]) for key in (
        "offsets_px", "roll_degrees", "chroma_optics", "footprints_px", "lwir_divisors")]) * len(controls)
    visible = np.empty((n, *shape, 4), dtype=np.uint16)
    covered = np.empty_like(visible)
    rng = np.random.default_rng(PLAN["scene_seed"])
    truth, frames = [], []
    for scene in range(PLAN["scene_count"]):
        center = rng.integers((10, 8), (20, 17)) + .5
        shift_signs = rng.choice((-1, 1), size=2)
        roll_sign = int(rng.choice((-1, 1)))
        noise = PLAN["noise_code_bound"]
        background = PLAN["background_code"] + rng.integers(-noise, noise, endpoint=True, size=(*shape, 4), dtype=np.int32)
        rgb, lwir = (draw(rng, name) for name in ("rgb_code_contrast", "lwir_code_contrast"))
        strength, weak = (draw(rng, name) for name in ("target_marker_amplitude", "weak_marker_amplitude"))
        assignment = PLAN["assignment"]
        decoy_type = assignment[scene % len(assignment)]
        wrong = "stripe" if (scene // len(assignment)) % 2 else "inverse"
        decoy_marker = {"marker_free": ("blank", 0), "copied": ("checker", strength),
                        "weak": ("checker", weak), "wrong_pattern": (wrong, strength)}[decoy_type]
        for offset, pose, footprint, control in product(PLAN["offsets_px"], PLAN["roll_degrees"], PLAN["footprints_px"], controls):
            dx, dy = PLAN["offsets_px"][offset] * shift_signs
            roll = PLAN["roll_degrees"][pose] * roll_sign
            x, y = center + (dx, dy)
            present = control == "target"
            object_x = x if present else x + PLAN["decoy_shift_px"]
            marker, amplitude = ("checker", strength) if present else decoy_marker
            projected_luma, projected_color = project(grid, (object_x, y), roll, footprint, marker)
            luma = integrate(projected_luma, shape, samples, PLAN["luma_sigma_px"])
            for blur, optics in PLAN["chroma_optics"].items():
                chroma = integrate(projected_color, shape, samples, optics["sigma_px"])
                rgb_visible, rgb_covered = digitize(background, luma, chroma, rgb, amplitude, optics["mix"])
                for divisor in PLAN["lwir_divisors"]:
                    index = len(truth)
                    thermal = background[..., 3] + np.rint(luma * (lwir / divisor)).astype(np.int32)
                    visible[index, ..., :3], covered[index, ..., :3] = rgb_visible, rgb_covered
                    visible[index, ..., 3] = covered[index, ..., 3] = thermal
                    truth.append((index, f"transfer-{scene:02d}", footprint, divisor, control, decoy_type, offset,
                                  pose, blur, dx, dy, roll, x if present else "", y if present else "", object_x,
                                  y, rgb, lwir, marker, amplitude, optics["sigma_px"], optics["mix"]))
                    frames.append((index, "holdout", *METADATA.values()))
    if len(truth) != n:
        raise ValueError("renderer did not complete the declared population")
    for name, codes in (("visible", visible), ("covered", covered)):
        directory = output / name
        directory.mkdir()
        np.save(directory / "codes.npy", codes, allow_pickle=False)
        np.save(directory / "masks.npy", np.ones(codes.shape, dtype=np.uint8), allow_pickle=False)
        write_rows(directory / "frames.csv", model.OBS, frames)
    write_rows(output / "reference.csv", REFERENCE, truth)


def run(output, lock, prior):
    expected = settings(prior)
    if json.loads(lock.read_text()) != expected:
        raise ValueError("transfer lock differs from the current method or design")
    output.mkdir()
    render(output)
    original, covered = (output / f"{name}_frozen.csv" for name in ("visible", "covered"))
    frozen_decisions(output / "visible", original)
    frozen_decisions(output / "covered", covered)
    if original.read_bytes() != covered.read_bytes():
        raise ValueError("covered control changed frozen A01 evidence")
    decide(output / "visible", output / "covered", original, output / "paired_decisions.csv")
    (output / "transfer_lock.json").write_bytes(lock.read_bytes())
    manifest = {"lock_sha256": sha256(lock),
                "files": {str(p.relative_to(output)): sha256(p) for p in sorted(output.rglob("*")) if p.is_file()}}
    (output / "run_manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("freeze", "run"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--prior", required=True, type=Path)
    parser.add_argument("--lock", type=Path)
    opts = parser.parse_args()
    if opts.mode == "freeze":
        freeze(opts.output, opts.prior)
    elif opts.lock is not None:
        run(opts.output, opts.lock, opts.prior)
    else:
        parser.error("run requires a transfer lock")
