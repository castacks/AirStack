"""Controlled RGB cue fixture and observation-only diagnostic filter."""

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))
from audit import sha256, table, unique
from run import METADATA, M10, PLAN as PARENT, REFERENCE, frozen_decisions, inclusive_draw, model

PLAN = json.loads((HERE / "plan.json").read_text())
ARMS = ("C0", "C1", "C2")
FROZEN_INPUTS = ("preflight/baseline.py", "preflight/config.json", "preflight/evidence/calibration.json",
                 "experiment/model.py", "experiment/protocol.json", "experiment/evidence/deployment.json")


def cue(rgb, valid, x, y):
    if x == "" or y == "":
        return "unavailable", "no_proposal", None, None
    left, top = round(float(x) - .5) - 1, round(float(y) - .5) - 1
    if left < 0 or top < 0 or left + 4 > rgb.shape[1] or top + 4 > rgb.shape[0]:
        return "unavailable", "out_of_raster", None, None
    region = np.s_[top:top + 4, left:left + 4]
    if not np.all(valid[region] == 1):
        return "unavailable", "invalid_pixels", None, None
    patch = rgb[region].astype(np.int32)
    chroma = patch[..., 0] - patch[..., 2]
    means = chroma.reshape(2, 2, 2, 2).mean(axis=(1, 3)).ravel()
    strength = float(np.abs(means).mean())
    if strength < PLAN["minimum_chroma_codes"]:
        return "unavailable", "weak_chroma", strength, None
    agreement = float(means @ PLAN["cue_signs"] / (4 * strength))
    decision = "match" if agreement >= PLAN["minimum_template_agreement"] else "mismatch"
    return decision, "measured", strength, agreement


def chroma_layer(shape, x, y, signs, amplitude):
    image = np.zeros(shape, dtype=np.float64)
    left, top = int(x) - 1, int(y) - 1
    image[top:top + 4, left:left + 4] = np.repeat(np.repeat(np.reshape(signs, (2, 2)), 2, axis=0), 2, axis=1)
    padded = np.pad(image, 1)
    center, up, down, left, right = PLAN["camera_chroma_blur"]
    filtered = (center * image + up * padded[:-2, 1:-1] + down * padded[2:, 1:-1]
                + left * padded[1:-1, :-2] + right * padded[1:-1, 2:])
    return np.rint(filtered * amplitude).astype(np.int32)


def fixture(output, split):
    spec = PLAN[split]
    rng = np.random.default_rng(spec["seed"])
    raster = tuple(PARENT["geometry_px"])
    rr, cc = np.indices(raster)
    shape = (*raster, 4)
    n = spec["scenes"] * len(PLAN["footprints_px"]) * len(PLAN["lwir_divisors"]) * len(PARENT["controls"])
    visible, occluded = (np.empty((n, *shape), dtype=np.uint16) for _ in range(2))
    frames, references = [], []
    signs = PLAN["cue_signs"]
    for scene in range(spec["scenes"]):
        x, y = rng.integers((10, 8), (20, 17)) + .5
        rgb = int(inclusive_draw(rng, "rgb_contrast_codes_inclusive"))
        lwir = int(inclusive_draw(rng, "lwir_contrast_codes_inclusive"))
        jitter = PARENT["background_code"] + inclusive_draw(rng, "jitter_codes_inclusive", size=shape)
        weak = scene % 16 == PLAN["weak_scene_remainder_mod16"]
        low, high = PLAN[f"{'weak' if weak else 'strong'}_marker_amplitude_codes"]
        amplitude = int(rng.integers(low, high, endpoint=True))
        copied = scene % 8 == PLAN["copied_decoy_remainder_mod8"]
        decoy_signs = signs if copied else ([-s for s in signs] if scene % 2 else [1, -1, 1, -1])
        for width in PLAN["footprints_px"]:
            for divisor in PLAN["lwir_divisors"]:
                for control in PARENT["controls"]:
                    target = control == "target"
                    rendered_x = x if target else x + PARENT["decoy_horizontal_shift_px"]
                    footprint = (abs(cc - rendered_x) < width / 2) & (abs(rr - y) < width / 2)
                    index = len(frames)
                    frame = jitter.copy()
                    frame[..., :3] += footprint[..., None] * rgb
                    transmitted = round(lwir / divisor)
                    frame[..., 3] += footprint * transmitted
                    occluded[index] = frame
                    layer = chroma_layer(raster, rendered_x, y, signs if target else decoy_signs, amplitude)
                    frame[..., 0] += layer
                    frame[..., 2] -= layer
                    if not np.all((frame > 0) & (frame < 4095)):
                        raise ValueError("marker exceeds the admitted detector range")
                    visible[index] = frame
                    frames.append((index, split, *METADATA.values()))
                    marker = "target_pattern" if target or copied else "wrong_pattern"
                    references.append((index, f"{split}-{scene:02d}", width, divisor, control,
                                       x if target else "", y if target else "", rendered_x, y, rgb, lwir, transmitted,
                                       marker, int(weak), int(copied and not target), amplitude))
    for name, codes in (("visible", visible), ("occluded", occluded)):
        folder = output / name
        folder.mkdir()
        np.save(folder / "codes.npy", codes, allow_pickle=False)
        np.save(folder / "masks.npy", np.ones(codes.shape, dtype=np.uint8), allow_pickle=False)
        write_rows(folder / "frames.csv", model.OBS, frames)
    write_rows(output / "reference.csv", (*REFERENCE, "marker", "weak_marker", "copied_decoy", "amplitude"), references)


def write_rows(path, fields, rows):
    with path.open("w", newline="") as file:
        writer = csv.writer(file, lineterminator="\n")
        writer.writerow(fields)
        writer.writerows(rows)


def observations(folder):
    return (np.load(folder / "codes.npy", mmap_mode="r", allow_pickle=False),
            np.load(folder / "masks.npy", mmap_mode="r", allow_pickle=False))


def decide(visible, occluded, frozen_path, output):
    """The inference boundary has no reference, split ledger or future input."""
    first, first_mask = observations(visible)
    second, second_mask = observations(occluded)
    frozen = unique((row for row in table(frozen_path) if row["arm"] == "A01"), lambda row: int(row["id"]))
    if first.shape != second.shape or first.shape != first_mask.shape or second.shape != second_mask.shape:
        raise ValueError("unpaired observation dimensions")
    if set(frozen) != set(range(len(first))):
        raise ValueError("incomplete frozen A01 roster")
    fields = ("id", "arm", "status", "base_status", "cue_status", "cue_reason", "strength_codes", "agreement",
              "proposal_x", "proposal_y", "support", "raw_score", "bin", "original_a01_p", "base_reason", "base_route")
    records = []
    for index, original in frozen.items():
        position = original["proposal_x"], original["proposal_y"]
        bin_id = min(int(float(original["raw_score"]) * model.P["bins"]), model.P["bins"] - 1) if position[0] else ""
        visible_cue = cue(first[index, ..., :3], first_mask[index, ..., :3], *position)
        occluded_cue = cue(second[index, ..., :3], second_mask[index, ..., :3], *position)
        for arm, reading in zip(ARMS, (("unused", "frozen_control", None, None), visible_cue, occluded_cue), strict=True):
            state = "abstain" if reading[0] == "mismatch" else original["status"]
            records.append((index, arm, state, original["status"], *reading, *position, original["support"],
                            original["raw_score"], bin_id, original["probability"], original["reason"], original["route"]))
    write_rows(output, fields, records)


def provenance():
    code = {name: sha256(HERE / name) for name in ("plan.json", "DESIGN.md", "experiment.py", "evaluate.py")}
    code.update({f"../{name}": sha256(HERE.parent / name) for name in ("run.py", "audit.py", "plan.json")})
    return {"code": code, "frozen": {name: sha256(M10 / name) for name in FROZEN_INPUTS},
            "numpy": np.__version__, "python": sys.version.split()[0]}


def run(output, split):
    output.mkdir()
    fixture(output, split)
    separate = output / "occluded_frozen.csv"
    original = output / "visible_frozen.csv"
    frozen_decisions(output / "visible", original)
    frozen_decisions(output / "occluded", separate)
    if original.read_bytes() != separate.read_bytes():
        raise ValueError("marker or cover changed frozen proposals or qualification")
    decide(output / "visible", output / "occluded", original, output / "paired_decisions.csv")
    files = {str(path.relative_to(output)): sha256(path) for path in sorted(output.rglob("*")) if path.is_file()}
    (output / "run_manifest.json").write_text(json.dumps({"split": split, "provenance": provenance(), "files": files},
                                                        indent=2, sort_keys=True) + "\n")


def develop(output):
    output.mkdir()
    run(output / "development", "development")
    records = table(output / "development/paired_decisions.csv")
    control = Counter((row["arm"], row["cue_status"]) for row in records)
    if not all(control["C1", state] for state in ("match", "mismatch", "unavailable")) or any(
            row["cue_status"] != "unavailable" for row in records if row["arm"] == "C2"):
        raise ValueError("development controls could not establish the predeclared cue behavior")
    lock = {"provenance": provenance(), "development_manifest": sha256(output / "development/run_manifest.json"),
            "development_controls": {f"{arm}/{state}": n for (arm, state), n in control.items()}}
    (output / "rule_lock.json").write_text(json.dumps(lock, indent=2, sort_keys=True) + "\n")


def holdout(output, lock_path):
    lock = json.loads(lock_path.read_text())
    development = lock_path.parent / "development"
    manifest = development / "run_manifest.json"
    if lock["provenance"] != provenance() or lock["development_manifest"] != sha256(manifest):
        raise ValueError("rule lock no longer matches the development result or implementation")
    for name, expected in json.loads(manifest.read_text())["files"].items():
        if sha256(development / name) != expected:
            raise ValueError(f"locked development input changed: {name}")
    run(output, "holdout")
    (output / "rule_lock.json").write_bytes(lock_path.read_bytes())


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("develop", "holdout"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--lock", type=Path)
    args = parser.parse_args()
    if args.mode == "develop":
        develop(args.output)
    elif args.lock is not None:
        holdout(args.output, args.lock)
    else:
        parser.error("holdout requires a development lock")
