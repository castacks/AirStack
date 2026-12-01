"""Run a fresh independent-renderer roster with one crop-only diagnostic change."""

import argparse
import json
from pathlib import Path
import sys
from unittest.mock import patch

from crop import axes, sample, score

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "render-transfer"))
import run_transfer as parent
from experiment import PLAN as CUE_RULE, cue, frozen_decisions, model, observations, sha256, table, unique, write_rows

PLAN = json.loads((HERE / "plan.json").read_text())
ARMS = ("C0", "C1", "C2", "C3")
DECISIONS = ("id", "arm", "status", "base_status", "cue_status", "cue_reason", "strength_codes", "agreement",
             "proposal_x", "proposal_y", "support", "raw_score", "bin", "original_a01_p", "base_reason", "base_route")


def settings(prior, transfer):
    previous = json.loads(transfer.read_text())
    if previous != parent.settings(prior):
        raise ValueError("T04 lock no longer matches the frozen renderer or method")
    if PLAN["scene_seed"] == parent.PLAN["scene_seed"] or PLAN["scene_seed"] in (
            CUE_RULE["development"]["seed"], CUE_RULE["holdout"]["seed"]):
        raise ValueError("T05 requires a new scene seed")
    names = ("DESIGN.md", "plan.json", "crop.py", "run_t05.py", "assess_t05.py")
    return {"code": {name: sha256(HERE / name) for name in names}, "t04_lock_sha256": sha256(transfer),
            "original_method": previous["original_method"], "t04_code": previous["code"],
            "scene_configuration": parent.PLAN | {"scene_seed": PLAN["scene_seed"]},
            "prior_renderer_evidence": sha256(HERE.parent / "render-transfer/EVIDENCE_SHA256SUMS.txt")}


def freeze(destination, prior, transfer):
    with destination.open("x") as file:
        json.dump(settings(prior, transfer), file, indent=2, sort_keys=True)
        file.write("\n")


def decide(visible, covered, original, decisions_path, traces_path):
    color, color_mask = observations(visible)
    neutral, neutral_mask = observations(covered)
    baseline = unique((row for row in table(original) if row["arm"] == "A01"), lambda row: int(row["id"]))
    if not (color.shape == neutral.shape == color_mask.shape == neutral_mask.shape
            and set(baseline) == set(range(len(color)))):
        raise ValueError("unpaired observations or frozen proposals")
    decisions, traces = [], []
    for index, raw in baseline.items():
        position = raw["proposal_x"], raw["proposal_y"]
        bin_id = min(int(float(raw["raw_score"]) * model.P["bins"]), model.P["bins"] - 1) if position[0] else ""
        invariant = (*position, raw["support"], raw["raw_score"], bin_id, raw["probability"], raw["reason"], raw["route"])
        decisions.append((index, "C0", raw["status"], raw["status"], "unused", "frozen_control", None, None, *invariant))
        for arm, image, mask in (("C1", color, color_mask), ("C2", color, color_mask), ("C3", neutral, neutral_mask)):
            xy = axes(position, arm != "C1", PLAN["sample_offsets_px"])
            rgb, valid = image[index, ..., :3], mask[index, ..., :3]
            values, reason = sample(rgb, valid, *xy)
            reading = score(values, reason, CUE_RULE)
            if arm == "C1" and reading != cue(rgb, valid, *position):
                raise ValueError(f"locked integer decoder parity failed for frame {index}")
            status = "abstain" if reading[0] == "mismatch" else raw["status"]
            decisions.append((index, arm, status, raw["status"], *reading, *invariant))
            traces.append((index, arm, *(json.dumps(value, separators=(",", ":")) for value in xy),
                           json.dumps(values.ravel().tolist(), separators=(",", ":")) if values is not None else "",
                           *reading, status))
    write_rows(decisions_path, DECISIONS, decisions)
    write_rows(traces_path, ("id", "arm", "sample_x_px", "sample_y_px", "chroma_samples_row_major", "cue_status",
                             "cue_reason", "strength_codes", "agreement", "status"), traces)


def run(output, lock, prior, transfer):
    setup = settings(prior, transfer)
    if json.loads(lock.read_text()) != setup:
        raise ValueError("T05 execution differs from the prospective lock")
    output.mkdir()
    # The independent T04 implementation is reused verbatim. Only the new scene seed is configured.
    with patch.object(parent, "PLAN", setup["scene_configuration"]):
        parent.render(output)
    original, covered = (output / f"{name}_frozen.csv" for name in ("visible", "covered"))
    frozen_decisions(output / "visible", original)
    frozen_decisions(output / "covered", covered)
    if sha256(original) != sha256(covered):
        raise ValueError("covered control changed the frozen decisions")
    decide(output / "visible", output / "covered", original, output / "paired_decisions.csv", output / "sampling_trace.csv")
    sealed = output / "t05_lock.json"
    sealed.write_bytes(lock.read_bytes())
    manifest = {"lock_sha256": sha256(sealed), "files": {str(p.relative_to(output)): sha256(p)
                                                      for p in sorted(output.rglob("*")) if p.is_file()}}
    (output / "run_manifest.json").write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mode", choices=("freeze", "run"))
    parser.add_argument("output", type=Path)
    parser.add_argument("--prior", required=True, type=Path)
    parser.add_argument("--transfer", required=True, type=Path)
    parser.add_argument("--lock", type=Path)
    opts = parser.parse_args()
    if opts.mode == "freeze":
        freeze(opts.output, opts.prior, opts.transfer)
    elif opts.lock is not None:
        run(opts.output, opts.lock, opts.prior, opts.transfer)
    else:
        parser.error("run requires a T05 lock")
