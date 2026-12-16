"""Drive the frozen M09, B01/B02, A01 and T54 entries with bounded controls."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import subprocess
import sys

import numpy as np

import observation as o
from verify import REGIMES

M09 = o.RESEARCH / "m09"
PREFLIGHT = o.RESEARCH / "m10/preflight"
M10 = o.RESEARCH / "m10/experiment"
T54 = o.RESEARCH / "m10/forecast-consumer"
ISSUE_FIELDS = ("case", "realization", "split", "R_code", "G_code", "B_code", "lwir_code")


def csv_rows(path):
    with path.open() as file:
        return list(csv.DictReader(file))


def write_csv(path, fields, rows):
    with path.open("w", newline="") as file:
        writer = csv.DictWriter(file, fieldnames=fields, lineterminator="\n")
        writer.writeheader()
        writer.writerows(rows)


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def run(script, *args):
    subprocess.run([sys.executable, "-B", str(script), *(str(arg) for arg in args)], check=True)


def write_observations(output):
    raster = output / "raster"
    scorer = output / "scorer"
    raster.mkdir()
    scorer.mkdir()
    rng = np.random.default_rng(o.FIX["seed"])
    codes, masks, frames, issue_inputs, contexts = [], [], [], [], []
    camera, _ = o.geometry()
    # Independent center and integer-ray support defined in the fixed scene protocol.
    row, col = np.indices((25, 33))
    support = (row >= 9) & (row <= 15) & (col >= 12) & (col <= 20)
    occluder = (row >= 8) & (row <= 16) & (col >= 12) & (col <= 16)
    for idx, (name, solid, burden) in enumerate(REGIMES):
        frame = o.render(solid, burden, rng)
        adapted = frame["codes"].copy()
        thermal_top = 2**o.LWIR["code_bits"] - 1
        adapted[..., 3] = o.quantize(adapted[..., 3], 0, thermal_top, 12)
        codes.append(adapted)
        masks.append(np.where((adapted == 0) | (adapted == 4095), 2, 1).astype(np.uint8))
        frames.append(dict(id=idx, split="holdout", rgb_ms=1995, lwir_ms=1995,
                           registration_valid=1, range_m=10, material_qualified=0))

        # Render an observation at the authored issue clock, without supplying an
        # otherwise unqualified detector code or looking at the candidate pixels.
        issue = o.render(solid, burden, rng)
        np.save(scorer / f"{idx}-issue.npy", issue["codes"], allow_pickle=False)
        np.save(scorer / f"{idx}-candidate.npy", frame["codes"], allow_pickle=False)
        np.savez_compressed(scorer / f"{idx}-geometry.npz", first=frame["first"],
                            path_m=frame["length"], target_truth=support,
                            visible_truth=support & ~occluder if solid else support)
        issue_inputs.append(dict(zip(ISSUE_FIELDS, ("domain_unknown", str(idx), "holdout", "", "", "", ""))))
        contexts.append({
            "id": idx, "regime": name, "clock": "t87-authored", "reset": f"t87-{idx}",
            "sample_time_ns": {"issue_RGB": 990_000_000, "issue_LWIR": 990_000_000,
                               "candidate_RGB": 3_000_000_000, "candidate_LWIR": 3_000_000_000},
            "software_available_ns": {"issue_pair": 995_000_000, "candidate_pair": 3_003_000_000},
            "nominal_forecast_cutoff_ns": 1_000_000_000, "forecast_horizon_ns": 2_000_000_000,
            "decision_ns": 3_005_000_000, "forecast_valid": False,
            "forecast_fallback_reason": "missing_supported_m09_transfer_and_t08_receipt",
            "grid_focal_px": camera.fx, "modalities": list(o.CHANNELS),
            "world_center_m": [0, 0, 10], "center_px": [16, 12],
            "model_config_sha256": digest(o.HERE / "parameters.json"),
            "issue_codes_sha256": digest(scorer / f"{idx}-issue.npy"),
            "candidate_codes_sha256": digest(scorer / f"{idx}-candidate.npy"),
            "scorer_geometry_sha256": digest(scorer / f"{idx}-geometry.npz"),
        })
    # Reuse the clear observation as a timing-only negative control.
    codes.append(codes[0])
    masks.append(masks[0])
    frames.append(dict(frames[0], id="4", rgb_ms=1979, lwir_ms=1979))
    contexts.append(dict(contexts[0], id=4, regime="clear_stale_control",
                         decision_ns=3_021_000_000))
    write_csv(raster / "frames.csv", tuple(frames[0]), frames)
    np.save(raster / "codes.npy", codes, allow_pickle=False)
    np.save(raster / "masks.npy", masks, allow_pickle=False)
    return issue_inputs, contexts


def m09_smoke(output, inputs):
    frozen, = csv_rows(T54 / "fixtures/m08-issues.csv")
    # The CLI dispatches holdout rows only. Change the join-only split for the
    # existing matched positive control; keep all original code bytes/values.
    positive = dict(frozen, split="holdout")
    issue_path = output / "issue.csv"
    write_csv(issue_path, ISSUE_FIELDS, [*inputs, positive])
    checkpoints = output / "checkpoint"
    checkpoints.mkdir()
    source = M09 / "checkpoints/physics-768-901.json"
    (checkpoints / source.name).write_bytes(source.read_bytes())
    scores = output / "m09.csv"
    run(M09 / "infer.py", issue_path, checkpoints, scores)
    rows = csv_rows(scores)
    blocked = [row for row in rows if row["case"] == "domain_unknown"]
    control = [row for row in rows if row["case"] == "matched"]
    assert len(blocked) == 4 and all(row["status"] == "abstain" and row["flags"] == "domain_unknown"
                                      and not row["location"] for row in blocked)
    assert len(control) == 3 and all(row["status"] == "issued" for row in control)
    return {"checkpoint_sha256": digest(source), "t87": blocked,
            "positive_control": [{"mode": row["mode"], "status": row["status"]}
                                 for row in control]}


def m10_smoke(output, contexts):
    candidates_file = output / "frontends.csv"
    run(PREFLIGHT / "baseline.py", output / "raster", candidates_file)
    candidates = [row for row in csv_rows(candidates_file) if row["arm"] in ("B01", "B02")]
    assert len(candidates) == 10
    stage = output / "stage"
    stage.mkdir()
    for name in ("frames.csv", "masks.npy"):
        (stage / name).write_bytes((output / "raster" / name).read_bytes())
    write_csv(stage / "candidates.csv", tuple(candidates[0]), candidates)
    decisions = output / "m10.csv"
    run(M10 / "isolate.py", stage, M10 / "evidence/deployment.json", decisions, "--issue",
        "--deny-read", output / "scorer/0-geometry.npz")
    baseline = [row for row in csv_rows(decisions) if row["arm"] == "A01"]
    assert len(baseline) == 5 and baseline[-1]["status"] == "abstain"
    for context, row in zip(contexts, baseline, strict=True):
        assert row["id"] == str(context["id"])
        path = output / f"a01-{row['id']}.csv"
        modified = output / f"veto-{row['id']}.csv"
        audit = output / f"veto-{row['id']}.json"
        write_csv(path, tuple(row), [row])
        run(T54 / "consume.py", path, modified, audit, "--enable-test-gate")
        assert modified.read_bytes() == path.read_bytes()
        verdict = json.loads(audit.read_text())
        assert verdict["action"] == "passed_through" and verdict["reason"] == "missing_forecast"
        context["t54"] = verdict
        context["a01_sha256"] = digest(path)
    return {"deployment_sha256": digest(M10 / "evidence/deployment.json"),
            "candidates": candidates, "baseline_a01": baseline,
            "landlock_scorer_read_denied": True}


def main(output):
    output.mkdir()
    issues, contexts = write_observations(output)
    evidence = {"schema": "ore-ms.t87.smoke.v1", "claim": "software contract exercise only",
                "m09": m09_smoke(output, issues), "m10": m10_smoke(output, contexts),
                "contexts": contexts}
    (output / "smoke.json").write_text(json.dumps(evidence, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    main(parser.parse_args().output)
