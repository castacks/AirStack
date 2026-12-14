"""Validate lossless scalar-only serialization on archived T71 frames. CPU only."""
import argparse
import importlib.util
import json
from pathlib import Path
import tempfile

import numpy as np
import torch

HERE = Path(__file__).resolve().parent
SPEC = importlib.util.spec_from_file_location("t74", HERE.parent / "tide-t74/analyze.py")
T74 = importlib.util.module_from_spec(SPEC)
SPEC.loader.exec_module(T74)


def audit(run):
    assert T74.digest(run / "artifacts.sha256") == T74.INDEX_HASH
    assert T74.digest(run / "native.jsonl") == T74.LEDGER_HASH
    ledger = [json.loads(line) for line in (run / "native.jsonl").read_text().splitlines()]
    index = {name.removeprefix("./"): checksum for checksum, name in
             (line.split(maxsplit=1) for line in (run / "artifacts.sha256").read_text().splitlines())}
    reference, = [row for row in ledger if row["kind"] == "reference"]
    times = np.array([row["t"] for row in ledger if row["kind"] == "opportunity"])
    assert len(times) == 182 and np.all(np.diff(times) > 0)
    rng = np.random.default_rng(7202)
    rng.integers(256, size=(3, 2048))
    z, y, x = rng.integers(256, size=(256, 3)).T
    lines, full_sizes, scalar_sizes = [], [], []
    with tempfile.TemporaryDirectory() as directory:
        transfer = Path(directory) / "frame.pt"
        for i, time in enumerate(times):
            name = f"frames/frame{i:03d}.pt"
            source = run / name
            assert T74.digest(source) == index[name], name
            full = torch.load(source, mmap=True, weights_only=True, map_location="cpu")
            original = full["theta"]
            assert original.shape == (256, 256, 256) and original.dtype == torch.float32
            assert full["frame"] == i and full["t"] == time
            torch.save({"theta": original.contiguous().clone(), "frame": i, "t": float(time)}, transfer)
            restored = torch.load(transfer, mmap=True, weights_only=True, map_location="cpu")
            assert restored["t"] == time and restored["frame"] == i
            assert torch.equal(original.view(torch.int32), restored["theta"].view(torch.int32)), name
            full_sizes.append(source.stat().st_size)
            scalar_sizes.append(transfer.stat().st_size)
            lines.append(restored["theta"][z, y, :].numpy().astype(np.float64))
    lines = np.stack(lines)
    outcome = T74.analyze(times, lines, z, x)
    baseline_path = HERE.parent / "tide-t74/results.json"
    baseline = json.loads(baseline_path.read_text())
    assert outcome == baseline, "Recomputed T74 receipt differs"
    cal = (times >= 40) & (times < 45)
    low = z < 64
    point = lines[:, np.arange(len(z)), x]
    segment = lines[:, np.arange(len(z))[:, None], (x[:, None]+np.arange(16)) % 256].mean(axis=-1)
    turnover = reference["T_L"]
    assert turnover == reference["L_int"] / reference["u_rms"]
    checkpoint = 947_328_213
    frames = 1201
    frame_bound = 68_000_000
    assert max(scalar_sizes) <= frame_bound
    budget = frames * frame_bound + 7 * checkpoint + 8_000_000_000
    return {
        "qualified_scope": "archived T71 scalar tensor, timestamps, and full T74 receipt parity",
        "archive_index_sha256": T74.INDEX_HASH, "ledger_sha256": T74.LEDGER_HASH,
        "t74_receipt_sha256": T74.digest(baseline_path),
        "frames": len(times), "exact_receipt_match": True, "bit_exact_all_cells": True,
        "serialized_full_bytes": {"min": min(full_sizes), "max": max(full_sizes), "sum": sum(full_sizes)},
        "serialized_scalar_bytes": {"min": min(scalar_sizes), "max": max(scalar_sizes), "sum": sum(scalar_sizes)},
        "turnover_reference": {k: reference[k] for k in ("step", "t", "L_int", "u_rms", "T_L", "cadence")},
        "tau_in_turnovers": {k: [v/turnover for v in baseline["tau"][k]] for k in ("S", "ST")},
        "speed_periods_per_turnover": baseline["speed"] * turnover,
        "added_band_holdout_fraction": baseline["cohorts"]["holdout"]["band_energy"][1] /
                                       baseline["cohorts"]["holdout"]["total_energy"],
        "zero_shot": {"calibration_dc_offset": float(lines[cal][:, low].mean()),
                     "point_mean": float(point[cal][:, low].mean()),
                     "segment_mean": float(segment[cal][:, low].mean()),
                     "point_sd": float(point[cal][:, low].std()),
                     "model_power_by_mode": baseline["model_power"]},
        "budget": {"frames": frames, "frame_bound_bytes": frame_bound, "checkpoint_count": 7,
                   "checkpoint_bytes_each": checkpoint, "other_bytes": 8_000_000_000,
                   "planned_max_bytes": budget, "minimum_reserved_bytes": 100_000_000_000}
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    torch.set_num_threads(2)
    args.output.write_text(json.dumps(audit(args.run), indent=2, allow_nan=False) + "\n")
