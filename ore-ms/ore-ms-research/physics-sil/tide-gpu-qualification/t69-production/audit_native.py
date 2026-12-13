"""Verify native artifacts independently of the exporter implementation."""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys

import numpy as np
import torch

def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()

out = Path(sys.argv[1])
nu = json.loads((out / "config_snapshot.json").read_text())["solver"]["nu"]
start, end = map(float, sys.argv[2:])
events = [json.loads(line) for line in (out / "native.jsonl").read_text().splitlines()]
steps = [r for r in events if r["kind"] == "step"]
times = np.array([r["t"] for r in steps])
assert len(steps) > 0 and math.isclose(times[-1], end, abs_tol=1e-12)
before = 0.
for idx, step in enumerate(steps, 1):
    assert step["step"] == idx and step["previous_t"] == before
    assert step["t"] > before and 0 < step["dt"] <= .005 + 1e-12
    assert math.isclose(step["t"] - before, step["dt"], abs_tol=1e-12)
    assert all(math.isfinite(v) for v in step.values() if isinstance(v, (int, float)))
    assert step["divergence"] <= 2e-12
    before = step["t"]
ref, = [r for r in events if r["kind"] == "reference"]
refidx = np.searchsorted(times, start)
assert ref["step"] == refidx + 1 and ref["t"] == times[refidx]
k, E = map(np.array, (ref["k"], ref["E"]))
mask = (k > 0) & (E > 0)
k, E = k[mask], E[mask]
u = np.sqrt(2 / 3 * np.trapezoid(E, k))
L = np.pi / (2 * u**2) * np.trapezoid(E / k, k)
cadence = .05 * L / u
assert math.isclose(cadence, ref["cadence"], rel_tol=1e-14)
assert math.isclose(L, ref["L_int"], rel_tol=1e-14)
assert math.isclose(u, ref["u_rms"], rel_tol=1e-14)
cadence = ref["cadence"]
targets = []
while start + len(targets) * cadence <= end + 1e-9:
    targets.append(start + len(targets) * cadence)
opportunities = [r for r in events if r["kind"] == "opportunity"]
assert len(targets) == len(opportunities)
accepted = []
for idx, (op, target) in enumerate(zip(opportunities, targets, strict=True)):
    j = max(refidx, int(np.searchsorted(times, target - 1e-9)))
    assert op["target"] == target and op["step"] == j + 1 and op["opportunity"] == idx
    assert op["t"] == times[j] and op["previous_t"] == steps[j]["previous_t"]
    assert op["next_target"] == start + (idx + 1) * cadence
    kval = 85 * (nu**3 / steps[j]["eps"])**.25
    assert math.isclose(op["k_eta"], kval) and math.isclose(op["k_eta_b"], kval)
    assert op["accepted"] == (kval >= 1.5)
    if op["accepted"]:
        assert op["frame"] == len(accepted)
        accepted.append(op)
    else:
        assert op["frame"] is None
assert accepted
payloads = {r["file"]: r for r in events if r["kind"] == "payload"}
files = {str(p.relative_to(out)) for p in (out / "frames").glob("*.pt")}
assert files == {f"frames/frame{idx:03d}.pt" for idx in range(len(accepted))}
assert set(payloads) == files | {"terminal.pt"}
for path, receipt in payloads.items():
    p = out / path
    assert p.stat().st_size == receipt["bytes"] and digest(p) == receipt["sha256"]
for idx, op in enumerate(accepted):
    data = torch.load(out / f"frames/frame{idx:03d}.pt", map_location="cpu", weights_only=True)
    assert data["frame"] == idx and data["t"] == op["t"]
    assert data["k_max_eta"] == op["k_eta"]
    for key, shape in (("u", (3,256,256,256)), ("p", (256,256,256)), ("theta", (256,256,256))):
        assert data[key].dtype == torch.float32 and tuple(data[key].shape) == shape
        assert torch.isfinite(data[key]).all() and data[key].is_contiguous()
    del data
terminal = torch.load(out / "terminal.pt", map_location="cpu", weights_only=True)
assert terminal["u_hat"].shape == (3,256,256,129)
assert terminal["theta_hat"].shape == (1,256,256,129)
for field in ("u_hat", "theta_hat", "ou_hat"):
    assert terminal[field].dtype == torch.complex128 and torch.isfinite(terminal[field]).all()
assert terminal["last_diagnostic_step"] == terminal["step"] == len(steps)
assert terminal["t"] == times[-1] and terminal["next_target"] == start + len(targets)*cadence
assert terminal["seen"] == len(opportunities) and terminal["accepted"] == len(accepted)
assert terminal["rejected"] == len(opportunities) - len(accepted)
timeseries = list(csv.DictReader((out / "timeseries.csv").open()))
assert [int(r["step"]) for r in timeseries] == list(range(1, len(steps)+1))
# CSVLogger stores floats at limited textual precision.
assert np.allclose([float(r["t"]) for r in timeseries], times, rtol=1e-7, atol=1e-10)
print(json.dumps({"steps": len(steps), "t_end": times[-1], "reference": L/u,
                  "reference_time": ref["t"], "cadence": cadence, "candidates": len(targets),
                  "accepted": len(accepted), "rejected": len(targets)-len(accepted),
                  "terminal_sha256": payloads["terminal.pt"]["sha256"],
                  "ledger_sha256": digest(out/"native.jsonl"),
                  "max_divergence": max(r["divergence"] for r in steps)}, indent=2))
