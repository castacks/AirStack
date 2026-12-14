"""Independent CPU audit of the five-step T75B fixture, using its saved witnesses."""
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
import torch


def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def load(path):
    return torch.load(path, map_location="cpu", mmap=True, weights_only=True)


def witness(state, row):
    # Reconstruct Parseval weights and wave numbers independently of the solver.
    k = np.fft.fftfreq(256, 1/256)
    x = np.arange(129)
    k2 = k[:, None, None]**2 + k[None, :, None]**2 + x**2
    weight = np.where((x == 0) | (x == 128), 1., 2.) / 256**6
    u = state["u_hat"].numpy()
    q = state["theta_hat"][0].numpy()
    assert all(np.isfinite(v).all() for v in (u, q, state["ou_hat"].numpy()))
    assert u.dtype == q.dtype == np.complex128
    power = (abs(u)**2).sum(axis=0)*weight
    scalar = abs(q)**2*weight
    fields = dict(K=.5*power.sum(), eps=.0024*(power*k2).sum(),
                  scalar_variance=scalar.sum(), scalar_diffusion=.0024*(scalar*k2).sum(),
                  scalar_production=-(weight*(u[2]*q.conj()).real).sum(),
                  eps_inj=state["last_eps_inj"])
    assert state["t"] == row["t"] and state["step"] == row["step"]
    for name, value in fields.items():
        np.testing.assert_allclose(value, row[name], rtol=1e-12, atol=1e-15)
    div = u[0]*x + u[1]*k[None, :, None] + u[2]*k[:, None, None]
    fields["divergence"] = np.linalg.norm(div)/np.linalg.norm(u)
    assert fields["divergence"] <= 1e-12
    indices = np.floor(np.sqrt(k2)+.5).astype(int).ravel()
    for key, spectrum in (("energy", power), ("scalar_energy", scalar)):
        expected = np.bincount(indices, weights=.5*spectrum.ravel())[1:129]
        np.testing.assert_allclose(expected, row[key], rtol=1e-12, atol=1e-30)
    return {name: float(value) for name, value in fields.items()}


def audit(work):
    ref = work/"reference"
    files = sorted(ref.iterdir())
    assert len(files) == 12
    for f in files:
        assert digest(f) == digest(work/"restart"/f.name)
    assert sorted(p.name for p in (work/"restart").glob("*.pt")) == sorted(
        p.name for p in ref.glob("*.pt"))
    rows = [json.loads(p.read_text()) for p in sorted(ref.glob("step*.json"))]
    d = [r["diagnostic"] for r in rows]
    assert [r["step"] for r in d] == [1, 2, 3, 4, 5]
    schedule = load(ref/"checkpoint0002.pt")["schedule"]
    events = []
    previous = 0.
    for r, record in zip(d, rows):
        assert r["previous_t"] == previous < r["t"] == previous+r["dt"]
        eta = 85*(.0024**3/r["eps"])**.25
        assert r["k_max_eta"] == r["k_max_eta_B"] == eta
        assert r["divergence"] <= 1e-12 and eta >= 1.5
        assert all(np.isfinite(v).all() for v in r.values())
        i = len(events)
        target = schedule["start"] + i*schedule["cadence"]
        event = record["opportunity"]
        assert bool(event) == (previous < target <= r["t"]+1e-9)
        if event:
            assert event["accepted"] and event["target_index"] == i and event["target"] == target
            path = ref/f"frame{i:04d}.pt"
            assert digest(path) == event["sha256"]
            f, old = load(path), load(work/f"legacy{i}.pt")
            assert set(f) == {"frame", "theta", "t"} and f["frame"] == old["frame"] == i
            assert f["t"] == old["t"] == r["t"]
            assert f["theta"].shape == (256,)*3 and f["theta"].dtype == torch.float32
            assert torch.equal(f["theta"].view(torch.int32), old["theta"].view(torch.int32))
            events.append([r["step"], target, r["t"]])
        previous = r["t"]
    assert len(events) == 3
    result = dict(events=events, files_equal=len(files), cells_equal=3*256**3,
                  min_resolution=min(r["k_max_eta"] for r in d),
                  max_divergence=max(r["divergence"] for r in d))
    for i in (2, 5):
        path = ref/f"checkpoint{i:04d}.pt"
        assert digest(path) == path.with_suffix(".sha256").read_text().strip()
        result[f"witness{i}"] = witness(load(path), d[i-1])
    t = [r["t"] for r in d]
    for key, source, sink, scale in (("K", "eps_inj", "eps", 1),
                                    ("scalar_variance", "scalar_production", "scalar_diffusion", .5)):
        change = scale*(d[-1][key]-d[0][key])
        a, b = [float(np.trapezoid([r[k] for r in d], t)) for k in (source, sink)]
        relative = abs(change-a+b)/(abs(a)+abs(b))
        result[key] = dict(change=change, source=a, sink=b, relative_error=relative)
    # T69 tail calculation on the short fixture mean for diagnostic purposes only.
    k = np.arange(1, 129)
    energy = np.mean([r["energy"] for r in d], axis=0)
    eta = (.0024**3/np.mean([r["eps"] for r in d]))**.25
    dissipation = 2*.0024*k*k*energy
    fit = (k*eta >= .5) & (k <= 85) & (dissipation > 0)
    slope, intercept = np.polyfit(k[fit]*eta, np.log(dissipation[fit]), 1)
    resolved = np.trapezoid(dissipation[:85], k[:85])
    result["fixture_A2_percent"] = None
    if slope < 0:
        tail = -np.exp(intercept + slope*85*eta)/(slope*eta)
        result["fixture_A2_percent"] = float(100*resolved/(resolved+tail))
    result["fixture_A4_upticks"] = int((np.diff(energy[(k*eta >= .5) & (k <= 85)]) > 0).sum())
    return result


if __name__ == "__main__":
    if not __debug__:
        raise RuntimeError("Assertions required")
    print(json.dumps(audit(Path(sys.argv[1])), indent=2, allow_nan=False))
