"""Generate paired T32 synthetic truth and run issue-only frozen M08 inference."""
import json
import sys
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path
from random import Random

import numpy as np

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
sys.path.insert(0, str(RESEARCH / "m08"))
from contract import FEATURES, FORECASTS, LABELS, output, rows
from dynamics import CONFIG, HORIZONS, LENGTH, MODEL, basis, burden, logistic, targets, transition
from environment import Field
from forward import AnalogNoise, CASES, code_observation, context
from predict import forecast

N = 4096
BASE = 460320000
SEED = 260032
DETECTOR_SEED = 460330000
METHODS = ("joint", "climatology")
ARMS = ("matched", "misspecified")


def digest(path):
    with path.open("rb") as stream:
        result = sha256()
        for block in iter(lambda: stream.read(1024**2), b""):
            result.update(block)
        return result.hexdigest()


def dump(path, payload):
    with path.open("x") as stream:
        json.dump(payload, stream, indent=2, allow_nan=False)
        stream.write("\n")


def verify_sources():
    for line in (HERE / "FROZEN_SHA256SUMS.txt").read_text().splitlines():
        expected, file = line.split(maxsplit=1)
        if digest(RESEARCH / file) != expected:
            raise ValueError(f"production source differs: {file}")


def rosters():
    return [range(BASE + arm * N, BASE + (arm + 1) * N) for arm in range(len(ARMS))]


def project(states, h):
    original = np.array(basis(h, LENGTH))
    z = (np.arange(CONFIG["segments"]) + 0.5) * LENGTH / CONFIG["segments"]
    short = Field(CONFIG["period_m"] / 2, tuple(CONFIG["weights"]))
    shorter = np.array([short.basis(x, h, CONFIG["velocity_m_s"]) for x in z])
    theta = np.pi * z / (2 * LENGTH)
    varying = np.column_stack((np.cos(theta)[:, None] * original, np.sin(theta)[:, None] * shorter))
    baseline = np.column_stack((original, np.zeros_like(original)))
    paths = []
    for matrix in (baseline, varying):
        if not np.allclose(np.sum(matrix**2, axis=1), 1, atol=1e-12, rtol=0):
            raise ValueError("nonunit pointwise latent variance")
        latent = states @ matrix.T
        bounded = np.fromiter((logistic(x) for x in latent.flat), dtype=float, count=latent.size)
        paths.append(bounded.reshape(latent.shape).mean(axis=1))
    discrepancy = max(abs(p - burden(state[:MODEL.size], h))
                      for p, state in zip(paths[0][:16], states[:16], strict=True))
    if discrepancy > 1e-12:
        raise ValueError("matched projection failed parity")
    diagnostic = {
        "horizon_s": h, "matched_scalar_max_abs_error": discrepancy,
        "matched_early_late_2_5m_correlation": [float(baseline[i] @ baseline[j]) for i, j in ((0, 4), (11, 15))],
        "misspecified_early_late_2_5m_correlation": [float(varying[i] @ varying[j]) for i, j in ((0, 4), (11, 15))],
    }
    return paths, diagnostic


def trajectories(issue_only=False):
    rng = np.random.Generator(np.random.PCG64(SEED))
    coefficients = rng.standard_normal((N, 2 * MODEL.size)) * CONFIG["sigma"]
    yield project(coefficients, 0)
    if issue_only:
        return
    for before, h in zip(HORIZONS[:-1], HORIZONS[1:], strict=True):
        decay, scale = transition(h - before, CONFIG["tau_s"], CONFIG["sigma"])
        coefficients = decay * coefficients + scale * rng.standard_normal(coefficients.shape)
        yield project(coefficients, h)


def generate_issues(folder):
    folder.mkdir(exist_ok=False, parents=True)
    paths, _ = next(trajectories(issue_only=True))
    spec = CASES["matched"]
    nuisance = context(spec)
    if nuisance[1] != LENGTH:
        raise ValueError("forward and forecast path lengths differ")
    with (folder / "issues.csv").open("x", newline="") as stream:
        writer = output(stream, FEATURES)
        for roster, initial in zip(rosters(), paths, strict=True):
            for index, (ident, value) in enumerate(zip(roster, initial, strict=True)):
                seed = DETECTOR_SEED + 2 * index
                codes = code_observation(spec, nuisance, float(value), AnalogNoise(seed), Random(seed + 1))
                writer.writerow(("matched", ident, "holdout", *codes))


def infer(source, destination):
    # This stage reads only the native issue table. No generator or truth call is made.
    with destination.open("x", newline="") as stream:
        writer = output(stream, FORECASTS)
        for feature in rows(source, FEATURES):
            key = feature["case"], feature["realization"], feature["split"]
            for method in METHODS:
                for prediction in forecast(feature, method):
                    writer.writerow((*key, method, *prediction))


def lock(folder):
    return {"protocol_sha256": digest(HERE / "PROTOCOL.md"), "generator_sha256": digest(Path(__file__)),
            **{file: digest(folder / file) for file in ("issues.csv", "forecasts.csv")}}


def verify_lock(folder):
    if json.loads((folder / "forecast-lock.json").read_text()) != lock(folder):
        raise ValueError("sealed issue or forecast bytes differ")


def generate_truth(folder):
    verify_lock(folder)
    diagnostics = []
    with (folder / "truth.csv").open("x", newline="") as stream:
        writer = output(stream, LABELS)
        for h, (paths, checks) in zip(HORIZONS, trajectories(), strict=True):
            diagnostics.append(checks)
            for roster, labels in zip(rosters(), paths, strict=True):
                for ident, value in zip(roster, labels, strict=True):
                    writer.writerow(("matched", ident, "holdout", h, *targets(float(value))))
    dump(folder / "generator-checks.json", diagnostics)


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("stage", choices=("issues", "infer", "truth", "replay"))
    parser.add_argument("folder", type=Path)
    args = parser.parse_args()
    verify_sources()
    folder = args.folder
    if args.stage == "issues":
        generate_issues(folder)
    elif args.stage == "infer":
        infer(folder / "issues.csv", folder / "forecasts.csv")
        dump(folder / "forecast-lock.json", lock(folder))
    elif args.stage == "truth":
        generate_truth(folder)
    else:
        verify_lock(folder)
        infer(folder / "issues.csv", folder / "forecasts-replay.csv")
        if digest(folder / "forecasts-replay.csv") != digest(folder / "forecasts.csv"):
            raise ValueError("issue-only replay changed")
