"""Summarize retained T29 bytes and apply the bounded T30 covariance perturbation."""
import json
import sys
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "m08"))
from dynamics import CONFIG, HORIZONS, LENGTH, MODEL, basis, burden, logistic, targets, transition
from estimate import estimate
from predict import log_likelihood, weights
from environment import Field

CASE = {
    "case": "matched", "realization": "ray10-001", "split": "qualification",
    "R_code": "876", "G_code": "991", "B_code": "750", "lwir_code": "2062",
}
HORIZON = 6
DRAWS = 65536
SEED = 260030


def describe_t29(archive):
    frozen = json.loads((HERE.parent / "les-stochastic-discrepancy" / "results.json").read_text())
    with np.load(archive, allow_pickle=False) as data:
        original = data["concentration"]
        if sha256(original.tobytes()).hexdigest() != frozen["scalar_bytes_sha256"]:
            raise ValueError("T29 scalar hash differs from frozen results")
        x = data["x_m"]
        y = data["y_m"]
        z = float(data["z_m"])
        if (tuple(original.shape) != (16, 32, 33, 2) or x.tolist() != frozen["x_m_near_far"]
                or z != frozen["z_m"] or not np.isclose(y[18] - y[14], 0.00625, atol=1e-14, rtol=0)):
            raise ValueError("T29 sample coordinates differ from the locked geometry")
    selected = original.astype("float64").reshape(512, 33, 2)
    rows = []
    windows = (("all", slice(None)), ("first_half", slice(0, 256)), ("last_half", slice(256, None)))
    for station, along in enumerate(x):
        for label, window in windows:
            center = selected[window, 16, station]
            endpoints = selected[window, [14, 18], station]
            cov = np.cov(endpoints, rowvar=False, ddof=0)
            rows.append({
                "x_m": float(along), "window": label, "frames": len(center),
                "center_mean_header_units": float(center.mean()),
                "center_variance_header_units_squared": float(center.var()),
                "crosswind_endpoint_means_header_units": endpoints.mean(axis=0).tolist(),
                "crosswind_endpoint_variances_header_units_squared": cov.diagonal().tolist(),
                "crosswind_covariance_header_units_squared": float(cov[0, 1]),
                "crosswind_pearson": float(cov[0, 1] / np.sqrt(cov[0, 0] * cov[1, 1])),
            })
    return rows


def projection_matrices():
    midpoints = (np.arange(CONFIG["segments"]) + 0.5) * LENGTH / CONFIG["segments"]
    short = Field(CONFIG["period_m"] / 2, tuple(CONFIG["weights"]))
    angle = np.pi * midpoints / (2 * LENGTH)
    homogeneous = []
    varying = []
    for time in (0, HORIZON):
        original = np.array(basis(time, LENGTH))
        short_basis = np.array([short.basis(x, time, CONFIG["velocity_m_s"]) for x in midpoints])
        homogeneous.append(np.column_stack((original, np.zeros_like(original))))
        varying.append(np.column_stack((np.cos(angle)[:, None] * original,
                                        np.sin(angle)[:, None] * short_basis)))
    return homogeneous, varying


def summarize_marginal(values, mass):
    mean = float(mass @ values)
    sd = float(np.sqrt(mass @ (values - mean)**2))
    order = np.argsort(values, kind="stable")
    cdf = np.cumsum(mass[order])
    endpoints = values[order[np.searchsorted(cdf, CONFIG["interval"])]]
    return {"mean": mean, "sd": sd, "interval_95": endpoints.tolist()}


def condition(paths, logs):
    normalized, ess = weights(logs, paths[0])
    if ess < CONFIG["ess_min"]:
        raise ValueError("insufficient likelihood support for this sensitivity fixture")
    return np.asarray(normalized), ess


def endpoint_indicators(future):
    optical = np.asarray([targets(b)[1:] for b in future])
    return optical < [CONFIG["rgb_event_below"], CONFIG["lwir_event_below"]]


def summarize_arm(bases, paths, logs, decay):
    a, b = bases
    point_var = (a**2).sum(axis=1)
    if not np.allclose(point_var, 1, atol=1e-12, rtol=0) or not np.allclose(
            (b**2).sum(axis=1), 1, atol=1e-12, rtol=0):
        raise ValueError("covariance arm changed a pointwise marginal")
    a_bar, b_bar = (matrix.mean(axis=0) for matrix in bases)
    mass, ess = condition(paths, logs)
    events = endpoint_indicators(paths[1])
    return {
        "minimum_maximum_latent_point_variance": [float(point_var.min()), float(point_var.max())],
        "same_separation_latent_correlation_at_early_late_path_pairs":
            [float(a[i] @ a[j]) for i, j in ((0, 4), (11, 15))],
        "analytic_latent_path_mean_variance_issue_future": [float(a_bar @ a_bar), float(b_bar @ b_bar)],
        "analytic_latent_path_mean_issue_future_correlation":
            float(decay * (a_bar @ b_bar) / (np.linalg.norm(a_bar) * np.linalg.norm(b_bar))),
        "prior_burden_sd_issue_future": paths.std(axis=1).tolist(),
        "prior_burden_issue_future_correlation": float(np.corrcoef(paths)[0, 1]),
        "posterior_issue_ess": ess,
        "posterior_issue": summarize_marginal(paths[0], mass),
        "posterior_future": summarize_marginal(paths[1], mass),
        "posterior_future_rgb_lwir_attenuation_event_probability": (mass @ events).tolist(),
    }, events


def sensitivity():
    if HORIZON not in HORIZONS:
        raise ValueError("selected horizon is outside M08")
    decay, innovation_sd = transition(HORIZON, CONFIG["tau_s"], CONFIG["sigma"])
    bases = projection_matrices()
    rng = np.random.Generator(np.random.PCG64(SEED))
    initial = rng.standard_normal((DRAWS, 2 * MODEL.size)) * CONFIG["sigma"]
    future = decay * initial + innovation_sd * rng.standard_normal(initial.shape)
    maps = []
    for matrix_pair in bases:
        # Reuse the exact M05 bounded map rather than treating a path mean as Gaussian.
        paths = []
        for coefficients, matrix in zip((initial, future), matrix_pair, strict=True):
            latent = coefficients @ matrix.T
            bounded = np.fromiter((logistic(v) for v in latent.flat), dtype=float, count=latent.size)
            paths.append(bounded.reshape(latent.shape).mean(axis=1))
        maps.append(np.asarray(paths))
    error = max(abs(maps[0][i, j] - burden(coeffs[j, :MODEL.size], time))
                for i, (coeffs, time) in enumerate(((initial, 0), (future, HORIZON))) for j in range(16))
    if error > 1e-12:
        raise ValueError("homogeneous projection differs from M08")
    logs, flags = log_likelihood(CASE, "joint")
    info = estimate(CASE, "joint")
    if info[0] != "informed" or flags or not logs:
        raise ValueError("frozen synthetic issue was not admitted")
    arms = []
    events = []
    for matrix_pair, paths in zip(bases, maps, strict=True):
        metrics, indicators = summarize_arm(matrix_pair, paths, logs, decay)
        arms.append(metrics)
        events.append(indicators)
    changes = []
    batch_size = DRAWS // 8
    for start in range(0, DRAWS, batch_size):
        span = slice(start, start + batch_size)
        items = []
        for paths, indicators in zip(maps, events, strict=True):
            mass, _ = condition(paths[:, span], logs)
            sd = summarize_marginal(paths[1, span], mass)["sd"]
            items.append([sd, *(mass @ indicators[span])])
        changes.append(np.subtract(items[1], items[0]))
    return {
        "case": CASE, "draws_per_arm": DRAWS, "seed": SEED,
        "time_s": [0, HORIZON], "homogeneous_m08_scalar_max_abs_error": error,
        "m07_issue": {"status": info[0], "mean": info[3], "interval_95": list(info[4:6]), "sd": info[6]},
        "homogeneous": arms[0], "spatially_varying": arms[1],
        "batch_change_columns": ["future_burden_sd", "future_rgb_event_probability", "future_lwir_event_probability"],
        "varying_minus_homogeneous_paired_batch_min": np.min(changes, axis=0).tolist(),
        "varying_minus_homogeneous_paired_batch_max": np.max(changes, axis=0).tolist(),
    }


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("t29_archive", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    result = {"t29_descriptive": describe_t29(args.t29_archive), "sensitivity": sensitivity()}
    with args.output.open("x") as f:
        json.dump(result, f, indent=2, allow_nan=False)
        f.write("\n")
