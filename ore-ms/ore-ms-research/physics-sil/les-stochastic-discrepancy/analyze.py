"""Replay the frozen T28 contrasts and paired block bootstrap from admitted bytes."""
import json
from argparse import ArgumentParser
from hashlib import sha256
from pathlib import Path

import numpy as np

CENTER = 16
TOLERANCE_S = 0.008
DRAWS = 2000
SEED = 260028
TEMPORAL_LAGS_S = (0.025, 0.050, 0.100)
SPATIAL_LAGS_CELLS = (2, 4, 8)
MEMBERS = 16


def time_pairs(t, target):
    """One closest eligible future label per issue, with earlier-timestamp ties."""
    issue = []
    future = []
    for i, ti in enumerate(t):
        lags = t[i + 1:] - ti
        eligible = np.flatnonzero(abs(lags - target) <= TOLERANCE_S)
        if eligible.size:
            issue.append(i)
            future.append(i + 1 + eligible[np.argmin(abs(lags[eligible] - target))])
    return np.asarray(issue, dtype=int), np.asarray(future, dtype=int)


def correlations(pairs):
    """Pearson per station, from common paired support for both stations."""
    if len(pairs) < 2:
        return np.full(2, np.nan)
    centered = pairs - pairs.mean(axis=0)
    numerator = (centered[:, 0] * centered[:, 1]).sum(axis=0)
    denominator = np.sqrt((centered**2).sum(axis=0).prod(axis=0))
    return np.divide(numerator, denominator, out=np.full(2, np.nan), where=denominator > 0)


def statistic(groups):
    return float(np.diff(correlations(np.concatenate(groups)))[0] * -1)


def numeric(x):
    return float(x) if np.isfinite(x) else None


def describe(groups):
    paired = np.concatenate(groups)
    return {
        "pairs_each_station": len(paired),
        "pairs_per_member": [len(p) for p in groups],
        "near_far_pearson": [numeric(x) for x in correlations(paired)],
        "near_minus_far": numeric(statistic(groups)),
    }


def bootstrap(groups, member_draws):
    out = np.array([statistic([groups[index] for index in draw]) for draw in member_draws])
    valid = np.isfinite(out)
    return {
        "defined_draws": int(valid.sum()),
        "ci_97_5": np.percentile(out, [1.25, 98.75]).tolist() if valid.all() else None,
        "bootstrap_sha256_float64_le": sha256(out.astype("<f8").tobytes()).hexdigest(),
    }


def block_diagnostics(groups):
    # Delete-one effects are diagnostics for the time scale of contributions to the contrast.
    full = statistic(groups)
    effects = np.array([full - statistic(groups[:i] + groups[i + 1:]) for i in range(MEMBERS)])
    one_member = [numeric(statistic([g])) if len(g) else None for g in groups]
    acf = []
    for lag in (1, 2, 3, 4):
        pair = np.stack([effects[:-lag], effects[lag:]], axis=1)
        acf.append(numeric(correlations(np.repeat(pair[:, :, None], 2, axis=2))[0]))
    return {
        "per_member_contrast": one_member,
        "leave_one_member_effect": [numeric(x) for x in effects],
        "delete_one_effect_acf_at_1_to_4_member_lags": acf,
        "first_last_eight_member_contrasts": [
            numeric(statistic(groups[:8])), numeric(statistic(groups[8:])),
        ],
    }


def bracket(lags, profile, station):
    previous = 0.0
    for lag, row in zip(lags, profile, strict=True):
        value = row["near_far_pearson"][station]
        if value is None:
            return "unsupported"
        if value <= np.exp(-1):
            return [previous, lag]
        previous = lag
    return "out of range"


def analyze(data_dir):
    receipts = json.loads((data_dir / "receipts.json").read_text())
    with np.load(data_dir / "subset.npz", allow_pickle=False) as data:
        c = data["concentration"].astype("<f4")
        times = data["time_s"]
        x = data["x_m"]
        y = data["y_m"]
        z = float(data["z_m"])
    digest = sha256(c.tobytes()).hexdigest()
    if (digest != receipts["scalar_bytes_sha256"] or c.shape != (16, 32, 33, 2)
            or not np.isfinite(c).all() or not np.array_equal(
                times, [row["selected_native_time_s"] for row in receipts["members"]])):
        raise ValueError("scoring inputs differ from acquisition receipts")
    c = c.astype("float64")
    temporal = []
    temporal_pairs = []
    for target in TEMPORAL_LAGS_S:
        groups = []
        realized = []
        for t, member in zip(times, c, strict=True):
            i, j = time_pairs(t, target)
            realized.extend((t[j] - t[i]).tolist())
            groups.append(np.stack([member[i, CENTER], member[j, CENTER]], axis=1))
        temporal_pairs.append(groups)
        temporal.append({
            "target_lag_s": target,
            "realized_lag_s_min_p25_median_p75_max":
                np.percentile(realized, [0, 25, 50, 75, 100]).tolist() if realized else None,
            **describe(groups),
        })
    spatial = []
    spatial_pairs = []
    for width in SPATIAL_LAGS_CELLS:
        left, right = CENTER - width // 2, CENTER + width // 2
        groups = list(np.stack([c[:, :, left], c[:, :, right]], axis=2))
        spatial_pairs.append(groups)
        spatial.append({
            "separation_cells": width, "separation_m": float(y[right] - y[left]),
            **describe(groups),
        })

    # Draw 16 singleton blocks or 8 consecutive, nonoverlapping pairs.
    # One seed initializes the stream, and each draw is shared by both endpoints.
    rng = np.random.Generator(np.random.PCG64(SEED))
    single = rng.integers(0, MEMBERS, size=(DRAWS, MEMBERS))
    starts = 2 * rng.integers(0, MEMBERS // 2, size=(DRAWS, MEMBERS // 2))
    double = np.stack([starts, starts + 1], axis=-1).reshape(DRAWS, MEMBERS)
    primary = {}
    for name, groups in (("temporal_50ms", temporal_pairs[1]), ("spatial_6_25mm", spatial_pairs[1])):
        primary[name] = {
            "single_member_bootstrap": bootstrap(groups, single),
            "two_member_bootstrap": bootstrap(groups, double),
            "dependence_diagnostics": block_diagnostics(groups),
        }

    drift = []
    for station in range(2):
        halves = [c[half, :, CENTER, station].ravel() for half in (slice(0, 8), slice(8, 16))]
        drift.append([{"n": len(a), "mean_header_units": float(a.mean()), "variance_header_units_squared":
                       float(a.var())} for a in halves])
    return {
        "scalar_bytes_sha256": digest, "x_m_near_far": x.tolist(), "z_m": z,
        "selected_counts": list(c.shape), "min_max_header_units": [float(c.min()), float(c.max())],
        "zeros": int((c == 0).sum()), "negatives": int((c < 0).sum()),
        "selected_time_range_s": [float(times[0, 0]), float(times[-1, -1])],
        "temporal_profile": temporal, "spatial_profile": spatial,
        "temporal_1_over_e_bracket_s_near_far": [bracket(TEMPORAL_LAGS_S, temporal, s) for s in range(2)],
        "spatial_1_over_e_bracket_cells_near_far": [bracket(SPATIAL_LAGS_CELLS, spatial, s) for s in range(2)],
        "center_first_last_half_drift_near_far": drift,
        "pcg64_seed": SEED, "draws_per_block_choice": DRAWS, "primaries": primary,
    }


if __name__ == "__main__":
    parser = ArgumentParser(description=__doc__)
    parser.add_argument("data_dir", type=Path)
    parser.add_argument("results", type=Path)
    args = parser.parse_args()
    with args.results.open("x") as output:
        json.dump(analyze(args.data_dir), output, indent=2, allow_nan=False)
        output.write("\n")
