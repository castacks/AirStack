"""Run the locked T61 experiment and retain complete evidence outside Git."""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import platform
import sys

import numpy as np

from laws import (ARMS, CONFIG, HERE, LOCK, PROBES, SOURCE, TIME, covariance, events,
                  issue_burden, project, projections)


def source_hashes():
    files = {}
    for line in (HERE / "sources.sha256").read_text().splitlines():
        expected, name = line.split()
        actual = hashlib.sha256((SOURCE / name).read_bytes()).hexdigest()
        if expected != actual:
            raise ValueError(f"frozen source mismatch {name}")
        files[name] = actual
    return files


def operational():
    sys.path[:0] = [str(SOURCE / "m08"), str(SOURCE / "m07"), str(SOURCE / "m05")]
    import predict

    with (SOURCE / LOCK["issue_fixture"]).open(newline="") as stream:
        issue, = csv.DictReader(stream)
    method = LOCK["issue_method"]
    records = list(predict.forecast(issue, method))
    if any(row[1] != "conditioned" or row[2] for row in records):
        raise ValueError("operational issue row unqualified")
    logs, reasons = predict.log_likelihood(issue, method)
    if reasons:
        raise ValueError(f"unexpected likelihood exclusions {reasons}")
    estimate = predict.estimate(issue, method)
    paths, _ = predict.bank(CONFIG["tau_s"], CONFIG["sigma"])
    return {
        "row": issue,
        "status": estimate[0],
        "estimate": estimate,
        "ess": records[0][3],
        "grid": predict.GRID,
        "logs": logs,
        "official_marginals": [json.loads(row[-1]) for row in records],
        "official_paths": paths,
    }


def likelihood(issue, grid, logs):
    return np.exp(np.interp(issue, grid, logs) - np.max(logs))


def seeded(seed):
    return np.random.Generator(np.random.PCG64(seed))


def require_roster(ids, rows, expected):
    if (len(ids) != expected or len(np.unique(ids)) != expected or len(rows) != expected
            or not np.isfinite(rows).all() or len(np.unique(rows, axis=0)) != expected):
        raise ValueError("invalid or duplicate roster")


def quantiles(path, mass, levels):
    order = np.argsort(path, axis=0, kind="stable")
    sorted_path = np.take_along_axis(path, order, axis=0)
    cdf = np.cumsum(mass[order], axis=0)
    return np.column_stack([
        values[np.searchsorted(weight, levels * weight[-1])]
        for values, weight in zip(sorted_path.T, cdf.T, strict=True)
    ])


def summaries(path, mass):
    q = quantiles(path, mass, np.array([0.025, 0.5, 0.975]))
    values = projections(path)
    total = mass.sum()
    mean = np.einsum("n,nht->ht", mass, values) / total
    centered = values - mean
    variance = np.einsum("n,nht->ht", mass, centered ** 2) / total
    event = np.einsum("n,nht->ht", mass, events(values)) / total
    projected_q = projections(q)
    projected_q[:, :, 1:] = projected_q[::-1, :, 1:]
    return {
        "mean": mean,
        "variance": variance,
        "quantiles": projected_q,
        "event": event,
        "width": q[2] - q[0],
    }


def distributions(paths, mass):
    size = CONFIG["marginal_size"]
    levels = (np.arange(size) + 0.5) / size
    return np.array([np.sort(projections(quantiles(path, mass, levels)), axis=0)
                     for path in paths])


def scores(sample, observed, event):
    count = len(sample)
    sorted_pair = (2 * np.arange(count) + 1 - count) / count ** 2
    batch_size = LOCK["truth_batch_size"]
    distance = np.concatenate([
        np.abs(observed[start:start + batch_size, None, :, :] - sample[None, :, :, :]).mean(axis=1)
        for start in range(0, len(observed), batch_size)
    ])
    crps = distance - np.einsum("i,iht->ht", sorted_pair, sample)
    brier = (events(sample).mean(axis=0) - event) ** 2
    indices = np.ceil(count * np.array(LOCK["central_interval"])).astype(int) - 1
    lower, upper = sample[indices]
    coverage = (observed >= lower) & (observed <= upper)
    return np.stack([crps, brier, coverage], axis=1)


def interval(samples):
    mean = samples.mean(axis=0)
    se = samples.std(axis=0, ddof=1) / np.sqrt(len(samples))
    radius = LOCK["interval_critical"] * se
    return np.stack([mean, se, mean - radius, mean + radius])


def forecast_vector(summary):
    return np.column_stack([summary["mean"][:, 0], summary["event"][:, 1],
                            summary["event"][:, 2], summary["width"]])


def point_persistence(probes):
    decile = LOCK["point_standard_normal_decile"]
    issue_high = probes[:, 0] > decile
    return np.stack([(probes[issue_high, :len(TIME)] > decile).mean(axis=0),
                     (probes[issue_high, :len(TIME)] < -decile).mean(axis=0)])


def finite_scores(draws, truth):
    projected = projections(truth)
    observed_events = events(projected)
    gains, skill = [], []
    for i in range(len(ARMS)):
        baseline_score = scores(draws[0], projected[i], observed_events[i])
        aware_score = scores(draws[i], projected[i], observed_events[i])
        skill.append(np.stack([interval(baseline_score), interval(aware_score)]))
        gains.append(interval(baseline_score - aware_score))
    return np.array(gains), np.array(skill)


def run(destination):
    pins = source_hashes()
    op = operational()
    grid, logs = np.array(op["grid"]), np.array(op["logs"])
    n = LOCK["forecast_size"]
    bank_initial = seeded(LOCK["forecast_seed"]).standard_normal((n, 5))
    require_roster(np.arange(n), bank_initial, n)
    bank, latent, probe, step = project(LOCK["forecast_seed"] + 1_000_000, bank_initial)
    mass = likelihood(bank[0, :, 0], grid, logs)

    proposal_count = LOCK["truth_proposal_count"]
    rng = seeded(LOCK["truth_seed"])
    candidates = rng.standard_normal((proposal_count, 5))
    accepted = np.flatnonzero(rng.random(proposal_count) < likelihood(issue_burden(candidates), grid, logs))
    count = LOCK["truth_size"]
    roster = accepted[:count]
    truth_initial = candidates[roster]
    require_roster(roster, truth_initial, count)
    truth, _, _, _ = project(LOCK["truth_future_seed"], truth_initial)
    if len(np.unique(np.vstack([bank_initial, truth_initial]), axis=0)) != n + count:
        raise ValueError("forecast and truth issue states overlap")
    agree = np.array_equal(bank[:, :, 0], np.broadcast_to(bank[0, :, 0], (len(ARMS), n)))
    agree &= np.array_equal(truth[:, :, 0], np.broadcast_to(truth[0, :, 0], (len(ARMS), count)))
    if not agree:
        raise ValueError("arms do not share exact issue evidence")

    with np.errstate(invalid="raise", over="raise", divide="raise"):
        prefix_sizes = LOCK["convergence_prefix_sizes"]
        summaries_by_n = [[summaries(path[:size], mass[:size]) for path in bank]
                          for size in prefix_sizes]
        forecasts = np.array([[forecast_vector(s) for s in batch] for batch in summaries_by_n])
        contrast = forecasts - forecasts[:, :1]
        refinement = np.abs(contrast[-1] - contrast[-2])
        draw_sizes = [distributions(bank[:, :size], mass[:size]) for size in prefix_sizes]
        evaluations = [finite_scores(draws, truth) for draws in draw_sizes]
        gain, skill = evaluations[-1]
        partition = np.split(np.arange(n), LOCK["forecast_batches"])
        batch_stats = np.array([[forecast_vector(summaries(path[indices], mass[indices]))
                                 for path in bank] for indices in partition])
    uncertainty = interval(batch_stats - batch_stats[:, :1])
    j = int(np.flatnonzero(TIME == LOCK["primary_horizon_s"])[0])
    names = ("mean", "rgb_event", "lwir_event", "width")
    bounds = np.array([LOCK["material_absolute"][name] for name in names])
    shift = ((uncertainty[2, :, j] > bounds) | (uncertainty[3, :, j] < -bounds))
    shift &= refinement[:, j] <= LOCK["tolerances"]["convergence"]
    score_gain = gain[:, 2, 0, j, 0] > LOCK["material_absolute"]["crps_gain"]
    diagnostics = []
    for a, name in enumerate(ARMS):
        p = probe[a]
        diagnostics.append({
            "point_mean": p.mean(axis=0),
            "point_second_moment": np.mean(p * p, axis=0),
            "point_covariance": np.cov(p, rowvar=False),
            "point_covariance_exact": covariance(PROBES, name),
            "point_persistence": point_persistence(p),
            "prior_burden_variance": np.var(bank[a], axis=0),
            "prior_latent_ray_mean_variance": np.var(latent[a], axis=0),
            "conditional_latent_ray_mean_variance": np.average(
                (latent[a] - np.average(latent[a], axis=0, weights=mass)) ** 2, axis=0, weights=mass),
            "issue_to_future_burden_correlation_unc": np.corrcoef(bank[a].T)[0],
        })
    result = {
        "lock_sha256": hashlib.sha256((HERE / "protocol.json").read_bytes()).hexdigest(),
        "pins": pins,
        "runtime": {"python": platform.python_version(), "numpy": np.__version__},
        "horizons": TIME,
        "arms": ARMS,
        "issue": {k: op[k] for k in ("row", "status", "estimate", "ess")},
        "bank_ess": mass.sum() ** 2 / np.sum(mass ** 2),
        "exact_issue_equivalence": bool(agree),
        "truth_proposals_accepted": len(accepted),
        "forecast_summaries": summaries_by_n[-1],
        "forecast_contrast_metrics": names,
        "forecast_contrast_by_prefix": contrast,
        "forecast_contrast_batch_interval": uncertainty,
        "forecast_contrast_refinement": refinement,
        "scores_baseline_and_aware": skill,
        "scores_gain_intervals": gain,
        "scores_gain_by_prefix": [item[0][..., 0, :, 0] for item in evaluations],
        "material_shift": shift,
        "material_crps_gain": score_gain,
        "prior_diagnostics": diagnostics,
        "disposition_if_audit_passes": ("IDENTIFIABILITY LIMIT IDENTIFIED"
                                        if shift.any() or score_gain.any()
                                        else "NO MATERIAL SENSITIVITY RESOLVED"),
    }
    destination.mkdir(parents=True, exist_ok=False)
    np.savez(destination / "arrays.npz",
             bank=bank, latent=latent, probe=probe, step=step, mass=mass, truth_roster=roster,
             truth=truth, operational_paths=op["official_paths"],
             operational_marginals=op["official_marginals"], grid=grid, logs=logs, draws=draw_sizes)
    write_json(destination / "results.json", result)


def write_json(path, value):
    def convert(item):
        if isinstance(item, (np.ndarray, np.generic)):
            return item.tolist()
        raise TypeError(type(item))
    path.write_text(json.dumps(value, indent=2, default=convert, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("destination", type=Path)
    run(parser.parse_args().destination)
