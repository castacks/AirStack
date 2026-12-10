"""Run T62 with fixed model designs and a disjoint synthetic forecast roster."""
import argparse
from hashlib import sha256
from itertools import combinations
import json
from pathlib import Path
import platform

import numpy as np

from operators import (C, DIMS, H, HERE, MID, NAMES, P, ROOT, T61, TARGET, choose, combined,
                       generator, log_components, logsum, matrices, root, sample, scalar_burden,
                       support_for, validate_roster)

M = len(NAMES)
DESIGNS = tuple(P["designs"])
PAIRS = tuple(combinations(range(M), 2))
STRATA = np.repeat(np.arange(M), P["evaluation_rows_per_law"])
LEVELS = (np.arange(C["marginal_size"]) + 0.5) / C["marginal_size"]
ISSUE_DIM = len(MID)
FORECAST_P = P["forecast_proposals"]


def read_t61(path):
    expected = {}
    for line in (T61 / "evidence.sha256").read_text().splitlines():
        digest, name = line.split()
        expected[name] = digest
        actual = sha256((path / name).read_bytes()).hexdigest()
        if digest != actual:
            raise ValueError(f"T61 evidence hash mismatch {name}")
    result = json.loads((path / "run1/results.json").read_text())
    if not result["exact_issue_equivalence"] or result["disposition_if_audit_passes"] != (
            "NO MATERIAL SENSITIVITY RESOLVED"):
        raise ValueError("T61 prerequisite mismatch")
    with np.load(path / "run1/arrays.npz", allow_pickle=False) as values:
        arrays = {key: values[key] for key in ("bank", "mass", "grid", "logs")}
    return expected, result, arrays


def pin_sources():
    for line in (HERE / "sources.sha256").read_text().splitlines():
        digest, name = line.split()
        if sha256((ROOT / name).read_bytes()).hexdigest() != digest:
            raise ValueError(f"frozen source mismatch {name}")


def stats(terms, prior):
    mean = np.einsum("m,m...->...", prior, terms.mean(axis=1))
    var = np.einsum("m,m...->...", np.square(prior), terms.var(axis=1, ddof=1) / terms.shape[1])
    return interval(mean, np.sqrt(var))


def interval(mean, se):
    return np.stack([mean, se, mean - P["critical_monte_carlo_multiplier"] * se,
                     mean + P["critical_monte_carlo_multiplier"] * se])


def information(z, weights, covariance):
    by_arm = np.array([[logsum(log_components(rows, prob, cov)) for prob, cov in
                        zip(weights, covariance, strict=True)] for rows in z]).transpose(0, 2, 1)
    own = np.column_stack([by_arm[m, :, m] for m in range(M)]).T
    mi = []
    for prior in P["priors"]:
        ratio = (own - logsum(by_arm + np.log(prior))) / np.log(2)
        mi.append(stats(ratio, np.asarray(prior)))
    tv = []
    for a, b in PAIRS:
        terms = np.abs(np.tanh((by_arm[[a, b], :, a] - by_arm[[a, b], :, b]) / 2))
        tv.append(stats(terms, np.array([0.5, 0.5])))
    return {"mi_bits": mi, "pairwise_tv": tv}, by_arm


def observe(name, noise, seed):
    support = support_for(name)
    dims = support.map.shape[0]
    n = P["design_rows_per_law"]
    stats_by_law = [matrices(support, law, noise, dims) for law in NAMES]
    weights, covariance = zip(*stats_by_law, strict=True)
    z = []
    for law, (prob, cov) in enumerate(stats_by_law):
        rng = generator(seed, law)
        z.append(sample(prob, [root(item) for item in cov],
                        rng.standard_normal((n, dims)), rng.random(n)))
    z = np.array(z)
    report, density = information(z, weights, covariance)
    return report, z, density


def physical_count(density):
    score = density[:2, :, 0] - density[:2, :, 1]
    success = np.array([score[0] >= 0, score[1] < 0], dtype=float)
    estimates = np.array([interval(row.mean(), row.std(ddof=1) / np.sqrt(len(row))) for row in success])
    stable_margin = estimates[:, 2].min() - 0.5
    count = None
    if stable_margin > 0:
        count = int(np.ceil(np.log(1 / 0.05) / (2 * stable_margin ** 2))) | 1
    return {"correct_per_model": estimates, "min_lower_margin_from_chance": stable_margin,
            "synthetic_independent_history_count": count}


def likelihood(burden, baseline):
    return np.interp(burden, baseline["grid"], baseline["logs"]) - baseline["logs"].max()


def truth(baseline):
    supports = [support_for(d) for d in DESIGNS]
    joint = TARGET
    for support in supports:
        joint = combined(joint, support)
    sx = np.cumsum([DIMS, *(support.map.shape[0] for support in supports)])
    n = P["truth_proposals_per_law"]
    targets, identifiers, latent, observations, factors = [], [], [], [], []
    for arm, law in enumerate(NAMES):
        rng = generator(P["truth_seed"], arm)
        prob, cov = matrices(joint, law, 0, 0)
        factor = np.array([root(item) for item in cov])
        factors.append(factor)
        fields = sample(prob, factor, rng.standard_normal((n, len(joint.map))), rng.random(n))
        burdens = scalar_burden(fields[:, :DIMS])
        accepted = np.flatnonzero(np.log(rng.random(n)) < likelihood(burdens[:, 0], baseline))
        chosen = accepted[:P["evaluation_rows_per_law"]]
        if len(chosen) != P["evaluation_rows_per_law"]:
            raise ValueError("locked evaluation roster not available")
        identifiers.extend((arm, int(i)) for i in chosen)
        latent.extend(fields[chosen, :DIMS])
        targets.append(burdens[chosen, 1:])
        noise = rng.normal(scale=P["obs_sd_nominal"], size=(len(chosen), len(joint.map) - DIMS))
        selected = fields[chosen, DIMS:] + noise
        observations.append([selected[:, lo - DIMS:hi - DIMS]
                             for lo, hi in zip(sx, sx[1:])])
    validate_roster(np.array(identifiers), np.array(latent))
    return (np.vstack(targets), np.array(identifiers), np.array(latent),
            [np.vstack(parts) for parts in zip(*observations, strict=True)], factors)


def prepare(prob, cov, n_obs):
    gains, factors = [], []
    for matrix in cov:
        a, b, d = matrix[:n_obs, :n_obs], matrix[:n_obs, n_obs:], matrix[n_obs:, n_obs:]
        gain = np.linalg.solve(a, b)
        gains.append(gain)
        factors.append(root(d - b.T @ gain))
    return prob, cov[:, :n_obs, :n_obs], np.array(gains), np.array(factors)


def conditional(z, dist, normal, uniform):
    prob, obs_cov, gain, factors = dist
    logp = log_components(z, prob, obs_cov)
    mix = logsum(logp)
    keys = choose(np.exp(logp - mix[:, None]), uniform)
    fields = np.empty_like(normal)
    for i, factor in enumerate(factors):
        rows, columns = np.nonzero(keys == i)
        fields[rows, columns] = (z @ gain[i])[rows] + normal[rows, columns] @ factor.T
    return fields, mix, keys


def quantile(paths, weights):
    result = []
    for horizon in range(paths.shape[-1]):
        col = paths[..., horizon]
        order = np.argsort(col, axis=-1, kind="stable")
        x = np.take_along_axis(col, order, axis=-1)
        mass = np.take_along_axis(weights, order, axis=-1)
        cumulative = np.cumsum(mass, axis=-1)
        lookup = np.array([np.searchsorted(cdf, LEVELS * cdf[-1]) for cdf in cumulative])
        result.append(np.take_along_axis(x, lookup, axis=-1))
    return np.stack(result, axis=-1)


def posterior_draws(paths, log_weight, logp, truth_law, prefix):
    y = paths[:, :, :prefix]
    lw = log_weight[:, :, :prefix]
    denom = logsum(lw)
    weight = np.exp(lw - denom[..., None])
    mix_log = logp + denom - np.log(prefix)
    model = np.exp(mix_log - logsum(mix_log, axis=0))
    mean = np.einsum("mbs,mbsh->mbh", weight, y)
    within = np.einsum("mb,mbs,mbsh->bh", model, weight, (y - mean[:, :, None, :]) ** 2)
    marginal_mean = np.einsum("mb,mbh->bh", model, mean)
    between = np.einsum("mb,mbh->bh", model, (mean - marginal_mean) ** 2)
    index = np.arange(len(truth_law))
    aware = quantile(y[truth_law, index], weight[truth_law, index])
    mixed = quantile(y.transpose(1, 0, 2, 3).reshape(len(index), M * prefix, len(H)),
                     (weight * model[..., None]).transpose(1, 0, 2).reshape(len(index), M * prefix))
    ess = 1 / np.sum(weight ** 2, axis=-1)
    relevant = (model >= 0.01) | (np.arange(M)[:, None] == truth_law)
    return np.array([aware, mixed]), model.T, np.stack([within, between], axis=1), np.min(
        np.where(relevant, ess, np.inf), axis=0)


def forecast(name, z, baseline):
    n = len(z)
    support = combined(support_for(name), TARGET)
    n_obs = z.shape[1]
    distribution = [prepare(*matrices(support, law, P["obs_sd_nominal"], n_obs), n_obs)
                    for law in NAMES]
    rng = generator(P["forecast_seed"], DESIGNS.index(name))
    draws, model, variance, ess = [], [], [], []
    witness = {f"factor_{i}": dist[-1] for i, dist in enumerate(distribution)}
    for start in range(0, n, P["forecast_batch"]):
        stop = min(n, start + P["forecast_batch"])
        rows = z[start:stop]
        shape = (len(rows), FORECAST_P[-1])
        normal = rng.standard_normal((*shape, DIMS))
        uniform = rng.random(shape)
        paths, log_weight, logp, latent = [], [], [], []
        for dist in distribution:
            fields, lp, _ = conditional(rows, dist, normal, uniform)
            burden = scalar_burden(fields)
            paths.append(burden[:, :, 1:])
            log_weight.append(likelihood(burden[:, :, 0], baseline))
            logp.append(lp)
            if start == 0:
                latent.append(fields[:2, :16])
        packing = [np.array(items) for items in (paths, log_weight, logp)]
        if start == 0:
            witness.update({"normal": normal[:2, :16], "uniform": uniform[:2, :16],
                            "latent": np.array(latent)})
        packed = [posterior_draws(*packing, STRATA[start:stop], p) for p in FORECAST_P]
        draws.append(np.stack([o[0] for o in packed], axis=0))
        model.append(packed[-1][1])
        variance.append(packed[-1][2])
        ess.append(packed[-1][3])
    return (np.concatenate(draws, axis=2), np.concatenate(model), np.concatenate(variance),
            np.concatenate(ess), witness)


def issue_baseline(baseline):
    t61_time = C["horizons_s"]
    bank = baseline["bank"][:, :, [t61_time.index(h) for h in H]]
    mass = baseline["mass"]
    aware = quantile(bank, np.broadcast_to(mass, bank.shape[:2]))
    both = quantile(bank.reshape(1, -1, len(H)), np.tile(mass, M)[None])[0]
    avg = np.average(bank, axis=1, weights=mass)
    within = np.mean(np.average((bank - avg[:, None]) ** 2, axis=1, weights=mass), axis=0)
    between = avg.var(axis=0)
    mixture = np.broadcast_to(both, (len(STRATA), *both.shape))
    return np.stack([aware[STRATA], mixture]), np.stack([within, between])


def scores(draws, actual):
    ranks = np.arange(C["marginal_size"])
    weights = (2 * ranks + 1 - len(ranks)) / len(ranks) ** 2
    crps = np.abs(draws - actual[:, None, :]).mean(axis=1) - np.einsum("s,nsh->nh", weights, draws)
    probability = (draws > 0.8).mean(axis=1)
    outcome = actual > 0.8
    brier = (probability - outcome) ** 2
    lower, upper = np.ceil(len(ranks) * np.array(C["interval"])).astype(int) - 1
    coverage = (actual >= draws[:, lower]) & (actual <= draws[:, upper])
    return np.stack([crps, brier, coverage, probability, outcome], axis=-1)


def calibration(draws, actual):
    table = np.array([scores(draw, actual) for draw in draws])
    return table, [stats(row.reshape(M, -1, len(H), 5), np.full(M, 1 / M)) for row in table]


def measure_flow_confounds():
    # Off-diagonal correlations of a two-time pair and of the full roster.
    delta = 1e-4
    out = {}
    for name in ("A", "C"):
        sp = support_for(name)
        tau = C["tau_s"]
        kw = {"noise": P["obs_sd_nominal"], "noisy_columns": len(sp.map)}
        a = matrices(sp, "frozen", **kw, speed=1 + delta)[1][0]
        b = matrices(sp, "frozen", **kw, speed=1 - delta)[1][0]
        c = matrices(sp, "frozen", **kw, tau=tau + delta)[1][0]
        d = matrices(sp, "frozen", **kw, tau=tau - delta)[1][0]
        i, j = np.triu_indices(len(a), 1)
        jac = np.stack([(a - b)[i, j], (c - d)[i, j]], axis=1) / (2 * delta)
        rank = int(np.linalg.matrix_rank(jac, tol=1e-8))
        out[name] = {"covariance_jacobian_speed_and_tau": jac, "rank": rank}
    return out


def run(t61, destination):
    pin_sources()
    pinned, past, baseline = read_t61(t61)
    destination.mkdir(parents=True, exist_ok=False)
    raw = {}
    sensitivity = {}
    scenarios = [(d, P["obs_sd_nominal"]) for d in (*DESIGNS, *P["geometry_variants"])]
    scenarios.extend((d, noise) for d in DESIGNS for noise in P["obs_sd_variants"])
    for name, sd in scenarios:
        tag = f"{name}_{sd}"
        sensitivity[tag], raw[tag], _ = observe(name, sd, P["design_seed"])
    nominal = [sensitivity[f"{d}_{P['obs_sd_nominal']}"]["mi_bits"][0][0] for d in DESIGNS]
    winner = DESIGNS[int(np.argmax(nominal))]
    confirm, raw["confirmation"], density = observe(winner, P["obs_sd_nominal"], P["confirmation_seed"])
    actual, ids, latent, observations, truth_factors = truth(baseline)
    base, var_base = issue_baseline(baseline)
    base_scores, base_summary = calibration(base, actual)
    raw.update({"target": actual, "ids": ids, "truth_latent": latent, "issue_forecast": base})
    raw.update({f"truth_factor_{i}": row for i, row in enumerate(truth_factors)})
    forecast_report = {}
    for name, z in zip(DESIGNS, observations, strict=True):
        draws, model, variance, ess, witness = forecast(name, z, baseline)
        for key, value in {"obs": z, "draws": draws, "model": model, "variance": variance, "ess": ess,
                           **witness}.items():
            raw[f"{name}_{key}"] = value
        by_prefix = []
        for samples in draws:
            sample_scores, summary = calibration(samples, actual)
            gain = base_scores - sample_scores
            gain_summary = [stats(row.reshape(M, -1, len(H), 5), np.full(M, 1 / M))
                            for row in gain]
            by_prefix.append({"score": summary, "gain": gain_summary})
        forecast_report[name] = {
            "by_prefix": by_prefix,
            "mean_posterior_probability": model.mean(axis=0),
            "probability_of_truth_model": model[np.arange(len(model)), STRATA].mean(),
            "variance_decomposition": variance.mean(axis=0),
            "min_relevant_ess": ess.min(),
            "rows_below_ess": int(np.count_nonzero(ess < P["numeric"]["ess_min"])),
        }
    w = forecast_report[winner]
    h = H.index(P["primary_horizon_s"])
    short, long = [item["gain"][1][:, h, 0] for item in w["by_prefix"]]
    refinement = abs(short[0] - long[0])
    score_good = (long[2] > P["materials"]["forecast_crps_gain"] and
                  refinement <= P["materials"]["forecast_refinement"] and not w["rows_below_ess"])
    mi = confirm["mi_bits"][0]
    tv = np.array(confirm["pairwise_tv"])
    identify = mi[2] > P["materials"]["identity_mi_bits"] and tv[:, 2].max() > P["materials"]["pairwise_tv"]
    is_uncertain = (refinement > P["materials"]["forecast_refinement"] or w["rows_below_ess"] or
                    mi[2] <= P["materials"]["identity_mi_bits"] <= mi[3] or
                    any(v[2] <= P["materials"]["pairwise_tv"] <= v[3] for v in tv) or
                    long[2] <= P["materials"]["forecast_crps_gain"] <= long[3])
    decision = ("FORECAST VALUE DEMONSTRATED — SYNTHETIC ONLY" if score_good else
                "DISCRIMINATING OBSERVATION IDENTIFIED" if identify else
                "INCONCLUSIVE" if is_uncertain else "IDENTIFIABILITY LIMIT PERSISTS")
    result = {
        "t61_hashes": pinned,
        "t61_exact_issue_equivalence": past["exact_issue_equivalence"],
        "t61_disposition": past["disposition_if_audit_passes"],
        "t61_point_persistence_plus2": [row["point_persistence"][0][1]
                                        for row in past["prior_diagnostics"]],
        "protocol_sha256": sha256((HERE / "protocol.json").read_bytes()).hexdigest(),
        "runtime": {"python": platform.python_version(), "numpy": np.__version__},
        "design_sensitivity": sensitivity,
        "nominal_information_ranking": sorted(zip(DESIGNS, nominal), key=lambda row: -row[1]),
        "selected": winner,
        "independent_confirmation": confirm,
        "planning": physical_count(density),
        "transport_jacobians": measure_flow_confounds(),
        "issue_only_score": base_summary,
        "issue_only_variance_decomposition": var_base,
        "forecast": forecast_report,
        "selected_forecast_refinement": refinement,
        "selected_forecast_material": bool(score_good),
        "selected_identity_resolved": bool(identify),
        "decision_if_audit_passes": decision,
    }
    np.savez(destination / "raw.npz", **raw)
    write(destination / "results.json", result)


def write(filename, data):
    def to_json(value):
        if isinstance(value, (np.ndarray, np.generic)):
            return value.tolist()
        raise TypeError(type(value))
    filename.write_text(json.dumps(data, default=to_json, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("t61_root", type=Path)
    parser.add_argument("destination", type=Path)
    args = parser.parse_args()
    run(args.t61_root, args.destination)
