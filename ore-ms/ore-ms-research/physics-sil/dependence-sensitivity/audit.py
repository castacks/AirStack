"""Independent scalar/impulse-response verifier for the T61 evidence."""
import argparse
from bisect import bisect_left
import csv
from hashlib import sha256
from itertools import accumulate
import json
import math
from pathlib import Path
import random
import sys

import numpy as np

HOME = Path(__file__).resolve().parent
RESEARCH = HOME.parents[1]
P = json.loads((HOME / "protocol.json").read_text())
C = json.loads((RESEARCH / "m08/config.json").read_text())
O = json.loads((RESEARCH / "m07/config.json").read_text())["optical"]
NAMES = tuple(P["laws"])
H = C["horizons_s"]
TOL = P["tolerances"]["algebra"]
COORDS = P["probe_xyz_time"]
SEGMENTS = C["segments"]
X = [(i + 0.5) * C["length_m"] / SEGMENTS for i in range(SEGMENTS)]
THRESHOLDS = (P["burden_upper_event"], C["rgb_event_below"], C["lwir_event_below"])


def sha(path):
    return sha256(path.read_bytes()).hexdigest()


def require(condition, message):
    if not condition:
        raise ValueError(message)


def compare(actual, expected, name, limit=TOL):
    actual, expected = np.asarray(actual), np.asarray(expected)
    require(actual.shape == expected.shape, f"{name} shape mismatch")
    error = float(np.max(np.abs(actual - expected)))
    require(math.isfinite(error) and error <= limit, f"{name} mismatch {error} > {limit}")
    return error


def feature(x):
    phase = math.tau * x / C["period_m"]
    w = [math.sqrt(weight) for weight in C["weights"]]
    return [w[0], w[1] * math.cos(phase), w[1] * math.sin(phase),
            w[2] * math.cos(2 * phase), w[2] * math.sin(2 * phase)]


def latent_x(x, t):
    return x - C["velocity_m_s"] * t


def phi(x, y):
    parameters = P["laws"]["spatial"]
    return parameters["rotation_rad"] * (
        (1 - math.exp(min(0, x) / parameters["upstream_length_m"]))
        + math.tanh(y / parameters["crosswind_length_m"]))


def cov_func(left, right, law):
    x, y, t = left
    xx, yy, tt = right
    lag = abs(t - tt)
    xi, eta = latent_x(x, t), latent_x(xx, tt)
    phase = math.tau * (xi - eta) / C["period_m"]
    spatial = sum(weight * math.cos(i * phase) for i, weight in enumerate(C["weights"]))
    if law == "spatial":
        spatial *= math.cos(phi(xi, y) - phi(eta, yy))
    if law == "multiscale":
        p = P["laws"][law]
        f = p["fast_variance_fraction"]
        return spatial * (f * math.exp(-lag / p["fast_tau_s"])
                          + (1 - f) * math.exp(-lag / p["slow_tau_s"]))
    if law == "switching":
        p = P["laws"][law]
        rate = 2 * p["flip_rate_s_inv"] + 1 / p["carrier_tau_s"]
    else:
        rate = 1 / C["tau_s"]
    return spatial * math.exp(-lag * rate)


def psd(matrix):
    mat = np.asarray(matrix)
    require(mat.ndim == 2 and mat.shape[0] == mat.shape[1] and np.isfinite(mat).all(),
            "invalid covariance dimensions or finiteness")
    compare(mat, mat.T, "covariance symmetry")
    eig = np.linalg.eigvalsh(mat)
    require(eig[0] >= -P["tolerances"]["psd_eigenvalue"], "negative covariance eigenvalue")
    return float(eig[0])


def optical(q):
    return [q, math.exp(-C["length_m"] * (O["rgb_floor"] + O["rgb_span"] * q)),
            math.exp(-C["length_m"] * (O["lwir_floor"][1] + O["lwir_span"][1] * q))]


def optical_array(rows):
    q = np.asarray(rows)
    length = C["length_m"]
    return np.array([q, np.power(math.e, -length * O["rgb_floor"] - length * O["rgb_span"] * q),
                     np.power(math.e, -length * O["lwir_floor"][1]
                              - length * O["lwir_span"][1] * q)]).T


def event(sample, target):
    if target == 0:
        return sample > THRESHOLDS[target]
    return sample < THRESHOLDS[target]


def baseline(arrays, result):
    sys.path[:0] = [str(RESEARCH / "m07"), str(RESEARCH / "m05")]
    from estimate import GRID, model, observation
    from forward import CASES
    from environment import Field, transition

    with (RESEARCH / P["issue_fixture"]).open(newline="") as stream:
        issue, = csv.DictReader(stream)
    require(issue == result["issue"]["row"], "issue identity mismatch")
    settings, reasons = observation(issue, CASES[issue["case"]], P["issue_method"])
    require(bool(settings) and not reasons, "issue contract refusal")
    logs = [-sum(((value - predicted[index]) / noise) ** 2
                 for index, value, noise in settings) / 2 for predicted in model(issue["case"])]
    errors = {
        "likelihood": compare(logs, arrays["logs"], "M07 likelihood", 1e-10),
        "likelihood_grid": compare(GRID, arrays["grid"], "M07 grid"),
    }
    rng = random.Random(C["bank_seed"])
    paths = []
    coordinates = [[feature(latent_x(x, t)) for x in X] for t in H]
    frozen = Field(C["period_m"], tuple(C["weights"]))
    basis_error = 0.0
    transition_error = 0.0
    quadrature_delta = {"16_to_32": 0.0, "32_to_64": 0.0, "16_to_64": 0.0}
    for cols, t in zip(coordinates, H, strict=True):
        basis_error = max(basis_error, compare(
            cols, [frozen.basis(x, t, C["velocity_m_s"]) for x in X], "M05 basis"))
    for t0, t1 in zip(H, H[1:]):
        dt = t1 - t0
        rho = math.exp(-dt / C["tau_s"])
        innovation_variance = C["sigma"] ** 2 * (1 - rho ** 2)
        decay, scale = transition(dt, C["tau_s"], C["sigma"])
        transition_error = max(transition_error, compare(
            [decay, scale ** 2], [rho, innovation_variance], "OU exact moments"))
    for n in range(C["bank_size"]):
        coef = [rng.gauss(0, C["sigma"]) for _ in range(5)]
        row = []
        for j, t in enumerate(H):
            if j:
                rho = math.exp(-(t - H[j - 1]) / C["tau_s"])
                sd = C["sigma"] * math.sqrt(1 - rho * rho)
                coef = [rho * value + sd * rng.gauss(0, 1) for value in coef]

            def mean_at(features):
                return math.fsum(1 / (1 + math.exp(-math.fsum(
                    a * b for a, b in zip(coef, col, strict=True))))
                                 for col in features) / len(features)

            burden = mean_at(coordinates[j])
            row.append(burden)
            if n < 32:
                dense = []
                for segments in (32, 64):
                    fine = [feature(latent_x((i + 0.5) * C["length_m"] / segments, t))
                            for i in range(segments)]
                    dense.append(mean_at(fine))
                for key, error in zip(quadrature_delta, (abs(dense[0] - burden),
                                      abs(dense[1] - dense[0]), abs(dense[1] - burden)), strict=True):
                    quadrature_delta[key] = max(quadrature_delta[key], error)
        paths.append(row)

    maximum = max(logs)
    weights = [math.exp(np.interp(row[0], GRID, logs) - maximum) for row in paths]
    ess = math.fsum(weights) ** 2 / math.fsum(w * w for w in weights)
    draws = []
    for col in zip(*paths, strict=True):
        ordered = sorted(zip(col, weights, strict=True), key=lambda row: row[0])
        cdf = tuple(accumulate(w for _, w in ordered))
        size = C["marginal_size"]
        draws.append([ordered[bisect_left(cdf, (i + 0.5) * cdf[-1] / size)][0]
                      for i in range(size)])
    errors.update({
        "basis": basis_error,
        "exact_transition": transition_error,
        "all_operational_paths": compare(paths, arrays["operational_paths"], "frozen M08 paths"),
        "all_operational_draws": compare(draws, arrays["operational_marginals"], "frozen M08 draws"),
        "operational_ess": compare(ess, result["issue"]["ess"], "frozen ESS", 1e-10),
        "diagnostic_max_midpoint_refinement": quadrature_delta,
        "operational_marginal_sha256": sha256(arrays["operational_marginals"].tobytes()).hexdigest(),
    })
    return errors


def impulse(initial, noises, j, tau):
    output = initial * math.exp(-H[j] / tau)
    for k in range(j):
        dt = H[k + 1] - H[k]
        gain = math.sqrt(1 - math.exp(-2 * dt / tau)) * math.exp(-(H[j] - H[k + 1]) / tau)
        output += gain * noises[k]
    return output


def replay(init, seed):
    r = np.random.default_rng(seed)
    aux = r.standard_normal(init.shape)
    z, w, u = [], [], []
    for _ in H[1:]:
        z.append(r.normal(size=init.shape))
        w.append(r.normal(size=init.shape))
        u.append(r.uniform(size=len(init)))
    a = P["laws"]["switching"]
    b = P["laws"]["multiscale"]
    f, g = math.sqrt(b["fast_variance_fraction"]), math.sqrt(1 - b["fast_variance_fraction"])
    previous = 0
    sign = np.ones(len(init))
    path = np.empty((4, len(init), len(H)))
    means = np.empty_like(path)
    probes = np.empty((4, len(init), len(COORDS)))
    for j, t in enumerate(H):
        indices = [i for i, (_, _, time) in enumerate(COORDS) if time == t]
        coordinates = [(x, 0) for x in X] + [(COORDS[i][0], COORDS[i][1]) for i in indices]
        if j:
            chance = (1 - math.exp(-2 * a["flip_rate_s_inv"] * (t - previous))) / 2
            sign = np.where(u[j - 1] < chance, -sign, sign)
        previous = t
        longitudinal = np.array([feature(latent_x(x, t)) for x, _ in coordinates])
        angle = np.array([phi(latent_x(x, t), y) for x, y in coordinates])
        stationary = np.einsum("nk,pk->np", impulse(init, z, j, C["tau_s"]), longitudinal)
        secondary = np.einsum("nk,pk->np", impulse(aux, w, j, C["tau_s"]), longitudinal)
        switching = np.einsum("nk,pk->np", impulse(init, z, j, a["carrier_tau_s"]), longitudinal)
        fast = impulse(f * init + g * aux, [f * x + g * y for x, y in zip(z, w)],
                       j, b["fast_tau_s"])
        slow = impulse(g * init - f * aux, [g * x - f * y for x, y in zip(z, w)],
                       j, b["slow_tau_s"])
        multi = np.einsum("nk,pk->np", f * fast + g * slow, longitudinal)
        for i, values in enumerate([stationary, stationary * np.cos(angle) + secondary * np.sin(angle),
                                    switching * sign[:, None], multi]):
            require(j != 0 or np.max(np.abs(values[:, :SEGMENTS] - stationary[:, :SEGMENTS])) < TOL,
                    "analytical issue equality failed")
            probes[i][:, indices] = values[:, SEGMENTS:]
            ray = values[:, :SEGMENTS]
            path[i, :, j] = np.add.reduce(1 / (1 + np.exp(-ray)), axis=1) / SEGMENTS
            means[i, :, j] = np.add.reduce(ray, axis=1) / SEGMENTS
    return path, means, probes, np.array(z)[:, :, 0]


def weight_check(x, grid, logs):
    i = np.searchsorted(grid, x) - 1
    i = np.clip(i, 0, len(grid) - 2)
    fraction = np.clip((x - grid[i]) / (grid[i + 1] - grid[i]), 0, 1)
    return np.exp((1 - fraction) * logs[i] + fraction * logs[i + 1] - max(logs))


def roster_and_paths(arrays, result):
    grid, logs = arrays["grid"], arrays["logs"]
    initial = np.random.default_rng(P["forecast_seed"]).normal(size=(P["forecast_size"], 5))
    bank, latent, probes, step = replay(initial, P["forecast_seed"] + 1_000_000)
    exact_mass = weight_check(bank[0, :, 0], grid, logs)
    rng = np.random.default_rng(P["truth_seed"])
    candidates = rng.normal(size=(P["truth_proposal_count"], 5))
    features = np.array([feature(x) for x in X])
    ray = np.einsum("nk,pk->np", candidates, features)
    issue = np.mean(1 / (1 + np.exp(-ray)), axis=1)
    accepted = np.flatnonzero(rng.uniform(size=len(candidates)) < weight_check(issue, grid, logs))
    roster = accepted[:P["truth_size"]]
    require(np.array_equal(roster, arrays["truth_roster"]) and len(roster) == P["truth_size"],
            "rejection sample roster mismatch")
    require(len(accepted) == result["truth_proposals_accepted"], "acceptance count mismatch")
    truth, _, _, _ = replay(candidates[roster], P["truth_future_seed"])
    require(len({tuple(row) for row in np.vstack([initial, candidates[roster]])})
            == len(initial) + len(roster), "duplicate or shared starting states")
    require(all(np.array_equal(armed[:, :, 0], np.broadcast_to(
        armed[0, :, 0], armed.shape[:2])) for armed in (arrays["bank"], arrays["truth"])),
            "exact issue-burden identity failed")
    return {
        "bank": compare(bank, arrays["bank"], "independent bank"),
        "latent": compare(latent, arrays["latent"], "independent ray"),
        "probe": compare(probes, arrays["probe"], "independent probes"),
        "innovations": compare(step, arrays["step"], "independent innovations"),
        "posterior_weights": compare(exact_mass, arrays["mass"], "independent issue weights"),
        "truth": compare(truth, arrays["truth"], "independent truth"),
    }


def same_tail_with_correlation(r, q):
    nodes, weights = np.polynomial.legendre.leggauss(64)
    x = q + (9 - q) / 2 * (nodes + 1)
    y = (q - x * r) / math.sqrt(1 - r * r)
    integrand = np.exp(-x * x / 2) / math.sqrt(math.tau)
    upper = np.array([0.5 * math.erfc(v / math.sqrt(2)) for v in y])
    return float(np.dot(weights, integrand * upper) * (9 - q) / (2 * 0.1))


def moments(arrays, result):
    p = P["tolerances"]
    innovations = arrays["step"]
    metrics = {
        "transition_innovation_means": compare(innovations.mean(axis=1), np.zeros(len(innovations)),
                                               "standardized OU conditional mean", p["transition_mean"]),
        "transition_innovation_second_moments": compare(np.mean(innovations ** 2, axis=1),
                                                        np.ones(len(innovations)),
                                                        "OU innovation second moment",
                                                        p["transition_second_moment"]),
    }
    stencil = [[x, y, t] for t in H for y in (-2, 0, 2) for x in (-4, 0, 5, 10)]
    decile = P["point_standard_normal_decile"]
    issue_high = arrays["probe"][0, :, 0] > decile
    reference_future = arrays["probe"][0, issue_high, :len(H)]
    for i, arm in enumerate(NAMES):
        probes = arrays["probe"][i]
        matrix = np.array([[cov_func(a, b, arm) for b in COORDS] for a in COORDS])
        info = result["prior_diagnostics"][i]
        q = decile
        require(np.array_equal(issue_high, probes[:, 0] > q), "point event roster mismatch")
        measured = probes[issue_high, :len(H)]
        tail = np.array([[float(np.mean(row > q)) for row in measured.T],
                         [float(np.mean(row < -q)) for row in measured.T]])
        expected = [[1.0], [0.0]]
        for j, t in enumerate(H[1:], 1):
            rho = matrix[0, j]
            if arm == "switching":
                switch = P["laws"][arm]
                odd = (1 - math.exp(-2 * switch["flip_rate_s_inv"] * t)) / 2
                rho = cov_func(COORDS[0], COORDS[j], "frozen") * math.exp(
                    t * (1 / C["tau_s"] - 1 / switch["carrier_tau_s"]))
            else:
                odd = 0.0
            upper = same_tail_with_correlation(rho, q)
            lower = same_tail_with_correlation(-rho, q)
            expected[0].append((1 - odd) * upper + odd * lower)
            expected[1].append((1 - odd) * lower + odd * upper)
        metrics[arm] = {
            "probe_psd_min_eigenvalue": psd(matrix),
            "stencil_psd_min_eigenvalue": psd([[cov_func(a, b, arm) for b in stencil]
                                                for a in stencil]),
            "covariance_implementation_error": compare(info["point_covariance_exact"], matrix,
                                                        "analytic covariance"),
            "point_mean_error": compare(probes.mean(axis=0), np.zeros(len(COORDS)), "point mean",
                                        p["point_mean"]),
            "point_second_moment_error": compare(np.mean(probes ** 2, axis=0), np.ones(len(COORDS)),
                                                 "point second moment", p["point_second_moment"]),
            "point_covariance_error": compare(np.cov(probes.T), matrix, "sample covariance",
                                               p["point_covariance"]),
            "persistent_tail_probability_error": compare(tail, expected, "finite-decile persistence",
                                                         p["event_probability"]),
            "expected_finite_decile_persistence": expected,
            "reported_persistence_error": compare(tail, info["point_persistence"], "reported tails"),
            "paired_tail_difference_intervals": limits(np.stack([
                (measured > q).astype(float) - (reference_future > q),
                (measured < -q).astype(float) - (reference_future < -q),
            ], axis=1)).tolist(),
            "tail_reference_rows": int(issue_high.sum()),
        }
        analytic_ray = [
            sum(cov_func((x, 0, t), (y, 0, t), arm) for x in X for y in X) / SEGMENTS ** 2
            for t in H]
        metrics[arm]["ray_latent_variance_error"] = compare(
            info["prior_latent_ray_mean_variance"], analytic_ray, "aggregation variance",
            p["point_covariance"])
    return metrics


def quantile(col, w, levels):
    ix = np.lexsort((np.arange(len(col)), col))
    cumulative = np.add.accumulate(w[ix]).tolist()
    return np.array([col[ix[bisect_left(cumulative, level * cumulative[-1])]] for level in levels])


def summarize(paths, w):
    quantiles, means, variances, events, widths = [], [], [], [], []
    for col in paths.T:
        qs = quantile(col, w, P["central_interval"][:1] + [0.5] + P["central_interval"][1:])
        targets = optical_array(col)
        mean = np.average(targets, weights=w, axis=0)
        means.append(mean)
        variances.append(np.average((targets - mean) ** 2, weights=w, axis=0))
        quantiles.append([optical(qs[0]), optical(qs[1]), optical(qs[-1])])
        events.append([np.average(event(targets[:, j], j), weights=w) for j in range(3)])
        widths.append(qs[-1] - qs[0])
    q = np.array(quantiles).transpose((1, 0, 2))
    q[:, :, 1:] = q[::-1, :, 1:]
    return {"mean": np.array(means), "variance": np.array(variances), "quantiles": q,
            "event": np.array(events), "width": np.array(widths)}


def as_vector(summary):
    return np.c_[summary["mean"][:, 0], summary["event"][:, 1:],
                 summary["width"]]


def limits(rows):
    n = len(rows)
    mean = np.add.reduce(rows, axis=0) / n
    sd = np.sqrt(np.add.reduce((rows - mean) ** 2, axis=0) / (n - 1))
    se = sd / math.sqrt(n)
    k = P["interval_critical"]
    return np.array([mean, se, mean - k * se, mean + k * se])


def skill(draws, truth):
    output = np.zeros((len(truth), 3, len(H), 3))
    for h, burden in enumerate(truth.T):
        obs = optical_array(burden)
        for tgt in range(3):
            sample = draws[:, h, tgt]
            y = obs[:, tgt]
            n = len(sample)
            half_spread = np.sum(np.abs(sample - sample[:, None])) / (2 * n * n)
            prefix = np.r_[0, np.cumsum(sample)]
            rank = np.searchsorted(sample, y)
            absolute = ((2 * rank - n) * y + prefix[-1] - 2 * prefix[rank]) / n
            output[:, 0, h, tgt] = absolute - half_spread
            output[:, 1, h, tgt] = (event(sample, tgt).mean() - event(y, tgt)) ** 2
            lo, hi = [math.ceil(prob * n) - 1 for prob in P["central_interval"]]
            output[:, 2, h, tgt] = (sample[lo] <= y) & (y <= sample[hi])
    return output


def forecasts(arrays, result):
    bank, weight, truth = (arrays[name] for name in ("bank", "mass", "truth"))
    prefixes, suffix = P["convergence_prefix_sizes"], []
    levels = [(i + 0.5) / C["marginal_size"] for i in range(C["marginal_size"])]
    max_draw, max_score, max_summary = 0.0, 0.0, 0.0
    for j, n in enumerate(prefixes):
        reports = [summarize(path[:n], weight[:n]) for path in bank]
        vector = np.array([as_vector(item) for item in reports])
        suffix.append(vector - vector[0])
        sample = [np.array([np.sort(optical_array(quantile(col[:n], weight[:n], levels)), axis=0)
                            for col in path.T]).transpose((1, 0, 2)) for path in bank]
        max_draw = max(max_draw, compare(sample, arrays["draws"][j], "128 forecast draws"))
        crps_gain = []
        for i, name in enumerate(NAMES):
            c0, c1 = skill(sample[0], truth[i]), skill(sample[i], truth[i])
            delta = limits(c0 - c1)
            crps_gain.append(delta[:, 0, :, 0])
            if n == prefixes[-1]:
                max_score = max(max_score, compare(delta, result["scores_gain_intervals"][i],
                                                   f"paired score interval {name}"))
                max_score = max(max_score, compare([limits(c0), limits(c1)],
                                                   result["scores_baseline_and_aware"][i],
                                                   f"forecast quality {name}"))
                for key, expected in result["forecast_summaries"][i].items():
                    max_summary = max(max_summary, compare(reports[i][key], expected, key))
        max_score = max(max_score, compare(crps_gain, result["scores_gain_by_prefix"][j],
                                           "prefix CRPS gain"))
    batches = P["forecast_batches"]
    chunk = len(weight) // batches
    vector = np.array([[as_vector(summarize(path[i:i + chunk], weight[i:i + chunk]))
                        for path in bank] for i in range(0, len(weight), chunk)])
    intervals = limits(vector - vector[:, :1])
    refinement = np.abs(suffix[-1] - suffix[-2])
    h = H.index(P["primary_horizon_s"])
    margins = [P["material_absolute"][key] for key in result["forecast_contrast_metrics"]]
    shift = (((intervals[2, :, h] > margins) | (intervals[3, :, h] < -np.array(margins)))
             & (refinement[:, h] <= P["tolerances"]["convergence"]))
    gains = np.array(result["scores_gain_intervals"])
    scored = gains[:, 2, 0, h, 0] > P["material_absolute"]["crps_gain"]
    require(np.array_equal(shift, result["material_shift"]), "material shift rule mismatch")
    require(np.array_equal(scored, result["material_crps_gain"]), "material score rule mismatch")
    for i in range(len(NAMES)):
        diagnostic = result["prior_diagnostics"][i]
        ray = arrays["latent"][i]
        mean = np.average(ray, axis=0, weights=weight)
        for key, calculated in [
            ("prior_burden_variance", np.var(bank[i], axis=0)),
            ("prior_latent_ray_mean_variance", np.var(ray, axis=0)),
            ("conditional_latent_ray_mean_variance",
             np.average((ray - mean) ** 2, axis=0, weights=weight)),
            ("issue_to_future_burden_correlation_unc",
             [np.corrcoef(bank[i, :, 0], col)[0, 1] for col in bank[i].T]),
        ]:
            compare(calculated, diagnostic[key], key)
    compare(weight.sum() ** 2 / np.square(weight).sum(), result["bank_ess"], "bank ESS", 1e-10)
    return {
        "marginal_draw_error": max_draw,
        "score_coverage_uncertainty_error": max_score,
        "summaries_error": max_summary,
        "contrasts_error": compare(suffix, result["forecast_contrast_by_prefix"], "bank contrast"),
        "refinement_error": compare(refinement, result["forecast_contrast_refinement"], "refinement"),
        "forecast_bank_uncertainty_error": compare(intervals, result["forecast_contrast_batch_interval"],
                                                  "bank intervals"),
        "decision": ("IDENTIFIABILITY LIMIT IDENTIFIED" if shift.any() or scored.any()
                     else "NO MATERIAL SENSITIVITY RESOLVED"),
    }


def refusal(fn, label):
    try:
        fn()
    except (ValueError, FloatingPointError):
        return label
    raise ValueError(f"negative control accepted {label}")


def controls(arrays):
    from run_study import require_roster
    from laws import logistic, ou, project

    rows = np.random.default_rng(0).normal(size=(512, 5))
    limited, _, probe, _ = project(1, rows, spatial=False, switching=False, multiscale=False)
    for i in range(1, len(NAMES)):
        compare(limited[i], limited[0], f"{NAMES[i]} limiting path")
        compare(probe[i], probe[0], f"{NAMES[i]} limiting probe")
    compare(logistic(np.array([-1000.0, 1000.0])), [0, 1], "bounded extreme logistic")
    dt = 1e-14
    _, scale = ou(dt, C["tau_s"])
    require(abs(scale ** 2 / (2 * dt / C["tau_s"]) - 1) < 1e-13, "tiny-step cancellation")
    bad_baseline = arrays["operational_marginals"].copy()
    bad_baseline[1, 3] += 0.001
    return [
        refusal(lambda: psd([[1, 0.5], [0.25, 1]]), "asymmetric covariance rejected"),
        refusal(lambda: psd([[1, 1.1], [1.1, 1]]), "indefinite covariance rejected"),
        refusal(lambda: psd([[1, math.nan], [math.nan, 1]]), "nonfinite covariance rejected"),
        refusal(lambda: require_roster([1, 1], rows[:2], 2), "duplicate identifier rejected"),
        refusal(lambda: require_roster([1, 2], rows[[0, 0]], 2), "duplicate realization rejected"),
        refusal(lambda: logistic(np.array([math.inf])), "nonfinite field rejected"),
        refusal(lambda: ou(2, -1), "negative timescale rejected"),
        refusal(lambda: ou(math.nan, 6), "nonfinite timestep rejected"),
        refusal(lambda: compare(bad_baseline, arrays["operational_marginals"], "mutated baseline"),
                "mutated baseline rejected"),
        "extreme logistic and tiny OU step passed",
        "all three frozen-law limits passed",
    ]


def main(path, repeated, output):
    pins = {}
    for row in (HOME / "sources.sha256").read_text().splitlines():
        expected, name = row.split()
        require(expected == sha(RESEARCH / name), f"source hash mismatch {name}")
        pins[name] = expected
    hashes = {}
    for name in ("results.json", "arrays.npz"):
        hashes[name] = sha(path / name)
        require(hashes[name] == sha(repeated / name), f"byte reproducibility failed {name}")
    result = json.loads((path / "results.json").read_text())
    require(result["pins"] == pins, "source pin registry mismatch")
    require(result["lock_sha256"] == sha(HOME / "protocol.json"), "protocol hash mismatch")
    with np.load(path / "arrays.npz", allow_pickle=False) as evidence:
        arrays = dict(evidence)
    findings = {
        "input_sha256": hashes,
        "byte_identical_repeat": True,
        "operational_baseline": baseline(arrays, result),
        "independent_replay_max_error": roster_and_paths(arrays, result),
        "moments": moments(arrays, result),
        "forecast_audit": forecasts(arrays, result),
        "controls": controls(arrays),
        "result": "PASS",
    }
    require(findings["forecast_audit"]["decision"] == result["disposition_if_audit_passes"],
            "disposition mismatch")
    output.write_text(json.dumps(findings, allow_nan=False, indent=2) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    parser.add_argument("repeat", type=Path)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    main(args.evidence, args.repeat, args.output)
