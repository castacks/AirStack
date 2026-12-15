"""T82 population information and deterministic nonlinear forecast integration."""

import hashlib
import itertools
import json
from pathlib import Path
from statistics import NormalDist
import sys
from types import FunctionType

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tide-t81"))
from adapter import bank_orders, burden, dynamics, predict
from forward import CASES, context, ideal
from candidates import candidates
from model import SpectralOU
from scores import quantile
from test_equivalence import issue_rows

PROTOCOL_SHA = "08c59fd40081d43b4c0173fd9739b53b29efa82f4e289ffc1e66401056a6b0b9"
BASE = 1 / 6
SCALES = np.array([BASE, .4, 1])
LOCAL = (BASE, .4, .5)
ARMS = {"C00": (BASE, 0, 0), "C10": (BASE, .4, 0),
        "C01": (BASE, 0, 1), "C11": (BASE, .4, 1)}
TIMES = np.array([0, 1, 2, 4, 8, 16])
GEOMETRIES = {"10": (10,), "point+10": (0, 10), "4+10": (4, 10), "10+24": (10, 24)}
ORIGINAL = np.r_[candidates()["C00"].positive_powers, 0., 0.]
DELTA = np.array(candidates()["C01"].positive_powers) - ORIGINAL
K = 2 * np.pi * np.arange(1, 5) / 64
Z = K ** (2 / 3)


def model(parameters):
    rate, beta, alpha = parameters
    if not 0 <= alpha <= 1:
        raise ValueError("redistribution fraction outside [0, 1]")
    return SpectralOU(64, 1, rate, beta, .2, tuple(ORIGINAL + alpha * DELTA))


def transfer(k, length, center=5, integral=False):
    """Point (length 0) or centered longitudinal average/integral."""
    scale = length if integral else 1
    return scale * np.exp(1j * k * center) * np.sinc(k * length / (2 * np.pi))


def covariance(parameters, lengths, sd, rho, *, integral=False, sweeping=None):
    """Population covariance, analytical derivatives, and modal transfer."""
    rate, beta, alpha = parameters
    power = ORIGINAL + alpha * DELTA
    lag = np.repeat(TIMES, len(lengths))
    lag = lag[:, None] - lag[None, :]
    absolute = np.abs(lag)
    response = np.array([transfer(K, h) for h in lengths])
    response = np.tile(response, (len(TIMES), 1))
    phase = response[:, None, :] * response[None, :, :].conj() * np.exp(-1j * lag[..., None] * K)
    decay = (np.exp(-absolute[..., None] * (rate + beta * Z)) if sweeping is None
             else np.exp(-.5 * (sweeping * lag[..., None] * K)**2))
    modal = 2 * np.real(phase) * decay
    dc = .2 * np.exp(-rate * absolute)
    signal = dc + modal @ power
    noise = sd**2 * np.kron(np.eye(len(TIMES)), (1 - rho) * np.eye(len(lengths)) + rho)
    rate_jac = (-absolute * signal, -absolute * (modal @ (power * Z)))
    if sweeping is not None:
        rate_jac = (-absolute * dc, np.zeros_like(dc))
    derivatives = np.array([*rate_jac, modal @ DELTA, 2 * noise])
    if integral:
        units = np.tile([max(h, 1) for h in lengths], len(TIMES))
        scaling = np.outer(units, units)
        return (signal + noise) * scaling, derivatives * scaling
    return signal + noise, derivatives


def whiten(matrix, derivatives):
    factor = np.linalg.cholesky(matrix)
    return np.array([np.linalg.solve(factor, np.linalg.solve(factor, d).T).T
                     for d in derivatives])


def information(matrix, derivatives, scales):
    """Gaussian covariance information and 64-block CR lower bounds."""
    columns = whiten(matrix, derivatives).reshape(len(scales), -1).T * scales / np.sqrt(2)
    _, singular, directions = np.linalg.svd(columns, full_matrices=False)
    rank = int(np.count_nonzero(singular > singular[0] * 1e-9))
    if rank != len(scales):
        return {"rank": rank, "sensitivity_singular_values": singular.tolist()}
    uncertainty = (directions.T / singular**2) @ directions / 64
    se = np.sqrt(uncertainty.diagonal())
    return {"rank": rank, "fisher_condition": float((singular[0] / singular[-1])**2),
            "sensitivity_singular_values": singular.tolist(),
            "scaled_se_64": se.tolist(), "correlation": (uncertainty / np.outer(se, se)).tolist(),
            "weakest_scaled_direction": directions[-1].tolist()}


def kl(reference, candidate):
    """KL of centered Gaussian laws."""
    factor = np.linalg.cholesky(candidate)
    whitened = np.linalg.solve(factor, np.linalg.solve(factor, reference).T).T
    eig = np.linalg.eigvalsh(whitened)
    return float(np.sum(eig - 1 - np.log(eig)) / 2)


def geometry_results():
    result = {}
    grid = list(itertools.product([.10, .13333333333333333, BASE, .20, .23333333333333334],
                                  [0, .2, .4, .6, .8], [0, .25, .5, .75, 1]))
    for label, lengths in GEOMETRIES.items():
        table = {}
        for sd, rho in itertools.product([.15, .30], [0, .5]):
            matrix, jac = covariance(LOCAL, lengths, sd, rho)
            table[f"{sd}/{rho}"] = {
                "unknown_spectrum": information(matrix, jac[:3], SCALES),
                "known_spectrum": information(matrix, jac[:2], SCALES[:2]),
                "unknown_spectrum_and_noise_scale": information(matrix, jac, np.r_[SCALES, 1]),
            }
        bank = [covariance(p, lengths, .15, .5)[0] for p in grid]
        recovery = {}
        for label_truth, truth in {**ARMS, "RS": ARMS["C00"]}.items():
            observed = covariance(truth, lengths, .15, .5,
                                  sweeping=.8 if label_truth == "RS" else None)[0]
            costs = np.array([kl(observed, trial) for trial in bank])
            best = int(costs.argmin())
            near = np.array(grid)[128 * (costs - costs[best]) <= 3.84]
            recovery[label_truth] = {"optimum": grid[best], "kl_at_optimum": costs[best],
                "near_optimum_ranges": np.column_stack((near.min(axis=0), near.max(axis=0))).tolist(),
                "near_optimum_count": len(near),
                "constant_rate_kl_cost": float(costs[np.asarray(grid)[:, 1] == 0].min() - costs[best])}
        result[label] = {"lengths_m": lengths, "power_transfer": [
            (np.abs(transfer(K, length))**2).tolist() for length in lengths],
            "information": table, "population_recovery": recovery}
    return result


def conditional(mean_y, mean_z, yy, zy, zz, values):
    gain = np.linalg.solve(yy, zy.T).T
    return mean_z + gain @ (values - mean_y), zz - gain @ zy.T


def conditional_derivative(yy, zy, dyy, dzy, dzz, residual):
    """Fixed-mean conditional derivatives for one parameter."""
    gain = np.linalg.solve(yy, zy.T).T
    dgain = np.linalg.solve(yy, (dzy - gain @ dyy).T).T
    return dgain @ residual, dzz - dgain @ zy.T - gain @ dzy.T


def normal_nodes(start, count):
    """Deterministic Halton Gaussian integration nodes, no random histories."""
    primes = (2, 3, 5, 7, 11, 13, 17, 19, 23, 29, 31, 37, 41, 43, 47, 53, 59, 61)
    prob = NormalDist()
    columns = []
    for base in primes:
        indices = np.arange(start, start + count)
        values = np.zeros(count)
        scale = 1 / base
        while indices.any():
            values += scale * (indices % base)
            indices //= base
            scale /= base
        columns.append([prob.inv_cdf(p) for p in values])
    return np.array(columns).T


def quadrature_marginals(parameters, nodes):
    """Each column couples its issue state to one future marginal."""
    spectral = model(parameters)
    issue = nodes[:, :9] * np.sqrt(spectral.diagonal)
    result = [burden(spectral, issue)]
    for horizon in dynamics.HORIZONS[1:]:
        transition, innovation = spectral.transition(horizon)
        future = issue @ transition.T + nodes[:, 9:] * np.sqrt(innovation)
        result.append(burden(spectral, future))
    return np.column_stack(result)


def frozen_policy(paths):
    """Bind an integrated marginal bank while retaining T81/M08 policy."""
    orders = bank_orders(paths)
    bank = lambda tau, sigma: (paths, orders)
    return FunctionType(predict.forecast.__code__, dict(vars(predict), bank=bank),
                        predict.forecast.__name__)


def weighted_cdf_distance(forecast, truth, weights):
    """Expected CRPS against the weighted reference and its excess over self."""
    x = np.sort(forecast)
    j = np.argsort(truth)
    y = truth[j]
    edges = np.sort(np.r_[x, y])
    fx = np.searchsorted(x, edges[:-1], side="right") / len(x)
    gy = np.r_[0, np.cumsum(np.array(weights)[j])][np.searchsorted(y, edges[:-1], side="right")]
    widths = np.diff(edges)
    excess = np.sum(widths * (fx - gy)**2)
    return float(excess + np.sum(widths * gy * (1 - gy))), float(excess)


def summarize(policy, row, method):
    result = {}
    for h, status, flags, ess, samples in policy(row, method):
        entry = {"status": status, "flags": flags, "ess": ess}
        if samples:
            b = sorted(json.loads(samples))
            arr = np.array(b)
            targets = np.array([dynamics.targets(value) for value in b])
            entry |= {"burden_mean": float(arr.mean()), "burden_variance": float(arr.var()),
                      "burden_quantiles": [quantile(b, p) for p in (.025, .5, .975)],
                      "mean_targets": targets.mean(axis=0).tolist(),
                      "transmission_event_probabilities": [
                          float(np.mean(targets[:, 1] < dynamics.CONFIG["rgb_event_below"])),
                          float(np.mean(targets[:, 2] < dynamics.CONFIG["lwir_event_below"]))]}
        result[h] = entry
    return result


def forecast_results():
    nodes = normal_nodes(1, 4096)
    independent = normal_nodes(4097, 4096)
    rows = issue_rows()
    issue = rows["matched"]
    variants = {**ARMS, "C11_lambda": (.20, .4, 1),
                "C11_beta": (BASE, .20, 1), "C11_alpha": (BASE, .4, .75)}
    refs = {}
    logs, _ = predict.log_likelihood(issue, "joint")
    for name in ("C00", "C10"):
        support = quadrature_marginals(ARMS[name], independent)
        mass, ess = predict.weights(logs, support[:, 0])
        refs[name] = support, mass, ess
    result = {}
    issue_weights = {}
    for name, parameters in variants.items():
        paths = quadrature_marginals(parameters, nodes)
        policy = frozen_policy(paths)
        prefix = frozen_policy(paths[:2048])
        full = summarize(policy, issue, "joint")
        half = summarize(prefix, issue, "joint")
        issue_weights[name], _ = predict.weights(logs, paths[:, 0])
        result[name] = {
            "parameters": parameters, "matched": full,
            "missing": summarize(policy, rows["missing"], "joint"),
            "unknown_range": summarize(policy, rows["range_unknown"], "joint"),
            "persistence": summarize(policy, issue, "persistence"),
            "prefix_max_discrepancy": {
                key: max(float(np.max(abs(np.asarray(full[h][key]) - half[h][key])))
                         for h in dynamics.HORIZONS)
                for key in ("burden_mean", "burden_variance", "burden_quantiles",
                            "transmission_event_probabilities")},
            "expected_crps": {},
        }
        for method in ("joint", "persistence"):
            forecasts = list(policy(issue, method))
            result[name]["expected_crps"][method] = {
                ref: [weighted_cdf_distance(json.loads(row[-1]), truth[:, j], mass)
                      for j, row in enumerate(forecasts)] for ref, (truth, mass, _) in refs.items()}
    for name in variants:
        result[name]["issue_weight_total_variation_from_c00"] = float(
            np.sum(abs(np.array(issue_weights[name]) - issue_weights["C00"])) / 2)
    effects = {}
    for h in dynamics.HORIZONS:
        effects[h] = {}
        for key in ("burden_mean", "burden_variance", "burden_quantiles",
                    "transmission_event_probabilities"):
            a, b, c, d = (np.asarray(result[name]["matched"][h][key]) for name in ARMS)
            effects[h][key] = {"temporal_at_original": (b - a).tolist(),
                               "spatial_at_constant": (c - a).tolist(),
                               "interaction": ((d - c) - (b - a)).tolist()}
    return {"arms": result, "factorial_effects": effects,
            "reference_effective_quadrature_sizes": {name: entry[2] for name, entry in refs.items()}}


def issue_and_conditional_results():
    row = issue_rows()["matched"]
    admitted, excluded = predict.observation(row, CASES["matched"], "joint")
    args = context(CASES["matched"])
    step = 1e-5
    response = (np.array(ideal(*args, .5 + step)) - ideal(*args, .5 - step)) / (2 * step)
    precision = sum((response[i] / sd)**2 for i, _, sd in admitted)
    result = {}
    for name, lengths in GEOMETRIES.items():
        cov, jac = covariance(LOCAL, lengths, .15, .5)
        n = len(lengths)
        issue_cov = cov[:n, :n]
        # Choose the last observation geometry at the 4 s timestamp.
        idx = 4 * n - 1
        cross = cov[idx:idx + 1, :n]
        predictive = cov[idx:idx + 1, idx:idx + 1] - .15**2
        residual = np.full(n, .4)
        mean, variance = conditional(np.zeros(n), np.zeros(1), issue_cov, cross,
                                     predictive, residual)
        gradients = [conditional_derivative(issue_cov, cross, d[:n, :n],
                        d[idx:idx + 1, :n], d[idx:idx + 1, idx:idx + 1], residual)
                     for d in jac[:3]]
        result[name] = {"mean": float(mean[0]), "variance": float(variance[0, 0]),
                        "scaled_mean_derivatives": [float(a[0] * scale)
                                                     for (a, _), scale in zip(gradients, SCALES)],
                        "scaled_variance_derivatives": [float(b[0, 0] * scale)
                                                         for (_, b), scale in zip(gradients, SCALES)]}
    return {"m07": {"admitted_channel_indices": [i for i, _, _ in admitted],
                    "excluded": excluded, "burden_derivative": response.tolist(),
                    "local_burden_information": float(precision),
                    "maximum_local_rank_for_latent_state": 1,
                    "stationary_single_issue_temporal_information": 0},
            "linear_4s_conditional": result}


def run():
    if hashlib.sha256((HERE / "PROTOCOL.md").read_bytes()).hexdigest() != PROTOCOL_SHA:
        raise ValueError("T82 protocol hash mismatch")
    return {"protocol_sha256": PROTOCOL_SHA, "geometry": geometry_results(),
            "issue_and_conditional": issue_and_conditional_results(),
            "forecast": forecast_results()}


if __name__ == "__main__":
    print(json.dumps(run(), indent=2, allow_nan=False))
