"""T83 frozen-fixture comparisons and numerical integration checks."""

import hashlib
import json
from time import perf_counter

import numpy as np

from parameter_forecast import (ForecastBank, HERE, HORIZONS, dynamics, moments, normals,
                                predict, propagate, quantiles)
from test_equivalence import issue_rows

PROTOCOL_SHA = "3e77785d0d10dc26bb023e92b4c7fd01b805ae53e2d59a6671278df648248af1"
C00 = (1 / 6, 0, 0)
R1 = (1 / 6, .4, .5)
THRESHOLDS = {"mean": .002, "variance": .0001, "quantiles": .01, "events": .02}
CONDITIONS = ("rate_only", "linked_spectrum")


def curve(t, name):
    if name not in CONDITIONS:
        raise ValueError("unknown parameter curve")
    return (1 / 6 - .05 * t, .4 + .35 * t, .5 + .45 * t if name == "linked_spectrum" else .5)


def nodes(order, name):
    return [curve((2 * i + 1) / order - 1, name) for i in range(order)]


def policy_summary(rows):
    event_probs = []
    for _, _, _, _, samples in rows:
        if samples:
            targets = np.array([dynamics.targets(x) for x in json.loads(samples)])
            event_probs.append([np.mean(targets[:, 1] < dynamics.CONFIG["rgb_event_below"]),
                                np.mean(targets[:, 2] < dynamics.CONFIG["lwir_event_below"])])
    return {"status": [r[1] for r in rows], "flags": [r[2] for r in rows], "ess": rows[0][3],
            "events": np.array(event_probs)}


def evaluate(bank, rows, *, all_cases=False):
    joint, policy = bank.forecast(rows["matched"])
    summary = joint.summarize()
    summary["variance"] = summary["covariance"].diagonal()
    summary["evidence"] = joint.evidence_relative_to_grid_max
    summary["policy"] = policy_summary(policy)
    summary["events"] = summary["policy"]["events"]
    summary["posterior_parameter_mean"] = summary["parameter_weights"] @ bank.parameters
    if all_cases:
        summary["missing"] = policy_summary(bank.forecast(rows["missing"])[1])
        summary["unknown_range"] = policy_summary(bank.forecast(rows["range_unknown"])[1])
    return summary


def assess():
    if hashlib.sha256((HERE / "PROTOCOL.md").read_bytes()).hexdigest() != PROTOCOL_SHA:
        raise ValueError("T83 protocol hash mismatch")
    rows = issue_rows()
    options = {"paired_c00": [C00], "fixed_r1": [R1],
               **{name: nodes(9, name) for name in CONDITIONS}}
    primary = normals(83031, 8192)
    alternate = normals(83032, 8192)
    primary_cache = {}
    start = perf_counter()
    timings = {}

    def evaluate_nodes(parameters, draws, *, all_cases=False):
        stored = []
        for p in parameters:
            if draws is alternate:
                stored.append(propagate(p, draws))
            else:
                if p not in primary_cache:
                    primary_cache[p] = propagate(p, primary)
                stored.append(primary_cache[p][:len(draws)])
        return evaluate(ForecastBank(parameters, np.ones(len(parameters)), stored), rows,
                        all_cases=all_cases)

    results = {}
    for name, parameters in options.items():
        tick = perf_counter()
        results[name] = evaluate_nodes(parameters, primary, all_cases=True)
        timings[name] = perf_counter() - tick
    for name, result in results.items():
        parameters = options[name]
        half = evaluate_nodes(parameters, primary[:4096])
        second = evaluate_nodes(parameters, alternate)
        result["parameters"] = parameters
        result["integration_discrepancy"] = {}
        comparisons = {"half_draws": half, "independent_stream": second}
        if name in CONDITIONS:
            coarse = evaluate_nodes(nodes(3, name), primary)
            medium = evaluate_nodes(nodes(5, name), primary)
            comparisons["order_5"] = medium
            comparisons["order_3"] = coarse
        for tag, other in comparisons.items():
            result["integration_discrepancy"][tag] = {
                key: abs(result[key] - other[key]) for key in (*THRESHOLDS, "covariance", "between")}

    envelope = {}
    for name in CONDITIONS:
        parameters = [curve(-1, name), *options[name], curve(1, name)]
        values = [evaluate_nodes([p], primary) for p in parameters]
        envelope[name] = {"parameters": parameters,
            "ranges": {key: np.stack((np.min([v[key] for v in values], axis=0),
                                     np.max([v[key] for v in values], axis=0)), axis=-1)
                       for key in THRESHOLDS},
            "statuses": sorted({s for v in values for s in v["policy"]["status"]})}

    differences = {}
    for name in CONDITIONS:
        result, fixed = results[name], results["fixed_r1"]
        contrast = {}
        for key, threshold in THRESHOLDS.items():
            delta = result[key] - fixed[key]
            # A conservative per-entry bound adds numerical discrepancies
            # from both sides of a contrast.
            def error(item):
                return np.maximum.reduce([v[key] for tag, v in item["integration_discrepancy"].items()
                                          if tag != "order_3"])
            noise = error(result) + error(fixed)
            contrast[key] = {"difference": delta, "numerical_bound": noise,
                             "material": abs(delta) > np.maximum(threshold, noise)}
        differences[name] = contrast

    frozen_paths, _ = predict.bank(dynamics.CONFIG["tau_s"], dynamics.CONFIG["sigma"])
    frozen_paths = np.array(frozen_paths)
    frozen_rows = tuple(predict.forecast(rows["matched"], "joint"))
    logs, _ = predict.log_likelihood(rows["matched"], "joint")
    weights, _ = predict.weights(logs, frozen_paths[:, 0])
    mean, cov = moments(frozen_paths, np.asarray(weights))
    frozen = {"mean": mean, "covariance": cov, "variance": cov.diagonal(),
              "quantiles": quantiles(frozen_paths, np.asarray(weights)),
              "policy": policy_summary(frozen_rows)}
    return {"protocol_sha256": PROTOCOL_SHA, "horizons_s": HORIZONS,
            "frozen_c00": frozen, "forecasts": results, "finite_set_envelopes": envelope,
            "contrasts_to_fixed_r1": differences, "runtime_seconds": {
                "primary_forecasts_in_execution_order": timings, "total": perf_counter() - start}}


def jsonify(value):
    if isinstance(value, (np.ndarray, np.generic)):
        return value.tolist()
    raise TypeError(type(value).__name__)


if __name__ == "__main__":
    print(json.dumps(assess(), default=jsonify, indent=2, allow_nan=False))
