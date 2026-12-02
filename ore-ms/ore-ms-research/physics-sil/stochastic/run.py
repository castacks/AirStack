"""Execute the frozen T05 numerical and stochastic comparisons offline."""
import argparse
from hashlib import sha256
import json
import math
from pathlib import Path
from statistics import NormalDist
import sys

import numpy as np

import covariance

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
sys.path.insert(0, str(RESEARCH / "m06"))
import adapters


def load_pinned_config(name, expected):
    raw = (RESEARCH / name / "config.json").read_bytes()
    if sha256(raw).hexdigest() != expected:
        raise ValueError(f"{name} configuration pin mismatch")
    return json.loads(raw)


def exact_checks(plan, field, subject_config, joint):
    step_checks = []
    maximum = 0.0
    for sigma in (plan["wp04_stationary_sd"], field["burden_sigma"]):
        for step in plan["transition_steps_s"]:
            decay, sd = adapters.transition(step, field["burden_tau"], sigma)
            ref_decay, ref_var, quadrature = covariance.transition_reference(step, field["burden_tau"], sigma)
            error = max(abs(decay - ref_decay), abs(sd**2 - ref_var) + quadrature)
            maximum = max(maximum, error)
            step_checks.append({"step_s": step, "sigma": sigma, "decay": decay, "variance": sd**2,
                                "reference_decay": ref_decay, "reference_variance": ref_var,
                                "quadrature_error_estimate": quadrature, "discrepancy_bound": error})
    tau, sigma = field["burden_tau"], field["burden_sigma"]
    left_a, left_q = adapters.transition(2, tau, sigma)
    right_a, right_q = adapters.transition(4, tau, sigma)
    whole_a, whole_q = adapters.transition(6, tau, sigma)
    composition = max(abs(whole_a - left_a * right_a),
                      abs(whole_q**2 - (right_a * left_q)**2 - right_q**2))
    model = adapters.Field(field["period_m"], tuple(field["weights"]))
    points = plan["points"]
    speed = field["velocity_m_s"]
    basis = np.array([model.basis(x, t, speed) for _, t, x in points])
    wrapped = np.array([model.basis(x + field["period_m"], t, speed) for _, t, x in points])
    times = np.array([t for _, t, _ in points])
    recurse = np.exp(-abs(times[:, None] - times) / tau) * (basis @ basis.T) * sigma**2
    kernel_error = float(np.max(abs(recurse - joint)))
    wrap_error = float(np.max(abs(wrapped - basis)))
    interface_error, interface_rows = check_midpoints(subject_config, plan)
    limit = plan["exact_tolerance"]
    return {
        "verdict": "SUPPORTED" if max(maximum, composition, kernel_error, wrap_error, interface_error) <= limit
        else "CONTRADICTED",
        "steps": step_checks,
        "semigroup_error": composition, "kernel_error": kernel_error,
        "periodic_wrap_error": wrap_error, "m06_max_midpoint_burden_error": interface_error,
        "m06_midpoints_checked": interface_rows, "absolute_tolerance": limit,
    }


def check_midpoints(config, plan):
    field = config["field"]
    angle_scale = 2 * math.pi / field["period_m"]
    weights = field["weights"]
    length = float(config["segments"])  # 1 m bins through the native M06 adapter.
    maximum = 0.0
    count = 0
    for index in range(plan["integration_cases"]):
        seed = plan["subject_seed_start"] + index
        for t, coefficients, heat in adapters.snapshots(config, "stochastic", seed, plan["times_s"]):
            segments = adapters.segments(config, "stochastic", t, coefficients, heat, plan["origin_m"], 1., length)
            for bin_index, segment in enumerate(reversed(segments)):
                if (segment.lo_m, segment.hi_m, segment.z_m) != (bin_index, bin_index + 1,
                                                               plan["origin_m"] + bin_index + .5):
                    raise ValueError("M06 midpoint or path order changed")
                phase = angle_scale * (segment.z_m - field["velocity_m_s"] * t)
                dc, cos1, sin1, cos2, sin2 = coefficients
                latent = (math.sqrt(weights[0]) * dc + math.sqrt(weights[1]) *
                          (cos1 * math.cos(phase) + sin1 * math.sin(phase)) + math.sqrt(weights[2]) *
                          (cos2 * math.cos(2 * phase) + sin2 * math.sin(2 * phase)))
                maximum = max(maximum, abs(segment.burden - 1 / (1 + math.exp(-latent))))
                count += 1
    return maximum, count


def subject_samples(config, plan):
    field = config["field"]
    model = adapters.Field(field["period_m"], tuple(field["weights"]))
    points = plan["points"]
    basis = [model.basis(x, t, field["velocity_m_s"]) for _, t, x in points]
    out = np.empty((plan["cases_per_arm"], len(points)), dtype="<f8")
    for index in range(len(out)):
        seed = plan["subject_seed_start"] + index
        states = {t: burden for t, burden, _ in adapters.snapshots(config, "stochastic", seed, plan["times_s"])}
        out[index] = [adapters.evaluate(states[point[1]], b) for point, b in zip(points, basis, strict=True)]
    return out


def estimate(samples):
    return float(np.mean(samples)), float(np.std(samples, ddof=1) / math.sqrt(len(samples)))


def interval(delta, se, target, margin, critical):
    lower, upper = delta - critical * se, delta + critical * se
    if lower >= -margin and upper <= margin:
        status = "SUPPORTED"
    elif lower > margin or upper < -margin:
        status = "CONTRADICTED"
    else:
        status = "NOT YET TESTABLE"
    return {"estimate": target + delta, "target": target, "se": se, "delta_interval": [lower, upper],
            "margin": margin, "verdict": status}


def comparison(observations, expected, plan, controls):
    count = len(expected) * 3 + len(controls)
    critical = NormalDist().inv_cdf(1 - plan["family_alpha"] / (2 * count))
    margins = {key: plan["probability_margin"] if key.startswith("cdf_") or key == "coverage"
               else plan["moment_margin"] for key in expected}
    subject, reference = [{key: estimate(value) for key, value in arm.items()} for arm in observations]
    results = {"subject_vs_theory": {}, "reference_vs_theory": {}, "subject_minus_reference": {}}
    for key, target in expected.items():
        s, ss = subject[key]
        r, rs = reference[key]
        results["subject_vs_theory"][key] = interval(s - target, ss, target, margins[key], critical)
        results["reference_vs_theory"][key] = interval(r - target, rs, target, margins[key], critical)
        results["subject_minus_reference"][key] = interval(s - r, math.hypot(ss, rs), 0, margins[key], critical)
    negatives = {}
    for name, (key, sample) in controls.items():
        value, se = estimate(sample)
        negatives[name] = {"endpoint": key, "cases": len(sample),
                           **interval(value - expected[key], se, expected[key], margins[key], critical)}
    decisions = {row["verdict"] for table in results.values() for row in table.values()}
    if "CONTRADICTED" in decisions:
        verdict = "CONTRADICTED"
    elif decisions == {"SUPPORTED"} and all(r["verdict"] == "CONTRADICTED" for r in negatives.values()):
        verdict = "SUPPORTED"
    else:
        verdict = "NOT YET TESTABLE"
    return {"verdict": verdict, "family_size": count, "critical_value": critical,
            "contrasts": results, "negative_controls": negatives}


def run(output):
    plan = json.loads((HERE / "plan.json").read_text())
    m05 = load_pinned_config("m05", plan["m05_config_sha256"])
    m06 = load_pinned_config("m06", plan["m06_config_sha256"])
    field = m06["field"]
    baseline = next(arm for arm in m05["stationary_arms"] if arm["name"] == "baseline")
    slow = next(arm for arm in m05["stationary_arms"] if arm["name"] == "slow")
    if (baseline["tau_s"], baseline["sigma"], m05["period_m"], m05["weights"]) != (
            field["burden_tau"], field["burden_sigma"], field["period_m"], field["weights"]):
        raise ValueError("pinned M05 and M06 parameters disagree")
    output.mkdir(exist_ok=False, parents=True)
    cases = plan["cases_per_arm"]
    cov = covariance.standard_covariance(field, plan)
    expected = covariance.expected_endpoints(plan, cov)
    math_result = exact_checks(plan, field, m06, cov)
    reference = covariance.draw(cov, cases, plan["reference_seed"])
    no_advection = covariance.draw(covariance.standard_covariance(field, plan, velocity=0),
                                   cases, plan["no_advection_seed"])
    slow_ref = covariance.draw(covariance.standard_covariance(field, plan, tau=slow["tau_s"]),
                               cases, plan["slow_seed"])
    subject = subject_samples(m06, plan)
    for name, values in (("subject", subject), ("joint-reference", reference),
                         ("no-advection", no_advection), ("slow-tau", slow_ref)):
        if values.shape != (cases, len(plan["points"])) or not np.isfinite(values).all():
            raise ValueError(f"incomplete or invalid observation cohort for {name}")
        np.save(output / f"{name}.npy", values, allow_pickle=False)
    index = {point[0]: i for i, point in enumerate(plan["points"])}
    rho = math.exp(-plan["conditional_horizon_s"] / field["burden_tau"])
    negatives = {
        "no_advection": ("fixed_6", no_advection[:, index["start"]] * no_advection[:, index["fixed_6"]]),
        "slow_frozen_tau": ("comove_6", slow_ref[:, index["start"]] * slow_ref[:, index["comove_6"]]),
        "permuted_case_labels": ("comove_6", reference[::2, index["start"]] * reference[1::2, index["comove_6"]]),
        "understated_forecast_width": ("coverage", covariance.endpoint_scores(
            reference, plan, rho, plan["half_width_factor_control"])["coverage"]),
    }
    if {name: data[0] for name, data in negatives.items()} != plan["controls"]:
        raise ValueError("negative-control endpoint differs from plan")
    stochastic = comparison([covariance.endpoint_scores(v, plan, rho) for v in (subject, reference)],
                            expected, plan, negatives)
    tau_estimates = {}
    for arm in ("subject_vs_theory", "reference_vs_theory"):
        entry = stochastic["contrasts"][arm]["comove_6"]
        r = entry["estimate"]
        limits = [entry["target"] + x for x in entry["delta_interval"]]
        if 0 < limits[0] <= limits[1] < 1 and 0 < r < 1:
            tau_value = -plan["conditional_horizon_s"] / math.log(r)
            tau_estimates[arm] = {"estimate_s": tau_value,
                                  "interval_s": [-plan["conditional_horizon_s"] / math.log(x) for x in limits]}
    result = {"assignment": plan["assignment"], "cases_per_arm": cases, "mathematical": math_result,
              "independent_stochastic": stochastic, "co_moving_tau": tau_estimates,
              "isaac_native": {"verdict": "NOT YET TESTABLE", "native_state_samples": 0},
              "joint_covariance": cov.tolist(), "forecast_variance_6s": 1 - rho**2}
    (output / "result.json").write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    run(parser.parse_args().evidence)
