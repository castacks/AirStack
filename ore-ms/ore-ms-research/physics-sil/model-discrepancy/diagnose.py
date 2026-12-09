"""Evaluate only the analytic and retained-summary checks in the T59 lock."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
from statistics import NormalDist

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]


def read(path):
    return json.loads(path.read_bytes())


def tail_retention(rho, p, upper, panels, bound):
    q = NormalDist().inv_cdf(p)
    left, right = (-q, bound) if upper else (-bound, q)
    step = (right - left) / panels
    spread = math.sqrt(1 - rho * rho)

    def density(x):
        z = (q + rho * x) / spread if upper else (q - rho * x) / spread
        return math.exp(-x*x / 2) * math.erfc(-z / math.sqrt(2)) / (2 * math.sqrt(2 * math.pi))

    total = math.fsum((1 if i in (0, panels) else 4 if i % 2 else 2) * density(left + i*step)
                      for i in range(panels + 1))
    return total * step / (3*p)


def model_diagnostics(plan, config):
    def kernel(offset):
        return math.fsum(weight * math.cos(2*math.pi*k*offset/config["period_m"])
                         for k, weight in enumerate(config["weights"]))

    times = []
    for lag in plan["lag_s"]:
        advected = math.exp(-lag / config["tau_s"])
        fixed = advected * kernel(lag * config["velocity_m_s"])
        tails = []
        for p in plan["tail_probabilities"]:
            lower, upper = (tail_retention(fixed, p, tail, plan["numerical_checks"]["tail_primary_simpson_panels"],
                                           plan["numerical_checks"]["tail_primary_bound"])
                            for tail in (False, True))
            tails.append(dict(p=p, lower=lower, upper=upper, mean=(lower+upper)/2, difference=upper-lower))
        times.append(dict(lag_s=lag, fixed_world_correlation=fixed, comoving_correlation=advected, tails=tails))

    nodes, weights = np.polynomial.hermite.hermgauss(plan["numerical_checks"]["moment_primary_gauss_hermite_nodes"])
    nodes = nodes * math.sqrt(2)
    weights = weights / math.sqrt(math.pi)
    count = config["segments"]
    spacing = config["length_m"] / count
    probabilities = []
    for mode in plan["tau_modes"]:
        tau = config[mode]
        for horizon in plan["horizons_s"]:
            mean = plan["fixed_initial_point_latent"] * math.exp(-horizon/tau)
            variance = config["sigma"]**2 * -math.expm1(-2*horizon/tau)
            spread = math.sqrt(variance)

            def burden(x):
                return 1 / (1 + np.exp(-(mean + spread*x)))

            first = burden(nodes)
            center = float(weights @ first)
            covariances = []
            for separation in range(count):
                rho = kernel(separation * spacing)
                second = burden(rho * nodes[:, None] + math.sqrt(max(0, 1-rho**2))*nodes[None, :])
                covariances.append(float((weights*(first-center)) @ (second-center) @ weights))
            path_variance = (count*covariances[0] + 2*math.fsum((count-i)*covariances[i]
                                                              for i in range(1, count))) / count**2
            threshold = plan["point_burden_exceedance_threshold"]
            z = (math.log(threshold/(1-threshold))-mean) / spread
            probabilities.append(dict(tau_s=tau,horizon_s=horizon,latent_mean=mean,latent_variance=variance,
                                      point_and_path_burden_mean=center,point_burden_variance=covariances[0],
                                      path_burden_variance=path_variance,point_exceedance=math.erfc(z/math.sqrt(2))/2))
    return {"spatial_kernel": [{"offset_m": x, "correlation": kernel(x)} for x in plan["spatial_offsets_m"]],
            "temporal": times, "fixed_state_projection": probabilities}


def retained():
    t29 = read(ROOT / "physics-sil/les-stochastic-discrepancy/results.json")
    t34 = read(ROOT / "physics-sil/d12-width-forecast/results.json")
    t32 = read(ROOT / "physics-sil/spatial-covariance-forecast/results.json")
    t50 = (ROOT / "physics-sil/tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md").read_text()
    report = {}
    for name, primary in t29["primaries"].items():
        report[name] = {key: primary[key]["ci_97_5"] for key in ("single_member_bootstrap", "two_member_bootstrap")}
    report["t34"] = {"observed_spatial": t34["observed_spatial_contrast"],
                     "spatial_error_change": t34["spatial_error_difference"],
                     "crps_change": t34["crps_difference"], "intervals": t34["intervals"]}
    seed_rows, gate_rows = {}, {}
    for line in t50.splitlines():
        if re.match(r"^\| \d+ \|", line):
            fields = [field.strip() for field in line.strip("|").split("|")]
            seed = fields[0]
            if fields[-1].startswith("["):
                seed_rows[seed] = [[float(endpoint) for endpoint in cell.strip("[]").split(",")]
                                   for cell in fields[-2:]]
            else:
                gate_rows[seed] = fields[-1]
    interval = [min(band[0] for bands in seed_rows.values() for band in bands),
                max(band[1] for bands in seed_rows.values() for band in bands)]
    report["t50"] = dict(seeds=list(seed_rows), outer_interval_pp=interval,
                         failed_dependence_seeds=[seed for seed, gate in gate_rows.items() if gate == "Dependence"])
    report["t32_horizons"] = [
        {key: row[key] for key in ("condition","horizon","n","coverage","bias","sd","width","crps")}
        for row in t32["scores"] if row["target"] == "burden" and row["stratum"] == "all" and row["method"] == "joint"
    ]
    report["t32_primary"] = t32["primary"]["misspecified_minus_matched_simultaneous95"]
    report["m11_scalar_budget"] = read(ROOT / "m11/evidence/forecast_checks.json")["parameter_budget"]
    return report


def verify_original_bytes(root):
    manifest = read(ROOT / "physics-sil/public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json")
    source = manifest["sources"]["eth_plif"]
    artifacts = []
    for item in (*source["run_records"], *source["metadata"]):
        path = root / item["local_path"]
        if not path.is_file():
            artifacts.append({"file": item["local_path"], "status": "missing"})
            continue
        with path.open("rb") as f:
            digest = hashlib.file_digest(f, "sha256").hexdigest()
        if digest != item["sha256"] or path.stat().st_size != item["bytes"]:
            raise ValueError(f"T49 pin mismatch: {item['local_path']}")
        artifacts.append({"file": item["local_path"], "status": "matched", "sha256": digest, "bytes": item["bytes"]})
    return artifacts


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("t49", type=Path)
    args = parser.parse_args()
    print(json.dumps({
        "analytic": model_diagnostics(read(HERE / "PROTOCOL.json"), read(ROOT / "m08/config.json")),
        "retained": retained(), "eth_artifact_integrity_only": verify_original_bytes(args.t49),
    }, indent=2, sort_keys=True, allow_nan=False))
