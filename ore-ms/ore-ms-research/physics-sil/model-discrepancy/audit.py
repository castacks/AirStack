"""Reconstruct T59 equations with independent quadrature and audit retained arithmetic."""

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import statistics
import subprocess
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / "m05"))
from environment import Field, transition


def read(file):
    return json.loads(file.read_bytes())


def bound(actual, expected, tolerance, name):
    if abs(actual - expected) > tolerance:
        raise ValueError(f"{name}: {actual} differs from {expected} by more than {tolerance}")


def gaussian_tail_copula(rho, probability, panels):
    """Plackett identity integrated in angle, avoiding the endpoint singularity."""
    angle = math.asin(rho)
    q = statistics.NormalDist().inv_cdf(probability)
    step = angle / panels
    correction = math.fsum((1 if i in (0, panels) else 4 if i % 2 else 2)
                           * math.exp(-q*q/(1+math.sin(i*step))) for i in range(panels+1))
    return probability + step * correction / (6*math.pi*probability)


def normal_grid(panels, bound):
    step = 2*bound/panels
    for i in range(panels + 1):
        x = -bound + step*i
        factor = 1 if i in (0, panels) else 4 if i % 2 else 2
        yield x, factor*step*math.exp(-x*x/2)/(3*math.sqrt(2*math.pi))


def verified_model(analytic, config, plan):
    field = Field(config["period_m"], tuple(config["weights"]))
    cut = plan["numerical_checks"]
    exact = cut["absolute_model_reconciliation_tolerance"]
    numeric = cut["absolute_quadrature_audit_tolerance"]
    max_error = {"kernel_or_transition": 0.0, "tails": 0.0, "moments": 0.0}
    expected_projection = [(config[mode], h) for mode in plan["tau_modes"] for h in plan["horizons_s"]]
    if ([row["offset_m"] for row in analytic["spatial_kernel"]] != plan["spatial_offsets_m"]
            or [row["lag_s"] for row in analytic["temporal"]] != plan["lag_s"]
            or [(row["tau_s"], row["horizon_s"]) for row in analytic["fixed_state_projection"]]
            != expected_projection):
        raise ValueError("changed diagnostic roster")

    def check(value, expected, category, tolerance):
        bound(value, expected, tolerance, category)
        max_error[category] = max(max_error[category], abs(value-expected))

    def correlation(x, dt, velocity):
        return math.fsum(a*b for a,b in zip(field.basis(0),field.basis(x,dt,velocity),strict=True))

    for point in analytic["spatial_kernel"]:
        check(point["correlation"], correlation(point["offset_m"],0,0), "kernel_or_transition", exact)
    for row in analytic["temporal"]:
        lag = row["lag_s"]
        decay, _ = transition(lag, config["tau_s"], config["sigma"])
        rho = decay * correlation(0,lag,config["velocity_m_s"])
        check(row["fixed_world_correlation"], rho, "kernel_or_transition", exact)
        check(row["comoving_correlation"], decay, "kernel_or_transition", exact)
        if [value["p"] for value in row["tails"]] != plan["tail_probabilities"]:
            raise ValueError("changed tail roster")
        for value in row["tails"]:
            expected = gaussian_tail_copula(rho, value["p"], cut["tail_audit_plackett_panels"])
            for key in ("lower","upper","mean"):
                check(value[key], expected, "tails", numeric)
            check(value["difference"], 0, "tails", numeric)

    grid = tuple(normal_grid(cut["moment_audit_simpson_panels"], cut["moment_audit_normal_bound"]))
    count = config["segments"]
    spacing = config["length_m"]/count
    for row in analytic["fixed_state_projection"]:
        a, q = transition(row["horizon_s"], row["tau_s"], config["sigma"])
        mean = a * plan["fixed_initial_point_latent"]
        check(row["latent_mean"], mean, "kernel_or_transition", exact)
        check(row["latent_variance"], q*q, "kernel_or_transition", exact)
        threshold = plan["point_burden_exceedance_threshold"]
        z = (math.log(threshold)-math.log1p(-threshold)-mean)/q
        check(row["point_exceedance"], 1-statistics.NormalDist().cdf(z), "tails", exact)

        def sigmoid(sample):
            return (1+math.tanh((mean+q*sample)/2))/2

        values = [sigmoid(x) for x,_ in grid]
        expectation = math.fsum(value*w for value,(_,w) in zip(values,grid,strict=True))
        moment2 = math.fsum(value**2*w for value,(_,w) in zip(values,grid,strict=True))
        total = count*moment2
        for offset in range(1,count):
            rho = correlation(offset*spacing,0,0)
            spread = math.sqrt(1-rho*rho)
            pair_moment = math.fsum(
                va*wa*wb*sigmoid(rho*x+spread*y)
                for (x,wa),va in zip(grid,values,strict=True) for y,wb in grid
            )
            total += 2*(count-offset)*pair_moment
        check(row["point_and_path_burden_mean"], expectation, "moments", numeric)
        check(row["point_burden_variance"], moment2 - expectation**2, "moments", numeric)
        check(row["path_burden_variance"], total/count**2 - expectation**2, "moments", numeric)
    return max_error


def retained_audit(report):
    t29 = read(ROOT / "physics-sil/les-stochastic-discrepancy/results.json")
    for name in ("spatial_6_25mm", "temporal_50ms"):
        for block, interval in report[name].items():
            if interval != t29["primaries"][name][block]["ci_97_5"]:
                raise ValueError(f"changed T29 {name} interval")
            if (name == "spatial_6_25mm" and interval[1] >= 0
                    or name == "temporal_50ms" and not interval[0] < 0 < interval[1]):
                raise ValueError(f"wrong T29 {name} direction")
    t34 = read(ROOT / "physics-sil/d12-width-forecast/results.json")
    near, far = t34["observed_spatial_pearson_near_far"]
    contrast = near-far
    common, variable = t34["predicted_spatial_contrast_by_arm"]
    previous, revised = (t34["summaries"][name]["pooled"]["crps"] for name in ("common_width","width_conditioned"))
    for key, expected in (("observed_spatial", contrast),
                          ("spatial_error_change", abs(contrast-variable) - abs(contrast-common)),
                          ("crps_change", revised-previous)):
        bound(report["t34"][key], expected, 1e-12, f"T34 {key}")
    if report["t34"]["intervals"] != t34["intervals"]:
        raise ValueError("changed T34 intervals")
    for interval in report["t34"]["intervals"].values():
        if not interval["crps_difference_97_5"][0] < 0 < interval["crps_difference_97_5"][1]:
            raise ValueError("wrong T34 CRPS disposition")
    t50 = (ROOT / "physics-sil/tide-spatial-tail/T50_DNS_SPATIAL_TAIL_RESULT.md").read_text()
    match = re.search(r"outer interval of \*\*\[−([\d.]+), \+([\d.]+)\]", t50)
    equality = report["t50"]["outer_interval_pp"] == [-float(match[1]),float(match[2])]
    if (not equality or report["t50"]["seeds"] != ["0","1","2","3","4","5","7","8"]
            or report["t50"]["failed_dependence_seeds"] != ["1","2"] or "**INCONCLUSIVE.**" not in t50):
        raise ValueError("T50 outer interval or disposition")
    dependence_seeds = []
    for line in t50.splitlines():
        row = [token.strip() for token in line.strip("|").split("|")]
        if len(row) != 5 or not row[0].isdigit():
            continue
        residuals = [float(token) for token in row[2].split(",")]
        if len(residuals) != 3:
            raise ValueError("T50 residual roster")
        if any(abs(value) > 0.30 for value in residuals):
            dependence_seeds.append(row[0])
    if dependence_seeds != report["t50"]["failed_dependence_seeds"]:
        raise ValueError("T50 residual screen")

    for row in report["m11_scalar_budget"]:
        horizon = row["horizon_s"]
        pairs = [(math.exp(-horizon/tau), sigma**2*(1-math.exp(-2*horizon/tau)))
                 for tau in (4,6,10) for sigma in (0.8,1.0,1.2)]
        bound(row["mean_conditional_aleatoric_variance"], statistics.mean(v for _,v in pairs),
              1e-12, "M11 mean conditional variance")
        bound(row["parameter_variance_at_initial_state_1"], statistics.pvariance(a for a,_ in pairs),
              1e-12, "M11 between-parameter variance")
    scores = {(r["condition"],r["horizon"]):r for r in report["t32_horizons"]}
    if len(scores) != 10 or any(row["n"] != 4096 for row in scores.values()):
        raise ValueError("T32 condition and realization support")
    for variable in ("coverage","crps"):
        delta = scores["misspecified",6][variable][0] - scores["matched",6][variable][0]
        bound(report["t32_primary"][variable][0], delta, 1e-12, f"T32 +6 s {variable}")


def main(result, t49):
    subprocess.run(["sha256sum","-c","--quiet","INPUT_SHA256SUMS.txt"],cwd=HERE,check=True)
    report = read(result)
    errors = verified_model(report["analytic"],read(ROOT/"m08/config.json"),read(HERE/"PROTOCOL.json"))
    retained_audit(report["retained"])
    source = read(ROOT / "physics-sil/public-data-qualification/T49_ACQUIRED_DATA_MANIFEST.json")["sources"]["eth_plif"]
    originals = {item["local_path"]: item for item in (*source["run_records"], *source["metadata"])}
    receipts = report["eth_artifact_integrity_only"]
    if {receipt["file"] for receipt in receipts} != originals.keys() or len(receipts) != len(originals):
        raise ValueError("T49 artifact roster")
    for receipt in receipts:
        if receipt["status"] == "matched":
            data = (t49/receipt["file"]).read_bytes()
            original = originals[receipt["file"]]
            if (hashlib.sha256(data).hexdigest() != receipt["sha256"] or receipt["sha256"] != original["sha256"]
                    or len(data) != receipt["bytes"] or receipt["bytes"] != original["bytes"]):
                raise ValueError("recovered T49 artifact changed")
    print(json.dumps({"status":"verified", "analytic_max_absolute_error":errors,
                      "historical_dispositions_recomputed": ["T29","T34","T50"],
                      "t32_plus6_delta_checked": True, "new_scientific_scores": 0},indent=2,sort_keys=True))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("result",type=Path)
    parser.add_argument("t49",type=Path)
    args = parser.parse_args()
    main(args.result,args.t49)
