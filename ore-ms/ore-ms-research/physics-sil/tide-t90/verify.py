"""Independent references and one prospectively fixed T90 conditioning issue."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
from scipy.special import logsumexp, ndtr
from scipy.stats import poisson

from conditioning import CONFIG, GRID, SUPPORT, bank, condition, issue_disposition, update
from likelihood import (DOMAIN, HERE, READ_E, edges, log_mass, native_thermal_edges,
                        normal_bin_log, rgb_log_mass, sigma, signal, t87)
from qualify import ROOT, reference_signal


def verify_sensor():
    bands = t87.bands()
    burdens = np.array([0., .5, 1.])
    mean = signal(burdens)
    sd = sigma(mean)
    references = [reference_signal(b, bands) for b in burdens]
    mean_error = float(np.max(abs(mean/np.array([r[0] for r in references])-1)))
    noise_error = float(np.max(abs(sd/np.array([r[1] for r in references])-1)))
    assert mean_error < 1e-9 and noise_error < 1e-7
    assert np.all(np.ptp(sd[:, :3], axis=0) > 0) and np.ptp(sd[:, 3]) == 0
    rng = np.random.default_rng(9001)
    draws = np.column_stack((t87.noisy_rgb(np.broadcast_to(mean[1,:3], (100000,3)), rng),
                             rng.normal(mean[1,3], sd[1,3], 100000)))
    normalized_cov = np.cov(draws, rowvar=False) / np.outer(sd[1], sd[1])
    covariance_error = float(np.max(abs(normalized_cov - np.eye(4))))
    assert covariance_error < .02

    logs, examples = [], [547,505,353,2400]
    for i, code in enumerate(examples):
        lo, hi = edges(code, i==3)
        if i < 3:
            n = np.arange(3200)
            direct = poisson.pmf(n, mean[1,i]) @ (ndtr((hi-n)/READ_E)-ndtr((lo-n)/READ_E))
            logs.append(float(rgb_log_mass(lo, hi, mean[1,i])-math.log(direct)))
        else:
            analytic = (math.erf((hi-mean[1,i])/(math.sqrt(2)*sd[1,i])) -
                        math.erf((lo-mean[1,i])/(math.sqrt(2)*sd[1,i])))/2
            logs.append(float(normal_bin_log(lo,hi,mean[1,i],sd[1,i])-math.log(analytic)))
    log_error = max(map(abs,logs))
    assert log_error < 1e-9
    for channel in (0,3):
        limits = np.array([edges(code,channel==3) for code in range(4096)])
        np.testing.assert_array_equal(limits[1:,0],limits[:-1,1])
        if channel == 0:
            n = np.arange(3200)
            cdf = ndtr((limits[:,1,None]-n)/READ_E) @ poisson.pmf(n,mean[1,0])
        else:
            cdf = ndtr((limits[:,1]-mean[1,3])/sd[1,3])
        assert abs(np.diff(np.r_[0,cdf]).sum()-1) < 1e-12
    assert native_thermal_edges()[0]==0 and native_thermal_edges()[-1]==16384
    rails = [float(rgb_log_mass(*edges(code,False),mean[1,0])) for code in (0,4095)]
    assert all(math.isfinite(x) and x < 0 for x in rails)
    lo,hi = edges(0,False)
    zero_shot = float(rgb_log_mass(lo,hi,0.))
    assert abs(zero_shot-math.log(ndtr(hi/READ_E))) < 1e-12
    remote = float(normal_bin_log(100.,100.01,0.,1.))
    assert math.isfinite(remote) and remote < -5000
    return {"relative_mean_error":mean_error,"relative_sigma_error":noise_error,
            "max_normalized_covariance_error":covariance_error,"log_reference_error":log_error,
            "rgb_rail_log_masses":rails,"remote_log_probability":remote,
            "zero_shot_log_probability":zero_shot}


def verify_posterior(result, issue):
    paths, orders = bank(CONFIG["tau_s"], CONFIG["sigma"])
    x = np.array(paths)
    mass = np.array(result["mass"])
    interpolated = np.interp(x[:,0], GRID, result["logs"])
    independent = np.exp(interpolated-logsumexp(interpolated))
    error = float(np.max(abs(mass-independent)))
    assert error <= 1e-12 and abs(float(mass.sum())-1) <= 1e-12
    assert abs(1/(mass@mass)-result["conditioning_ess"]) < 1e-10
    # Evaluate the code law directly on the same initial burdens, bypassing interpolation.
    exact = log_mass(issue["codes"], x[:,0])
    exact_mass = np.exp(exact-logsumexp(exact))
    tv = float(np.sum(abs(mass-exact_mass))/2)
    assert tv <= .001
    for j, order in enumerate(orders):
        permutation = np.array(order)
        cdf = np.cumsum(independent[permutation])
        quantiles = np.searchsorted(cdf,(np.arange(128)+.5)/128*cdf[-1])
        np.testing.assert_equal(x[permutation[quantiles],j], result["burden_samples"][j])
    _, low_ess, low_reason = update(-1e8*(np.array(GRID)-min(x[:,0]))**2, paths)
    assert low_ess < 24 and low_reason == "latent_particles_insufficient"
    assert update(np.zeros(len(GRID)), paths)[-1] == "noninformative_likelihood"
    fallback = condition(issue | {"codes": [None, 0, 4095, None]})
    assert fallback["status"] == "prior_fallback"
    assert fallback["burden_samples"] == fallback["prior_burden_samples"]
    assert issue_disposition(issue | {"available_ns": issue["cutoff_ns"]+1})[-1] == "invalid_issue_clock"
    assert issue_disposition(issue | {"support":SUPPORT | {"end_m":[4,0,0]}})[0] == "abstain"
    return {"independent_max_weight_error":error,"direct_bank_total_variation":tv,
            "weight_sum":float(mass.sum()),"low_ess_control":low_ess,
            "low_ess_reason":low_reason,"fallback_reason":fallback["reason"],
            "prior_burden_mean":x.mean(axis=0).tolist(),"posterior_burden_mean":(mass@x).tolist(),
            "prior_burden_sd":x.std(axis=0).tolist(),
            "posterior_burden_sd":np.sqrt(mass@((x-mass@x)**2)).tolist()}


def m09_guard(issue, output):
    source, scores = output/"m09-input.csv", output/"m09-output.csv"
    checkpoints = output/"checkpoint"
    checkpoints.mkdir()
    checkpoint = ROOT/"m09/checkpoints/physics-768-901.json"
    (checkpoints/checkpoint.name).write_bytes(checkpoint.read_bytes())
    with source.open("w") as file:
        writer = csv.writer(file,lineterminator="\n")
        writer.writerow(["case","realization","split","R_code","G_code","B_code","lwir_code"])
        writer.writerow(["domain_unknown",issue["id"],"holdout",*issue["codes"]])
    subprocess.run([sys.executable,"-B",str(ROOT/"m09/infer.py"),
                    str(source),str(checkpoints),str(scores)], check=True)
    with scores.open() as file:
        row, = csv.DictReader(file)
    assert row["status"] == "abstain" and row["flags"] == "domain_unknown"
    assert not row["location"] and not row["scale"]
    return row


def write(path, value):
    path.write_text(json.dumps(value,indent=2,allow_nan=False)+"\n")


def main(output):
    output.mkdir()
    sensor = verify_sensor()
    previous = HERE.parent/"tide-t89/receipt.json"
    t89 = json.loads(previous.read_bytes())
    assert (t89["sampling"]["target_hits"],t89["sampling"]["path_m"]) == (9,10)
    issue = {"id":"t90-fixed-001","domain":DOMAIN,"support":SUPPORT,
             "end_ns":995000000,"available_ns":998000000,"cutoff_ns":1000000000,
             "codes":t89["issue"]["adapted_codes"]}
    write(output/"issue.json", issue)
    # Keep labels and T89 truth outside the new provider process's input.
    subprocess.run([sys.executable,"-B",str(HERE/"conditioning.py"),"--provider",DOMAIN,
                    str(output/"issue.json"),str(output/"posterior.json")],check=True)
    result = json.loads((output/"posterior.json").read_bytes())
    assert result["status"] == "conditioned"
    check = verify_posterior(result,issue)
    guard = m09_guard(issue,output)
    ext = t87.cross_sections([.55,11.],t87.FOG["median_radius_um"][1],
                             t87.FIX["gauss_order_log_radius"])[0]
    # Export T87 scenario maps with explicit semantics. The legacy T08 transfer is unavailable.
    t = np.exp(-10*.024*np.array(result["burden_samples"])[...,None]*(ext/ext[0]))
    receipt = {"schema":"ore-ms.t90.receipt.v1","baseline":"2076bcb6a5373899179ba942dd0030ac92c9b000",
               "protocol_sha256":hashlib.sha256((HERE/"PROTOCOL.md").read_bytes()).hexdigest(),
               "t89_source_sha256":hashlib.sha256(previous.read_bytes()).hexdigest(),
               "synthetic_issue":issue,"scorer_only":{"target_hits":9,"optical_scenario_burden":.5},
               "sensor_verification":sensor,"conditioning_verification":check,
               "status":result["status"],"ess":result["conditioning_ess"],
               "horizons_s":CONFIG["horizons_s"],
               "t87_scenario_direct_transmission_p05_p50_p95":np.quantile(t,[.05,.5,.95],axis=1).tolist(),
               "forecast_band_um":[.55,11.],
               "posterior_sha256":hashlib.sha256((output/"posterior.json").read_bytes()).hexdigest(),
               "m09":guard,"candidate":None,"forecast_arrival":None,
               "t08":"not_executed_m09_domain_unavailable",
               "m10_t54":"not_executed_upstream_admission_unavailable","disposition":"B"}
    write(output/"receipt.json",receipt)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output",type=Path)
    main(parser.parse_args().output)
