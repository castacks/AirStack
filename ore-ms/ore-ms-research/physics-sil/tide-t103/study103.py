"""Score the frozen T102 landmark decisions on their existing pilot outcomes."""
import argparse
from collections import Counter
from functools import lru_cache
from itertools import combinations
import json
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tide-t102"))
import study102 as frozen
from information import diagnostics, lift, patch_information, pose_jacobian, spectrum

ARMS = frozen.ARMS
CONTROLS = ARMS[:2]
PAIRS = tuple(combinations(range(len(ARMS)), 2))
POSE_METRICS = ("nominal_rotation_deg", "nominal_translation_m", "inlier_reprojection_median_px")


def read_rows(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def write_rows(path, rows):
    with path.open("w") as stream:
        for row in rows:
            stream.write(json.dumps(row, separators=(",", ":"), allow_nan=False) + "\n")


def mode_for(row):
    return "rgb" if row["encoding"].startswith("RGB") else "thr"


def population(row):
    keys = ("seed", "noise", "encoding", "horizon", "source", "destination",
            "elapsed_ns", "issue_ns", "decision_cutoff_ns")
    return {key: row[key] for key in keys}


def membership(choices):
    sets = [set(choice) for choice in choices]
    result = {}
    for i, j in PAIRS:
        intersection = len(sets[i] & sets[j])
        union = len(sets[i] | sets[j])
        assert len(choices[i]) == len(sets[i]) == len(sets[j]) == len(choices[j])
        result[f"{ARMS[i]}_{ARMS[j]}"] = {
            "shared": intersection, "changed": len(sets[i])-intersection,
            "jaccard": intersection/union if union else None,
            "order_changed": choices[i] != choices[j],
        }
    return result


def pixel_information(terms, jacobians):
    xy = np.linalg.inv(jacobians[:, :, :2])
    return xy.swapaxes(-1, -2) @ terms[:, :2, :2] @ xy


def relative_change(now, before):
    denom = np.linalg.norm(before, axis=(-2, -1))
    numerator = np.linalg.norm(now-before, axis=(-2, -1))
    result = np.full(denom.shape, np.nan)
    return np.divide(numerator, denom, out=result, where=denom > 0)


def nullable(values):
    return [float(x) if np.isfinite(x) else None for x in values]


def weak_angle(a, b):
    first, second = spectrum(np.stack((a, b)))
    if any(x[0] <= 1e-9*x[-1] or x[1]-x[0] <= 1e-9*x[-1] for x in (first, second)):
        return None
    v, w = (np.linalg.eigh(x)[1][:, 0] for x in (a, b))
    return float(np.degrees(np.arccos(np.clip(abs(v @ w), 0., 1.))))


def transmission_ratios(posterior, seconds, seed, transport, mode, z, slant):
    if not len(z):
        return [[], []]
    states = posterior.draws
    rho, sigma = frozen.prior.transition(seconds, frozen.prior.CONFIG["tau_s"],
                                         frozen.prior.CONFIG["sigma"])
    evolved = rho*states + sigma*np.random.default_rng(seed).standard_normal(states.shape)

    def transmission(draws, time):
        tx = transport.evaluate(frozen.columns(draws, time, z, slant))
        return tx[..., :3].mean(axis=-1) if mode == "rgb" else tx[..., 3]

    initial = transmission(states, 0.)
    return [(transmission(draws, seconds)/initial).mean(axis=0).tolist()
            for draws in (states, evolved)]


def transfer(terms, jacobians, choices):
    matrices = terms.sum(axis=1)
    weakness = [weak_angle(matrices[j], matrices[2]) for j in range(2)]
    landmarks = {}
    for i, arm in enumerate(ARMS):
        eigen = spectrum(pixel_information(terms[i], jacobians))
        selected = terms[i, np.asarray(choices[i], dtype=int)].sum(axis=0)
        landmarks[arm] = {
            "pixel_eigenvalues": eigen.tolist(),
            "translation_trace": np.trace(terms[i, :, :3, :3], axis1=-1, axis2=-2).tolist(),
            "rotation_trace": np.trace(terms[i, :, 3:, 3:], axis1=-1, axis2=-2).tolist(),
            "coupling_frobenius": np.linalg.norm(terms[i, :, :3, 3:], axis=(-2, -1)).tolist(),
            "aggregate_coupling_frobenius": float(np.linalg.norm(matrices[i, :3, 3:])),
            "selected_information": diagnostics(selected),
        }
    return {
        "landmarks": landmarks,
        "relative_landmark_change_G2_vs_G0_G1": [nullable(relative_change(terms[2], terms[j]))
                                               for j in range(2)],
        "relative_aggregate_change_G2_vs_G0_G1": nullable(relative_change(matrices[2], matrices[:2])),
        "aggregate_weak_axis_angle_deg_G2_vs_G0_G1": weakness,
    }


def issue_phase(rows, info, histories, packets, transport, thermal_range):
    """Reconstruct and verify the historic choices using issue data only."""
    @lru_cache(maxsize=64)
    def conditioned(seed, stamp, noise):
        row = packets[seed, stamp, noise]
        posterior = frozen.infer(row["issue"], frozen.NOISE[noise])
        assert posterior.diagnostics["mass_sha256"] == row["posterior"]["mass_sha256"]
        return posterior

    @lru_cache(maxsize=8)
    def issue(seed, encoding, i):
        mode = "rgb" if encoding.startswith("RGB") else "thr"
        meta = info[mode]
        stamp = int(meta["clocks"][0][i])
        time, state = histories[seed][stamp]
        image = meta["frames"][i][0]
        raw = frozen.emission(image, transport, state, time, encoding)
        gray = frozen.gray(raw, mode, thermal_range)
        return frozen.issue_candidates(raw, gray, image, meta["k"])

    issued = []
    for r in rows:
        mode = mode_for(r)
        seed, encoding, i, j, noise = (r[k] for k in ("seed", "encoding", "source", "destination", "noise"))
        left, right = info[mode]["clocks"]
        stamp, cutoff = int(left[i]), int(max(left[i], right[i]))
        assert stamp == r["issue_ns"] and cutoff == r["decision_cutoff_ns"] < int(left[j])
        assert r["elapsed_ns"] == int(left[j])-stamp
        packet = packets[seed, stamp, noise]["issue"]
        assert packet["end_ns"] == stamp <= packet["available_ns"] <= cutoff
        centers, points, patches, depth, slant = issue(seed, encoding, i)
        assert centers.tolist() == r["candidate_pixels"]
        jacobians = pose_jacobian(points, info[mode]["k"])
        seconds, step_seed = r["elapsed_ns"]/1e9, seed*100000+i*100+j
        posterior = conditioned(seed, stamp, noise)
        _, terms, clipping = frozen.forecast(
            patches, depth, slant, jacobians, posterior, seconds, step_seed, transport, encoding)
        choices = r["prospective_indices"]
        assert [frozen.greedy(term) for term in terms] == choices
        assert list(clipping) == r["clipped_issue_codes"]
        nominal = [x["eigenvalues"] for x in r["forecast_expected_information"]]
        np.testing.assert_allclose(spectrum(terms.sum(axis=1)), nominal, rtol=1e-9, atol=1e-4)
        axial, path = depth[:, 3, 3], slant[:, 3, 3]
        issued.append(population(r) | {
            "candidate_pixels": r["candidate_pixels"], "axial_depth_m": axial.tolist(),
            "slant_m": path.tolist(), "choices": choices, "membership": membership(choices),
            "future_issue_tx_G1_G2": transmission_ratios(posterior, seconds, step_seed,
                                                          transport, mode, axial, path),
            "transfer": transfer(terms, jacobians, choices),
        })
    return issued


def assess_pose(points, pixels, k, reference):
    """Frozen T102 PnP settings, with an added realized inlier residual."""
    if len(points) < 8:
        return {"status": "insufficient_support"}
    cv2.setRNGSeed(980)
    ok, r, t, inliers = cv2.solvePnPRansac(points, pixels, k, None, iterationsCount=100,
                                          reprojectionError=2., confidence=.99, flags=cv2.SOLVEPNP_EPNP)
    if not ok or inliers is None or len(inliers) < 8:
        return {"status": "insufficient_inliers"}
    use = inliers[:, 0]
    if np.linalg.matrix_rank(points[use]-points[use].mean(axis=0)) < 3:
        return {"status": "degenerate_inliers"}
    r, t = cv2.solvePnPRefineLM(points[use], pixels[use], k, None, r, t)
    delta = cv2.Rodrigues(r)[0] @ reference[:3, :3].T
    angle = np.degrees(np.arccos(np.clip((np.trace(delta)-1)/2, -1, 1)))
    projected = cv2.projectPoints(points[use], r, t, k, None)[0][:, 0]
    return {"status": "estimated", "inliers": len(use),
            "nominal_rotation_deg": float(angle),
            "nominal_translation_m": float(np.linalg.norm(t[:, 0]-reference[:3, 3])),
            "inlier_reprojection_median_px": float(np.median(np.linalg.norm(projected-pixels[use], axis=1)))}


def score_choices(choices, points, destinations, tracked, indices, terms, k, reference, different):
    masks = np.zeros(len(points), dtype=bool)
    masks[indices] = True
    record = {}
    selected_matrices = []
    for arm, choice in zip(ARMS, choices, strict=True):
        use = np.asarray(sorted(choice), dtype=int)
        valid = use[tracked[use]]
        matrix = terms[use].sum(axis=0)
        selected_matrices.append(matrix)
        record[arm] = {
            "selected": len(use), "valid_tracks": len(valid),
            "supported_patches": int(masks[use].sum()), "observability": diagnostics(matrix),
            "pose": assess_pose(points[valid], destinations[valid], k, reference) if different else
            {"status": "identical_decisions_not_executed"},
        }

    greedy = np.asarray(frozen.greedy(terms), dtype=int)
    greedy_value = float(spectrum(terms[greedy].sum(axis=0))[0])
    reference_value = max(greedy_value, *(record[a]["observability"]["eigenvalues"][0] for a in ARMS))
    for a in ARMS:
        record[a]["offline_reference_regret"] = reference_value-record[a]["observability"]["eigenvalues"][0]
    return record, {"value": reference_value, "greedy_value": greedy_value,
                    "greedy_indices": greedy.tolist()}, [
        weak_angle(selected_matrices[j], selected_matrices[2]) for j in range(2)]


def outcome_phase(issued, rows, info, histories, transport, thermal_range):
    @lru_cache(maxsize=8)
    def observed(seed, encoding, index):
        mode = "rgb" if encoding.startswith("RGB") else "thr"
        meta = info[mode]
        time, state = histories[seed][int(meta["clocks"][0][index])]
        raw = frozen.emission(meta["frames"][index][0], transport, state, time, encoding)
        return raw, frozen.gray(raw, mode, thermal_range)

    @lru_cache(maxsize=2)
    def measurements(seed, encoding, i, j, candidate_pixels):
        mode = "rgb" if encoding.startswith("RGB") else "thr"
        meta = info[mode]
        k = meta["k"]
        centers = np.asarray(candidate_pixels, dtype=int).reshape(-1, 2)
        _, initial = observed(seed, encoding, i)
        future, target = observed(seed, encoding, j)
        dest, tracked, jacobians, indices, unavailable = frozen.track(
            initial, target, centers, meta["frames"][j][0], k)
        yy, xx = frozen.coordinates(np.rint(dest[indices]).astype(int))
        terms = np.zeros((len(centers), 6, 6))
        terms[indices] = lift(patch_information(frozen.luminance(future[yy, xx])), jacobians)
        return dest, tracked, indices, terms, dict(unavailable)

    outcomes = []
    different = any(x["changed"] for r in issued for x in r["membership"].values())
    for receipt, original in zip(issued, rows, strict=True):
        mode, choices = mode_for(receipt), receipt["choices"]
        seed, encoding, i, j = (receipt[k] for k in ("seed", "encoding", "source", "destination"))
        pixels = tuple(map(tuple, receipt["candidate_pixels"]))
        dest, tracked, indices, terms, unavailable = measurements(seed, encoding, i, j, pixels)
        assert int(tracked.sum()) == original["valid_tracks"]
        assert len(indices) == original["observed_patches"] and unavailable == original["unavailable"]
        full = original["changing_geometry"]["target"]
        reproduced = diagnostics(terms[indices].sum(axis=0))
        assert reproduced["rank"] == full["rank"]
        np.testing.assert_allclose(reproduced["eigenvalues"], full["eigenvalues"],
                                   rtol=1e-10, atol=1e-8)
        meta = info[mode]
        k = meta["k"]
        xyz = frozen.cloud(np.asarray(pixels).reshape(-1, 2), np.asarray(receipt["axial_depth_m"]), k)
        labels = meta["poses"]
        output, oracle, angles = score_choices(choices, xyz, dest, tracked, indices, terms, k,
                                               np.linalg.solve(labels[j], labels[i]), different)
        outcomes.append(population(receipt) | {
            "membership": receipt["membership"], "arms": output, "offline_reference": oracle,
            "weak_axis_angle_deg_G2_vs_G0_G1": angles, "full_roster_unavailable": unavailable,
            "valid_candidate_indices": np.flatnonzero(tracked).tolist(),
            "supported_candidate_indices": indices.tolist(),
        })
    return outcomes


def quantiles(values):
    clean = [v for v in values if v is not None]
    return {"n": len(clean), "q10_median_q90": np.quantile(clean, [.1, .5, .9]).tolist() if clean else None}


def decision_counts(rows):
    counts = {}
    slots = sum(r["arms"]["G2"]["selected"] for r in rows)
    for i, j in PAIRS:
        key = f"{ARMS[i]}_{ARMS[j]}"
        entries = [r["membership"][key] for r in rows]
        counts[key] = {
            "rows_changed": sum(x["changed"] > 0 for x in entries),
            "rows_order_changed": sum(x["order_changed"] for x in entries),
            "slots_changed": sum(x["changed"] for x in entries), "slots": slots,
            "changes_per_row": dict(sorted(Counter(x["changed"] for x in entries).items())),
            "jaccard": quantiles([x["jaccard"] for x in entries]),
        }
    return counts


def transfer_summary(issued):
    output = {}
    for mode in ("rgb", "thr"):
        rows = [r for r in issued if mode_for(r) == mode]
        mode_result = {}
        for name, is_far in (("near", False), ("far", True)):
            population = [(r, i) for r in rows for i, z in enumerate(r["axial_depth_m"]) if (z >= 5.) == is_far]
            depth_result = {"candidate_slots": len(population)}
            for i, arm in enumerate(ARMS):
                kept = [(r, j) for r, j in population if j in r["choices"][i]]
                eigen = [r["transfer"]["landmarks"][arm]["pixel_eigenvalues"][j] for r, j in kept]
                depth_result[arm] = {
                    "selected_axial_m": quantiles([r["axial_depth_m"][j] for r, j in kept]),
                    "selected_slant_m": quantiles([r["slant_m"][j] for r, j in kept]),
                    "selected_pixel_eigen_min": quantiles([e[0] for e in eigen]),
                    "selected_pixel_eigen_max": quantiles([e[1] for e in eigen]),
                    "candidate_translation_trace_sum": sum(
                        r["transfer"]["landmarks"][arm]["translation_trace"][j] for r, j in population),
                    "candidate_rotation_trace_sum": sum(
                        r["transfer"]["landmarks"][arm]["rotation_trace"][j] for r, j in population),
                    "candidate_coupling_norm": quantiles(
                        [r["transfer"]["landmarks"][arm]["coupling_frobenius"][j] for r, j in population]),
                    "candidate_future_issue_tx": None if i == 0 else
                    quantiles([r["future_issue_tx_G1_G2"][i-1][j] for r, j in population]),
                }
            depth_result["candidate_relative_landmark_G2_vs_G0_G1"] = [
                quantiles([r["transfer"]["relative_landmark_change_G2_vs_G0_G1"][k][j] for r, j in population])
                for k in range(2)]
            mode_result[name] = depth_result
        mode_result["aggregate_weak_axis_deg_G2_vs_G0_G1"] = [
            quantiles([r["transfer"]["aggregate_weak_axis_angle_deg_G2_vs_G0_G1"][k] for r in rows])
            for k in range(2)]
        mode_result["aggregate_matrix_change_G2_vs_G0_G1"] = [
            quantiles([r["transfer"]["relative_aggregate_change_G2_vs_G0_G1"][k] for r in rows])
            for k in range(2)]
        output[mode] = mode_result
    return output


def intervals(values):
    values = np.asarray(values)
    resample = np.random.default_rng(103200).integers(len(values), size=(2000, len(values)))
    return values[resample].mean(axis=1)


def utility(rows, seeds):
    values = np.array([
        np.mean([[r["arms"][a]["observability"]["eigenvalues"][0] for a in ARMS]
                 for r in rows if r["seed"] == seed], axis=0)
        for seed in seeds
    ])
    samples, mean = intervals(values), values.mean(axis=0)
    comparisons = {}
    for i, arm in enumerate(CONTROLS):
        relative = samples[:, 2]/samples[:, i]-1 if np.all(samples[:, i] > 0) else None
        comparisons[arm] = {
            "absolute": float(mean[2]-mean[i]),
            "absolute_ci": np.quantile(samples[:, 2]-samples[:, i], [.025, .975]).tolist(),
            "relative": float(mean[2]/mean[i]-1) if mean[i] > 0 else None,
            "relative_ci": None if relative is None else np.quantile(relative, [.025, .975]).tolist(),
        }
    return {"mean_min_information": mean.tolist(), "comparisons": comparisons}


def pose_summary(rows):
    output = {}
    for arm in ARMS:
        group = [r["arms"][arm] for r in rows]
        status = Counter(x["pose"]["status"] for x in group)
        estimated = [x["pose"] for x in group if x["pose"]["status"] == "estimated"]
        output[arm] = {
            "status": dict(status), "attempts": sum(x["valid_tracks"] >= 8 and
                x["pose"]["status"] != "identical_decisions_not_executed" for x in group),
            "slots": sum(x["selected"] for x in group),
            "valid_tracks": sum(x["valid_tracks"] for x in group),
            "supported_patches": sum(x["supported_patches"] for x in group),
            "rank_six_rows": sum(x["observability"]["rank"] == 6 for x in group),
            "mean_offline_reference_regret": float(np.mean([x["offline_reference_regret"] for x in group])),
            "successful_metrics": {k: quantiles([x[k] for x in estimated]) for k in POSE_METRICS},
        }
    output["paired"] = {}
    for arm in CONTROLS:
        common = [r for r in rows if all(r["arms"][a]["pose"]["status"] == "estimated" for a in (arm, "G2"))]
        seeds = sorted({r["seed"] for r in common})
        entry = {"common_success_rows": len(common), "histories": len(seeds), "G2_minus_control": {}}
        for k in POSE_METRICS:
            by_seed = [np.mean([r["arms"]["G2"]["pose"][k]-r["arms"][arm]["pose"][k]
                                for r in common if r["seed"] == seed]) for seed in seeds]
            entry["G2_minus_control"][k] = {
                "mean": float(np.mean(by_seed)) if by_seed else None,
                "ci": np.quantile(intervals(by_seed), [.025, .975]).tolist() if len(by_seed) >= 2 else None,
            }
        output["paired"][arm] = entry
    return output


def disposition(rows, counts, primary):
    comparisons = [counts[k] for k in ("G0_G2", "G1_G2")]
    any_change = any(x["changed"] for r in rows for x in r["membership"].values())
    if not any_change:
        return "C"
    evaluated = any(any(x["changed"] for x in r["membership"].values()) and
                    any(r["arms"][a]["supported_patches"] for a in ARMS) for r in rows)
    if not evaluated:
        return "D"
    if all(x["relative_ci"] is not None and x["relative_ci"][0] >= .05
           for x in primary["comparisons"].values()):
        return "A"
    rgb_count = sum(mode_for(r) == "rgb" for r in rows)
    equivalent = all(x["rows_changed"] < .05*rgb_count and x["slots_changed"] < .01*x["slots"]
                     for x in comparisons)
    return "C" if equivalent else "B"


def main(root, t102_stream, out, resume_issue_sha256=None):
    for manifest in ("PROTOCOL.sha256", "INPUT_SHA256SUMS.txt", "SOURCE_SHA256SUMS.txt"):
        subprocess.run(["sha256sum", "--strict", "--quiet", "-c", manifest], cwd=HERE, check=True)
    cv2.setNumThreads(1)
    t102 = frozen.read(HERE.parent / "tide-t102/results.json")
    assert t102["disposition"] == "B" and not t102["prospective_selection_evaluated"]
    assert frozen.prior.sha(t102_stream) == t102["paired_scores_sha256"]
    rows = read_rows(t102_stream)
    assert len(rows) == t102["pair_rows"] == 792
    assert len({tuple(population(r).values()) for r in rows}) == 792
    info = frozen.load(root)
    roster = frozen.roster(info)
    assert json.loads(json.dumps({m:{h: v[h] for h in frozen.HORIZONS} for m, v in roster.items()})) == t102["timing"]
    for r in rows:
        assert "decision" not in r and [r["source"], r["destination"], r["elapsed_ns"]] in (
            t102["timing"][mode_for(r)][r["horizon"]]["pairs"])
    history = {seed: frozen.timeline(info, {m: sorted(meta["frames"]) for m, meta in info.items()}, seed)
               for seed in t102["histories"]}
    transport = frozen.Transport(frozen.SCALE)
    thermal = frozen.read(HERE.parent / "tide-t100/results.json")["thermal_range"]
    packets = {(p["seed"], p["issue"]["end_ns"], p["noise"]): p for p in
               read_rows(HERE.parent / "tide-t101/posterior-issues.jsonl")}
    out.mkdir(exist_ok=resume_issue_sha256 is not None)
    issue_path = out / "issued.jsonl"
    if resume_issue_sha256 is None:
        write_rows(issue_path, issue_phase(rows, info, history, packets, transport, thermal))
    else:
        assert not any((out/name).exists() for name in ("decisions.jsonl", "results.json"))
        assert frozen.prior.sha(issue_path) == resume_issue_sha256
    issue_sha = frozen.prior.sha(issue_path)
    issued = read_rows(issue_path)
    for receipt, original in zip(issued, rows, strict=True):
        assert population(receipt) == population(original)
        assert receipt["candidate_pixels"] == original["candidate_pixels"]
        assert receipt["choices"] == original["prospective_indices"]
    print(f"Verified and sealed {len(issued)} issue rows: {issue_sha}", flush=True)

    outcomes = outcome_phase(issued, rows, info, history, transport, thermal)
    assert issue_sha == frozen.prior.sha(issue_path)
    outcome_path = out / "decisions.jsonl"
    write_rows(outcome_path, outcomes)
    rgb = [r for r in outcomes if mode_for(r) == "rgb"]
    counts = decision_counts(rgb)
    primary = utility(rgb, t102["histories"])
    pose = pose_summary(rgb)
    strata = []
    for noise, encoding, horizon in frozen.STRATA:
        selected = [r for r in outcomes if (r["noise"], r["encoding"], r["horizon"]) ==
                    (noise, encoding, horizon)]
        strata.append({"noise": noise, "encoding": encoding, "horizon": horizon, "rows": len(selected),
                       "membership": decision_counts(selected), "utility": utility(selected, t102["histories"]),
                       "geometry_and_pose": pose_summary(selected)})
    report = {
        "protocol_sha256": frozen.prior.sha(HERE / "PROTOCOL.md"),
        "t102_paired_sha256": t102["paired_scores_sha256"], "issue_sha256": issue_sha,
        "decision_sha256": frozen.prior.sha(outcome_path),
        "disposition": disposition(outcomes, counts, primary),
        "histories": t102["histories"], "rows": len(outcomes), "rgb_rows": len(rgb),
        "joint_recorded_stems": t102["joint_recorded_stems"],
        "changed_rows_any_arms": sum(any(x["changed"] for x in r["membership"].values()) for r in outcomes),
        "changed_rows_supported_subset": sum(any(x["changed"] for x in r["membership"].values()) and
                                             any(r["arms"][a]["supported_patches"] for a in ARMS)
                                             for r in outcomes),
        "rgb_membership": counts, "primary_rgb_utility": primary, "rgb_geometry_and_pose": pose,
        "lwir_geometry_and_pose": pose_summary([r for r in outcomes if mode_for(r) == "thr"]),
        "transfer": transfer_summary(issued), "strata": strata,
        "empirical_covariance_calibrated": False, "m12_hil": "deferred",
    }
    frozen.write(out / "results.json", report)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("t102_stream", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--resume-issue-sha256", help="Resume scoring a previously sealed issue receipt")
    args = parser.parse_args()
    main(args.root, args.t102_stream, args.out, args.resume_issue_sha256)
