"""Paired T102 pose-information forecasts and gated landmark decision."""
import argparse
from collections import Counter
from functools import lru_cache
from itertools import product
import json
from pathlib import Path
import subprocess
import sys

import cv2
import numpy as np
from scipy.special import expit

from information import diagnostics, lift, patch_information, pose_jacobian, spectrum

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "tide-t101"))
from measurement import N, NOISE, SCALE, infer, prior
from model import AXIAL, ENC, Transport, gray, load, roster, srgb_decode, srgb_encode
from study100 import crps, emission, timeline

HORIZONS = ("short", "intermediate")
OFFSETS = np.arange(-3, 4)
CANDIDATE_LIMIT = 48
BUDGET = 16
ARMS = ("G0", "G1", "G2")
ENCODINGS = tuple(e for encodings in ENC.values() for e in encodings)
STRATA = tuple(product(NOISE, ENCODINGS, HORIZONS))


def read(path):
    return json.loads(path.read_text())


def write(path, result):
    path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n")


def coordinates(centers):
    return (centers[:, 1, None, None] + OFFSETS[None, :, None],
            centers[:, 0, None, None] + OFFSETS[None, None, :])


def interior(mask):
    return cv2.erode(mask.astype(np.uint8), np.ones((7, 7), np.uint8),
                     borderType=cv2.BORDER_CONSTANT, borderValue=0)


def cloud(centers, depth, k):
    return (np.c_[centers, np.ones(len(centers))] @ np.linalg.inv(k).T) * depth[:, None]


def luminance(raw):
    if raw.dtype == np.uint16:
        return raw.astype(float) / 65535
    return (raw.astype(float) @ np.array([.114, .587, .299])) / 255


def depth_rasters(image):
    depth, slant = np.full(image.valid.shape, np.nan), np.full(image.valid.shape, np.nan)
    depth[image.valid], slant[image.valid] = image.axial, image.path
    return depth, slant


def issue_candidates(observation, raw_gray, image, k):
    depth, slant = depth_rasters(image)
    mask = interior(slant <= 10)
    corners = cv2.goodFeaturesToTrack(raw_gray, CANDIDATE_LIMIT, .01, 9, mask=mask)
    centers = (np.empty((0, 2), dtype=int) if corners is None
               else np.rint(corners[:, 0]).astype(int))
    yy, xx = coordinates(centers)
    points = cloud(centers, depth[centers[:, 1], centers[:, 0]], k)
    return centers, points, observation[yy, xx], depth[yy, xx], slant[yy, xx]


@lru_cache(maxsize=32)
def slab_basis(seconds):
    # Same 16 axial midpoint samples, phase origin and weights as T99.
    axial = AXIAL[AXIAL <= 10.]
    fraction = (np.arange(16)+.5)/16
    angle = 2*np.pi*(axial[:, None]*fraction-prior.CONFIG["velocity_m_s"]*seconds)/prior.MODEL.period_m
    weights = np.sqrt(prior.MODEL.weights)
    modes = [np.full_like(angle, weights[0])]
    for i, weight in enumerate(weights[1:], 1):
        modes.extend((weight*np.cos(i*angle), weight*np.sin(i*angle)))
    return axial, np.stack(modes).reshape(len(modes), -1)


def columns(draws, seconds, depth, slant):
    axial, basis = slab_basis(seconds)
    burden = expit(draws @ basis).reshape(len(draws), len(axial), 16).mean(axis=-1)
    return np.stack([np.interp(depth, axial, b) for b in burden])*slant


def reencode(patches, issue_tx, future_tx, encoding):
    if patches.dtype == np.uint8:
        issue_tx, future_tx = issue_tx[..., [2, 1, 0]], future_tx[..., [2, 1, 0]]
        top = 255
    else:
        issue_tx, future_tx = issue_tx[..., 3], future_tx[..., 3]
        top = 65535
    signal = patches / float(top)
    if encoding == "RGB-E1":
        signal = srgb_decode(signal)
    scene = .75 + (signal-.75)/issue_tx
    clipped = np.count_nonzero((scene < 0) | (scene > 1))
    future = .75 + future_tx*(np.clip(scene, 0, 1)-.75)
    if encoding == "RGB-E1":
        future = srgb_encode(future)
    return np.rint(future*top).astype(patches.dtype), int(clipped), scene.size


def greedy(information):
    candidates = np.arange(len(information))
    total = np.zeros((6, 6))
    chosen = []
    for _ in range(min(BUDGET, len(candidates))):
        position = int(np.argmax(spectrum(total + information[candidates])[:, 0]))
        best = candidates[position]
        total += information[best]
        chosen.append(int(best))
        candidates = np.delete(candidates, position)
    return chosen


def forecast(patches, depth, slant, jacobians, posterior, elapsed, seed, transport, encoding):
    points = len(patches)
    if not points:
        return np.zeros((3, N, 6, 6)), np.zeros((3, 0, 6, 6)), (0, 0)
    draws = posterior.draws
    rho, sigma = prior.transition(elapsed, prior.CONFIG["tau_s"], prior.CONFIG["sigma"])
    innovations = np.random.default_rng(seed).standard_normal(draws.shape)
    issue_tx = transport.evaluate(columns(draws, 0., depth, slant))
    base = lift(patch_information(luminance(patches)), jacobians)
    matrix = [np.broadcast_to(base.sum(axis=0), (N, 6, 6))]
    mean_landmarks = [base]
    clip = (0, 0)
    for future in (draws, rho*draws + sigma*innovations):
        future_tx = transport.evaluate(columns(future, elapsed, depth, slant))
        simulated, *clip = reencode(patches, issue_tx, future_tx, encoding)
        terms = lift(patch_information(luminance(simulated)), jacobians)
        matrix.append(terms.sum(axis=1))
        mean_landmarks.append(terms.mean(axis=0))
    return np.stack(matrix), np.stack(mean_landmarks), clip


def track(initial, future, centers, image, k):
    count = len(centers)
    valid = np.zeros(count, dtype=bool)
    destination = np.full((count, 2), np.nan)
    reasons = Counter()
    if not count:
        return destination, valid, np.empty((0, 2, 6)), np.empty(0, dtype=int), reasons
    start = centers[:, None].astype(np.float32)
    settings = {"winSize": (21, 21), "maxLevel": 3}
    next_points, forward, _ = cv2.calcOpticalFlowPyrLK(initial, future, start, None, **settings)
    if next_points is not None:
        destination = next_points[:, 0]
        ix = np.flatnonzero((forward[:, 0] > 0) & np.isfinite(destination).all(axis=1))
        if len(ix):
            back, backward, _ = cv2.calcOpticalFlowPyrLK(future, initial, next_points[ix], None, **settings)
            if back is not None:
                valid[ix] = (backward[:, 0] > 0) & (np.linalg.norm(back[:, 0]-centers[ix], axis=1) <= 1)
    reasons["lk_or_round_trip"] = int(count-valid.sum())
    accepted = np.flatnonzero(valid)
    rounded = np.rint(destination[accepted]).astype(int)
    h, w = image.valid.shape
    inside = ((rounded >= 3) & (rounded < [w-3, h-3])).all(axis=1)
    reasons["outside_patch"] = int((~inside).sum())
    patch_centers = rounded[inside]
    x, y = patch_centers.T
    support = interior(image.valid)[y, x] > 0
    reasons["unsupported_depth_patch"] = int((~support).sum())
    indices = accepted[inside][support]
    patch_centers = patch_centers[support]
    depth, _ = depth_rasters(image)
    x, y = patch_centers.T
    points = cloud(patch_centers, depth[y, x], k)
    return destination, valid, pose_jacobian(points, k), indices, reasons


def assess_pose(points, destinations, k, reference):
    """T98-R PnP contract on the available subset, with nominal labels only."""
    if len(points) < 8:
        return {"status": "insufficient_support"}
    cv2.setRNGSeed(980)
    ok, r, t, inliers = cv2.solvePnPRansac(points, destinations, k, None, iterationsCount=100,
                                          reprojectionError=2., confidence=.99, flags=cv2.SOLVEPNP_EPNP)
    if not ok or inliers is None or len(inliers) < 8:
        return {"status": "insufficient_inliers"}
    use = inliers[:, 0]
    if np.linalg.matrix_rank(points[use]-points[use].mean(axis=0)) < 3:
        return {"status": "degenerate_inliers"}
    r, t = cv2.solvePnPRefineLM(points[use], destinations[use], k, None, r, t)
    delta = cv2.Rodrigues(r)[0] @ reference[:3, :3].T
    angle = np.degrees(np.arccos(np.clip((np.trace(delta)-1)/2, -1, 1)))
    return {"status": "estimated", "inliers": len(use), "nominal_rotation_deg": float(angle),
            "nominal_translation_m": float(np.linalg.norm(t[:, 0]-reference[:3, 3]))}


def decision_outcome(choices, points, destination, tracked, terms, k, reference):
    result = {}
    for arm, choice in zip(ARMS, choices, strict=True):
        indices = np.asarray(choice, dtype=int)
        use = indices[tracked[indices]]
        observed = diagnostics(terms[indices].sum(axis=0))
        result[arm] = {"budget_used": len(indices), "valid_tracks": len(use), "observability": observed,
                       "pose": assess_pose(points[use], destination[use], k, reference)}
    return result


def aggregate(rows, seeds):
    rng = np.random.default_rng(102200)
    resample = rng.integers(len(seeds), size=(2000, len(seeds)))
    output = []
    for noise, encoding, horizon in STRATA:
        subset = [row for row in rows if (row["noise"], row["encoding"], row["horizon"]) ==
                  (noise, encoding, horizon)]
        cell = {"noise": noise, "encoding": encoding, "horizon": horizon, "pairs": len(subset),
                "candidates": sum(x["candidates"] for x in subset),
                "observed_information_patches": sum(x["observed_patches"] for x in subset)}
        for key in ("changing_geometry", "fixed_geometry"):
            values = np.stack([np.mean([r[key]["crps"] for r in subset if r["seed"] == seed], axis=0)
                               for seed in seeds])
            mean = values.mean(axis=0)
            boot = values[resample].mean(axis=1)
            comparisons = []
            for i in range(2):
                relative = boot[:, 2]/boot[:, i]-1 if np.all(boot[:, i] > 0) else None
                comparisons.append({"control": ARMS[i], "delta": float(mean[2]-mean[i]),
                                    "relative": float(mean[2]/mean[i]-1) if mean[i] > 0 else None,
                                    "relative_ci": None if relative is None else
                                    np.quantile(relative, [.025, .975]).tolist()})
            cell[key] = {"mean_crps": mean.tolist(), "G2_comparisons": comparisons}
        output.append(cell)
    return output


def material(tables):
    rgb = [x for x in tables if x["encoding"].startswith("RGB")]
    return bool(rgb) and all(c["relative_ci"] is not None and c["relative_ci"][1] <= -.05
                             for r in rgb for c in r["changing_geometry"]["G2_comparisons"])


def decision_summary(rows, seeds):
    rgb = [r for r in rows if r["encoding"].startswith("RGB")]
    values = np.asarray([[np.mean([r["decision"][a]["observability"]["eigenvalues"][0]
                                  for r in rgb if r["seed"] == s]) for a in ARMS] for s in seeds])
    boot = values[np.random.default_rng(102200).integers(len(seeds), size=(2000, len(seeds)))].mean(axis=1)
    intervals = np.quantile(boot[:, 2, None]-boot[:, :2], [.025, .975], axis=0).T.tolist()
    availability = [sum(r["decision"][a]["pose"]["status"] == "estimated" for r in rgb) for a in ARMS]
    passed = all(ci[0] > 0 for ci in intervals) and availability[2] >= max(availability[:2])
    return {"rgb_weakest_gain_ci_vs_G0_G1": intervals, "rgb_pose_available": availability,
            "rgb_rows": len(rgb), "benefit": passed}


def main(root, out):
    for manifest in ("PROTOCOL.sha256", "SOURCE_SHA256SUMS.txt"):
        subprocess.run(["sha256sum", "--strict", "--quiet", "-c", manifest], cwd=HERE, check=True)
    cv2.setNumThreads(1)
    info = load(root)
    pairs = roster(info)
    t100 = read(HERE.parent / "tide-t100/results.json")
    assert json.loads(json.dumps(pairs)) == t100["timing"]
    t101 = read(HERE.parent / "tide-t101/results.json")
    seeds = t101["retained_seeds"]
    assert seeds == [x["seed"] for x in t101["optical"] if x["admitted"]]
    packets = {}
    for line in (HERE.parent / "tide-t101/posterior-issues.jsonl").read_text().splitlines():
        row = json.loads(line)
        packets[row["seed"], row["issue"]["end_ns"], row["noise"]] = row
    # The simulated issue packet assembles when both stereo exposures and the
    # left-clock T90 packet are available. The left clock still drives M08.
    cutoffs = {}
    for mode, groups in pairs.items():
        left, right = info[mode]["clocks"]
        for horizon in HORIZONS:
            for i, j, elapsed in groups[horizon]["pairs"]:
                stamp = int(left[i])
                cutoff = int(max(left[i], right[i]))
                assert cutoff < int(left[j]) and int(left[j])-stamp == elapsed
                for seed, noise in product(seeds, NOISE):
                    packet = packets[seed, stamp, noise]["issue"]
                    assert packet["end_ns"] == stamp <= packet["available_ns"] <= cutoff
                cutoffs[mode, i] = cutoff
    transport = Transport(SCALE)
    assert 10 <= transport.grid[-1]
    rows, prospective = [], []
    for seed in seeds:
        history = timeline(info, {m: sorted(meta["frames"]) for m, meta in info.items()}, seed)

        @lru_cache(maxsize=None)
        def observed(mode, index, encoding):
            meta = info[mode]
            clock, state = history[int(meta["clocks"][0][index])]
            raw = emission(meta["frames"][index][0], transport, state, clock, encoding)
            return raw, gray(raw, mode, t100["thermal_range"])

        @lru_cache(maxsize=None)
        def conditioned(stamp, noise):
            row = packets[seed, stamp, noise]
            posterior = infer(row["issue"], NOISE[noise])
            assert posterior.diagnostics["mass_sha256"] == row["posterior"]["mass_sha256"]
            return posterior

        for mode, groups in pairs.items():
            meta = info[mode]
            k = meta["k"]
            for horizon in HORIZONS:
                for i, j, elapsed in groups[horizon]["pairs"]:
                    stamp = int(meta["clocks"][0][i])
                    step_seed = seed*100000+i*100+j
                    for encoding in ENC[mode]:
                        initial, ig = observed(mode, i, encoding)
                        centers, points, patches, depth, slant = issue_candidates(
                            initial, ig, meta["frames"][i][0], k)
                        jacobians = pose_jacobian(points, k)
                        forecasts = {}
                        for noise in NOISE:
                            matrices, mean, clip = forecast(
                                patches, depth, slant, jacobians, conditioned(stamp, noise),
                                elapsed/1e9, step_seed, transport, encoding)
                            forecasts[noise] = (matrices, [greedy(terms) for terms in mean], clip)

                        # Forecasts and selections are complete before scoring this target.
                        future, fg = observed(mode, j, encoding)
                        destination, tracked, future_j, indices, missing = track(
                            ig, fg, centers, meta["frames"][j][0], k)
                        yy, xx = coordinates(np.rint(destination[indices]).astype(int))
                        future_info = patch_information(luminance(future[yy, xx]))
                        changing = lift(future_info, future_j)
                        fixed = lift(future_info, jacobians[indices])
                        retained = np.zeros((len(centers), 6, 6))
                        retained[indices] = changing
                        for noise, (matrices, choices, clip) in forecasts.items():
                            values = spectrum(matrices)[..., 0]
                            row = {"seed": seed, "noise": noise, "encoding": encoding, "horizon": horizon,
                                   "issue_ns": stamp, "decision_cutoff_ns": cutoffs[mode, i], "source": i, "destination": j, "elapsed_ns": elapsed,
                                   "candidate_pixels": centers.tolist(), "candidates": len(centers),
                                   "valid_tracks": int(tracked.sum()), "observed_patches": len(indices),
                                   "unavailable": dict(missing), "clipped_issue_codes": list(clip),
                                   "prospective_indices": choices,
                                   "forecast_expected_information": [diagnostics(m.mean(axis=0)) for m in matrices],
                                   "weakest_eigenvalue_draw_sd": values.std(axis=1).tolist()}
                            for key, terms in (("changing_geometry", changing), ("fixed_geometry", fixed)):
                                target = diagnostics(terms.sum(axis=0))
                                row[key] = {"target": target,
                                            "crps": crps(values, target["eigenvalues"][0]).tolist()}
                            rows.append(row)
                            prospective.append((choices, points, destination, tracked, retained, k, mode, i, j))
        observed.cache_clear()
        conditioned.cache_clear()
        print(f"Scored history {seed}, {len(rows)} paired rows", flush=True)

    tables = aggregate(rows, seeds)
    passed = material(tables)
    outcome = None
    if passed:
        for row, payload in zip(rows, prospective, strict=True):
            choices, points, destination, tracked, terms, k, mode, i, j = payload
            pose = info[mode]["poses"]
            row["decision"] = decision_outcome(choices, points, destination, tracked, terms, k,
                                               np.linalg.solve(pose[j], pose[i]))
        outcome = decision_summary(rows, seeds)
    result = {
        "protocol_sha256": prior.sha(HERE / "PROTOCOL.md"), "disposition": (
            "A1" if outcome and outcome["benefit"] else "A2" if passed else "B"),
        "arms": list(ARMS), "histories": seeds, "pair_rows": len(rows), "timing": {
            mode: {h: groups[h] for h in HORIZONS} for mode, groups in pairs.items()},
        "joint_recorded_stems": t100["joint_recorded_stems"], "multispectral_decision": False,
        "material_pose_information_skill": passed, "prospective_selection_evaluated": passed,
        "pose_estimator_executed": passed, "decision": outcome, "empirical_covariance_calibrated": False,
        "max_stereo_assembly_delay_ns": max(cutoff-int(info[m]["clocks"][0][i])
                                              for (m, i), cutoff in cutoffs.items()),
        "tables": tables,
    }
    out.mkdir()
    with (out / "paired-scores.jsonl").open("w") as scores:
        for row in rows:
            scores.write(json.dumps(row, allow_nan=False, separators=(",", ":")) + "\n")
    result["paired_scores_sha256"] = prior.sha(out / "paired-scores.jsonl")
    write(out / "results.json", result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("root", type=Path)
    parser.add_argument("out", type=Path)
    args = parser.parse_args()
    main(args.root, args.out)
