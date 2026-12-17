"""Score saved paired observations at the independent history level."""
from collections import Counter

import numpy as np

from study95 import GEOMETRIES, MODES
from reliability import POLICIES, score


def interval(values, coverage=.95):
    return np.quantile(values, [(1-coverage)/2, (1+coverage)/2]).tolist()


def comparison(candidate, comparator, weights, coverage=.95):
    delta = candidate-comparator
    ratio = float(delta.mean()/comparator.mean())
    return {"delta": float(delta.mean()), "interval": interval(weights @ delta, coverage),
            "relative": ratio, "relative_interval": interval(
                (weights @ delta)/(weights @ comparator), coverage)}


def bootstrap(rows):
    rng = np.random.default_rng(95095)
    weights = np.zeros((10000, len(rows)))
    for kind in GEOMETRIES:
        indices = [i for i, row in enumerate(rows) if row["geometry"] == kind]
        n = len(indices)
        weights[:, indices] = rng.multinomial(n, np.full(n, 1/n), size=len(weights)) / len(rows)
    return weights


def joint(y, weights):
    # Column order is neither, LWIR only, RGB only, both.
    cells = np.eye(4)[y @ [2, 1]]
    counts = cells.sum(axis=0).astype(int)
    distribution = np.vstack((cells.mean(axis=0), weights @ cells))
    neither, lwir_only, rgb_only, both = distribution.T
    rgb, lwir = both+rgb_only, both+lwir_only
    denominator = np.sqrt(rgb*lwir*(1-rgb)*(1-lwir))
    phi = np.full_like(rgb, np.nan)
    np.divide(both*neither-rgb_only*lwir_only, denominator, out=phi, where=denominator>0)
    oracle, fixed = 1-neither, np.maximum(rgb, lwir)
    return {"counts_neither_lwir_rgb_both": counts.tolist(), "rgb": float(rgb[0]),
            "lwir": float(lwir[0]), "fixed": float(fixed[0]), "oracle": float(oracle[0]),
            "gap": float((oracle-fixed)[0]), "gap_interval": interval((oracle-fixed)[1:]),
            "phi": float(phi[0]) if np.isfinite(phi[0]) else None,
            "phi_interval": interval(phi[1:][np.isfinite(phi[1:])]) if np.isfinite(phi[1:]).any() else None}


def discordant_auc(y, margin, weights):
    rgb = (y[:,0]==1) & (y[:,1]==0)
    lwir = (y[:,0]==0) & (y[:,1]==1)
    delta = margin[rgb,None]-margin[lwir]
    wins = (delta>0) + .5*(delta==0)
    wr, wl = weights[:,rgb], weights[:,lwir]
    denominator = wr.sum(axis=1)*wl.sum(axis=1)
    selected = denominator>0
    values = np.clip(np.sum((wr[selected] @ wins)*wl[selected], axis=1)/denominator[selected], 0, 1)
    return {"rgb_only": int(rgb.sum()), "lwir_only": int(lwir.sum()),
            "auc": float(wins.mean()) if wins.size else None,
            "interval": interval(values) if len(values) else None,
            "bootstrap_valid": len(values)}


def summarize(rows):
    weights = bootstrap(rows)
    y = np.array([[int(f["correct"]) for f in r["future"]] for r in rows])
    p = np.array([r["predictions"] for r in rows])
    outcomes = {}
    for i, mode in enumerate(MODES):
        metrics = [score(p[:,i,j], y[:,i]) for j in range(3)]
        outcomes[mode] = {
            "scores": {policy: results[0] for policy, results in zip(POLICIES, metrics, strict=True)},
            "comparisons": {
                ref: {name: comparison(metrics[2][k], metrics[j][k], weights,
                                       .975 if ref=="R1" and k==1 else .95)
                      for k, name in enumerate(("brier", "log"), 1)}
                for j, ref in enumerate(POLICIES[:2])},
            "qualified": bool(0 < y[:,i].sum() < len(y) and all(m[0]["ece"]<=.20 for m in metrics))}
    primary = [outcomes[mode]["comparisons"]["R1"]["brier"]["interval"] for mode in MODES]
    disposition = "C"
    if not all(o["qualified"] for o in outcomes.values()):
        disposition = "D"
    elif any(hi < -.005 for _, hi in primary) and all(hi < .005 for _, hi in primary):
        disposition = "A"
    elif all(lo > -.005 for lo, _ in primary):
        disposition = "B"

    transfer = {}
    for metric in rows[0]["transfer"]:
        measures = [r["transfer"][metric] for r in rows]
        observed = np.array([m["observed"] for m in measures])
        latent = np.array([m["latent"] for m in measures])
        error = np.array([m["mean"] for m in measures]) - observed[:,None]
        spread = np.array([m["sd"] for m in measures])
        loss = np.array([m["crps"] for m in measures])
        transfer[metric] = {
            "bias": error.mean(axis=0).tolist(), "mae": np.abs(error).mean(axis=0).tolist(),
            "mean_sd": spread.mean(axis=0).tolist(), "crps": loss.mean(axis=0).tolist(),
            "R2_vs_R1": comparison(loss[:,2], loss[:,1], weights),
            "latent_between_history_sd": float(latent.std()),
            "observed_minus_latent_rms": float(np.sqrt(np.mean((observed-latent)**2)))}
    groups = {"all": joint(y, weights)}
    for kind in GEOMETRIES:
        use = np.array([r["geometry"]==kind for r in rows])
        groups[kind] = joint(y[use], weights[:,use]*len(rows)/use.sum())

    intrinsic = np.array([r["intrinsic_contrast"] for r in rows])
    return {"schema": "ore-ms.t95.v1", "histories": len(rows), "horizon_s": rows[0]["horizon_s"],
            "disposition": disposition, "reliability": outcomes, "transfer": transfer,
            "intrinsic_contrast_mean": intrinsic.mean(axis=0).tolist(),
            "intrinsic_contrast_sd": intrinsic.std(axis=0).tolist(),
            "joint": groups, "discordant_auc": {
                policy: discordant_auc(y, p[:,0,j]-p[:,1,j], weights)
                for j, policy in enumerate(POLICIES)},
            "conditioner_status": dict(Counter(r["forecaster_status"] for r in rows))}
