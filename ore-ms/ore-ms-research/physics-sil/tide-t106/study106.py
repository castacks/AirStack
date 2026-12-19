"""Matched T106 RGB-D graph replay using only arrival-time inputs."""
import argparse
from dataclasses import dataclass
from hashlib import file_digest
import json
from pathlib import Path
import sys
from time import perf_counter

import cv2
import numpy as np

from graph import Graph, chart, matrix, rigid_inverse
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/"tide-t101"))
from measurement import SCALE, infer, path_burden, propagate, simulate
from model import Image, Transport
from study100 import emission, timeline

ARMS = ("P0", "P1", "P2")
SEEDS = list(range(106100,106108))
BUDGET = 4
LIMIT = 400


def read(path):
    return json.loads(path.read_text())


def write(path, obj):
    path.write_text(json.dumps(obj,indent=2,allow_nan=False)+"\n")


def sha(path):
    with path.open("rb") as stream:
        return file_digest(stream,"sha256").hexdigest()


@dataclass
class Features:
    pixels: np.ndarray
    points: np.ndarray
    descriptors: np.ndarray
    quality: np.ndarray
    slant: np.ndarray


def extract(rgb, z, k):
    mask = np.uint8(np.isfinite(z)&(z>=1)&(z<=30))*255
    orb = cv2.ORB_create(nfeatures=LIMIT)
    keys, descriptors = orb.detectAndCompute(cv2.cvtColor(rgb,cv2.COLOR_BGR2GRAY),mask)
    if descriptors is None:
        return Features(np.empty((0,2)),np.empty((0,3)),np.empty((0,32),np.uint8),
                        np.empty(0),np.empty(0))
    pixels = np.array([key.pt for key in keys])
    u,v = np.rint(pixels).astype(int).T
    valid = mask[v,u]>0
    i = np.flatnonzero(valid)[:LIMIT]
    points = (np.c_[pixels[i], np.ones(len(i))] @ np.linalg.inv(k).T)*z[v[i],u[i],None]
    return Features(pixels[i],points,descriptors[i],
                    np.maximum(0.,[keys[j].response for j in i]),np.linalg.norm(points,axis=1))


def factor(a,b,k):
    if min(len(a.descriptors),len(b.descriptors))<12:
        return None,{"reason":"insufficient_features"}
    pairs = [m for m in cv2.BFMatcher(cv2.NORM_HAMMING,crossCheck=True).match(a.descriptors,b.descriptors)
             if m.distance<=64]
    if len(pairs)<12:
        return None,{"reason":"insufficient_matches","matches":len(pairs)}
    x = a.points[[m.queryIdx for m in pairs]]
    y = b.pixels[[m.trainIdx for m in pairs]]
    cv2.setRNGSeed(106)
    ok,r,t,inlier = cv2.solvePnPRansac(x,y,k,None,iterationsCount=100,reprojectionError=2.,
                                     confidence=.99,flags=cv2.SOLVEPNP_EPNP)
    if not ok or inlier is None or len(inlier)<12:
        return None,{"reason":"insufficient_inliers","matches":len(x)}
    ix = inlier[:,0]
    if np.linalg.svd(x[ix]-x[ix].mean(axis=0),compute_uv=False)[-1]<.01:
        return None,{"reason":"depth_degenerate","matches":len(x)}
    r,t = cv2.solvePnPRefineLM(x[ix],y[ix],k,None,r,t)
    out = np.eye(4)
    out[:3,:3],out[:3,3] = cv2.Rodrigues(r)[0],t[:,0]
    projected = cv2.projectPoints(x[ix],r,t,k,None)[0][:,0]
    return out,{"reason":"accepted","matches":len(x),"inliers":len(ix),
                "median_residual_px":float(np.median(np.linalg.norm(projected-y[ix],axis=1)))}


def utility(feat,arm,burden,transport):
    if not len(feat.quality):
        return 0.
    if arm == "P0":
        return float(feat.quality.mean())
    # T101 effective-burden proxy on stored slant paths. Retention sees no pose reference.
    path = np.minimum(feat.slant,30.)
    def tx(b):
        return transport.evaluate(b[:,None]*path)[...,:3].mean(axis=-1)
    ratio = tx(burden[ARMS.index(arm)])/tx(burden[0])
    return float(np.mean(np.square(ratio).mean(axis=0)*feat.quality))


class Estimator:
    def __init__(self, arm,k,transport):
        self.arm,self.k,self.transport = arm,k,transport
        self.graph = Graph()
        self.active = {}
        self.rows = []

    def step(self,i,stamp,features,burden):
        start = perf_counter()
        graph = self.graph
        log = {"id":i,"time_s":float(stamp),"attempts":[],"eviction":None,
               "marginalization":None,"pose":None,"utility":{}}
        if i == 0:
            graph.poses[0] = np.zeros(6)
            self.active[0] = features
        else:
            edges = []
            for j in sorted(self.active):
                measured,evidence = factor(self.active[j],features,self.k)
                log["attempts"].append({"source":j,"historical":j<i-1,**evidence})
                if measured is not None:
                    edges.append((j,i,measured,evidence["inliers"]))
            if edges:
                j,_,best,_ = max(edges,key=lambda e:(e[3],e[0]))
                graph.poses[i] = chart(matrix(graph.poses[j]) @ rigid_inverse(best))
                self.active[i] = features
                graph.edges.extend([e[:3] for e in edges])
                graph.optimize()
        if i in graph.poses:
            log["pose"] = matrix(graph.poses[i]).tolist()
        log["processing_keyframes"] = len(self.active)
        log["processing_descriptor_bytes"] = sum(x.descriptors.nbytes for x in self.active.values())
        if len(self.active)>BUDGET:
            scores = {j:utility(x,self.arm,burden,self.transport)
                      for j,x in self.active.items() if j != i}
            evicted = min(scores,key=lambda j:(scores[j],j))
            log["utility"] = scores
            log["eviction"] = evicted
            log["marginalization"] = graph.evict(evicted)
            del self.active[evicted]
        log["active"] = sorted(self.active)
        log["factors"] = len(graph.edges)
        log["descriptor_bytes"] = sum(x.descriptors.nbytes for x in self.active.values())
        log["elapsed_s"] = perf_counter()-start
        assert len(self.active)<=BUDGET and log["descriptor_bytes"]<=BUDGET*LIMIT*32
        self.rows.append(log)


def metrics(rows,truth,mask=None):
    use = np.array([r["pose"] is not None for r in rows])
    if mask is not None:
        use &= mask
    actual = {i:np.array(rows[i]["pose"]) for i in np.flatnonzero(use)}
    errors = [float(np.linalg.norm(actual[i][:3,3]-truth[i,:3,3])) if i in actual else None
              for i in range(len(rows))]
    rpe = []
    for i in actual:
        if i-1 not in actual:
            continue
        rel = rigid_inverse(actual[i-1]) @ actual[i]
        ref = rigid_inverse(truth[i-1]) @ truth[i]
        delta = rigid_inverse(ref) @ rel
        rpe.append((np.linalg.norm(delta[:3,3]),np.degrees(np.linalg.norm(chart(delta)[3:]))))
    last = actual[max(actual)] if actual else np.eye(4)
    return {"available":len(actual),"ate_rmse_m":float(np.sqrt(np.mean([e**2 for e in errors if e is not None])))
            if actual else None,"translation_error_m":errors,"adjacent_pairs":len(rpe),
            "rpe_median":np.median(rpe,axis=0).tolist() if rpe else None,
            "final_translation_m":float(np.linalg.norm(last[:3,3])),
            "final_rotation_deg":float(np.degrees(np.linalg.norm(chart(last)[3:])))}


def operations(rows):
    attempts = [x for r in rows for x in r["attempts"]]
    accepted = [x for x in attempts if x["reason"]=="accepted"]
    return {"attempts":len(attempts),"factors_established":len(accepted),
            "historical_attempts":sum(x["historical"] for x in attempts),
            "historical_factors":sum(x["historical"] for x in accepted),
            "evictions":sum(r["eviction"] is not None for r in rows),
            "failed_ids":[r["id"] for r in rows if r["pose"] is None],
            "max_resident":max(len(r["active"]) for r in rows),
            "peak_processing":max(r["processing_keyframes"] for r in rows),
            "max_factors":max(r["factors"] for r in rows),
            "max_descriptor_bytes":max(r["descriptor_bytes"] for r in rows),
            "max_processing_descriptor_bytes":max(r["processing_descriptor_bytes"] for r in rows),
            "solver_frontend_s":sum(r["elapsed_s"] for r in rows),
            "prior_updates":sum(r["marginalization"] is not None for r in rows),
            "median_eviction_age_s":float(np.median([r["time_s"]-rows[r["eviction"]]["time_s"]
                                                   for r in rows if r["eviction"] is not None]))
            if any(r["eviction"] is not None for r in rows) else None}


def clean_gate(m,o):
    return (m["available"]>=115 and o["factors_established"]>=100 and o["historical_factors"]>=1
            and m["final_translation_m"]>.5 and m["final_rotation_deg"]>3
            and m["ate_rmse_m"]<=.20 and m["rpe_median"][0]<=.04 and m["rpe_median"][1]<=1.)


def inputs(base):
    pinned = read(HERE.parent/"tide-t105/TRAJECTORY_MANIFEST.json")
    assert sha(base/"t105-isaac-rgbd.tar.gz")==pinned["archive"]["sha256"]
    root = base/"trajectory"
    for name,digest in read(HERE.parent/"tide-t105/results.json")["files_sha256"].items():
        assert sha(root/name)==digest,name
    ledger = [json.loads(x) for x in (root/"frames.jsonl").read_text().splitlines()]
    assert [r["id"] for r in ledger]==list(range(121))
    stamps = np.array([r["timeline_seconds"] for r in ledger])
    labels = np.array([r["world_from_optical"] for r in ledger])
    truth = rigid_inverse(labels[0]) @ labels
    k = np.array(read(root/"calibration.json")["K"])
    return root, stamps, truth, k


def arrivals(root):
    for i in range(121):
        yield cv2.imread(str(root/f"{i:06}.png")),np.load(root/f"{i:06}.npy",allow_pickle=False)


def run_clean(root,stamps,k):
    solver = Estimator("P0",k,None)
    for i,(raw,z) in enumerate(arrivals(root)):
        solver.step(i,stamps[i],extract(raw,z,k),None)
    return solver.rows


def weather(stamps):
    ns = np.rint(stamps*1e9).astype(np.int64)
    return ns,{seed:timeline({"rgb":{"clocks":[ns]}},{"rgb":range(121)},seed) for seed in SEEDS}


def preflight(root,ns,k,histories,transport):
    peaks = {s:0. for s in histories}
    for i,(raw,z) in enumerate(arrivals(root)):
        image = Image.build(raw,z,np.isfinite(z)&(z>0),k)
        for seed,history in histories.items():
            time,state = history[int(ns[i])]
            tau = float(image.column(state,time).max(initial=0)*transport.scale*transport.ext)
            peaks[seed] = max(peaks[seed],tau)
    return peaks


def compare_history(root,stamps,ns,k,seed,history,transport):
    solvers = {a:Estimator(a,k,transport) for a in ARMS}
    issues = []
    for i,(raw,z) in enumerate(arrivals(root)):
        time,state = history[int(ns[i])]
        image = Image.build(raw,z,np.isfinite(z)&(z>0),k)
        degraded = emission(image,transport,state,time,"RGB-E0")
        features = extract(degraded,z,k)
        burden = None
        if i >= BUDGET:
            packet = simulate(float(path_burden(state,time)),int(ns[i]),seed*1000+i,1.)
            posterior = infer(packet,1.)
            assert packet["available_ns"]<=int(ns[i])
            elapsed = float(stamps[min(i+6,120)]-stamps[i])
            # The terminal cutoff has no future arrival: propagation is identity.
            burden = (propagate(posterior,elapsed,seed*1000+i) if elapsed > 0
                      else np.tile(posterior.issue_burden,(3,1)))
            issues.append({"id":i,"horizon_s":elapsed,"packet":packet,
                           "posterior":posterior.diagnostics})
        for solver in solvers.values():
            solver.step(i,stamps[i],features,burden)
    return {arm:s.rows for arm,s in solvers.items()},issues


def compare_paths(rows):
    out = {}
    for control in ARMS[:2]:
        a,b = rows[control],rows["P2"]
        from_sets = [set(r["active"]) for r in a]
        to_sets = [set(r["active"]) for r in b]
        overlap = [len(x&y)/len(x|y) for x,y in zip(from_sets,to_sets,strict=True)]
        def exclusive(method, other):
            return sum(attempt["historical"] and attempt["reason"]=="accepted" and
                       attempt["source"] not in other[i-1]
                       for i,r in enumerate(method) if i>0 for attempt in r["attempts"])
        out[control] = {"different_active_rows":sum(x!=y for x,y in zip(from_sets,to_sets,strict=True)),
                        "different_evictions":sum(x["eviction"]!=y["eviction"] for x,y in zip(a,b,strict=True)),
                        "mean_active_jaccard":float(np.mean(overlap)),
                        "P2_exclusive_historical_factors":exclusive(b,from_sets),
                        "control_exclusive_historical_factors":exclusive(a,to_sets)}
    return out


def effects(history):
    result = {}
    for control in ARMS[:2]:
        v = np.array([[r["metrics"][a]["ate_rmse_m"] for a in (control,"P2")] for r in history])
        draw = np.random.default_rng(106200).integers(len(v),size=(2000,len(v)))
        sampled = v[draw].mean(axis=1)
        coverage = [[r["metrics"][a]["available"] for a in (control,"P2")] for r in history]
        means = v.mean(axis=0)
        ci = np.quantile(1-sampled[:,1]/sampled[:,0],[.025,.975])
        result[control] = {"gain":float(1-means[1]/means[0]),"gain_ci":ci.tolist(),
                           "means_m":means.tolist(),"paired_difference_m":float(np.mean(v[:,1]-v[:,0])),
                           "availability_gate":all(y>=x and y>=109 and x>=109 for x,y in coverage)}
    return result


def main(base,out,existing_clean=None):
    cv2.setNumThreads(1)
    root,stamps,truth,k = inputs(base)
    out.mkdir(exist_ok=existing_clean is not None)
    if existing_clean is None:
        rows = run_clean(root,stamps,k)
        m,o = metrics(rows,truth),operations(rows)
        clean = {"rows":rows,"metrics":m,"operations":o,"admitted":clean_gate(m,o)}
        write(out/"clean.json",clean)
    else:
        clean = read(existing_clean)
        assert clean["admitted"] == clean_gate(clean["metrics"],clean["operations"])
    result = {"baseline":"389847774f0d2bcd88b877cd56b73f982f5bd952",
              "protocol_sha256":sha(HERE/"PROTOCOL.md"),"clean_admitted":clean["admitted"],
              "clean_metrics":clean["metrics"],"clean_operations":clean["operations"],"histories":[],
              "budget":BUDGET,"depth":"operational simulated metric depth","disposition":"D"}
    if not clean["admitted"]:
        write(out/"results.json",result)
        return
    transport = Transport(SCALE)
    ns, histories = weather(stamps)
    peaks = preflight(root,ns,k,histories,transport)
    result["spectral_tau"] = peaks
    admitted = [s for s in SEEDS if peaks[s] <= .30]
    result["admitted_seeds"] = admitted
    print("Preflight",peaks,flush=True)
    if len(admitted)<4:
        write(out/"results.json",result)
        return
    for seed in admitted:
        rows,issues = compare_history(root,stamps,ns,k,seed,histories[seed],transport)
        common = np.array([all(rows[a][i]["pose"] is not None for a in ARMS) for i in range(121)])
        payload = {"seed":seed,"rows":rows,"issues":issues,
                   "metrics":{a:metrics(r,truth) for a,r in rows.items()},
                   "common_metrics":{a:metrics(r,truth,common) for a,r in rows.items()},
                   "operations":{a:operations(r) for a,r in rows.items()},
                   "mechanism":compare_paths(rows)}
        write(out/f"history-{seed}.json",payload)
        del payload["rows"],payload["issues"]
        result["histories"].append(payload)
        print(seed,[payload["metrics"][a]["ate_rmse_m"] for a in ARMS],flush=True)
    result["effects"] = effects(result["histories"])
    sensitive = any(x["mechanism"]["P1"]["different_active_rows"] and
                    (x["mechanism"]["P1"]["P2_exclusive_historical_factors"] or
                     x["mechanism"]["P1"]["control_exclusive_historical_factors"])
                    for x in result["histories"])
    material = all(x["availability_gate"] and x["gain_ci"][0]>=.10 for x in result["effects"].values())
    result["mechanism_verified"] = sensitive
    result["disposition"] = "A" if material and sensitive else "B" if sensitive else "C"
    write(out/"results.json",result)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("base",type=Path)
    parser.add_argument("out",type=Path)
    parser.add_argument("--existing-clean",type=Path)
    args = parser.parse_args()
    main(args.base,args.out,args.existing_clean)
