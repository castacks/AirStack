"""Discrete T105 route-indexed navigation using the unchanged T106 RGB-D graph."""
import argparse
from collections import Counter
from pathlib import Path
import sys
from time import perf_counter

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent/"tide-t106"))
from study106 import (Estimator, Image, Transport, SCALE, cv2, emission, extract, infer,
                      inputs, metrics, operations, path_burden, propagate, read, rigid_inverse,
                      sha, simulate, timeline, write)
from model import AXIAL
from measurement import prior
from graph import chart

END = 120
TICKS = 150
CHECKPOINTS = tuple(range(0,121,6))
ARMS = ("N0","N1","N2","N3")
SEEDS = tuple(range(107100,107108))


def admit(root,truth,k):
    report = {}
    for stride in (1,2,3):
        indices = list(range(0,121,stride))
        solver = Estimator("P0",k,None)
        for j,i in enumerate(indices):
            raw,z = observation(root,i)
            solver.step(j,.1*j,extract(raw,z,k),None)
        m,o = metrics(solver.rows,truth[indices]),operations(solver.rows)
        support = [next((x["inliers"] for x in r["attempts"] if x["source"]==j-1
                         and x["reason"]=="accepted"),0) for j,r in enumerate(solver.rows[1:],1)]
        rate = np.count_nonzero(support)/len(support)
        passed = (m["available"]>=.95*len(indices) and rate>=.90 and m["ate_rmse_m"]<=.20
                  and m["rpe_median"][0]<=.04 and m["rpe_median"][1]<=1.)
        report[stride] = {"admitted":bool(passed),"frames":len(indices),"pose":m,"operations":o,
                          "immediate_factor_rate":float(rate),"median_adjacent_inliers":float(np.median(support))}
    return report


def observation(root,i):
    return cv2.imread(str(root/f"{i:06}.png")),np.load(root/f"{i:06}.npy",allow_pickle=False)


def choices(admitted,consecutive,total):
    return tuple(admitted) if consecutive>=2 or total>=12 else (0,*admitted)


def stride_decision(i,previous,allowed,support,quality,localized):
    q0,q1,q6 = quality
    values = {a: .32*min(a,END-i)+1.6*support.get(a,0)*q1*(1 if localized else .8)
              + .12*(3-a)*(q6-q0)-.04*abs(a-previous)-.025+.40*(i+a>=END) for a in allowed}
    return max(values,key=lambda a:(values[a],a)),values


def quality(transport,burden):
    return np.square(transport.evaluate(10*np.asarray(burden))[...,:3].mean(axis=-1))


class Mission:
    def __init__(self,arm,k):
        self.arm = arm
        self.route = 0
        self.previous = 2
        self.holds = self.consecutive = 0
        self.estimator = Estimator("P0",k,None)
        self.arrivals = []
        self.decisions = []

    def acquire(self,tick,features,optical_depth):
        self.estimator.step(len(self.arrivals),tick/10,features,None)
        self.arrivals.append({"tick":tick,"route":self.route,"max_spectral_tau":optical_depth})

    def decide(self,tick,admitted,support,qualities):
        allowed = choices(admitted,self.consecutive,self.holds)
        localized = self.estimator.rows[-1]["pose"] is not None
        if self.arm=="N0":
            action, values = 2,{}
        else:
            action, values = stride_decision(self.route,self.previous,allowed,support,qualities,localized)
        assert action in allowed
        self.decisions.append({"tick":tick,"route":self.route,"action":action,
                               "allowed":allowed,"quality":qualities,"scores":values})
        self.route = min(self.route+action,END)
        self.previous = action
        self.holds += action==0
        self.consecutive = self.consecutive+1 if action==0 else 0
        return action


def atmospheric(root,k,transport):
    max_slant = 0.
    for i in range(121):
        raw,z = observation(root,i)
        image = Image.build(raw,z,np.isfinite(z)&(z>0),k)
        max_slant = max(max_slant,float(image.path.max(initial=0)))
    ns = np.arange(TICKS+1,dtype=np.int64)*100_000_000
    histories = {seed:timeline({"rgb":{"clocks":[ns]}},{"rgb":range(TICKS+1)},seed) for seed in SEEDS}
    bounds = {}
    for seed,states in histories.items():
        peak = max(prior.slab_burden(AXIAL,state,time).max() for time,state in states.values())
        bounds[seed] = float(peak*max_slant*SCALE*transport.ext)
    return ns,histories,bounds


def simulate_history(root,k,transport,seed,ns,history,admitted,support):
    missions = {a:Mission(a,k) for a in ARMS}
    arrived = {a:True for a in ARMS}
    issues = []
    optical = []
    for tick,stamp in enumerate(ns):
        time,state = history[int(stamp)]
        cache = {}
        for a,m in missions.items():
            if arrived[a]:
                i = m.route
                if i not in cache:
                    raw,z = observation(root,i)
                    image = Image.build(raw,z,np.isfinite(z)&(z>0),k)
                    column = image.column(state,time)
                    tau = float(column.max(initial=0)*SCALE*transport.ext)
                    assert tau<=.30
                    rgb = emission(image,transport,state,time,"RGB-E0")
                    cache[i] = (extract(rgb,z,k),tau)
                m.acquire(tick,*cache[i])
            arrived[a] = False
        active = [a for a,m in missions.items() if m.route<END]
        optical.append(float(quality(transport,path_burden(state,time))))
        if not active or tick==TICKS:
            break
        packet = simulate(float(path_burden(state,time)),int(stamp),seed*1000+tick,1.)
        assert packet["available_ns"]==int(stamp)
        posterior = infer(packet,1.)
        current = float(quality(transport,posterior.issue_burden).mean())
        forecasts = {1:propagate(posterior,.1,seed*1000+tick),
                     6:propagate(posterior,min(6,TICKS-tick)/10,seed*1000+tick+100_000)}
        issues.append({"tick":tick,"measurement":packet,"posterior":posterior.diagnostics,
                       "quality_now":current})
        for a in active:
            ix = {"N1":0,"N2":1,"N3":2}.get(a,0)
            q = [current,*[float(quality(transport,forecasts[h][ix]).mean()) for h in (1,6)]]
            arrived[a] = bool(missions[a].decide(tick,admitted,support,q))
    return missions,issues,optical


def localized(m):
    return {a["route"]:np.asarray(r["pose"]) for a,r in
            zip(m.arrivals,m.estimator.rows,strict=True) if r["pose"] is not None}


def spatial(m,truth,indices):
    x = localized(m)
    valid = [i for i in indices if i in x]
    err = [float(np.linalg.norm(x[i][:3,3]-truth[i,:3,3])) for i in valid]
    delta = []
    spans = []
    for a,b in zip(valid,valid[1:]):
        residual = rigid_inverse(rigid_inverse(truth[a])@truth[b]) @ rigid_inverse(x[a]) @ x[b]
        delta.append([float(np.linalg.norm(residual[:3,3])),
                      float(np.degrees(np.linalg.norm(chart(residual)[3:])))])
        spans.append([a,b,float(np.linalg.norm(truth[b,:3,3]-truth[a,:3,3]))])
    return {"indices":valid,"rmse_m":float(np.sqrt(np.mean(np.square(err)))) if err else None,
            "rpe_median":np.median(delta,axis=0).tolist() if delta else None,"relative_spans":spans}


def summarize_mission(m,truth,common):
    local = localized(m)
    rows = m.estimator.rows
    route_ids = [r["route"] for r in m.arrivals]
    actions = [d["action"] for d in m.decisions]
    switches = sum(x!=y for x,y in zip([2,*actions],actions))
    duration = len(actions)/10
    dist = np.linalg.norm(np.diff(truth[:,:3,3],axis=0),axis=1)
    checkpoint = [max(0.,1-np.linalg.norm(local[i][:3,3]-truth[i,:3,3])/.20) if i in local else 0.
                  for i in CHECKPOINTS]
    score = 100*(m.route==END)+20*m.route/END-.5*duration-.05*switches+10*np.mean(checkpoint)
    gaps = [b["route"] for a,b in zip(m.arrivals,m.arrivals[1:]) if
            a["route"] not in local and b["route"] in local]
    actual_tau = [a["max_spectral_tau"] for a in m.arrivals]
    return {"completion":m.route==END,"last_index":m.route,"progress":m.route/END,
            "route_distance_m":float(dist[:m.route].sum()),"arrival_route_indices":route_ids,
            "mission_s":duration,"acquisitions":len(m.arrivals),"pose_available":len(local),
            "viewpoint_coverage":len(m.arrivals)/121,"checkpoint_availability":sum(i in local for i in CHECKPOINTS),
            "action_counts":{str(a):actions.count(a) for a in range(4)},
            "switches":switches,"lag_recovery_route_indices":gaps,
            "failed_action_count":0,"score":float(score),
            "acquisition_tau_mean":float(np.mean(actual_tau)),"acquisition_tau_peak":max(actual_tau),
            "common_checkpoint_pose":spatial(m,truth,common),
            "resources":operations(rows)}


def compare_actions(a,b,optical):
    first = {}
    second = {}
    for d in a.decisions:
        first.setdefault(d["route"],d)
    for d in b.decisions:
        second.setdefault(d["route"],d)
    shared = sorted(first.keys()&second.keys())
    aligned = [i for i in shared if first[i]["tick"]==second[i]["tick"]]
    outcome = {"shared_decision_views":len(shared),
               "different_shared_view_strides":sum(first[i]["action"]!=second[i]["action"] for i in shared),
               "cocausal_views":len(aligned),"different_cocausal_strides":sum(
               first[i]["action"]!=second[i]["action"] for i in aligned),
               "different_acquisition_schedule":a.arrivals!=b.arrivals if a.route==b.route else True}
    for name,sign in (("onset",-1),("clearing",1)):
        cohort = [i for i in aligned if (t:=first[i]["tick"])+6<len(optical)
                  and sign*(optical[t+6]-optical[t])>=.005]
        outcome[name] = {"cocausal_views":len(cohort),
                         "different_actions":sum(first[i]["action"]!=second[i]["action"] for i in cohort)}
    return outcome


def effects(histories):
    out = {}
    for control in ("N2","N1","N0"):
        delta = np.array([h["metrics"]["N3"]["score"]-h["metrics"][control]["score"] for h in histories])
        indices = np.random.default_rng(107200).integers(len(delta),size=(2000,len(delta)))
        out[control] = {"utility_delta":float(delta.mean()),
                        "ci":np.quantile(delta[indices].mean(axis=1),[.025,.975]).tolist(),
                        "completion_progress_gate":all(h["metrics"]["N3"]["completion"]>=h["metrics"][control]["completion"]
                            and h["metrics"]["N3"]["progress"]>=h["metrics"][control]["progress"] for h in histories)}
    return out


def main(base,out,cached_clean=None):
    cv2.setNumThreads(1)
    root,_,truth,k = inputs(base)
    out.mkdir(exist_ok=cached_clean is not None)
    clean = read(cached_clean) if cached_clean else {str(a):row for a,row in admit(root,truth,k).items()}
    if not cached_clean:
        write(out/"clean.json",clean)
    admitted = sorted(int(a) for a,x in clean.items() if x["admitted"])
    result = {"baseline":"1d74df3bc89ee35db98d40fa9a3e5e9bec714a27",
              "protocol_sha256":sha(HERE/"PROTOCOL.md"),"clean":clean,"admitted_positive_strides":admitted,
              "disposition":"D","histories":[],"budget":4,"maximum_mission_s":15,
              "depth":"operational clean simulated metric depth"}
    if 2 not in admitted or len(admitted)<2:
        write(out/"results.json",result)
        return
    peak = max(clean[str(a)]["median_adjacent_inliers"] for a in admitted)
    support = {a:clean[str(a)]["median_adjacent_inliers"]/peak for a in admitted}
    result["support"] = support
    transport = Transport(SCALE)
    ns,histories,bounds = atmospheric(root,k,transport)
    result["guard"] = bounds
    eligible = [seed for seed in SEEDS if bounds[seed]<=.30]
    result["admitted_seeds"] = eligible
    print("Admitted histories",eligible,flush=True)
    if len(eligible)<4:
        write(out/"results.json",result)
        return
    for seed in eligible:
        start = perf_counter()
        missions,issues,_ = simulate_history(root,k,transport,seed,ns,histories[seed],admitted,support)
        common = [i for i in CHECKPOINTS if all(i in localized(m) for m in missions.values())]
        optical = [float(quality(transport,path_burden(state,time)))
                   for time,state in histories[seed].values()]
        payload = {"seed":seed,"metrics":{a:summarize_mission(m,truth,common) for a,m in missions.items()},
                   "common_checkpoint_indices":common,
                   "comparison":{a:compare_actions(missions["N3"],missions[a],optical) for a in ARMS[:-1]},
                   "runtime_s":perf_counter()-start}
        result["histories"].append(payload)
        write(out/f"history-{seed}.json",payload | {
            "issues":issues,"truth_photometric_quality_scorer_only":optical,
            "missions":{a:{"arrivals":m.arrivals,"decisions":m.decisions,"graph":m.estimator.rows}
                        for a,m in missions.items()},
        })
        print(seed,[(a,payload["metrics"][a]["mission_s"],payload["metrics"][a]["score"]) for a in ARMS],
              flush=True)
    result["effects"] = effects(result["histories"])
    changed = any(h["comparison"]["N2"]["different_acquisition_schedule"] for h in result["histories"])
    material = all(result["effects"][a]["completion_progress_gate"] and result["effects"][a]["ci"][0]>=2
                   for a in ("N2","N1"))
    result["disposition"] = "C" if not changed else "A" if material else "B"
    write(out/"results.json",result)


if __name__=="__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("base",type=Path)
    p.add_argument("out",type=Path)
    p.add_argument("--existing-clean",type=Path)
    args = p.parse_args()
    main(args.base,args.out,args.existing_clean)
