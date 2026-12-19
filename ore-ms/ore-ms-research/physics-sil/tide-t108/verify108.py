"""T107 decision-envelope and retained-evidence verification, with no new replay."""
import argparse
from collections import Counter
from hashlib import file_digest
from itertools import combinations, product
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent/"tide-t107"))
from study107 import stride_decision

ACTIONS = (0, 1, 2, 3)


def read(path):
    return json.loads(path.read_text())


def sha(path):
    with path.open("rb") as stream:
        return file_digest(stream,"sha256").hexdigest()


def margin(a,b,remaining,previous,localized,support):
    """Return constant, next-quality coefficient and six-tick change coefficient."""
    geometry = .32*(min(a,remaining)-min(b,remaining))
    switching = -.04*(abs(a-previous)-abs(b-previous))
    completion = .40*(int(a>=remaining)-int(b>=remaining))
    optical = 1.6*(1 if localized else .8)*(support[a]-support[b])
    return geometry+switching+completion,optical,.12*(b-a)


def envelope(support):
    bins = {}
    for remaining_group in (1,2,3,4):
        # End reward is possible at remaining=3, and absent at remaining>=4.
        mins = {}
        for b in (0,1,2):
            values = []
            for previous,localized,quality,change in product(ACTIONS,(False,True),(0.,1.),(-1.,1.)):
                c,w,v = margin(3,b,remaining_group,previous,localized,support)
                values.append(c+w*quality+v*change)
            mins[str(b)] = min(values)
        bins[str(remaining_group)] = mins
    extrema = {str(i):set() for i in (1,2,3,4)}
    incorrect_progress = 0
    count = 0
    pair_checks = 0
    for rem,prev,localized,hold,quality in product(range(1,121),ACTIONS,(False,True),(False,True),
                                                   product((0.,1.),repeat=3)):
        opts = ACTIONS if hold else ACTIONS[1:]
        selected,scores = stride_decision(120-rem,prev,opts,support,quality,localized)
        extrema[str(min(rem,4))].add(selected)
        incorrect_progress += min(selected,rem)!=min(3,rem)
        for a,b in combinations(opts,2):
            c,w,v = margin(a,b,rem,prev,localized,support)
            np.testing.assert_allclose(scores[a]-scores[b],c+w*quality[1]+v*(quality[2]-quality[0]),
                                       atol=5e-16,rtol=5e-15)
            pair_checks += 1
        count += 1
    # With r>=4 every capped displacement is distinct. For r=1,2,
    # also prove dominance over the shorter actual displacements, not labels.
    assert all(min(bins[r].values())>0 for r in ("3","4"))
    assert bins["1"]["0"]>0 and min(bins["2"][b] for b in ("0","1"))>0
    thresholds = {}
    for slower in (0,1,2):
        c,w,v = margin(3,slower,4,slower,True,support)
        thresholds[str(slower)] = {
            "next_quality_to_tie_with_ideal_clearing": (c+v)/(-w) if w<0 else None,
            "clearing_change_to_tie_at_best_supported_next_quality": (c+min(w,0.))/(-v),
        }
    return {"corner_states":count,"symbolic_pair_checks":pair_checks,
            "incorrect_capped_progress_corners":incorrect_progress,
            "minimum_margin_3_vs_slower_by_remaining_group":bins,
            "selected_labels_at_corners":{k:sorted(v) for k,v in extrema.items()},
            "best_case_tie_thresholds":thresholds}


def evidence(root,t105_root):
    manifest = read(HERE.parent/"tide-t107/evidence.json")
    report = read(HERE.parent/"tide-t107/results.json")
    assert sha(HERE.parent/"tide-t107/results.json")==manifest["results_sha256"]
    assert sha(root/"t107-navigation-evidence.tar.gz")==manifest["archive"]["sha256"]
    assert sha(t105_root/"t105-isaac-rgbd.tar.gz")==manifest["t105_sha256"]
    for name,digest in manifest["files_sha256"].items():
        assert sha(root/name)==digest,name
    assert report["disposition"]=="C" and len(report["histories"])==8
    support_result = {}
    observed = {str(a):[] for a in (2,3)}
    counts = {str(a):Counter() for a in (2,3)}
    qualities, perturbations, gaps = [],[],[]
    for row in report["histories"]:
        h = read(root/f'history-{row["seed"]}.json')
        assert h["missions"]["N2"]["arrivals"]==h["missions"]["N3"]["arrivals"]
        for arm,stride in (("N0",2),("N3",3)):
            ride = h["missions"][arm]
            c = counts[str(stride)]
            for j,r in enumerate(ride["graph"]):
                c["poses_returned"] += r["pose"] is not None
                c["graph_acquisitions"] += 1
                for edge in r["attempts"]:
                    c["attempts"] += 1
                    c["accepted"] += edge["reason"]=="accepted"
                    if edge["source"]==j-1:
                        c["immediate_attempts"] += 1
                        c["immediate_accepted"] += edge["reason"]=="accepted"
                        if edge["reason"]=="accepted":
                            observed[str(stride)].append(edge["inliers"])
        for x,y in zip(h["missions"]["N2"]["decisions"],h["missions"]["N3"]["decisions"],strict=True):
            assert x["action"]==y["action"]==3
            qualities.append(y["quality"])
            gaps.append(y["scores"]["3"]-max(v for a,v in y["scores"].items() if a!="3"))
            perturbations.append(max(abs(y["scores"][a]-x["scores"][a]) for a in x["scores"]))
    for stride in ("1","2","3"):
        clean = report["clean"][stride]
        support_result[stride] = {"clean_admitted":clean["admitted"],
                                  "clean_median_adjacent_inliers":clean["median_adjacent_inliers"],
                                  "clean_immediate_factor_rate":clean["immediate_factor_rate"],
                                  "clean_available":clean["pose"]["available"]}
        if stride in counts:
            values = observed[stride]
            support_result[stride].update(dict(counts[stride]),
                                           degraded_min_accepted_adjacent_inliers=min(values),
                                           degraded_median_accepted_adjacent_inliers=float(np.median(values)),
                                           degraded_max_accepted_adjacent_inliers=max(values))
    return {"support_curve":support_result,"hard_minimum_inliers":12,
            "hard_minimum_centered_3d_singular_m":.01,
            "m08_quality_range_by_coordinate":np.column_stack((np.min(qualities,axis=0),
                                                               np.max(qualities,axis=0))).tolist(),
            "m08_action_margin_minimum":min(gaps),"m08_max_score_perturbation_vs_persistence":max(perturbations),
            "audited_m08_decisions":len(perturbations),
            "retained_onset_clearing":manifest["onset_clearing"],
            "t107_utility_effects":report["effects"],
            "route_support_forecast_mapping_admitted":False,
            "comparison_executed":False}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("t107_artifacts",type=Path)
    p.add_argument("t105_artifacts",type=Path)
    p.add_argument("output",type=Path)
    args=p.parse_args()
    frozen = read(HERE.parent/"tide-t107/results.json")
    support = {int(a):x for a,x in frozen["support"].items()} | {0:0.}
    result = {"disposition":"C","baseline":"235ae523e503dd364381c285ca799d6e8640e96e",
              "protocol_sha256":sha(HERE/"PROTOCOL.md"),
              "T107_disposition":"C","support_curve_normalized":support,
              "sensitivity":envelope(support),
              "evidence":evidence(args.t107_artifacts,args.t105_artifacts),
              "int17":"OPEN / HOLD","m12_hil":"deferred","m13":"unauthorized"}
    args.output.write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    main()
