"""T92 separate correctness map. The frozen A01 score and cutoff are inputs."""
from collections import Counter
import math

MIN_PROPOSALS = 73
Z = 1.96
BINS = 10
LIMIT = .05


def wilson(k, n):
    if not n:
        return [None, None]
    p = k/n
    center = p+Z**2/(2*n)
    radius = Z*math.sqrt((p*(1-p)+Z**2/(4*n))/n)
    scale = 1+Z**2/n
    return [max(0.,(center-radius)/scale), min(1.,(center+radius)/scale)]


def ratio(a,b):
    return a/b if b else None


def score_bin(row):
    score = float(row["score"])
    if not 0 <= score <= 1:
        raise ValueError("unbounded proposal score")
    return min(int(score*BINS),BINS-1)


def correctness(row, label):
    return bool(row["x"] and label=="present" and
                math.hypot(float(row["x"])-16,float(row["y"])-12)<=1)


def reliability(rows, labels):
    bins = [{"n":0,"correct":0} for _ in range(BINS)]
    for row in rows:
        if row["x"]:
            cell = bins[score_bin(row)]
            cell["n"] += 1
            cell["correct"] += correctness(row,labels[row["id"]])
    for cell in bins:
        n,c = cell["n"],cell["correct"]
        interval = wilson(c,n)
        cell.update(observed=ratio(c,n),wilson95=interval,
                    minimum_met=n>=MIN_PROPOSALS and interval[0]>=1-LIMIT)
    return bins


def make_map(bins):
    return [(cell["correct"]+1)/(cell["n"]+2) if cell["minimum_met"] else None
            for cell in bins]


def summary(rows, labels, issued, mapping=None):
    if len(rows)!=len(labels) or {r["id"] for r in rows}!=set(labels):
        raise ValueError("proposal and truth roster mismatch")
    correct = {r["id"] for r in rows if correctness(r,labels[r["id"]])}
    proposed = {r["id"] for r in rows if r["x"]}
    positive = {i for i,label in labels.items() if label=="present"}
    assert issued <= proposed
    counts = Counter(labels.values())
    neg = {}
    for label in ("absent","hidden"):
        keys = {i for i in labels if labels[i]==label}
        fp,fi = len(keys&proposed),len(keys&issued)
        neg[label] = {"n":len(keys),"false_proposals":fp,"false_issues":fi,
                      "false_proposal_rate":ratio(fp,len(keys)),
                      "false_issue_rate":ratio(fi,len(keys)),
                      "false_issue_wilson95":wilson(fi,len(keys))}
    reliability_rows = reliability(rows,labels)
    known = [(mapping[score_bin(r)], r["id"] in correct) for r in rows
             if mapping is not None and r["x"] and mapping[score_bin(r)] is not None]
    calib = (sum(c["n"]*abs(mapping[i]-c["observed"])
                 for i,c in enumerate(reliability_rows) if c["n"] and mapping[i] is not None)
             /len(known) if known else None)
    errors = [math.hypot(float(r["x"])-16,float(r["y"])-12)
              for r in rows if r["id"] in issued&positive]
    return {"n":len(rows),"counts":dict(counts),"proposed":len(proposed),
            "correct_proposals":len(correct),"proposal_coverage":ratio(len(proposed),len(rows)),
            "proposal_correctness":ratio(len(correct),len(proposed)),
            "proposal_correctness_wilson95":wilson(len(correct),len(proposed)),
            "issued":len(issued),"correct_issued":len(issued&correct),
            "unconditional_correct_issue_rate":ratio(len(issued&correct),len(rows)),
            "coverage":ratio(len(issued),len(rows)),
            "selective_risk":ratio(len(issued-correct),len(issued)),
            "selective_risk_wilson95":wilson(len(issued-correct),len(issued)),
            "abstention_rate":ratio(len(rows)-len(issued),len(rows)),
            "proposal_missed_target_rate":ratio(len(positive-correct),len(positive)),
            "missed_target_rate":ratio(len(positive-(correct&issued)),len(positive)),
            "mean_issued_localization_error_px":ratio(sum(errors),len(errors)),
            "negative":neg,"per_bin":reliability_rows,"known_probabilities":len(known),
            "brier":ratio(sum((p-y)**2 for p,y in known),len(known)),"ece":calib}


def pass_split(report):
    return report["correct_issued"]>0 and all(
        x["false_issue_wilson95"][1] is not None and x["false_issue_wilson95"][1]<=LIMIT
        for x in report["negative"].values())
