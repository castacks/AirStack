"""T71 realized native Reynolds and dependence diagnostics."""

import json
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0,str(Path(__file__).resolve().parent.parent/"tide-diagnosis"))
from diagnose import correlations, distribution

out=Path(sys.argv[1])
events=[json.loads(line) for line in (out/"native.jsonl").read_text().splitlines()]
steps=[row for row in events if row["kind"]=="step"]
ref,=[row for row in events if row["kind"]=="reference"]
op=[row for row in events if row["kind"]=="opportunity"]
t,K,eps,var=(np.asarray([row[key] for row in steps])
             for key in ("t","K","eps","scalar_variance"))
assert t[-1]==60 and len(t)>0
window=t>=40
nu=.0024
reynolds=2*K/3*np.sqrt(15/(nu*eps))
keta=85*(nu**3/eps)**.25
indices=[row["step"]-1 for row in op]
rejections=sum(not row["accepted"] for row in op)
science=json.loads((out/"independent-science-audit.json").read_text())
dynamics=json.loads((out/"dynamics-audit"/"dynamics_ext.json").read_text())
stationarity=all(science[key]["pass"] for key in ("K","scalar_variance"))
balance=all(science[key]["pass"] for key in ("energy_balance","scalar_half_variance_balance"))
resolution=all(science[key]["pass"] for key in ("A2","A4","resolution"))
equations=all(dynamics[f"D{i}_pass"] for i in range(1,5))
eligible=stationarity and balance and resolution and equations and rejections==0
report={"Re_lambda_native_full":distribution(reynolds),
        "Re_lambda_native_sampling":distribution(reynolds[window]),
        "Re_lambda_publisher_summary":json.loads((out/"metrics.json").read_text())["Re_lambda"],
        "sampling_k_eta_equals_k_eta_B":distribution(keta[window]),
        "minimum_margin_above_1_5":float(min(keta[window])-1.5),
        "step_fraction_resolved":float(np.mean(keta[window]>=1.5)),
        "targets":len(op),"admitted":len(op)-rejections,"rejected":rejections,
        "opportunity_margin_min":float(min(keta[indices])-1.5),
        "autocorrelation":{f"{a}:{b}":{key:correlations(t,signal,ref["T_L"],a,b)
                            for key,signal in (("K",K),("scalar_half_variance",var/2))}
                           for a,b in ((20,60),(40,60))},
        "equations_passed":equations,"resolution_passed":resolution,
        "stationarity_passed":stationarity,"balance_passed":balance,
        "uniform_cadence_forecasting_eligible":eligible}
print(json.dumps(report,indent=2,allow_nan=False))
