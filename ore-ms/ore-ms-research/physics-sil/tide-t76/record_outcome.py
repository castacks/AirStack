"""Record the single authorized attempt after the guarded process exits."""
import argparse
import json
from pathlib import Path
import shutil
import subprocess
import time

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
REPO = RESEARCH.parents[1]
PATH = "physics-sil/tide-t76/"


def git(*args):
    return subprocess.check_output(["git","-C",str(REPO),*args],text=True).strip()


def read(path):
    return json.loads(path.read_text())


def quote(value):
    return str(value).replace("\n"," ").replace("|","\\|")


def record(run, logs, outcome):
    result = read(outcome)
    source = read(HERE/"live-preflight.json")
    rows = [json.loads(line) for line in (logs/"observations.jsonl").read_text().splitlines()]
    last = next((r["step"] for r in reversed(rows) if r["step"]),{})
    stop = result.get("stop_diagnostics") or {}
    final = stop.get("last_observed") or last
    checked = result.get("qualification",{}).get("result")
    reason = stop.get("reason") or result.get("failure",{}).get("reason")
    if result["exit_status"] != 0:
        title = "T76 stopped at a locked execution gate"
        status = "FAIL"
        detail = f"Guarded attempt stopped. {quote(reason or 'See execution log and archive receipt')}."
        next_step = "Resolve the recorded stop condition and review a separately authorized design before another attempt."
    elif not checked:
        title,status,detail = "T76 receipt incomplete","INCONCLUSIVE","The guarded attempt exited without a qualification receipt."
        next_step = "Audit the preserved execution receipts before drawing a scientific conclusion."
    elif not checked["stationarity"]:
        title,status,detail = "T76 failed the sampling stationarity screen","INCONCLUSIVE","The numerical history completed. Stationary-model scoring was ineligible."
        next_step = "Use the preserved source/sink and block histories to diagnose the stationarity miss before considering replication."
    elif result["scoring"]!="COMPLETE":
        title,status,detail = "T76 scoring incomplete","INCONCLUSIVE","The numerical history qualified. Scientific scoring or archive verification remained incomplete."
        next_step = "Resolve the recorded scoring or archive issue with the preserved history."
    else:
        scores = read(run/"scoring/results.json")
        dispositions = [scores[name]["decision"]["disposition"] for name in ("Tier1","Tier2")]
        status = ("PASS" if dispositions==["PASS","PASS"] else
                  "FAIL" if "FAIL" in dispositions else "INCONCLUSIVE")
        title = "T76 independent replication assessed"
        detail = f"Tier 1 {dispositions[0]}. Tier 2 {dispositions[1]}."
        next_step = ("Review independent replication across regimes before proposing any model change." if status=="PASS"
                     else "Use the locked threshold and precision receipts to identify which transfer or structural endpoint remains unresolved.")
        shutil.copyfile(run/"scoring/results.json",HERE/"scientific-results.json")
        shutil.copyfile(run/"scoring/frozen-models.json",HERE/"fitted-models.json")
    shutil.copyfile(outcome,HERE/"outcome.json")
    shutil.copyfile(logs/"authorized-attempt.log",HERE/"execution.log")
    lines = ["# T76 | Execution outcome","",f"**{title}**","",""+detail,"",
             f"- Guarded process exit status {result['exit_status']}.",
             f"- Last recorded native step {final.get('number',final.get('step','unavailable'))}, "
             f"solver time {final.get('t','unavailable')}.",
             f"- Workflow {source['workflow']} and device {source['device_uuid']}.",
             f"- Box manifest entries verified against local outputs {len(result.get('verified_archive',{}))}.",
             f"- [Execution and archive receipt](outcome.json) · [Guarded process log](execution.log) · "
             "[Box archive](https://app.box.com/folder/447259962822)",""]
    if stop.get("spinup_blocks"):
        lines += ["## Spin-up screen","","| Fixed interval | K | Scalar half-variance |",
                  "|---|---:|---:|"]
        for i,b in enumerate(stop["spinup_blocks"]):
            lines.append(f"| [{40+5*i},{45+5*i}) | {b[0]:.8g} | {b[1]:.8g} |")
        lines.append("")
    if checked:
        lines += ["## Numerical receipt","",
                  f"Kinetic and scalar balance errors were {checked['balances'][0]:.6g} and "
                  f"{checked['balances'][1]:.6g}. A2 was {checked['a2_percent']:.6g}% and A4 counted "
                  f"{checked['a4_upticks']} upticks. Sampling stationarity was "
                  f"{'accepted' if checked['stationarity'] else 'rejected'}.",""]
    if result.get("verification_error"):
        lines += [f"Archive verification issue recorded by the final reader: {quote(result['verification_error'])}",""]
    if result["scoring"]=="COMPLETE":
        lines += ["## Scientific comparison","","| Tier | S−ST primary improvements | Low / added fraction | ST ratio |",
                  "|---|---|---|---|"]
        for name in ("Tier1","Tier2"):
            v=scores[name]
            f=lambda x:", ".join(f"{w:.6g}" if w is not None else "undefined" for w in x)
            lines.append(f"| {name} | {f(v.get('contrasts') or [])} | {f(v.get('fractions') or [])} | {v.get('ratio','undefined')} |")
        lines += ["","[Full numerical scores and uncertainty](scientific-results.json) · "
                  "[Frozen target development fit](fitted-models.json)",""]
    else:
        lines += ["Both scoring tiers remain ineligible or unevaluated. The attempt carries no independent replication conclusion.",""]
    lines += ["## Next scientific milestone","",next_step,""]
    (HERE/"OUTCOME.md").write_text("\n".join(lines))
    index=HERE/"README.md"
    header=index.read_text()
    if "[Execution outcome](OUTCOME.md)" not in header:
        index.write_text(header.replace("# T76 | Independent TIDE DNS replication\n",
                                         "# T76 | Independent TIDE DNS replication\n\n[Execution outcome](OUTCOME.md)\n",1))
    records=RESEARCH/"dashboard/records.json"
    model=read(records)
    model["next_decision_detail"]=next_step
    task=next(t for t in model["tasks"] if t[0]=="T76")
    task[2:5]=[status,title,detail]
    for row in model["decisions"]:
        if row["id"]=="T76-entry":
            row.update(status=status,detail=detail)
            if PATH+"OUTCOME.md" not in row["sources"]:
                row["sources"].insert(0,PATH+"OUTCOME.md")
    model["infrastructure"].insert(0,dict(id="t76-outcome",milestones=["M11"],status=status,
        title=title,detail=detail,sources=[PATH+"OUTCOME.md",PATH+"outcome.json"]))
    records.write_text(json.dumps(model,indent=2,ensure_ascii=False)+"\n")
    git("add",str(HERE),str(records))
    subprocess.run([sys_exe(),str(RESEARCH/"dashboard/build.py")],cwd=REPO,check=True)
    git("add",str(RESEARCH/"dashboard/index.html"))
    subprocess.run([sys_exe(),str(RESEARCH/"dashboard/build.py"),"--check"],cwd=REPO,check=True)
    subprocess.run([sys_exe(),str(REPO/"ore-ms/maintenance/check_docs.py")],cwd=REPO,check=True)
    git("diff","--cached","--check")
    message="Record T76 execution outcome and frozen scoring disposition"
    print(git("-c","user.name=Codex","-c","user.email=codex@localhost","commit","-m",message))
    print(git("rev-parse","HEAD"))
    print(git("status","-sb"))


def sys_exe():
    import sys
    return sys.executable


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("logs",type=Path)
    p.add_argument("outcome",type=Path)
    opts=p.parse_args()
    while not opts.outcome.is_file():
        time.sleep(10)
    # Wait for the complete output rather than accepting a partially written receipt.
    for attempt in range(5):
        try:
            read(opts.outcome)
            break
        except json.JSONDecodeError:
            if attempt==4:
                raise
            time.sleep(1)
    record(opts.run,opts.logs,opts.outcome)
