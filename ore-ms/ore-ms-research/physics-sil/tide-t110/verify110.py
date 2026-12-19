"""Evidence verifier for independent M11 numerical and native replay checks."""
from collections import Counter
from fractions import Fraction
import hashlib
import json
from pathlib import Path
import struct
import subprocess
import sys

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
RESEARCH = HERE.parents[1]
M11_COMMIT = "1f04d8bd04a257defc000c4cb92b046e77570bb8"
NS = 10**9
PERIOD = 10**8


def read(path):
    return json.loads(path.read_text())


def lines(path):
    return [json.loads(line) for line in path.read_text().splitlines()]


def sha(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream,"sha256").hexdigest()


def cpu_replay(root):
    m11 = RESEARCH/"m11"
    hashes = {}
    for line in (m11/"PACKAGE_SHA256SUMS.txt").read_text().splitlines():
        wanted,name = line.split(maxsplit=1)
        path = (m11/name).relative_to(RESEARCH.parents[1])
        original = subprocess.check_output(["git","show",f"{M11_COMMIT}:{path}"],cwd=RESEARCH)
        assert hashlib.sha256(original).hexdigest()==wanted
        current = (m11/name).read_bytes()
        if name=="REQUIREMENTS_TRACEABILITY.csv":
            assert current.startswith(original)
        else:
            assert current==original
    for line in (m11/"EVIDENCE_SHA256SUMS.txt").read_text().splitlines():
        wanted,name = line.split(maxsplit=1)
        hashes[name] = sha(root/"replay"/name)==wanted
    return {"exact_output_matches":hashes,"timing":read(root/"replay/timing.json"),
            "fusion_gain":read(root/"replay/fusion_checks.json")["A01_minus_B03_feasible_gain"]}


def conversion(dt,first):
    step = Fraction.from_float(dt)*NS
    stamps = [int((first+i)*step) for i in range(21)]
    return {"binary32_bits":struct.pack(">f",dt).hex(),"step_ns":float(step),
            "per_step_bias_ns":float(step-PERIOD),
            "predicted_20_step_native_bias_ns":float(20*(step-PERIOD)),
            "predicted_intervals_ns":[b-a for a,b in zip(stamps,stamps[1:])],
            "predicted_horizon_ns":stamps[-1]-stamps[0]}


def cadence(root):
    seal_file = root/"cadence-result.json"
    if not seal_file.exists():
        phases = lines(root/"phases.jsonl") if (root/"phases.jsonl").exists() else []
        failure = next((x for x in phases if x["status"]=="failed"),None)
        events = lines(root/"physics-post-steps.jsonl") if (root/"physics-post-steps.jsonl").exists() else []
        return {"status":"INCONCLUSIVE","reason":failure.get("traceback","").splitlines()[-1]
                if failure else "No sealed cadence receipt",
                "startup_events":len(events),"startup_native_dt_s":sorted({x["dt_s"] for x in events}),
                "journal_files":sorted(p.name for p in root.iterdir()) if root.exists() else []}
    seal = read(seal_file)
    for name,digest in seal["evidence_sha256"].items():
        assert sha(root/name)==digest
    journal = lines(root/"explicit-brackets.jsonl")
    by = {(x["bracket"],x["boundary"]):x for x in journal}
    events = lines(root/"physics-post-steps.jsonl")
    gates = lines(root/"explicit-gates.jsonl")
    raw = lines(root/"clock-raw.jsonl")
    epochs = [x for x in gates if x["gate"]=="accepted_epoch" and x["status"]=="PASS"]
    raw_ns = [r["sec"]*NS+r["nanosec"] for r in raw]
    native_matches, graph_matches, raw_matches, inert_brackets = 0,0,0,0
    host_steps, render_wall, poll_wall = [],[],[]
    for row in epochs:
        b = row["bracket"]
        before,after = by[b,"before_step"],by[b,"after_step"]
        render,final = by[b,"after_render"],by[b,"after_poll"]
        n = after["native_count"]
        exact = sum((Fraction.from_float(e["dt_s"]) for e in events if e["sequence"]<=n), Fraction())
        native_matches += float(exact)==after["native_monotonic_s"]
        ports = render["clock"]["graph"]["ports"]
        graph_matches += all(ports[k]==float(exact) for k in ("Time.outputs:simulationTime","Publish.inputs:timeStamp"))
        i,j = before["clock"]["callback_count"],final["clock"]["callback_count"]
        raw_matches += row["stamp_ns"]==int(float(exact)*NS) and row["stamp_ns"] in raw_ns[i:j]
        inert_brackets += (after["native_count"]-before["native_count"]==1 and
                           after["native_count"]==render["native_count"]==final["native_count"] and
                           after["native_monotonic_s"]==render["native_monotonic_s"]==final["native_monotonic_s"])
        host_steps.append(after["monotonic_ns"]-before["monotonic_ns"])
        render_wall.append(render["monotonic_ns"]-after["monotonic_ns"])
        poll_wall.append(final["monotonic_ns"]-render["monotonic_ns"])
    dts = sorted({e["dt_s"] for e in events})
    first = next((by[x["bracket"],"after_step"]["native_count"] for x in epochs if x["bracket"]==10),None)
    timing = lambda values:[min(values)/1e6,max(values)/1e6] if values else None
    return {"status":seal["status"],"first_failure":seal["first_failed_gate"],
            "measured_epochs_ns":seal["measured_epochs_ns"],"required_epoch_count":21,
            "accepted_brackets":len(epochs),"events":len(events),"unique_native_dt_s":dts,
            "evidence_complete":seal["evidence_complete"],"raw_callbacks":len(raw),
            "native_accumulator_matches":native_matches,"graph_matches":graph_matches,
            "raw_conversion_matches":raw_matches,"inert_render_and_poll_brackets":inert_brackets,
            "host_step_ms_min_max":timing(host_steps),"host_render_ms_min_max":timing(render_wall),
            "host_poll_ms_min_max":timing(poll_wall),
            "conditional_projection":conversion(dts[0],first) if len(dts)==1 and first is not None else None}



def native_witness(root):
    if not (root/"steps.jsonl").exists():
        return {"steps":0}
    native = lines(root/"physics-post-steps.jsonl")
    rows = lines(root/"steps.jsonl")
    durations = sorted({r["dt_s"] for r in native})
    assert len(durations)==1
    interval = Fraction.from_float(durations[0])
    matched = 0
    counts = []
    wall = []
    for r in rows:
        count = r["event"]["sequence"]
        counts.append(count)
        exact = float(count*interval)
        matched += exact==r["monotonic_simulation_time_s"]==r["simulation_time_s"]
        wall.append((r["host_end_ns"]-r["host_start_ns"])/1e6)
    assert counts==list(range(counts[0],counts[0]+len(rows)))
    return {"steps":len(rows),"accumulator_matches":matched,"first_sequence":counts[0],
            "last_sequence":counts[-1],"wall_step_ms_min_max":[min(wall),max(wall)],
            "modeled_r4_window":conversion(durations[0],13)}


def retained_wire():
    evidence = read(RESEARCH/"static-isaac-geometry-r4/explicit-clock-live-verification.json")
    count = 0
    for row in evidence["brackets"]:
        native = row["physics_events"][0]
        time = float(Fraction.from_float(native["dt_s"])*native["sequence"])
        assert row["accepted_epoch_ns"]==int(time*NS)
        assert all(stamp==int(time*NS) for stamp in row["raw_wire_ns"])
        count += len(row["raw_wire_ns"])
    record = read(RESEARCH/"physics-sil/retained-evidence.json")
    dt = evidence["brackets"][0]["physics_events"][0]["dt_s"]
    projection = conversion(dt,13)
    assert projection["predicted_intervals_ns"][0]==record["retained_r4_cadence"]["delta_ns"]
    return {"historical_direct_ros_callbacks_verified":count,
            "historical_r4_tick_10_ns":int(13*Fraction.from_float(dt)*NS),
            "historical_r4_tick_11_ns":int(14*Fraction.from_float(dt)*NS),
            "historical_r4_projection":projection}


def replay(original,repeated):
    old = lines(original/"frames.jsonl")
    new = lines(repeated/"frames.jsonl")
    metadata = read(original/"calibration.json")
    assert list(range(121))==[x["id"] for x in new]
    assert len({tuple(x["reference"]) for x in new})==121
    rgb_counts,depth_counts = [],[]
    depth_error = []
    for i in range(121):
        u,v = [cv2.imread(str(p/f"{i:06}.png")) for p in (original,repeated)]
        a,b = [np.load(p/f"{i:06}.npy",allow_pickle=False) for p in (original,repeated)]
        assert u.shape==v.shape==(metadata["height"],metadata["width"],3)
        rgb_counts.append(int(np.any(u!=v,axis=2).sum()))
        depth_counts.append(int((a!=b).sum()))
        valid = np.isfinite(a)&np.isfinite(b)
        depth_error.append(float(np.max(np.abs(a[valid]-b[valid]),initial=0)))
    return {"frames":len(new),
            "timestamps_exact":all(a["timeline_seconds"]==b["timeline_seconds"] for a,b in zip(old,new,strict=True)),
            "poses_exact":all(a["world_from_optical"]==b["world_from_optical"] for a,b in zip(old,new,strict=True)),
            "references_exact":sum(a["reference"]==b["reference"] for a,b in zip(old,new,strict=True)),
            "calibration_byte_match":sha(original/"calibration.json")==sha(repeated/"calibration.json"),
            "stage_byte_match":sha(original/"scene.usda")==sha(repeated/"scene.usda"),
            "rgb_byte_exact_frames":sum(sha(original/f"{i:06}.png")==sha(repeated/f"{i:06}.png") for i in range(121)),
            "depth_byte_exact_frames":sum(sha(original/f"{i:06}.npy")==sha(repeated/f"{i:06}.npy") for i in range(121)),
            "rgb_pixels_different":sum(rgb_counts),"depth_pixels_different":sum(depth_counts),
            "max_finite_depth_error_m":max(depth_error)}


def wp03(root):
    fixture = read(RESEARCH/"isaac-readiness/evidence/fixture-reference.json")
    output = []
    for case in fixture["cases"]:
        t = case["time_s"]
        if not (root/f"case-{t}.npz").exists():
            continue
        meta = read(root/f"case-{t}.json")
        raw = np.load(root/f"case-{t}.npz",allow_pickle=False)
        depth,ids = raw["depth"],raw["ids"]
        assert depth.shape==ids.shape==(25,33)
        stats = Counter()
        errors = []
        for v,row in enumerate(case["pixels"]):
            for u,(expected,_,target) in enumerate(row):
                label = json.dumps(meta["labels"].get(str(int(ids[v,u])),""))
                hit = "target" if "/World/ReceiptTarget" in label else "block" if "/World/Blocker" in label else "none"
                # Exact target edge pixels are reported separately, as the live plan requires.
                boundary = (u in (12,20) and 8<=v<=16) or (v in (8,16) and 12<=u<=20)
                group = "boundary" if boundary else "interior"
                stats[group] += 1
                if hit!=expected:
                    stats[group+"_id_mismatch"] += 1
                if target is not None and hit==expected and not boundary:
                    norm = np.linalg.norm([(u-16)/20,(v-12)/20,1.])
                    error = abs(float(depth[v,u])*norm-target)
                    errors.append(error)
        output.append({"time_fixture_s":t,"reference":meta["reference"],**stats,
                       "interior_hit_range_checks":len(errors),
                       "max_nonboundary_ray_error_m":max(errors,default=None)})
    return output


def main(root):
    original = root.parent/"t105-isaac-20261219"
    pin = read(RESEARCH/"physics-sil/tide-t105/TRAJECTORY_MANIFEST.json")
    assert sha(original/"t105-isaac-rgbd.tar.gz")==pin["archive"]["sha256"]
    for name,digest in read(RESEARCH/"physics-sil/tide-t105/results.json")["files_sha256"].items():
        assert sha(original/"trajectory"/name)==digest
    result = {"cpu":cpu_replay(root/"cpu"),"cadence":cadence(root/"live/cadence"),
              "replay":replay(original/"trajectory",root/"live/replay"),
              "wp03":wp03(root/"live/wp03"),"native_witness":native_witness(root/"live/native"),
              "retained_wire":retained_wire()}
    (root/"audit.json").write_text(json.dumps(result,indent=2,allow_nan=False)+"\n")


if __name__=="__main__":
    main(Path(sys.argv[1]))
