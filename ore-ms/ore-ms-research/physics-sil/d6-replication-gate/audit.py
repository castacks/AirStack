"""Reconcile D6 lineage and native support from metadata only."""

import argparse
import csv
from collections import Counter
from hashlib import sha256
import json
import math
from pathlib import Path
import re

HERE = Path(__file__).resolve().parent
PHYSICS = HERE.parent
D6 = "higres_fnl_6mm"
SERIES = re.compile(r"higres_fnl_6mm_yz\.(\d+)_(\d+)_(\d+)\.nc")
METADATA_PINS = {
    "toc.csv": "fde1c64816ff462782593d967978b6d735c82eabf1b04441185b6092dcf9c4c8",
    "groups.csv": "1d05e94fcc3865111fd0f21368fbf16bd7892726cb1584fa83def21a9dd5f136",
    "metadata.json": "bcb86ee02c114c190e96ddf4c8a6d26e7a718408d779c61507a72a2206dc39ea",
}


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def read(path):
    return json.loads(path.read_bytes())


def audit(source):
    for name, expected in METADATA_PINS.items():
        require(sha256((source / name).read_bytes()).hexdigest() == expected, f"metadata digest: {name}")
    with (source / "toc.csv").open() as f:
        header, _, *lines = csv.reader(f, delimiter="|")
    require(header[2].strip() == "filename" and header[6].strip() == "fixity (md5)", "TOC schema")
    members = {}
    for line in lines:
        url, _, name, _, length, _, md5 = [cell.strip() for cell in line]
        require(name not in members and name.endswith(".nc"), "duplicate or non-NetCDF member")
        members[name] = (url, int(length), md5)
    groups = Counter(Path(name).parts[1] for name in members)
    t31 = read(PHYSICS / "palm-replication-qualification/evidence.json")
    require(dict(groups) == t31["files_by_group"] and len(members) == t31["member_count"], "archive roster")
    with (source / "groups.csv").open() as f:
        reported = {line[0].strip(): int(line[2]) for line in list(csv.reader(f, delimiter="|"))[1:]}
    require(reported["LES_POINT_SOURCES/"] == len(members)
            and reported[f"LES_POINT_SOURCES/{D6}/"] == groups[D6], "summary counts")
    crate = read(source / "metadata.json")
    dataset, = [entry for entry in crate["@graph"] if entry["@id"] == "./"]
    require("time sections of the complete simulation" in " ".join(dataset["description"].split()),
            "publisher time-section lineage")

    native_series = {}
    for name in members:
        if Path(name).parts[1] != D6:
            continue
        parsed = SERIES.fullmatch(Path(name).name)
        if parsed:
            suffix, start, stop = map(int, parsed.groups())
            native_series.setdefault(suffix, []).append((start, stop, name))
    require(sorted(native_series) == [4, 5, 6, 7, 8], "D6 instantaneous series")
    times, edges = [], []
    for record in t31["d6_series"]:
        section = record["suffix"]
        files = sorted(native_series[section])
        expected = [(start, start+499) for start in range(1,37501,500)]
        require(len(files) == record["files"] and [(a,b) for a,b,_ in files] == expected, "native frame roster")
        first, last = record["edge_metadata"]
        for edge, (start, stop, name) in zip((first,last),(files[0],files[-1]),strict=True):
            require(edge["member"] == name and edge["parent_frame_indices_one_based"] == [start,stop],
                    "T31 edge correspondence")
            require(members[name] == (edge["archive_url"],edge["archive_object_bytes"],
                                      edge["publisher_md5_full_member_unverified"]), "T31 archive identity")
            require(f"run: {D6}.{section:02d} " in edge["title"] and f"yz.{section}.nc" in edge["history"],
                    "retained edge run/header identity")
            require(edge["dimensions"] == [500,514,512,40] and edge["axis_names"] == [["time"],["zu"],["y"],["x_yz"]],
                    "native axes")
            edges.append(edge)
        times.append({"section": section, "first_s": first["first_last_time_s"][0],
                      "last_s": last["first_last_time_s"][1], "instantaneous_files": len(files)})
    joins = [b["first_s"]-a["last_s"] for a,b in zip(times,times[1:])]
    low = min(edge["dt_min_max_s"][0] for edge in edges)
    high = max(edge["dt_min_max_s"][1] for edge in edges)
    require(all(low <= step <= high for step in joins), "unexpected section join time")
    require(all(math.isclose(step,retained,rel_tol=0,abs_tol=1e-12)
                for step,retained in zip(joins,t31["d6_section_boundary_steps_s"],strict=True)), "T31 boundary reconstruction")

    t28 = read(PHYSICS / "passive-scalar-qualification/evidence.json")
    t29 = read(PHYSICS / "les-stochastic-discrepancy/receipts.json")
    historical = read(PHYSICS / "les-stochastic-discrepancy/results.json")
    require(t31["manifest_sha256"] == t28["manifest_sha256"] == t29["manifest_sha256"] == METADATA_PINS["toc.csv"],
            "T28/T29/T31 manifest identity")
    require(t28["variable"] == "s_yz" and t28["units"] == t29["units"][-1] == "kg/m3", "scalar and units")
    require(t29["z_index"] == 98 and t29["y_indices_inclusive"] == [239,271] and t29["x_indices"] == [2,37],
            "T29 native extraction indices")
    x = historical["x_m_near_far"]
    y = edges[0]["y_pair_m"]
    z = historical["z_m"]
    require(all(edge["axis_hashes"] == edges[0]["axis_hashes"] and edge["y_pair_m"] == y
                and all(abs(a-b) < 1e-12 for a,b in zip(edge["x_near_far_m"],x,strict=True))
                and abs(edge["z_m"]-z) < 1e-12 for edge in edges), "T31 station geometry")
    separation = y[1]-y[0]
    require(math.isclose(separation,0.00625,rel_tol=0,abs_tol=1e-12), "crosswind separation")

    ymin, ymax = t28["y_indices_inclusive"]
    center = (ymin + ymax) // 2
    flanks = [center-2,center+2]
    derived_y = [t28["y_bounds_m"][0] + (index-ymin)*t28["y_step_m"] for index in flanks]
    require(all(math.isclose(a,b,rel_tol=0,abs_tol=1e-12) for a,b in zip(y,derived_y,strict=True)),
            "T28 grid-based flank reconstruction")

    exposed_members = {row["member"] for row in t29["members"]}
    t29_members = [m for _,_,m in sorted(native_series[6]) if m in exposed_members]
    require(len(t29_members) == 16 and [r["member"] for r in t29["members"]] == t29_members, "T29 member roster")
    for i,row in enumerate(t29["members"]):
        require(row["parent_indices"] == [4001+500*i,4500+500*i]
                and "run: higres_fnl_6mm.06 " in row["title"]
                and members[row["member"]] == (row["archive_url"],row["archive_object_bytes"],
                                               row["publisher_full_member_md5_unverified"]),
                "T29 section lineage or fixity")
    exposed_times = []
    for row in t29["members"]:
        selected = row["selected_native_time_s"]
        native_start, native_end = row["first_last_native_time_s"]
        require(len(selected) == 32 and selected[0] == native_start and selected[-1] <= native_end,
                "historical timestamp support")
        exposed_times.extend(selected)
    require(t29["selected_local_indices"] == list(range(0,500,16)) and len(exposed_times) == 512
            and all(a < b for a,b in zip(exposed_times,exposed_times[1:])), "historical frame sampling")
    profile, = [r for r in historical["spatial_profile"] if r["separation_cells"] == 4]
    r_near, r_far = profile["near_far_pearson"]
    require(math.isclose(r_near-r_far,profile["near_minus_far"],rel_tol=0,abs_tol=1e-12), "historical contrast arithmetic")
    require(profile["pairs_each_station"] == 512 and profile["pairs_per_member"] == [32]*16, "historical support")
    historical_intervals = [
        historical["primaries"]["spatial_6_25mm"][f"{scheme}_member_bootstrap"]["ci_97_5"]
        for scheme in ("single","two")
    ]
    require(all(interval[1] < 0 for interval in historical_intervals), "historical contrast direction")
    return {
        "archive_members": len(members), "groups": dict(sorted(groups.items())),
        "metadata_sha256": METADATA_PINS,
        "D6": {"instantaneous_members": sum(len(v) for v in native_series.values()),
               "profile_or_average_members": groups[D6]-sum(len(v) for v in native_series.values()),
               "sections": times, "joins_s": joins, "sampled_native_step_range_s": [low,high],
               "continuous_source_case_history": True,
               "independent_replicate_ledger_identified": False},
        "geometry": {"near_far_x_m": x, "flanks_y_m": y, "flanks_y_indices": flanks, "z_m": z, "separation_m": separation,
                     "field": "s_yz", "header_units": t28["units"]},
        "T29": {"first_last_parent_indices": [4001,12000], "pairs_each_station": 512,
                "first_last_selected_time_s": [exposed_times[0],exposed_times[-1]],
                "near_far_r": [r_near,r_far], "near_minus_far": r_near-r_far,
                "historical_97_5_percent_intervals": historical_intervals,
                "uncertainty_scope": "stored within-history intervals; not recomputed"},
        "replication": {"eligible": 0, "scalar_payloads_opened": 0, "new_scores": 0,
                        "disposition": "REPLICATION BLOCKED — INDEPENDENT HISTORY UNAVAILABLE"},
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("metadata", type=Path)
    print(json.dumps(audit(parser.parse_args().metadata), indent=2, sort_keys=True, allow_nan=False))
