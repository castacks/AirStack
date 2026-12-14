"""Summarize the diagnostic and the single qualification repeat."""
import json
from pathlib import Path
import sys


def pairs(lines):
    return {k:int(v) for k,v in (line.split() for line in lines.splitlines())}


def full(row, field):
    line = next(line for line in row[field].splitlines() if line.startswith("full "))
    return dict(item.split("=") for item in line.split()[1:])


def counters(first,last):
    return dict(memory_full_stall_usec=int(full(last,"pressure")["total"])-int(full(first,"pressure")["total"]),
                io_full_stall_usec=int(full(last,"io_pressure")["total"])-int(full(first,"io_pressure")["total"]),
                direct_scan_pages=last["stat"]["pgscan_direct"]-first["stat"]["pgscan_direct"],
                scan_pages=last["stat"]["pgscan"]-first["stat"]["pgscan"],
                stolen_pages=last["stat"]["pgsteal"]-first["stat"]["pgsteal"],
                major_faults=last["stat"]["pgmajfault"]-first["stat"]["pgmajfault"],
                events={key:pairs(last["events"])[key]-value for key,value in pairs(first["events"]).items()})


def samples(path):
    rows = [json.loads(line) for line in path.read_text().splitlines()]
    peak = max(rows,key=lambda row:row["current"])
    first,last = rows[0],rows[-1]
    return dict(samples=len(rows),seconds=last["monotonic"]-first["monotonic"],
                peak_current_bytes=peak["current"],min_raw_headroom_bytes=peak["limit"]-peak["current"],
                inactive_file_bytes_at_peak=peak["stat"]["inactive_file"],
                peak_anon_bytes=max(row["stat"]["anon"] for row in rows),
                peak_kernel_bytes=max(row["stat"]["kernel"] for row in rows),
                peak_non_inactive_file_charge_bytes=max(row["current"]-row["stat"]["inactive_file"] for row in rows),
                peak_dirty_bytes=max(row["stat"]["file_dirty"] for row in rows),
                peak_writeback_bytes=max(row["stat"]["file_writeback"] for row in rows),
                max_cgroup_full_psi_avg10=max(float(full(row,"pressure")["avg10"]) for row in rows),
                max_host_full_psi_avg10=max(float(full(row,"host_memory")["avg10"]) for row in rows),
                **counters(first,last))


def phases(path):
    starts, result = {}, []
    for line in path.read_text().splitlines():
        row = json.loads(line)
        key = (row["name"],row.get("path"),row.get("full_state"))
        if row["edge"]=="start":
            starts[key] = row
        else:
            first = starts.pop(key)
            result.append(dict(phase=row["name"],path=row.get("path"),full_state=row.get("full_state"),
                               seconds=row["monotonic"]-first["monotonic"],
                               dirty_before=first["stat"]["file_dirty"],dirty_after=row["stat"]["file_dirty"],
                               **counters(first,row)))
    if starts:
        raise ValueError("incomplete diagnostic phases")
    return result


if __name__ == "__main__":
    root = Path(sys.argv[1])
    correction = json.loads((root/"cache-correction.json").read_text())
    summary = dict(diagnostic=samples(root/"diagnostic-samples.jsonl"),
                   phases=phases(root/"diagnostic/phases.jsonl"),
                   correction=dict(resident_before=correction["correction"]["before"],
                                   resident_after=correction["correction"]["after"],
                                   cgroup_current_before=correction["before"]["current"],
                                   cgroup_current_after=correction["after"]["current"]),
                   repeat=samples(root/"repeat-samples.jsonl"))
    print(json.dumps(summary,indent=2,allow_nan=False))
