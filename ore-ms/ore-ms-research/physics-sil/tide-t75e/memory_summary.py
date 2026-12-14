"""Summarize the cgroup samples with cache and pressure reported separately."""
from datetime import datetime, timezone
import json
from pathlib import Path
import sys


def summarize(rows):
    groups = []
    for row in rows:
        if not groups or row["t"]-groups[-1][-1]["t"] > 2:
            groups.append([])
        groups[-1].append(row)

    def events(row):
        return {k:int(v) for k,v in (line.split() for line in row["events"].splitlines())}

    def full(row):
        fields = next(line.split()[1:] for line in row["pressure"].splitlines()
                      if line.startswith("full "))
        return dict(part.split("=") for part in fields)

    result = []
    for group in groups:
        first,last = group[0],group[-1]
        peak = max(group,key=lambda row:row["current"])
        result.append(dict(start_utc=datetime.fromtimestamp(first["t"],timezone.utc).isoformat(),
                           duration_seconds=last["t"]-first["t"], samples=len(group),
                           peak_current_bytes=peak["current"],
                           inactive_file_at_peak_bytes=peak["fields"]["inactive_file"],
                           peak_anon_bytes=max(row["fields"]["anon"] for row in group),
                           peak_current_minus_inactive_file_bytes=max(
                               row["current"]-row["fields"]["inactive_file"] for row in group),
                           event_deltas={k:events(last)[k]-v for k,v in events(first).items()},
                           full_pressure_avg10_max_percent=max(float(full(row)["avg10"]) for row in group),
                           full_pressure_stall_usec=int(full(last)["total"])-int(full(first)["total"])))
    return result


if __name__ == "__main__":
    rows = [json.loads(line) for line in Path(sys.argv[1]).read_text().splitlines()]
    print(json.dumps(summarize(rows),indent=2,allow_nan=False))
