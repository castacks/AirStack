#!/usr/bin/env bash
# Replay the original PF1 and M10 implementation without fitting any model.
set -euo pipefail
here=$(cd "$(dirname "$0")" && pwd)
research=$(cd "$here/../.." && pwd)
pf="$research/m10/preflight"
m10="$research/m10/experiment"
out=$(realpath -m "${1:?existing directory for T07 evidence}")
t06=$(realpath "${2:?sealed T06 evidence directory}")
export PYTHONDONTWRITEBYTECODE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
(cd "$t06" && sha256sum --quiet -c SHA256SUMS.txt)
(cd "$pf" && sha256sum --quiet -c PACKAGE_SHA256SUMS.txt)
(cd "$m10" && sha256sum --quiet -c PACKAGE_SHA256SUMS.txt)
bash "$pf/reproduce.sh" "$out/pf1" > "$out/pf1-reproduction.txt"
(cd "$out/pf1" && sha256sum -c "$pf/evidence/corpus.sha256") > "$out/pf1-verified.txt"
mkdir "$out/m10"
cp "$m10/evidence/"{model.json,calibration.json,calibration.sha256,deployment.json,pre_holdout.sha256} "$out/m10/"
bash "$m10/run.sh" holdout "$out/pf1" "$out/m10" > "$out/m10-audit.json"
cmp "$m10/evidence/metrics.json" "$out/m10/results/metrics.json"
cmp "$m10/evidence/verification.json" "$out/m10-audit.json"
python3 "$m10/isolate.py" "$out/m10/holdout_obs" "$out/m10/model.json" "$out/proposals-replay.csv"
python3 "$m10/isolate.py" "$out/m10/holdout_obs" "$out/m10/deployment.json" "$out/issued-replay.csv" \
  --issue --deny-read "$t06/primary/forecasts.csv"
cmp "$out/m10/holdout/proposals.csv" "$out/proposals-replay.csv"
cmp "$out/m10/holdout/issued.csv" "$out/issued-replay.csv"
python3 - "$here" "$out" "$m10" <<'PY' > "$out/forecast-column-controls.txt"
import csv
import json
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile

here, out, m10 = map(Path, sys.argv[1:])
plan = json.loads((here / "plan.json").read_text())
with tempfile.TemporaryDirectory() as temporary:
    inputs = Path(temporary) / "observations"
    inputs.mkdir()
    runtime = out / "m10/deployment.json"
    source = out / "m10/holdout_obs"
    for name in ("masks.npy", "candidates.csv"):
        shutil.copyfile(source / name, inputs / name)
    with (source / "frames.csv").open(newline="") as stream:
        rows = list(csv.reader(stream))
    for column in plan["forbidden_columns"]:
        with (inputs / "frames.csv").open("w", newline="") as stream:
            writer = csv.writer(stream, lineterminator="\n")
            writer.writerow([*rows[0], column])
            writer.writerows([*row, "1"] for row in rows[1:])
        cmd = [sys.executable, str(m10 / "isolate.py"), str(inputs), str(runtime),
               str(Path(temporary) / "output.csv"), "--issue"]
        result = subprocess.run(cmd, capture_output=True, text=True)
        if result.returncode == 0 or "unapproved schema in frames.csv" not in result.stderr:
            raise ValueError(f"negative control failed for {column}: {result.stderr}")
        print(f"REJECTED {column} by the native observation schema")
PY
python3 "$here/audit.py" "$out/pf1" "$out/m10" "$out"
