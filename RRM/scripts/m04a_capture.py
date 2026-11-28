#!/usr/bin/env python3
"""Bounded command evidence capture; no implicit retry or SUT operations."""
import datetime
import hashlib
import json
from pathlib import Path
import subprocess
import sys

label, seconds, *command = sys.argv[1:]
root = Path(__file__).resolve().parents[1] / 'evidence/F00-STARTUP-M04A'
started = datetime.datetime.now(datetime.timezone.utc).isoformat()
try:
    result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                            timeout=float(seconds), check=False)
    output, code = result.stdout, result.returncode
except subprocess.TimeoutExpired as error:
    output, code = error.stdout or b'', 124
path = root / (label + '.log')
path.write_bytes(output)
record = dict(command=command, timeout_s=float(seconds), started_utc=started,
              finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
              exit_code=code, output_bytes=len(output),
              output_sha256=hashlib.sha256(output).hexdigest())
(root / (label + '.json')).write_text(json.dumps(record, indent=2) + '\n')
print(json.dumps(record))
print(output.decode(errors='replace')[-6000:])
raise SystemExit(code)
