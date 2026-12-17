"""Independent receiver for the exact bytes published by the simulated producer."""
import hashlib
import json
from pathlib import Path
import sys
import time

source, receipt = (Path(arg) for arg in sys.argv[1:3])
epoch = int(sys.argv[3])
deadline = epoch + 1_996_000_000
while not source.is_file() and time.monotonic_ns() < deadline:
    time.sleep(.002)
if not source.is_file():
    raise SystemExit("forecast delivery timed out")
payload = source.read_bytes()
received = time.monotonic_ns()
if received >= deadline:
    raise SystemExit("forecast delivery missed target exposure")
receipt.write_text(json.dumps({"received_ns":1_000_000_000+received-epoch,
                               "forecast_sha256":hashlib.sha256(payload).hexdigest(),
                               "software_received_ns":received}))
