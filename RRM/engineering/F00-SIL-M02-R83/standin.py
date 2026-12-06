"""Inert Python/sleep fixture only. No ROS, simulator, devices or network."""
from pathlib import Path
import signal
import subprocess
import sys
import time

role = sys.argv[1]
if role == "monitor":
    sequence = 0
    while True:
        sequence += 1
        try:
            probe = Path("/probe/after-absence").read_text().strip()
        except FileNotFoundError:
            probe = "-"
        path = Path("/heartbeat/.next")
        path.write_text(f"{sequence} {probe}\n")
        path.replace("/heartbeat/latest")
        time.sleep(0.035)
else:
    if role == "delay":
        def delayed(*_):
            time.sleep(0.28)
            raise SystemExit(0)
        signal.signal(signal.SIGTERM, delayed)
    children = [subprocess.Popen(["/bin/sleep", "20"]) for _ in range(2)]
    print("inert descendants ready", flush=True)
    while True:
        time.sleep(0.05)
