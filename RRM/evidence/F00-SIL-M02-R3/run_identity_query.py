"""One authorized metadata-only lookup. No retry, login, Docker or ROS calls."""
import datetime
import hashlib
import json
import os
from pathlib import Path
import selectors
import signal
import subprocess
import time

out = Path(__file__).resolve().parent
argv = ['/osmo/usr/bin/osmo', 'workflow', 'list', '--name',
        'airstack-live-replan-ore-proj-one-gpu', '--pool', 'airstack',
        '--count', '1', '--order', 'desc', '--format-type', 'json']
# Refuse a second execution into the same evidence record.
record_path = out/'workflow-identity.command.json'
with record_path.open('x') as file:
    json.dump({'argv': argv, 'status': 'ATTEMPT_STARTED; no retry'}, file)
started = datetime.datetime.now(datetime.timezone.utc).isoformat()
begin = time.monotonic()
child = subprocess.Popen(argv, stdout=subprocess.PIPE, stderr=subprocess.PIPE,
                         stdin=subprocess.DEVNULL, start_new_session=True)
pgid = os.getpgid(child.pid)
assert pgid == child.pid and pgid != os.getpgrp()
mux = selectors.DefaultSelector(); data = {'stdout': bytearray(), 'stderr': bytearray()}
limits = {'stdout': 1048576, 'stderr': 16384}; reason = None; sent = []
for name, pipe in [('stdout', child.stdout), ('stderr', child.stderr)]:
    os.set_blocking(pipe.fileno(), False); mux.register(pipe, selectors.EVENT_READ, name)
try:
    while mux.get_map() or child.poll() is None:
        if time.monotonic()-begin >= 10:
            reason = 'CLIENT_TIMEOUT'; break
        for key, _ in mux.select(.025):
            chunk = os.read(key.fileobj.fileno(), 8192)
            if not chunk:
                mux.unregister(key.fileobj); key.fileobj.close(); continue
            name = key.data; room = limits[name]-len(data[name])
            data[name].extend(chunk[:room])
            if len(chunk) > room: reason = 'OUTPUT_LIMIT'; break
        if reason: break
finally:
    if child.poll() is None:
        os.killpg(pgid, signal.SIGTERM); sent.append('SIGTERM')
        try: child.wait(timeout=1)
        except subprocess.TimeoutExpired:
            os.killpg(pgid, signal.SIGKILL); sent.append('SIGKILL'); child.wait(timeout=1)
    code = child.wait(timeout=1)
    for key in list(mux.get_map().values()): key.fileobj.close()
    mux.close()
for name, raw in data.items(): (out/('workflow-identity.'+name+'.txt')).write_bytes(raw)
try:
    os.killpg(pgid, 0); group_absent = False
except ProcessLookupError: group_absent = True
record = {'argv': argv, 'started_utc': started,
 'finished_utc': datetime.datetime.now(datetime.timezone.utc).isoformat(),
 'elapsed_monotonic_s': time.monotonic()-begin, 'timeout_s': 10,
 'per_stream_limit_bytes': limits, 'exit_code': code, 'stop_reason': reason,
 'owned_client_pid': child.pid, 'owned_client_pgid': pgid,
 'signals_to_owned_client_only': sent, 'child_reaped': True, 'owned_group_absent': group_absent,
 'retry_count': 0, 'outputs': {k: {'bytes':len(v), 'sha256':hashlib.sha256(v).hexdigest()}
                            for k,v in data.items()}}
record_path.write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps(record,indent=2))
