"""Scoped R4 evidence adapter around the unchanged owned-client supervisor.
No automatic command execution on import; caller supplies read-only source/argv.
"""
import base64
import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import sys

OUT = Path(__file__).resolve().parent
SUPERVISOR = Path('RRM/scripts/m02a_owned_client.py')

def capture(label, source):
    request = {'source': source, 'deadline_s': 10}
    with (OUT/(label+'.request.json')).open('x') as f: json.dump(request, f)
    started = datetime.datetime.now(datetime.timezone.utc).isoformat()
    result = subprocess.run([sys.executable, '-B', str(SUPERVISOR)],
        input=json.dumps(request).encode(), capture_output=True, timeout=16)
    (OUT/(label+'.supervisor.json')).write_bytes(result.stdout)
    (OUT/(label+'.supervisor.stderr.txt')).write_bytes(result.stderr)
    (OUT/(label+'.command.json')).write_text(json.dumps({'supervisor':str(SUPERVISOR),
        'supervisor_sha256':hashlib.sha256(SUPERVISOR.read_bytes()).hexdigest(),
        'started_utc':started,'finished_utc':datetime.datetime.now(datetime.timezone.utc).isoformat(),
        'outer_exit_code':result.returncode,'outer_timeout_s':16,
        'source_sha256':hashlib.sha256(source.encode()).hexdigest()},indent=2)+'\n')
    assert result.returncode == 0, result.stderr.decode()
    record = json.loads(result.stdout)
    for stream, detail in record['output'].items():
        raw = base64.b64decode(detail['data'])
        assert hashlib.sha256(raw).hexdigest() == detail['sha256']
        (OUT/(label+'.'+stream+'.txt')).write_bytes(raw)
    assert record['cleanup_status']=='PASS' and record['child_returncode']==0 and not record['output_overflow'], label
    return (OUT/(label+'.stdout.txt')).read_text()

def command(label, argv):
    with (OUT/(label+'.argv.json')).open('x') as f:json.dump(argv,f,indent=2)
    return capture(label, 'import os\nos.execvp('+repr(argv[0])+','+repr(argv)+')\n')
