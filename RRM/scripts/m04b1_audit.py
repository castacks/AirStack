#!/usr/bin/env python3
"""Audit retained fixture bytes, compress long raw streams without loss."""
import base64
import datetime
import gzip
import hashlib
import json
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2];OUT=ROOT/'RRM/evidence/F00-STARTUP-M04B-1'
profile=json.loads((OUT/'PROFILE_RESULTS.json').read_text());assert len(profile['results'])==7 and profile['sentinel_reaped']
long_profile=next(r for r in profile['results'] if r['name']=='profile-210-deadline')['report']
assert long_profile['cleanup_status']=='PASS' and long_profile['elapsed_steady_s']>=210
assert all(r['sentinel_alive'] for r in profile['results'])
assert 'Ran 10 tests' in (OUT/'offline-tests-qualified.log').read_text() and (OUT/'offline-tests-qualified.log').read_text().rstrip().endswith('OK')
results=[]
for name in ['normal','delayed','missing_state','unsafe','wrong_service','output_cap','runtime_cap','long_startup','interrupted']:
    directory=OUT/('capture-'+name);result=json.loads((directory/'RESULT.json').read_text());assert result['qualification']=='PASS'
    if name=='output_cap':
        assert result['pre_ready_capture_failure'] and result['no_graph_launched'];results.append(result);continue
    report=json.loads((directory/'supervisor.stdout.json').read_text())
    assert report['cleanup_status']=='PASS' and report['child_reaped'] and report['child_proc_absent'] and report['owned_group_absent']
    raw=(directory/'telemetry.jsonl').read_bytes();rows=[json.loads(x) for x in raw.splitlines()]
    assert [r['sequence'] for r in rows]==list(range(len(rows)))
    assert all(a['receipt_monotonic_ns']<=b['receipt_monotonic_ns'] for a,b in zip(rows,rows[1:]))
    if result['all_received_callbacks_retained']:
        assert rows[-1]['kind']=='capture_end'
        messages=[r for r in rows if r['kind']=='message']
        assert len(messages)==sum(rows[-1]['data']['callback_counts'].values())
        result['callback_count']=len(messages)
    if name=='long_startup':
        assert 205<=rows[-1]['data']['elapsed_monotonic_s']<207
        assert result['callback_count']>10000 and report['child_returncode']==0
        identity=next(r for r in rows if r['kind']=='observer_identity')['data'];assert identity['domain']==230
        events=[json.loads(x) for x in (directory/'launch-events.jsonl').read_text().splitlines()]
        io=''.join(base64.b64decode(e['data']['raw_base64']).decode(errors='replace') for e in events if e['kind']=='process_io' and e['data']['stream']=='stdout')
        gate=next(json.loads(line) for line in io.splitlines() if line.startswith('{"startup_dependency_gate"'))
        assert gate['startup_dependency_gate']=='DEPENDENCIES_READY' and 160e9<gate['elapsed_monotonic_ns']<180e9
        starts=[r for r in events if r['kind']=='process_start'];exits=[r for r in events if r['kind']=='process_exit']
        assert len(starts)==2 and len(exits)==2 and exits[0]['data']['returncode']==0
        assert exits[0]['receipt_monotonic_ns']<starts[1]['receipt_monotonic_ns']
        result.update(capture_elapsed_s=rows[-1]['data']['elapsed_monotonic_s'],gate_elapsed_s=gate['elapsed_monotonic_ns']/1e9,
            supervisor_elapsed_s=report['elapsed_steady_s'],DDS_loss_bound='UNVERIFIED; every received callback retained, not every publication')
    results.append(result)
archives=[]
for directory in sorted(OUT.glob('capture-long_startup*')):
    p=directory/'telemetry.jsonl';raw=p.read_bytes();compressed=gzip.compress(raw,mtime=0)
    dest=p.with_suffix('.jsonl.gz');dest.write_bytes(compressed);assert gzip.decompress(compressed)==raw
    archives.append(dict(path=str(dest.relative_to(ROOT)),compressed_sha256=hashlib.sha256(compressed).hexdigest(),uncompressed_sha256=hashlib.sha256(raw).hexdigest(),uncompressed_bytes=len(raw),compressed_bytes=len(compressed),qualification='INVALID initial cross-fixture domain contamination' if 'initial' in directory.name else 'PASS isolated domain230 final'))
record=dict(timestamp_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),profile_cases=7,offline_tests=10,capture_cases=results,long_raw_archives=archives,
    actual_210_deadline_elapsed_s=long_profile['elapsed_steady_s'],source_transaction_observation='NONE; every guard/native transaction fixture is explicitly synthetic',
    initial_failures='Retained test-path bug, capacity timing assumptions, OpenBLAS thread exhaustion, shared-domain contamination/fixture wait bound. Corrected fixtures rerun; no SUT involvement or concealed operating trial.')
(OUT/'QUALIFICATION_RESULTS.json').write_text(json.dumps(record,indent=2)+'\n')
print(json.dumps({k:v for k,v in record.items() if k not in ('capture_cases','long_raw_archives')},indent=2))
print(json.dumps(next(r for r in results if r['case']=='long_startup'),indent=2))
