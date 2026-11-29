"""Offline replay of R34 raw evidence; never imports ROS or invokes runtime tools."""
import argparse
import collections
import csv
import hashlib
import importlib.util
import json
from pathlib import Path


def assess(evidence, collector, matrix=None, prior_matrix=None):
    spec=importlib.util.spec_from_file_location('r33_offline_collector',collector)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    rows=[json.loads(line) for line in (evidence/'trace.jsonl').read_text().splitlines()]
    wire=[json.loads(r['data']) for r in rows if r.get('topic','').endswith('actuation_readback_diagnostic')]
    validation=module.validate_trace(wire)
    assert validation==rows[-1]['result']
    events=[e for e in wire if e['schema']=='rrm-guard-readback/v1']
    assert all(a['mono_ns']<=b['mono_ns'] for a,b in zip(events,events[1:]))
    by=collections.defaultdict(list)
    for e in events:
        if e['request']:by[e['request']].append(e)
    attempts=[];previous_verified=None
    for request,group in sorted(by.items()):
        index={e['code']:e for e in group};codes=[e['code'] for e in group]
        assert codes[:3]==[1,3,23]
        assert len(group)==6
        if 12 in index:
            assert codes==[1,3,23,5,12,13]
            outcome=index[12];decision=index[13]
            assert (outcome['count'],outcome['type'],outcome['double_value'])==(1,3,1.0)
            assert decision['flags']==3 and decision['verified_ns']>0
            assert 0<=decision['age_ns']<=500000000
            assert decision['freshness_deadline_ns']==decision['verified_ns']+500000000
            previous_verified=outcome['verified_ns'];label='VALID'
        else:
            assert codes==[1,3,23,4,7,15]
            outcome=index[7];decision=index[15]
            assert decision['flags']==1 and decision['verified_ns']==0
            assert decision['freshness_deadline_ns']==-1
            assert outcome['count']==-1 and outcome['type']==-1
            label='RESPONSE_TIMEOUT'
        future=index.get(5,index.get(4))
        assert future['mono_ns']>=index[23]['mono_ns']>=index[3]['mono_ns']>=index[1]['mono_ns']
        attempts.append(dict(request=request,outcome=label,wait_ms=(future['mono_ns']-index[23]['mono_ns'])/1e6,decision_age_ns=decision['age_ns'],previous_success_age_ms=(outcome['mono_ns']-previous_verified)/1e6 if label!='VALID' and previous_verified else None))
    assert sorted(by)==list(range(1,35))
    assert collections.Counter(a['outcome'] for a in attempts)=={'VALID':27,'RESPONSE_TIMEOUT':7}
    assert [a['request'] for a in attempts if a['outcome']!='VALID']==[11,12,13,14,22,23,24]
    assert sum(a['previous_success_age_ms']<500 for a in attempts if a['outcome']!='VALID')==2
    summary=wire[-1]
    assert summary==dict(schema='rrm-guard-readback-summary/v1',captured=208,dropped=0,sent=208,publish_failed=0,last_started=34,last_completed=34)
    status=[r['data'] for r in rows if r.get('topic','').endswith('actuation_status')]
    transitions=[v for i,v in enumerate(status) if i==0 or status[i-1]!=v]
    assert transitions==['WAITING_FOR_SAFE_STARTUP','READY','READBACK_UNVERIFIED','READY','READBACK_UNVERIFIED','READY']
    safety=json.loads((evidence/'concurrent-safety.stdout.txt').read_text())
    assert sum(safety['counts'].values())==194 and not safety['stop_reasons']
    assert len(safety['missing_topics'])==5 and all('/tasks/' in t for t in safety['missing_topics'])
    for snapshots in ('first','last'):
        s=safety[snapshots]
        state=s['/robot_1/interface/mavros/state']['message']
        assert state['connected'] and not state['armed']
        assert s['/robot_1/interface/mavros/extended_state']['message']['landed_state']==1
        assert s['/robot_1/behavior/drone_safety_monitor/state_health_reason']['message']['data']=='healthy'
        for topic in ('state_estimate_timed_out','pause_escalation_required'):
            assert not s['/robot_1/behavior/drone_safety_monitor/'+topic]['message']['data']
    for name in ('native-trace-collector','concurrent-safety','restored-state'):
        supervisor=json.loads((evidence/(name+'.supervisor.json')).read_text())
        assert supervisor['child_returncode']==0 and supervisor['child_reaped'] and supervisor['child_proc_absent'] and supervisor['owned_group_absent']
        assert not supervisor['output_overflow'] and supervisor['stop_reason'] is None
    record=json.loads((evidence/'deployment-record.json').read_text())['events']
    mappings=[e for e in record if e['kind']=='native_launch_mapped']
    assert [(e['label'],e['identity']['pid']) for e in mappings]==[('candidate',105163),('restored',105537)]
    assert mappings[0]['plugin']['sha256']=='fd5cf2ddc7d844529701296558d2301a0ed6c4e3020f0deca22bc526d32ba537'
    assert mappings[1]['plugin']['sha256']=='5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b'
    assert record[-1]['kind']=='rollback_complete'
    post=json.loads((evidence/'restored-state.stdout.txt').read_text())
    assert post['last']['/robot_1/interface/actuation_status']['message']['data']=='STARTUP_NOT_VERIFIED'
    assert not post['last']['/robot_1/interface/actuation_ready']['message']['data']
    assert not post['missing_topics'] and not post['stop_reasons']
    before=json.loads((evidence/'candidate-runtime-scoped.stdout.txt').read_text())
    after=json.loads((evidence/'post-restoration-runtime.stdout.txt').read_text())
    for comm in ('mavros_node','px4','python3'):
        old=[(p['pid'],p['stat'].split()[21]) for c in before['containers'] for p in c['processes'] if p['comm']==comm]
        new=[(p['pid'],p['stat'].split()[21]) for c in after['containers'] for p in c['processes'] if p['comm']==comm]
        assert old==new
    manifest=json.loads((evidence/'raw-copy-manifest.json').read_text())
    for name,meta in manifest.items():
        data=(evidence/Path(name).name).read_bytes()
        assert len(data)==meta['bytes'] and hashlib.sha256(data).hexdigest()==meta['sha256']
    if matrix:
        old=list(csv.DictReader(prior_matrix.open()));new=list(csv.DictReader(matrix.open()))
        assert len(old)==len(new)==29
        assert all(all(a[k]==b[k] for k in a) for a,b in zip(old,new))
        assert collections.Counter(r['r34_disposition'] for r in new)=={'INCOMPLETE/BLOCKED':28,'EXCLUDED':1}
    return dict(result='PASS_OFFLINE_EVIDENCE_REPLAY',trace=validation,valid=27,timeouts=7,diagnostic_events=208,diagnostic_losses=0,restoration_binary='VERIFIED_ORIGINAL',restoration_readiness='NOT_READY_STARTUP_NOT_VERIFIED',historical_failure_subtype='UNPROVEN',original_requirement_pass=0,original_requirement_fail=0)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--evidence',type=Path,required=True);p.add_argument('--collector',type=Path,required=True);p.add_argument('--matrix',type=Path);p.add_argument('--prior-matrix',type=Path);a=p.parse_args()
    print(json.dumps(assess(a.evidence,a.collector,a.matrix,a.prior_matrix),indent=2))
