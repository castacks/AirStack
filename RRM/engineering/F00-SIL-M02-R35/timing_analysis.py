"""Offline timing reconstruction. Missing server events never become non-arrival."""
import argparse
import collections
import csv
import hashlib
import json
from pathlib import Path

BUDGET_NS=250_000_000


def localize(events,key,deadline_ns,clock='host-monotonic'):
    """Classify matched future captures only. key=(run, canonical client GUID, seq).

    Request/response take includes executor scheduling before take; it is not
    DDS arrival. Event input order is immaterial; mixed clocks fail closed.
    """
    rows=[r for r in events if (r['run'],r['client_guid'],r['sequence'])==key]
    if not rows:return 'UNOBSERVED'
    if any(r['clock']!=clock for r in rows):return 'CLOCK_DOMAIN_UNVERIFIED'
    by={r['stage']:r['ns'] for r in rows}
    if len(by)!=len(rows):raise ValueError('DUPLICATE_STAGE')
    # A remote take can precede the sender's function-return marker.
    chains=[['C_SEND_BEGIN','C_SEND_END'],['C_SEND_BEGIN','S_TAKE_END'],['S_TAKE_END','S_CALLBACK_BEGIN','S_CALLBACK_END','S_SEND_BEGIN','S_SEND_END'],['S_SEND_BEGIN','C_TAKE_END','C_PROMISE_SET']]
    for chain in chains:
        present=[by[k] for k in chain if k in by]
        if any(a>b for a,b in zip(present,present[1:])):raise ValueError('IMPOSSIBLE_MATCH_OR_CLOCK_ORDER')
    if 'C_TAKE_END' in by and 'C_PROMISE_SET' in by and by['C_TAKE_END']<=deadline_ns<by['C_PROMISE_SET']:
        return 'NATIVE_POST_TAKE_FUTURE_DELAY'
    if all(k in by for k in ('S_CALLBACK_BEGIN','S_CALLBACK_END')) and by['S_CALLBACK_END']-by['S_CALLBACK_BEGIN']>BUDGET_NS:
        return 'SERVER_CALLBACK_DURATION_GT_250MS'
    if 'S_SEND_END' in by and 'C_TAKE_END' in by and by['S_SEND_END']<=deadline_ns<by['C_TAKE_END']:
        return 'RESPONSE_DELIVERY_OR_CLIENT_TAKE_SCHEDULING'
    if 'C_SEND_END' in by and 'S_TAKE_END' in by and by['C_SEND_END']<=deadline_ns<by['S_TAKE_END']:
        return 'REQUEST_DELIVERY_OR_SERVER_TAKE_SCHEDULING'
    if 'S_TAKE_END' in by and 'S_SEND_END' in by and by['S_TAKE_END']<=deadline_ns<by['S_SEND_END']:
        return 'SERVER_AFTER_TAKE_PATH_CROSSES_DEADLINE'
    return 'INSUFFICIENT_MATCHED_TIMING'


def reconstruct(path):
    raw=path.read_bytes();records=[json.loads(line) for line in raw.splitlines()]
    wire=[json.loads(r['data']) for r in records if r.get('topic','').endswith('actuation_readback_diagnostic')]
    events=[e for e in wire if e['schema']=='rrm-guard-readback/v1']
    summary=[e for e in wire if e['schema']=='rrm-guard-readback-summary/v1']
    if len(summary)!=1 or summary[0]['captured']!=len(events) or summary[0]['sent']!=len(events) or summary[0]['dropped'] or summary[0]['publish_failed']:raise ValueError('INCOMPLETE_DIAGNOSTIC_WIRE')
    if [e['seq'] for e in events]!=list(range(len(events))):raise ValueError('SEQUENCE_GAP')
    groups=collections.defaultdict(list)
    for e in events:
        if e['request']:groups[e['request']].append(e)
    status=[r for r in records if r.get('topic','').endswith('actuation_status') and r['data'] in ('READY','READBACK_UNVERIFIED')]
    if len(status)!=len(groups):raise ValueError('STATUS_COUNT_ALIGNMENT_UNVERIFIED')
    out=[];previous='NOT_INITIALIZED';origin=events[0]['mono_ns']
    for (request,group),publication in zip(sorted(groups.items()),status):
        ix={r['code']:r for r in group};codes=[e['code'] for e in group]
        if codes not in ([1,3,23,5,12,13],[1,3,23,4,7,15]):raise ValueError('UNSUPPORTED_NATIVE_PATH')
        timeout=4 in ix;future=ix[4 if timeout else 5];validation=ix[7 if timeout else 12];decision=ix[15 if timeout else 13]
        a=ix[23]['mono_ns'];b=future['mono_ns']
        if timeout and b<a+BUDGET_NS:raise ValueError('IMPOSSIBLE_WAIT_INTERVAL')
        state='READBACK_UNVERIFIED' if timeout else 'READY'
        if publication['data']!=state:raise ValueError('STATUS_ORDER_INCONSISTENT')
        row=dict(request=request,begin_mono_ns=ix[1]['mono_ns'],relative_begin_ns=ix[1]['mono_ns']-origin,service_available_ns=ix[3]['mono_ns'],rcl_send_lower_ns=ix[3]['mono_ns'],rcl_send_upper_ns=a,request_sent_marker_ns=a,wait_start_lower_ns=a,wait_start_upper_ns=b-BUDGET_NS if timeout else b,deadline_lower_ns=a+BUDGET_NS,deadline_upper_ns=b if timeout else b+BUDGET_NS,deadline_uncertainty_ns=b-a-BUDGET_NS if timeout else b-a,future_observation_ns=b,future_outcome='TIMEOUT' if timeout else 'READY',future_observed_elapsed_ns=b-a,response_validation='NO_ACCEPTED_RESPONSE' if timeout else 'ONE_DOUBLE_FINITE_1.0',invalidation_lower_ns=b if timeout else '',invalidation_upper_ns=validation['mono_ns'] if timeout else '',verification_ns=decision['verified_ns'],verification_age_ns=decision['age_ns'],ready_decision_marker_ns=decision['mono_ns'],guard_state=state,state_change=previous+' -> '+state,status_receipt_mono_ns=publication['receipt_monotonic_ns'],status_alignment='ORDER_COUNT_CONSISTENT; no per-status request ID',wire_sequence='UNRECORDED',client_guid='UNRECORDED',server_reached='UNKNOWN',server_execution='UNKNOWN',server_completed='UNKNOWN',response_sent='UNKNOWN',client_response_taken='UNKNOWN',mechanism='NATIVE_FUTURE_TIMEOUT_UNLOCALIZED' if timeout else 'NATIVE_RESPONSE_ACCEPTED',confidence='HIGH native outcome; UNKNOWN latency location')
        if timeout and decision['verified_ns']!=0:raise ValueError('TIMEOUT_WITH_VERIFICATION')
        out.append(row);previous=state
    offsets=[r['receipt_wall_ns']-r['receipt_monotonic_ns'] for r in records if 'receipt_wall_ns' in r]
    return out,dict(trace_sha256=hashlib.sha256(raw).hexdigest(),attempts=len(out),timeouts=[r['request'] for r in out if r['future_outcome']=='TIMEOUT'],server_matched_attempts=0,server_evidence='No transaction-keyed server events available; arrival/completion unknown',deadline_semantics='Interval inferred from post-send marker and post-wait outcome; wait_for(250ms) starts between markers. Not exact function-entry/deadline timestamps.',interval_assumptions='Original source ordering, monotonic wait_for duration >=250ms on timeout, shared steady clock; no tighter bound on actual send or future readiness',wall_minus_mono_observed_min_ns=min(offsets),wall_minus_mono_observed_max_ns=max(offsets),wall_minus_mono_observed_spread_ns=max(offsets)-min(offsets),absolute_wall_uncertainty='Uncalibrated sequential-read skew/clock adjustments; observed spread is not a certified error bar',status_alignment='Order/count consistency only; identical payloads lack per-message request IDs')


def main():
    p=argparse.ArgumentParser();p.add_argument('--trace',type=Path,required=True);p.add_argument('--output',type=Path,required=True);a=p.parse_args()
    rows,summary=reconstruct(a.trace)
    for name,subset in [('ALL_ATTEMPTS.csv',rows),('TIMEOUTS.csv',[r for r in rows if r['future_outcome']=='TIMEOUT'])]:
        with (a.output/name).open('x',newline='') as f:
            w=csv.DictWriter(f,fieldnames=list(rows[0]),lineterminator='\n');w.writeheader();w.writerows(subset)
    (a.output/'timeline-summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))

if __name__=='__main__':main()
