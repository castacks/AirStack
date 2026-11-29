"""R29 timing revision of R27: same getter source, bounded journal and request.

An independent read-only watchdog verdict is mandatory. No ROS/control imports.
Simulator timestamps and host monotonic durations are never subtracted.
"""
import hashlib
import json
import math
import os
from pathlib import Path
import time

if hashlib.sha256(Path(__file__).with_name('r27_integrity.py').read_bytes()).hexdigest()!='c828cae85cfbfce4a192236562bf3e2efda9b9afddea678a069ce4903dd4f7c2':
    raise ValueError('R27_CORE_HASH')

from r27_integrity import encode, finite, contract_check as base_contract_check, read_physx

PHASE_LIMIT = {'acquiring':'acquisition_s', 'serializing':'serialization_s',
               'writing':'write_s'}
TIMING_KEYS = {'clock_id','startup_s','progress_s','acquisition_s','serialization_s',
               'write_s','total_s','decision'}


def clock_id():
    return 'CLOCK_MONOTONIC:'+Path('/proc/sys/kernel/random/boot_id').read_text().strip()


def contract_check(c):
    if set(c) != {'base','timing'}: raise ValueError('CONTRACT_FIELDS')
    base_contract_check(c['base'])
    t=c['timing']
    if set(t)!=TIMING_KEYS or not isinstance(t['clock_id'],str) or not t['clock_id']:
        raise ValueError('TIMING_CONTRACT')
    if not isinstance(t['decision'],str) or not t['decision']:raise ValueError('LIMIT_DECISION_REQUIRED')
    for k in TIMING_KEYS-{'clock_id','decision'}:
        if finite(t[k])<=0:raise ValueError('POSITIVE_LIMIT')
        # Outer stage/startup bounds are no looser than the R27 gap envelope.
        if t[k]>c['base']['max_gap_s']:raise ValueError('LIMIT_EXCEEDS_PROGRESS_ENVELOPE')
    if t['total_s']<max(t[k] for k in ('acquisition_s','serialization_s','write_s')):
        raise ValueError('TOTAL_LIMIT')


def bounded_json(path, limit=8192):
    with Path(path).open('rb') as f:raw=f.read(limit+1)
    if len(raw)>limit:raise ValueError('JSON_BOUND')
    return json.loads(raw)


def atomic_json(path, value):
    p=Path(path);tmp=p.with_suffix(p.suffix+'.tmp')
    raw=encode(value)
    if len(raw)>8192:raise ValueError('STATUS_BOUND')
    with tmp.open('wb') as f:
        if f.write(raw)!=len(raw):raise OSError('SHORT_STATUS_WRITE')
        f.flush()
    os.replace(tmp,p)


def body_check(s, c, previous=None):
    required={'sim_time_s','clock_id','wall_s','epoch','body_path','position',
              'quaternion','linear_velocity','angular_velocity'}
    if set(s)!=required:raise ValueError('SAMPLE_FIELDS')
    b=c['base']
    if s['clock_id']!=c['timing']['clock_id']:raise ValueError('CLOCK_DOMAIN')
    if s['epoch']!=b['epoch'] or s['body_path']!=b['body_path']:raise ValueError('IDENTITY_CHANGED')
    finite(s['sim_time_s']);finite(s['wall_s'])
    for k,n in [('position',3),('quaternion',4),('linear_velocity',3),('angular_velocity',3)]:
        if not isinstance(s[k],list) or len(s[k])!=n:raise ValueError('VECTOR_SHAPE')
        for v in s[k]:finite(v)
    if abs(sum(v*v for v in s['quaternion'])-1)>1e-6:raise ValueError('NONUNIT_QUATERNION')
    if previous:
        delta=s['sim_time_s']-previous['sim_time_s']
        if not 0<delta<=b['max_gap_s']:raise ValueError('SIM_DUPLICATE_REGRESSION_OR_GAP')
        if s['wall_s']<=previous['wall_s']:raise ValueError('WALL_REGRESSION')


def timing_check(t,c):
    keys={'acquisition_start','acquisition_end','serialization_start','serialization_end',
          'write_start','write_end','clock_id'}
    if set(t)!=keys or t['clock_id']!=c['timing']['clock_id']:raise ValueError('CLOCK_DOMAIN')
    names=['acquisition_start','acquisition_end','serialization_start','serialization_end','write_start','write_end']
    values=[finite(t[k]) for k in names]
    if any(y<x for x,y in zip(values,values[1:])):raise ValueError('MONOTONIC_ORDER')
    durations={k:t[y]-t[x] for k,x,y in [('acquisition_s','acquisition_start','acquisition_end'),
       ('serialization_s','serialization_start','serialization_end'),('write_s','write_start','write_end'),
       ('total_s','acquisition_start','write_end')]}
    if any(v>c['timing'][k] for k,v in durations.items()):raise ValueError('LATENCY_LIMIT')
    return durations


class TimedRecorder:
    """Small extension of R27 journal with paired durable commit receipts.

    Receipt records necessarily follow the operation they measure. Final success
    also requires an external watchdog hash/termination attestation; the journal
    cannot self-certify a final write that never returned.
    """
    def __init__(self,directory,contract,*,monotonic=None,wall=None,getter=None):
        contract_check(contract)
        self.c=json.loads(encode(contract));self.d=Path(directory)
        self.mono=monotonic or time.monotonic;self.wall=wall or time.time
        self.getter=getter or read_physx
        self.start=finite(self.mono());self.last_now=self.start;self.last_commit=None
        self.previous=None;self.last_seen_sim=None;self.count=0;self.attempts=0
        self.closed=False;self.failed=False;self.bytes=0;self.digest=hashlib.sha256()
        self.sums={k:0. for k in ('acquisition_s','serialization_s','write_s','total_s')}
        self.maxima=dict(self.sums);self.last_timing=None;self.commits=[];self.io_sums={'serialization_s':0.,'write_s':0.};self.io_maxima=dict(self.io_sums)
        self.status={'schema':'rrm-truth-progress/v2','run_id':self.c['base']['run_id'],
            'capture_id':self.c['base']['capture_id'],'clock_id':self.c['timing']['clock_id'],
            'capture_started':self.start,'first_commit':None,'last_commit':None,'attempt':0,'committed':0,
            'phase':'starting','stage_started':self.start,'attempt_started':None,'terminal':False,'failed':False}
        self._status('starting')
        self.path=self.d/(self.c['base']['capture_id']+'.jsonl')
        self.file=self.path.open('xb')
        try:self._write({'kind':'start','schema':'rrm-physx-truth/v2','contract':self.c})
        except BaseException:self.fail('START_WRITE_FAILURE');raise

    def now(self):
        value=finite(self.mono())
        if value<self.last_now:raise ValueError('MONOTONIC_REGRESSION')
        self.last_now=value;return value

    def _status(self,phase):
        self.status.update(phase=phase,stage_started=self.now(),attempt=self.attempts,
                           committed=self.count,last_commit=self.last_commit)
        atomic_json(self.d/'progress.json',self.status)

    def _abort_check(self):
        if (self.d/'abort.json').exists():raise ValueError('WATCHDOG_ABORT_LATCH')

    def _write(self,row):
        # Covers all journal operations, including header, receipt and trailer.
        self._abort_check();self._status('serializing');a=self.now();raw=encode(row);b=self.now()
        if b-a>self.c['timing']['serialization_s']:raise ValueError('SERIALIZATION_LIMIT')
        reserve=4096 if row['kind']!='end' else 0
        if self.bytes+len(raw)+reserve>self.c['base']['max_bytes']:raise ValueError('BYTE_BOUND')
        self._status('writing');start=self.now()
        if self.file.write(raw)!=len(raw):raise OSError('SHORT_WRITE')
        self.file.flush();os.fsync(self.file.fileno());end=self.now()
        if end-start>self.c['timing']['write_s']:raise ValueError('WRITE_LIMIT')
        self._abort_check();self.bytes+=len(raw);self.digest.update(raw)
        for k,v in [('serialization_s',b-a),('write_s',end-start)]:
            self.io_sums[k]+=v;self.io_maxima[k]=max(self.io_maxima[k],v)
        return a,b,start,end

    def fail(self,reason):
        self.failed=True;self.closed=True
        self.status.update(failed=True,terminal=True,reason=str(reason),phase='failed',failure_monotonic=self.mono())
        # Failure is latched even when storage/status publication itself fails.
        try:atomic_json(self.d/'progress.json',self.status)
        finally:
            if hasattr(self,'file'):self.file.close()

    def acquire(self,sim_time_s,vehicles):
        if self.closed:raise ValueError('CLOSED')
        try:
            self._abort_check();now=self.now()
            if self.last_commit is None and now-self.start>self.c['timing']['startup_s']:raise ValueError('NO_FIRST_SAMPLE')
            if self.last_commit is not None and now-self.last_commit>self.c['timing']['progress_s']:raise ValueError('PRODUCER_STALL')
            finite(sim_time_s)
            if self.last_seen_sim is not None and sim_time_s<=self.last_seen_sim:raise ValueError('SIM_DUPLICATE_OR_REGRESSION')
            self.last_seen_sim=sim_time_s
            if self.previous and now-self.last_commit<self.c['base']['sample_period_s']:return
            if set(vehicles)!={'/World/base_link'}:raise ValueError('VEHICLE_BINDING')
            if self.count>=self.c['base']['max_records']:raise ValueError('RECORD_BOUND')
            self.attempts+=1;self.status['attempt_started']=now;self._status('acquiring');a=self.now()
            body=self.getter(vehicles['/World/base_link'],'/World/base_link');b=self.now()
            if b-a>self.c['timing']['acquisition_s']:raise ValueError('ACQUISITION_LIMIT')
            sample=dict(body,sim_time_s=sim_time_s,clock_id=self.c['timing']['clock_id'],
                        wall_s=self.wall(),epoch=self.c['base']['epoch'],body_path=self.c['base']['body_path'])
            body_check(sample,self.c,self.previous)
            if b-self.start>self.c['base']['max_duration_s']:raise ValueError('CAPTURE_DURATION')
            row={'kind':'sample','sequence':self.count,'sample':sample,
                 'acquisition_start':a,'acquisition_end':b}
            s0,s1,w0,w1=self._write(row)
            timing=dict(acquisition_start=a,acquisition_end=b,serialization_start=s0,
                        serialization_end=s1,write_start=w0,write_end=w1,clock_id=self.c['timing']['clock_id'])
            durations=timing_check(timing,self.c)
            receipt_io=self._write({'kind':'commit','sequence':self.count,'timing':timing})
            committed=self.now()
            # Includes receipt serialization/fsync and all intermediate bookkeeping.
            if committed-a>self.c['timing']['total_s']:raise ValueError('TOTAL_COMMIT_LIMIT')
            if not self.count:
                if committed-self.start>self.c['timing']['startup_s']:raise ValueError('NO_FIRST_SAMPLE')
                self.status['first_commit']=committed
            durations['total_s']=committed-a
            self.commits.append(dict(sequence=self.count,commit_end=committed,receipt_io=list(receipt_io),total_s=committed-a))
            self.last_commit=committed;self.count+=1;self.previous=sample;self.last_timing=timing
            for k,v in durations.items():self.sums[k]+=v;self.maxima[k]=max(self.maxima[k],v)
            self.status.update(attempt_started=None,last_sample_sim_time=sample['sim_time_s'],last_acquisition_end=b)
            self._status('idle')
        except BaseException as exc:self.fail(str(exc));raise

    def close(self,reason='complete'):
        if self.closed:return
        try:
            self._abort_check();now=self.now()
            if not self.count:raise ValueError('NO_FIRST_SAMPLE')
            if now-self.last_commit>self.c['timing']['progress_s']:raise ValueError('PRODUCER_STALL')
            if reason!='complete':raise ValueError('INCOMPLETE_SHUTDOWN')
            if not self.c['base']['max_duration_s']-self.c['timing']['progress_s']<=now-self.start<=self.c['base']['max_duration_s']:
                raise ValueError('INCOMPLETE_DURATION')
            self.status['attempt_started']=None
            self._write({'kind':'end','reason':'complete','count':self.count,'attempts':self.attempts,
                         'sha256':self.digest.hexdigest(),'sum_seconds':self.sums,'max_seconds':self.maxima,
                         'final_commit_monotonic':self.last_commit,'commits':self.commits,
                         'io_sum_seconds_before_end':self.io_sums,'io_max_seconds_before_end':self.io_maxima})
            self.status.update(final_write_end=self.now(),io_sum_seconds=self.io_sums,io_max_seconds=self.io_maxima)
            self.file.close();self.closed=True
            self.status.update(terminal=True,failed=False,reason='complete',attempt_started=None)
            self._status('complete')
        except BaseException as exc:self.fail(str(exc));raise


class Watchdog:
    """Independent process calls inspect using the SAME host CLOCK_MONOTONIC.

    No signal, actuation or producer restart API. A failure writes abort.json;
    missing attestation rejects evidence even if the producer later writes end.
    """
    def __init__(self,contract,started):
        contract_check(contract);self.c=contract;self.started=finite(started)
        self.failed=None;self.last_now=started;self.committed=0;self.polls=0;self.max_poll_gap=0.

    def inspect(self,status,now):
        try:
            finite(now)
            if now<self.last_now:raise ValueError('WATCHDOG_CLOCK_REGRESSION')
            poll_gap=now-self.last_now;self.max_poll_gap=max(self.max_poll_gap,poll_gap);self.polls+=1
            self.last_now=now
            if self.failed:raise ValueError(self.failed)
            if status is None:
                if now-self.started>self.c['timing']['startup_s']:raise ValueError('NO_FIRST_SAMPLE')
                if poll_gap>self.c['timing']['progress_s']:raise ValueError('WATCHDOG_SAMPLING_GAP')
                return 'WAIT'
            for k in ('run_id','capture_id'):
                if status[k]!=self.c['base'][k]:raise ValueError('WATCHDOG_IDENTITY')
            if status['clock_id']!=self.c['timing']['clock_id']:raise ValueError('CLOCK_DOMAIN')
            if status['failed']:raise ValueError('PRODUCER_FAILED')
            start=finite(status['capture_started']);stage=finite(status['stage_started'])
            if not self.started<=start<=stage<=now:raise ValueError('STATUS_CLOCK_ORDER')
            if type(status['committed']) is not int or status['committed']<self.committed:raise ValueError('PROGRESS_REGRESSION')
            self.committed=status['committed']
            last=status['last_commit']
            if last is None:
                if now-self.started>self.c['timing']['startup_s']:raise ValueError('NO_FIRST_SAMPLE')
            elif not start<=finite(last)<=now or now-last>self.c['timing']['progress_s']:raise ValueError('PRODUCER_STALL')
            if last is not None and not start<=finite(status['first_commit'])<=self.started+self.c['timing']['startup_s']:raise ValueError('NO_FIRST_SAMPLE')
            limit=PHASE_LIMIT.get(status['phase'])
            if limit and now-stage>self.c['timing'][limit]:raise ValueError('STALLED_'+status['phase'].upper())
            attempt=status['attempt_started']
            if attempt is not None and (not start<=finite(attempt)<=now or now-attempt>self.c['timing']['total_s']):raise ValueError('TOTAL_COMMIT_LIMIT')
            if now-start>self.c['base']['max_duration_s']+self.c['timing']['progress_s']:raise ValueError('CAPTURE_DEADLINE')
            if poll_gap>self.c['timing']['progress_s']:raise ValueError('WATCHDOG_SAMPLING_GAP')
            if status['terminal']:
                if status['phase']!='complete' or not self.committed:raise ValueError('INCOMPLETE_TERMINATION')
                if not start<=finite(status['final_write_end'])<=stage:raise ValueError('FINAL_WRITE_TIME')
                return 'COMPLETE'
            return 'WAIT'
        except (ValueError,KeyError,TypeError) as exc:
            self.failed=str(exc);raise ValueError(self.failed)


def verify_journal(path,c):
    """Structural/operation checks only; cannot return a healthy overall verdict."""
    contract_check(c);p=Path(path)
    with p.open('rb') as f:raw=f.read(c['base']['max_bytes']+1)
    if len(raw)>c['base']['max_bytes']:raise ValueError('BYTE_BOUND')
    lines=raw.splitlines(keepends=True)
    if not raw.endswith(b'\n') or len(lines)<4:raise ValueError('INCOMPLETE_JOURNAL')
    rows=[json.loads(z) for z in lines]
    if any(encode(r)!=line for r,line in zip(rows,lines)):raise ValueError('NONCANONICAL')
    if rows[0]!={'kind':'start','schema':'rrm-physx-truth/v2','contract':c}:raise ValueError('CONTRACT_MISMATCH')
    end=rows[-1];body=rows[1:-1]
    if end.get('kind')!='end' or end.get('reason')!='complete' or end.get('sha256')!=hashlib.sha256(b''.join(lines[:-1])).hexdigest():raise ValueError('BAD_END')
    if set(end)!={'kind','reason','count','attempts','sha256','sum_seconds','max_seconds','final_commit_monotonic','commits','io_sum_seconds_before_end','io_max_seconds_before_end'}:raise ValueError('END_FIELDS')
    count=end['count']
    if type(count) is not int or not 1<=count<=c['base']['max_records'] or len(body)!=count*2 or len(end['commits'])!=count or end['attempts']!=count:raise ValueError('RECORD_COUNT')
    previous=None;last_commit=None
    totals={k:0. for k in ('acquisition_s','serialization_s','write_s','total_s')};maxima=dict(totals)
    for i in range(count):
        row,receipt=body[2*i:2*i+2]
        if set(row)!={'kind','sequence','sample','acquisition_start','acquisition_end'} or row['kind']!='sample' or type(row['sequence']) is not int or row['sequence']!=i:raise ValueError('SEQUENCE')
        if set(receipt)!={'kind','sequence','timing'} or receipt['kind']!='commit' or type(receipt['sequence']) is not int or receipt['sequence']!=i:raise ValueError('COMMIT_SEQUENCE')
        s=row['sample'];body_check(s,c,previous);t=receipt['timing'];durations=timing_check(t,c)
        if row['acquisition_start']!=t['acquisition_start'] or row['acquisition_end']!=t['acquisition_end']:raise ValueError('ACQUISITION_IDENTITY')
        if last_commit is not None and not 0<=t['acquisition_start']-last_commit<=c['timing']['progress_s']:raise ValueError('PROGRESS_GAP')
        commit=end['commits'][i]
        if set(commit)!={'sequence','commit_end','receipt_io','total_s'} or commit['sequence']!=i:raise ValueError('COMMIT_RECEIPT')
        r0,r1,w0,w1=[finite(v) for v in commit['receipt_io']]
        ce=finite(commit['commit_end'])
        if not t['write_end']<=r0<=r1<=w0<=w1<=ce:raise ValueError('RECEIPT_CLOCK_ORDER')
        if r1-r0>c['timing']['serialization_s'] or w1-w0>c['timing']['write_s']:raise ValueError('RECEIPT_LATENCY')
        if ce-t['acquisition_start']!=commit['total_s'] or commit['total_s']>c['timing']['total_s']:raise ValueError('TOTAL_COMMIT_LIMIT')
        durations['total_s']=commit['total_s']
        for k,v in durations.items():totals[k]+=v;maxima[k]=max(maxima[k],v)
        previous=s;last_commit=ce
    if totals!=end['sum_seconds'] or maxima!=end['max_seconds'] or last_commit!=end['final_commit_monotonic']:raise ValueError('AGGREGATE_MISMATCH')
    return {'journal':'STRUCTURALLY_VALID_ONLY','samples':count,'sum_seconds':totals,
            'max_seconds':maxima,'sha256':hashlib.sha256(raw).hexdigest(),
            'freshness':'NOT_ATTESTED_WITHOUT_INDEPENDENT_WATCHDOG','last_commit':last_commit,
            'last_sim_time':previous['sim_time_s']}


def verify(path,c,watchdog_result):
    result=verify_journal(path,c)
    if set(watchdog_result)!={'verdict','run_id','capture_id','clock_id','journal_sha256','contract_sha256','final_status','observed_monotonic','observer_progress'}:raise ValueError('WATCHDOG_ATTESTATION_REQUIRED')
    if watchdog_result['verdict']!='PASS' or watchdog_result['journal_sha256']!=result['sha256'] or watchdog_result['contract_sha256']!=hashlib.sha256(encode(c)).hexdigest():raise ValueError('WATCHDOG_REJECTED')
    for k in ('run_id','capture_id'):
        if watchdog_result[k]!=c['base'][k]:raise ValueError('WATCHDOG_IDENTITY')
    if watchdog_result['clock_id']!=c['timing']['clock_id']:raise ValueError('CLOCK_DOMAIN')
    status=watchdog_result['final_status'];now=finite(watchdog_result['observed_monotonic'])
    if status['committed']!=result['samples'] or status['last_commit']!=result['last_commit'] or status['last_sample_sim_time']!=result['last_sim_time']:raise ValueError('FINAL_PROGRESS_MISMATCH')
    # Recheck final timing independent of self-declared end.
    progress=watchdog_result['observer_progress']
    if type(progress['polls']) is not int or progress['polls']<2 or not 0<=finite(progress['max_poll_gap'])<=c['timing']['progress_s']:raise ValueError('WATCHDOG_SAMPLING_GAP')
    w=Watchdog(c,progress['armed_monotonic']);w.last_now=now
    if w.inspect(status,now)!='COMPLETE':raise ValueError('INCOMPLETE_TERMINATION')
    if not status['capture_started']+c['base']['max_duration_s']-c['timing']['progress_s']<=status['final_write_end']<=status['capture_started']+c['base']['max_duration_s']+c['timing']['progress_s']:raise ValueError('FINAL_WRITE_TIME')
    result.update(integrity='PASS',timing='WITHIN_DECLARED_MONOTONIC_LIMITS',
                  freshness='BOUNDED_GETTER_TO_COMMIT_ONLY; native backend acquisition age unverified',
                  physical_registration='NOT_ESTABLISHED')
    return result


def attest(directory,c,watchdog,status,now):
    """Called only by external observer after it continuously inspected progress."""
    if watchdog.inspect(status,now)!='COMPLETE':raise ValueError('NOT_COMPLETE')
    d=Path(directory)
    if (d/'abort.json').exists():raise ValueError('ABORT_LATCH')
    info=verify_journal(d/(c['base']['capture_id']+'.jsonl'),c)
    result=dict(verdict='PASS',run_id=c['base']['run_id'],capture_id=c['base']['capture_id'],
        clock_id=c['timing']['clock_id'],journal_sha256=info['sha256'],
        contract_sha256=hashlib.sha256(encode(c)).hexdigest(),final_status=status,observed_monotonic=now,
        observer_progress=dict(armed_monotonic=watchdog.started,polls=watchdog.polls,max_poll_gap=watchdog.max_poll_gap))
    verify(d/(c['base']['capture_id']+'.jsonl'),c,result)
    atomic_json(d/'watchdog-result.json',result);return result


def observe(directory,c,*,enable_once=False):
    """Read-only process observer; writes diagnostic abort/result only, no signals.

    Launch before enabling capture; startup allowance starts at observer arming.
    Poll latency is measured, not a hard real-time scheduling guarantee.
    """
    if c['timing']['clock_id']!=clock_id():raise ValueError('CLOCK_DOMAIN')
    d=Path(directory);w=Watchdog(c,time.monotonic())
    atomic_json(d/'watchdog-armed.json',dict(clock_id=clock_id(),run_id=c['base']['run_id'],armed=w.started))
    poll=min(c['base']['sample_period_s'],min(c['timing'][k] for k in PHASE_LIMIT.values())/4)
    try:
        if enable_once:
            atomic_json(d/'capture.json',dict(run_id=c['base']['run_id'],capture_id=c['base']['capture_id'],enabled=True))
        while True:
            s=bounded_json(d/'progress.json') if (d/'progress.json').exists() else None
            now=time.monotonic()
            if w.inspect(s,now)=='COMPLETE':return attest(d,c,w,s,now)
            time.sleep(poll)
    except Exception as exc:
        failure=dict(verdict='FAIL',reason=str(exc),run_id=c['base']['run_id'],clock_id=c['timing']['clock_id'],observed_monotonic=time.monotonic())
        atomic_json(d/'abort.json',failure);atomic_json(d/'watchdog-result.json',failure)
        raise
    finally:
        if enable_once:
            atomic_json(d/'capture.json',dict(run_id=c['base']['run_id'],capture_id=c['base']['capture_id'],enabled=False))


class QualifiedTruthCapture:
    """Existing R27 request/vehicle integration, now with timed producer."""
    def __init__(self,directory,warn=print,max_records=128,max_bytes=3*1024*1024,max_duration_s=8):
        self.d=Path(directory);self.c=bounded_json(self.d/'contract.json');contract_check(self.c)
        if self.c['timing']['clock_id']!=clock_id():raise ValueError('CLOCK_DOMAIN')
        if not self.c['timing']['decision'].startswith('PD:'):raise ValueError('OPERATIONAL_LIMIT_APPROVAL_REQUIRED')
        if self.c['base']['source_sha256']!=hashlib.sha256(Path(__file__).read_bytes()).hexdigest():raise ValueError('SOURCE_HASH')
        for k,v in [('max_records',max_records),('max_bytes',max_bytes),('max_duration_s',max_duration_s)]:
            if self.c['base'][k]!=v:raise ValueError('CONSTRUCTOR_CONTRACT')
        self.recorder=None;self.failed=False;self.finished=False

    def sample(self,sim_time_s,vehicles,*,playing=True,now=None,clock_observation=None,loop_observation=None):
        if self.failed or self.finished:return
        try:
            request=self.d/'capture.json'
            if not request.exists():return
            r=bounded_json(request,1024)
            if set(r)!={'run_id','capture_id','enabled'} or type(r['enabled']) is not bool:raise ValueError('REQUEST')
            if any(r[k]!=self.c['base'][k] for k in ('run_id','capture_id')):raise ValueError('REQUEST_IDENTITY')
            if not r['enabled']:
                if self.recorder:self.close('disabled')
                return
            if not playing:raise ValueError('PAUSED')
            if not self.recorder:
                armed=bounded_json(self.d/'watchdog-armed.json')
                if armed['run_id']!=self.c['base']['run_id'] or armed['clock_id']!=clock_id() or not 0<=time.monotonic()-armed['armed']<=self.c['timing']['startup_s']:raise ValueError('WATCHDOG_NOT_ARMED')
                self.recorder=TimedRecorder(self.d,self.c)
            finite(sim_time_s)
            if self.recorder.last_seen_sim is not None and sim_time_s<=self.recorder.last_seen_sim:
                raise ValueError('SIM_DUPLICATE_OR_REGRESSION')
            if time.monotonic()-self.recorder.start>=self.c['base']['max_duration_s']-self.c['base']['sample_period_s']:
                self.close('complete');return
            self.recorder.acquire(sim_time_s,vehicles)
        except BaseException as exc:
            self.failed=True
            if self.recorder:self.recorder.fail(str(exc))
            raise

    def close(self,reason='simulation_closed'):
        self.finished=True
        if self.recorder:self.recorder.close(reason)
