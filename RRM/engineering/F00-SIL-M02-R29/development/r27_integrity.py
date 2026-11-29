"""Isolated observational PhysX recorder. No ROS, subprocess or control imports.

Declared frames are not calibrated by this module. Integrity is distinct from
physical frame registration and full source-to-binary qualification.
"""
import hashlib
import json
import math
import os
from pathlib import Path
import re
import time


def encode(value):
    return (json.dumps(value, sort_keys=True, separators=(',', ':'), allow_nan=False)+'\n').encode()


def finite(value):
    if type(value) not in (float, int) or not math.isfinite(value):
        raise ValueError('NONFINITE_OR_NONNUMERIC')
    return value


def contract_check(c):
    required = {'run_id','capture_id','epoch','body_path','position_frame','orientation_frame',
                'linear_velocity_frame','angular_velocity_frame','units','source_kind',
                'source_sha256','configuration_sha256','max_gap_s','max_age_s',
                'max_records','max_bytes','max_duration_s','sample_period_s'}
    if set(c) != required:
        raise ValueError('CONTRACT_FIELDS')
    for key in required - {'units','max_gap_s','max_age_s','max_records','max_bytes','max_duration_s','sample_period_s'}:
        if not isinstance(c[key], str) or not c[key] or len(c[key]) > 255:
            raise ValueError('CONTRACT_IDENTITY')
    if c['source_kind'] != 'physx_dynamic_control' or c['body_path'] != '/World/base_link/body':
        raise ValueError('INDEPENDENT_SOURCE_REQUIRED')
    for key in ('source_sha256','configuration_sha256'):
        if not re.fullmatch('[a-f0-9]{64}', c[key]): raise ValueError('PROVENANCE_HASH')
    if not re.fullmatch('[A-Za-z0-9_-]{1,64}', c['capture_id']): raise ValueError('CAPTURE_ID')
    if c['units'] != {'position':'m','linear_velocity':'m/s','angular_velocity':'rad/s',
                       'time':'s','quaternion':'xyzw'}: raise ValueError('UNITS')
    for key in ('max_gap_s','max_age_s','max_duration_s','sample_period_s'):
        if finite(c[key]) <= 0: raise ValueError('POSITIVE_BOUND')
    for key, cap in (('max_records',128),('max_bytes',3*1024*1024)):
        if type(c[key]) is not int or not 1 <= c[key] <= cap: raise ValueError('RESOURCE_BOUND')
    if c['sample_period_s'] > c['max_gap_s']:raise ValueError('CADENCE_GAP_CONTRACT')
    if c['max_duration_s'] > 8: raise ValueError('DURATION_BOUND')


def sample_check(sample, c, previous=None):
    if set(sample) != {'sim_time_s','sim_now_s','monotonic_s','wall_s','epoch',
                       'body_path','position','quaternion','linear_velocity','angular_velocity'}:
        raise ValueError('SAMPLE_FIELDS')
    if sample['epoch'] != c['epoch'] or sample['body_path'] != c['body_path']:
        raise ValueError('IDENTITY_CHANGED')
    for key in ('sim_time_s','sim_now_s','monotonic_s','wall_s'): finite(sample[key])
    if not 0 <= sample['sim_now_s']-sample['sim_time_s'] <= c['max_age_s']:
        raise ValueError('STALE_OR_FUTURE_TRUTH')
    for key, length in (('position',3),('quaternion',4),('linear_velocity',3),('angular_velocity',3)):
        values=sample[key]
        if not isinstance(values,list) or len(values)!=length: raise ValueError('VECTOR_SHAPE')
        for v in values: finite(v)
    if abs(sum(v*v for v in sample['quaternion'])-1) > 1e-6:
        raise ValueError('NONUNIT_QUATERNION')  # representation validity, not flight tolerance
    if previous:
        for key in ('sim_time_s','monotonic_s','wall_s'):
            delta=sample[key]-previous[key]
            if delta <= 0: raise ValueError('CLOCK_ORDER')
            if key != 'wall_s' and delta > c['max_gap_s']: raise ValueError('SAMPLE_GAP')
        if sample['monotonic_s']-previous['monotonic_s'] > c['max_duration_s']:
            raise ValueError('DURATION_BOUND')


class Recorder:
    def __init__(self, path, contract):
        contract_check(contract)
        self.contract=json.loads(encode(contract));self.path=Path(path)
        self.file=self.path.open('xb');self.count=0;self.previous=None
        self.digest=hashlib.sha256();self.bytes=0;self.closed=False
        try:
            self._write({'kind':'start','schema':'rrm-physx-truth/v1','contract':self.contract})
        except Exception:
            self.closed=True;self.file.close();raise

    def _write(self, row):
        raw=encode(row)
        if self.bytes+len(raw)>self.contract['max_bytes']: raise ValueError('BYTE_BOUND')
        if self.file.write(raw)!=len(raw): raise OSError('SHORT_WRITE')
        self.file.flush();os.fsync(self.file.fileno());self.bytes+=len(raw)
        self.digest.update(raw)

    def append(self, sample):
        if self.closed: raise ValueError('CLOSED')
        try:
            sample_check(sample,self.contract,self.previous)
            if self.count>=self.contract['max_records']: raise ValueError('RECORD_BOUND')
            if self.previous and sample['monotonic_s']-self.first_mono>self.contract['max_duration_s']:
                raise ValueError('DURATION_BOUND')
            # Reserve a bounded terminal record before accepting the sample.
            row={'kind':'sample','sequence':self.count,'sample':sample}
            if self.bytes+len(encode(row))+512>self.contract['max_bytes']: raise ValueError('BYTE_BOUND')
            self._write(row)
            if not self.count:self.first_mono=sample['monotonic_s']
            self.previous=json.loads(encode(sample));self.count+=1
        except Exception:
            self.closed=True;self.file.close()  # no successful trailer on any invalid/write error
            raise

    def close(self, reason='complete'):
        if self.closed:return
        try:
            self._write({'kind':'end','reason':reason,'count':self.count,'sha256':self.digest.hexdigest()})
        finally:
            self.closed=True;self.file.close()


def verify(path, expected_contract):
    contract_check(expected_contract)
    p=Path(path)
    if p.stat().st_size>expected_contract['max_bytes']:raise ValueError('FILE_BOUND')
    with p.open('rb') as f:raw=f.read(expected_contract['max_bytes']+1)
    if len(raw)>expected_contract['max_bytes']:raise ValueError('FILE_BOUND')
    lines=raw.splitlines(keepends=True)
    if not raw.endswith(b'\n') or len(lines)<3: raise ValueError('TRUNCATED_OR_EMPTY')
    rows=[json.loads(line) for line in lines]
    if any(encode(r)!=line for r,line in zip(rows,lines)): raise ValueError('NONCANONICAL')
    if rows[0]!={'kind':'start','schema':'rrm-physx-truth/v1','contract':expected_contract}:
        raise ValueError('CONTRACT_MISMATCH')
    end=rows[-1];samples=rows[1:-1]
    if end!={'kind':'end','reason':'complete','count':len(samples),
             'sha256':hashlib.sha256(b''.join(lines[:-1])).hexdigest()}: raise ValueError('BAD_OR_INCOMPLETE_END')
    if not 1<=len(samples)<=expected_contract['max_records']:raise ValueError('RECORD_BOUND')
    previous=None
    for i,row in enumerate(samples):
        if set(row)!={'kind','sequence','sample'} or row['kind']!='sample' or type(row['sequence']) is not int or row['sequence']!=i:
            raise ValueError('SEQUENCE_GAP')
        sample_check(row['sample'],expected_contract,previous);previous=row['sample']
    if previous['monotonic_s']-samples[0]['sample']['monotonic_s']>expected_contract['max_duration_s']:
        raise ValueError('DURATION_BOUND')
    return {'samples':len(samples),'integrity':'PASS','physical_registration':'NOT_ESTABLISHED',
            'continuity':'Within declared sample-gap contract; not every physics step or zero transport loss'}


def read_physx(vehicle, vehicle_path):
    """Reuse existing getter-only body_record; exclude vehicle.state estimator-like fields."""
    from physical_truth import body_record
    raw=body_record(vehicle,vehicle_path)
    return {out:raw[key] for out,key in [('position','rigid_body_position_m'),
            ('quaternion','rigid_body_quaternion_xyzw'),('linear_velocity','rigid_body_linear_velocity_m_s'),
            ('angular_velocity','rigid_body_angular_velocity_rad_s')]}


class QualifiedTruthCapture:
    """Prospective drop-in adapter, disabled until an exact local request is present.

    Instantiation/sample invocation in an operational simulator is NOT authorized
    by the existence of this isolated package. ClockObservation is not required.
    """
    def __init__(self, directory, warn=print, max_records=128,
                 max_bytes=3*1024*1024, max_duration_s=8):
        self.directory=Path(directory);self.warn=warn;self.recorder=None
        self.failed=False;self.finished=False;self.started=None
        with (self.directory/'contract.json').open('rb') as f:raw=f.read(8193)
        if len(raw)>8192:raise ValueError('CONTRACT_BOUND')
        self.contract=json.loads(raw);contract_check(self.contract)
        if self.contract['source_sha256']!=hashlib.sha256(Path(__file__).read_bytes()).hexdigest():
            raise ValueError('RECORDER_SOURCE_MISMATCH')
        for key,value in [('max_records',max_records),('max_bytes',max_bytes),('max_duration_s',max_duration_s)]:
            if self.contract[key]!=value:raise ValueError('CONSTRUCTOR_CONTRACT_MISMATCH')

    def sample(self, sim_time_s, vehicles, *, playing=True, now=None,
               clock_observation=None, loop_observation=None):
        if self.failed or self.finished:return
        try:
            request=self.directory/'capture.json'
            if not request.exists():return
            with request.open('rb') as f:raw=f.read(1025)
            if len(raw)>1024:raise ValueError('REQUEST_BOUND')
            r=json.loads(raw)
            if set(r)!={'capture_id','run_id','enabled'} or type(r['enabled']) is not bool:
                raise ValueError('REQUEST_FIELDS')
            if r['run_id']!=self.contract['run_id'] or r['capture_id']!=self.contract['capture_id']:
                raise ValueError('REQUEST_IDENTITY')
            if not r['enabled']:
                if self.recorder:self.close('disabled_before_complete')
                return
            current=time.monotonic() if now is None else finite(now)
            if not playing:raise ValueError('SIMULATION_PAUSED')
            if set(vehicles)!={'/World/base_link'}:raise ValueError('VEHICLE_BINDING')
            body=read_physx(vehicles['/World/base_link'],'/World/base_link')
            sample=dict(body,sim_time_s=sim_time_s,sim_now_s=sim_time_s,monotonic_s=current,
                        wall_s=time.time(),epoch=self.contract['epoch'],body_path=self.contract['body_path'])
            sample_check(sample,self.contract,self.recorder.previous if self.recorder else None)
            if self.recorder and current-self.started>=self.contract['max_duration_s']:
                self.close('complete');return
            if not self.recorder:
                self.recorder=Recorder(self.directory/(self.contract['capture_id']+'.jsonl'),self.contract)
                self.started=current
            if self.recorder.previous and current-self.recorder.previous['monotonic_s']<self.contract['sample_period_s']:
                return
            self.recorder.append(sample)
        except Exception:
            self.failed=True
            if self.recorder:self.recorder.close('error')
            raise  # enclosing simulator may catch; no successful evidence trailer

    def close(self, reason='simulation_closed'):
        self.finished=True
        if self.recorder:self.recorder.close(reason)
