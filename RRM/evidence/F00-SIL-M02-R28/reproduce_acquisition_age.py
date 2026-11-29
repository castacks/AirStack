"""Offline preactivation counterexample; never imports ROS/Isaac or changes SUT."""
import importlib.util,json,tempfile,hashlib
from pathlib import Path
from unittest.mock import patch
root=Path(__file__).resolve().parents[3]
p=root/'RRM/engineering/F00-SIL-M02-R27/development/truth_recorder.py'
s=importlib.util.spec_from_file_location('r27',p);m=importlib.util.module_from_spec(s);s.loader.exec_module(m)
s=importlib.util.spec_from_file_location('fixtures',p.with_name('test_truth_recorder.py'));f=importlib.util.module_from_spec(s);s.loader.exec_module(f)
c=f.contract();clock=[101.0];durations=[]
def delayed_getter(*args):
 # Getter consumes200ms after current/step timestamp was captured: above max_age100ms.
 clock[0]+=.2;durations.append(.2)
 return {k:f.sample()[k] for k in ('position','quaternion','linear_velocity','angular_velocity')}
with tempfile.TemporaryDirectory() as tmp:
 d=Path(tmp);(d/'contract.json').write_bytes(m.encode(c));(d/'capture.json').write_bytes(m.encode(dict(run_id=c['run_id'],capture_id=c['capture_id'],enabled=True)))
 a=m.QualifiedTruthCapture(d)
 with patch.object(m,'read_physx',side_effect=delayed_getter),patch.object(m.time,'monotonic',side_effect=lambda:clock[0]),patch.object(m.time,'time',side_effect=lambda:1000+clock[0]):
  for i in range(33):
   clock[0]=101+i*.25
   a.sample(1+i*.25,{'/World/base_link':object()})
 result=m.verify(d/'fixture.jsonl',c)
 print(json.dumps(dict(test='DETERMINISTIC_OFFLINE_COUNTEREXAMPLE',r27_source_sha256=hashlib.sha256(p.read_bytes()).hexdigest(),configured_max_age_s=c['max_age_s'],getter_elapsed_s=.2,integrity_result=result,automatic_complete=a.finished,finding='Complete integrity-PASS journal despite each getter taking longer than configured age budget; sim_now and sim_time identical by construction. Does not establish an actual simulator fault.'),indent=2))
 assert result['integrity']=='PASS' and a.finished and max(durations)>c['max_age_s']
