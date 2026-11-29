"""No-signal deterministic tests; execute the candidate's actual rollback block."""
import ast,contextlib,copy,json,types,unittest
from pathlib import Path
from recovery import Recovery,View

def live(pid=1,ticks='original',verified=True):
    return View(pid,ticks,True,True,verified)
def dead(pid=1,ticks='original'):
    return View(pid,ticks,False,True,True)

class CoordinatorTests(unittest.TestCase):
    def setUp(self):
        self.r=Recovery();self.actions=[]
        self.views={'server':live(),'native':dead(2)}
        def start(role):
            self.actions.append(role);v=live(10+len(self.actions),'restored'+role)
            self.views[role]=v;return v
        self.start=start
    def step(self,safe=True):
        return self.r.step(self.views.__getitem__,self.start,lambda view:safe)
    def test_r38_pending_original_blocks_native_and_completion(self):
        self.r.requested_stop('server');self.r.requested_stop('native');self.r.fail_capture()
        self.assertEqual(self.step().state,'SHUTDOWN_PENDING_NOT_RESTORED')
        self.assertEqual(self.actions,[]);self.assertFalse(self.r.complete)
        self.assertFalse(self.r.capture_allowed(True))
    def test_halted_session_cannot_resume_after_late_exit(self):
        self.r.requested_stop('server');self.step();self.views['server']=dead()
        self.assertEqual(self.step().state,'SHUTDOWN_PENDING_NOT_RESTORED');self.assertEqual(self.actions,[])
    def test_zombie_is_exited_without_waiting_for_reaper(self):
        self.views['server']=View(1,'original',True,True,True,'Z')
        self.assertEqual(self.step().state,'ORIGINAL_STARTED_VERIFY_OBSERVATION')
        self.assertEqual(self.actions,['server'])
    def test_server_then_observed_safe_then_native(self):
        self.views['server']=dead();self.step()
        self.assertEqual(self.actions,['server'])
        self.assertEqual(self.step(False).state,'AWAIT_FRESH_SAFE_ORIGINAL_SERVER')
        self.assertEqual(self.actions,['server'])
        self.step();self.assertEqual(self.actions,['server','native'])
        self.assertTrue(self.step().complete)
    def test_never_retries_failed_launch(self):
        self.views['server']=dead()
        def fail(role):self.actions.append(role);raise RuntimeError('exec failed')
        a=self.r.step(self.views.__getitem__,fail,lambda view:True)
        self.assertEqual(a.state,'ORIGINAL_RESTORE_LAUNCH_FAILED_NO_RETRY')
        self.step();self.assertEqual(self.actions,['server'])
    def test_dead_restored_process_is_not_started_again(self):
        self.views['server']=dead();self.step();self.views['server']=dead(11,'restoredserver')
        self.assertEqual(self.step().state,'ORIGINAL_RESTORE_EXITED_NO_RETRY')
        self.assertEqual(self.actions,['server'])
    def test_pid_reuse_rejects_restore(self):
        self.views['server']=dead();self.step();self.views['server']=live(11,'reused')
        self.assertEqual(self.step().state,'RESTORED_IDENTITY_CHANGED')
        self.assertEqual(self.actions,['server'])
    def test_unverified_identity_cannot_start_anything(self):
        self.views['server']=View(1,'unknown',True,False,False)
        self.assertEqual(self.step().state,'PROCESS_IDENTITY_UNVERIFIED')
        self.assertEqual(self.actions,[])
    def test_unverified_original_binary_blocks_native(self):
        self.views['server']=live(verified=False)
        self.assertEqual(self.step().state,'ORIGINAL_COMPONENT_UNVERIFIED')
        self.assertEqual(self.actions,[])
    def test_observation_error_is_not_process_death(self):
        def bad(role):raise PermissionError()
        a=self.r.step(bad,self.start,lambda view:True)
        self.assertEqual(a.state,'PROCESS_OBSERVATION_FAILED');self.assertEqual(self.actions,[])
    def test_safety_exception_blocks_native(self):
        def bad(view):raise ValueError('unknown source')
        a=self.r.step(self.views.__getitem__,self.start,bad)
        self.assertEqual(a.state,'SERVER_SAFETY_OBSERVATION_FAILED');self.assertEqual(self.actions,[])
    def test_critical_stop_remains_latched_after_successful_rollback(self):
        self.r.fail_capture();self.step();self.step()
        self.assertTrue(self.r.complete);self.assertFalse(self.r.capture_allowed(True))
    def test_both_originals_running_never_restart_for_readiness(self):
        self.views['native']=live(2);self.assertTrue(self.step().complete)
        self.assertTrue(self.step().complete);self.assertEqual(self.actions,[])

# Execute precisely the changed finally branch, with all process/time operations
# replaced by deterministic in-memory fixtures. The operational main is not run.
candidate=ast.parse(Path(__file__).with_name('controlled_session_candidate.py').read_text())
main_try=next(n for n in candidate.body if isinstance(n,ast.Try) and n.finalbody)
rollback_if=main_try.finalbody[0]
assert isinstance(rollback_if,ast.If)
rollback_code=compile(ast.fix_missing_locations(ast.Module(body=rollback_if.body,type_ignores=[])),'<candidate-actual-rollback>','exec')

class World:
    def __init__(self,server='pending',native='absent',safe=True):
        self.now=0.;self.safe=safe;self.actions=[];self.rows=[];self.children={}
        self.snapshots={'server':dict(pid=1,start_ticks='s1',argv=['server-original']),'native':dict(pid=2,start_ticks='s2',argv=['native-original'])}
        self.procs={}
        if server!='absent':self.procs[1]=dict(ticks='s1',state='Z' if server=='zombie' else 'S',role='server',valid=True)
        if native!='absent':self.procs[2]=dict(ticks='s2',state='S',role='native',valid=True)
        self.r=Recovery();self.r.requested_stop('native')
        if server in ('pending','absent','zombie'):self.r.requested_stop('server')
        self.r.fail_capture()
        self.required={f'/robot_1/{name}' for name in ('interface/mavros/state','interface/mavros/extended_state','behavior/drone_safety_monitor/state_estimate_timed_out','behavior/drone_safety_monitor/state_health_reason','behavior/drone_safety_monitor/pause_escalation_required','behavior/drone_safety_monitor/pause_intervention_status')}
        self.latest={}
    def identity(self,pid):
        p=self.procs[pid];return dict(pid=pid,start_ticks=p['ticks'],argv=[p['role']+'-original'])
    def launch(self,role,restored,anchor):
        assert restored
        self.actions.append(role);pid=10+len(self.actions)
        self.procs[pid]=dict(ticks='s'+str(pid),state='S',role=role,valid=True)
        child=types.SimpleNamespace(pid=pid);self.children[(role,True)]=child;return child
    def inspect(self,role,pid,restored):
        assert self.procs[pid]['valid'],'original verification failed'
    def sleep(self,seconds):
        self.now+=seconds
        if self.safe:
            self.latest.update({t:dict(receipt_monotonic_ns=int(self.now*1e9),critical=None) for t in self.required})
    def run(self):
        world=self
        class FakePath:
            def __init__(self,*args):self.parts=[str(x) for x in args]
            def __truediv__(self,x):return FakePath(*self.parts,x)
            def exists(self):return int(self.parts[1]) in world.procs
            def joinpath(self,x):return FakePath(*self.parts,x)
            def read_text(self):
                p=world.procs[int(self.parts[1])];stat=['0']*22;stat[2]=p['state'];stat[21]=p['ticks'];return ' '.join(stat)
        ns=dict(View=View,recovery=self.r,stop_candidate=lambda role:None,rec=lambda kind,**kw:self.rows.append(dict(kind=kind,**kw)),
                children=self.children,snapshots=self.snapshots,Path=FakePath,
                identity=self.identity,inspect_process=self.inspect,launch=self.launch,
                time=types.SimpleNamespace(monotonic=lambda:self.now,monotonic_ns=lambda:int(self.now*1e9),sleep=self.sleep),
                lock=contextlib.nullcontext(),latest=self.latest,required=self.required,rssmax={},cpu={})
        exec(rollback_code,ns)
        return self.rows

class CandidateIntegrationTests(unittest.TestCase):
    def test_actual_r38_pending_exit_never_launches_native(self):
        w=World();rows=w.run();self.assertEqual(w.actions,[])
        self.assertEqual(rows[0]['state'],'SHUTDOWN_PENDING_NOT_RESTORED')
        self.assertTrue(any(x['kind']=='RESTORATION_INCOMPLETE_STOP' for x in rows))
        self.assertFalse(any(x['kind']=='original_components_restored' for x in rows))
    def test_actual_success_server_before_native_and_marker_last(self):
        w=World(server='absent');rows=w.run()
        self.assertEqual(w.actions,['server','native'])
        self.assertEqual(rows[-1]['kind'],'original_components_restored')
        self.assertFalse(w.r.capture_allowed(True))
    def test_actual_server_zombie_does_not_require_reaping(self):
        w=World(server='zombie');rows=w.run();self.assertEqual(w.actions,['server','native'])
        self.assertEqual(rows[-1]['kind'],'original_components_restored')
    def test_actual_no_safe_observation_never_starts_native(self):
        w=World(server='absent',safe=False);rows=w.run()
        self.assertEqual(w.actions,['server']);self.assertLessEqual(w.now,8.011)
        self.assertEqual(rows[-1]['kind'],'RESTORATION_INCOMPLETE_STOP')
    def test_actual_reused_original_pid_blocks_all_starts(self):
        w=World();w.procs[1]['ticks']='reused';rows=w.run()
        self.assertEqual(rows[0]['state'],'PROCESS_IDENTITY_UNVERIFIED')
        self.assertEqual(w.actions,[]);self.assertEqual(rows[-1]['kind'],'RESTORATION_INCOMPLETE_STOP')
    def test_actual_native_stop_still_pending_cannot_be_restored(self):
        w=World(server='normal',native='pending');rows=w.run()
        self.assertEqual(w.actions,[]);self.assertEqual(rows[-1]['kind'],'RESTORATION_INCOMPLETE_STOP')
    def test_actual_original_verification_failure_blocks_all_starts(self):
        w=World(server='normal');w.procs[1]['valid']=False;rows=w.run()
        self.assertEqual(w.actions,[]);self.assertEqual(rows[-1]['kind'],'RESTORATION_INCOMPLETE_STOP')

if __name__=='__main__':
    unittest.main(verbosity=2)
