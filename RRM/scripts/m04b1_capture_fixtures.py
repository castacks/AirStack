"""Isolated real DDS/launch/capture fixture; native/transaction evidence synthetic."""
import importlib.util
import json
import os
import signal
from pathlib import Path
import subprocess
import sys
import threading
import time

os.environ['ROS_DOMAIN_ID']='230' if len(sys.argv)>1 and sys.argv[1]=='long_startup' else '231'
os.environ['OPENBLAS_NUM_THREADS']='1'
os.environ['OMP_NUM_THREADS']='1'
ENG=Path('/rrm/engineering/F00-STARTUP-M04B-1');OUT=Path('/rrm/evidence/F00-STARTUP-M04B-1')
sys.path.insert(0,str(ENG))
from launch_observed import install_observers
import rclpy
from rclpy.qos import qos_profile_sensor_data
from mavros_msgs.msg import State,ExtendedState
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool,String
from rosgraph_msgs.msg import Clock
from rcl_interfaces.srv import GetParameters,SetParameters
from std_srvs.srv import Trigger
from launch import LaunchService,LaunchDescription,LaunchContext
from launch.actions import ExecuteProcess,RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
FIXTURE_DOMAIN=int(os.environ['ROS_DOMAIN_ID']);assert FIXTURE_DOMAIN in (230,231)


def case(name):
    out=OUT/('capture-'+name);out.mkdir()
    config=dict(output=str(out),domain=FIXTURE_DOMAIN,duration_s=205.0 if name=='long_startup' else 4.0,fixture_label='synthetic guarded readiness/transaction; no native binary')
    if name=='output_cap':config['limit_bytes']=300
    if name=='runtime_cap':config['limit_bytes']=24000
    (out/'config.json').write_text(json.dumps(config))
    source='import runpy,sys; sys.path.insert(0,'+repr(str(ENG))+'); sys.argv=["record_ros.py",'+repr(str(out/'config.json'))+']; runpy.run_path('+repr(str(ENG/'record_ros.py'))+',run_name="__main__")'
    request=dict(source=source,deadline_s=210)
    (out/'request.json').write_text(json.dumps(request))
    collector=subprocess.Popen([sys.executable,'-B',str(ENG/'owned_client_210.py')],stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=subprocess.PIPE,text=True)
    collector.stdin.write(json.dumps(request));collector.stdin.close();collector.stdin=None
    cutoff=time.monotonic()+5
    while not (out/'recorder-ready.json').exists() and collector.poll() is None and time.monotonic()<cutoff:time.sleep(.02)
    if name=='output_cap':
        stdout,stderr=collector.communicate(timeout=3)
        (out/'supervisor.stdout.json').write_text(stdout);(out/'supervisor.stderr.txt').write_text(stderr)
        report=json.loads(stdout)
        assert not (out/'recorder-ready.json').exists() and report['child_returncode']==21 and report['cleanup_status']=='PASS'
        result=dict(case=name,qualification='PASS',pre_ready_capture_failure=True,no_graph_launched=True,child_reaped=report['child_reaped'])
        (out/'RESULT.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True);return
    assert (out/'recorder-ready.json').exists(),collector.communicate(timeout=2)
    rclpy.init();node=rclpy.create_node('startup_fixture_'+name,start_parameter_services=False,enable_rosout=False)
    prefix='/robot_1/interface/'
    pubs={key:node.create_publisher(kind,topic,qos_profile_sensor_data) for key,kind,topic in [
        ('state',State,prefix+'mavros/state'),('ground',ExtendedState,prefix+'mavros/extended_state'),
        ('ready',Bool,prefix+'actuation_ready'),('status',String,prefix+'actuation_status'),
        ('odom',Odometry,'/robot_1/odometry_conversion/odometry'),('clock',Clock,'/clock')]}
    services=[];calls=[];stop=threading.Event();errors=[]
    def serve(req,res):calls.append('service request');return res
    def provider():
        services.append(node.create_service(GetParameters,prefix+'mavros/setpoint_raw/get_parameters',serve))
        kind=Trigger if name=='wrong_service' else SetParameters
        services.append(node.create_service(kind,prefix+'mavros/setpoint_raw/set_parameters',serve))
    if name not in ('delayed','long_startup'):provider()
    native_marker=out/'native-symbolic.txt';t0=time.monotonic()
    def publish():
        try:
            while not stop.is_set():
                rclpy.spin_once(node,timeout_sec=.025)
                age=time.monotonic()-t0
                if name in ('delayed','long_startup') and age>(170 if name=='long_startup' else .8) and not services:provider()
                if name!='missing_state':
                    m=State();m.connected=True;m.armed=name=='unsafe';m.header.stamp.sec=42;pubs['state'].publish(m)
                m=ExtendedState();m.landed_state=1;pubs['ground'].publish(m)
                ready=native_marker.exists()
                m=Bool();m.data=ready;pubs['ready'].publish(m)
                m=String();m.data='READY' if ready else 'WAITING_FOR_SAFE_STARTUP';pubs['status'].publish(m)
                m=Clock();m.clock.sec=42;pubs['clock'].publish(m)
                m=Odometry();m.header.stamp.sec=42;m.header.frame_id='map';m.child_frame_id='base_link';pubs['odom'].publish(m)
        except Exception as error:errors.append(repr(error))
    thread=threading.Thread(target=publish);thread.start()
    if name=='interrupted':threading.Timer(.8,lambda:os.kill(collector.pid,signal.SIGINT)).start()
    spec=importlib.util.spec_from_file_location('candidate','/rrm/engineering/F00-STARTUP-M04A/development/robot/ros_ws/src/interface/interface_bringup/launch/interface.launch.py')
    candidate=importlib.util.module_from_spec(spec);spec.loader.exec_module(candidate)
    def factory(**kw):
        if kw['package']=='robot_interface' and kw['executable']=='robot_interface_node':
            return ExecuteProcess(cmd=[sys.executable,'-c','from pathlib import Path;import sys;Path(sys.argv[1]).write_text("synthetic native start");print("SYNTHETIC PX4 actuation startup: VERIFIED")',str(native_marker)],output='screen')
        return Node(**kw)
    candidate.Node=factory
    context=LaunchContext();context.launch_configurations.update(interface_defer_until_mavros_ready='true',interface_startup_dependency_timeout_s='180.0' if name=='long_startup' else '2.0')
    actions=candidate.launch_setup(context)
    gate=next(a for a in actions if isinstance(a,Node) and a.node_package=='interface_bringup')
    handler=next(a for a in actions if isinstance(a,RegisterEventHandler))
    writer,observers=install_observers(out)
    launch=LaunchService();launch.include_launch_description(LaunchDescription(observers+[handler,gate]))
    try:launch_code=launch.run()
    finally:
        # Keep fixture telemetry until recorder completes, retaining entire fixture window.
        try:stdout,stderr=collector.communicate(timeout=215 if name=='long_startup' else 7)
        finally:
            stop.set();thread.join(timeout=2);node.destroy_node();rclpy.shutdown();writer.close()
    (out/'supervisor.stdout.json').write_text(stdout);(out/'supervisor.stderr.txt').write_text(stderr)
    report=json.loads(stdout)
    rows=[json.loads(x) for x in (out/'telemetry.jsonl').read_text().splitlines()]
    events=[json.loads(x) for x in (out/'launch-events.jsonl').read_text().splitlines()]
    assert not errors and not thread.is_alive() and not calls
    assert report['cleanup_status']=='PASS' and report['child_reaped'] and report['owned_group_absent']
    if name=='runtime_cap':assert report['child_returncode']==21
    elif name=='unsafe':assert report['child_returncode']==10
    elif name=='interrupted':assert report['stop_reason']=='PARENT_STOP_REQUEST' and report['child_returncode']!=0
    else:
        assert report['child_returncode']==0
        assert rows[-1]['kind']=='capture_end'
        messages=[r for r in rows if r['kind']=='message']
        assert messages and any(r['data']['topic']=='/clock' for r in messages)
        assert all('middleware_source_ns' in r['data'] for r in messages)
        assert any(r['data']['message'].get('header',{}).get('stamp',{}).get('sec')==42 for r in messages)
        counts=rows[-1]['data']['callback_counts']
        assert sum(counts.values())==len(messages)
    assert [r['sequence'] for r in rows]==list(range(len(rows)))
    assert any(r['kind']=='process_start' for r in events) and any(r['kind']=='process_exit' for r in events)
    assert any(r['kind']=='process_io' for r in events)
    expect=name in ('normal','delayed','runtime_cap','long_startup','interrupted')
    assert native_marker.exists()==expect
    result=dict(case=name,qualification='PASS',launch_exit=launch_code,supervisor_exit=collector.returncode,
        observer_child_exit=report['child_returncode'],records=len(rows),launch_events=len(events),native_synthetic=expect,
        service_requests=len(calls),all_received_callbacks_retained=name not in ('unsafe','output_cap','runtime_cap','interrupted'),
        direct_native_transaction_observed=False)
    (out/'RESULT.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result),flush=True)


if __name__=='__main__':
    if len(sys.argv)>1:case(sys.argv[1])
    else:
        results=[]
        for name in ['normal','delayed','missing_state','unsafe','wrong_service','output_cap']:
            start=time.time_ns()
            p=subprocess.run([sys.executable,'-B',__file__,name],capture_output=True,timeout=15)
            (OUT/('capture-'+name+'.log')).write_bytes(p.stdout+p.stderr)
            results.append(dict(case=name,started_wall_ns=start,finished_wall_ns=time.time_ns(),exit_code=p.returncode))
            if p.returncode:
                print(p.stdout.decode()+p.stderr.decode(),flush=True);break
        (OUT/'CAPTURE_RESULTS.json').write_text(json.dumps(results,indent=2)+'\n')
        assert len(results)==6 and all(r['exit_code']==0 for r in results),results
