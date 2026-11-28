#!/usr/bin/env python3
"""Isolated Jazzy integration. Fake MAVROS only; native interface is a sentinel.

Run inside the owned network-none development container. No SUT imports or nodes.
Parent runs each case as a separate bounded process, retaining raw stdout/stderr.
"""
import datetime
import importlib.util
import json
import os
from pathlib import Path
import subprocess
import sys
import threading
import time

RRM = Path(__file__).resolve().parents[1]
OUT = RRM/'evidence/F00-STARTUP-M04A'
PKG = RRM/'engineering/F00-STARTUP-M04A/development/robot/ros_ws/src/interface/interface_bringup'
CASES = ['normal', 'delayed', 'missing_state', 'missing_ground', 'missing_service',
         'stale', 'armed', 'in_air', 'wrong_service_type', 'wrong_state_type', 'disconnected']


def run_case(case):
    assert os.environ['ROS_DOMAIN_ID'] == '230'
    import rclpy
    from rclpy.qos import qos_profile_sensor_data
    from mavros_msgs.msg import State, ExtendedState
    from std_msgs.msg import String
    from rcl_interfaces.srv import GetParameters, SetParameters
    from std_srvs.srv import Trigger
    from launch import LaunchService, LaunchDescription, LaunchContext
    from launch.actions import ExecuteProcess, RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch_ros.actions import Node

    started = time.monotonic()
    sentinel = OUT/(case+'.sentinel')
    sentinel.unlink(missing_ok=True)
    rclpy.init()
    fixture = rclpy.create_node('fixture_'+case, enable_rosout=False,
                               start_parameter_services=False)
    prefix = '/robot_1/interface/mavros/'
    state_type = String if case == 'wrong_state_type' else State
    state_pub = fixture.create_publisher(state_type, prefix+'state', qos_profile_sensor_data)
    ground_pub = fixture.create_publisher(ExtendedState, prefix+'extended_state', qos_profile_sensor_data)
    counters = dict(service_calls=0, state_sent=0, ground_sent=0)
    errors = []
    services = []
    stopped = threading.Event()

    def service_callback(request, response):
        counters['service_calls'] += 1
        return response

    def add_services():
        services.append(fixture.create_service(GetParameters, prefix+'setpoint_raw/get_parameters', service_callback))
        if case != 'missing_service':
            kind = Trigger if case == 'wrong_service_type' else SetParameters
            services.append(fixture.create_service(kind, prefix+'setpoint_raw/set_parameters', service_callback))

    def publish_loop():
        try:
            matched_at = None
            while not stopped.is_set():
                rclpy.spin_once(fixture, timeout_sec=0.02)
                # For wrong State type, ground discovery is enough to begin fixture publishing.
                if ground_pub.get_subscription_count() and matched_at is None:
                    matched_at = time.monotonic()
                    if case not in ('stale', 'delayed'):
                        add_services()
                if matched_at is None:
                    continue
                age = time.monotonic()-matched_at
                if case in ('stale', 'delayed') and age >= 1.0 and not services:
                    add_services()
                if case == 'delayed' and age < 1.0:
                    continue
                if case == 'stale' and age > 0.25:
                    continue
                if case != 'missing_state':
                    message = state_type()
                    if state_type is State:
                        message.connected = case != 'disconnected'
                        message.armed = case == 'armed'
                    else:
                        message.data = 'incorrect DDS topic type fixture'
                    state_pub.publish(message)
                    counters['state_sent'] += 1
                if case != 'missing_ground':
                    message = ExtendedState()
                    message.landed_state = 2 if case == 'in_air' else 1
                    ground_pub.publish(message)
                    counters['ground_sent'] += 1
        except Exception as error:
            errors.append(repr(error))

    spec = importlib.util.spec_from_file_location('actual_m04a_launch', PKG/'launch/interface.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    native_actions = []

    def node_factory(**kwargs):
        if kwargs['package'] == 'robot_interface' and kwargs['executable'] == 'robot_interface_node':
            action = ExecuteProcess(cmd=[sys.executable, '-c',
                'from pathlib import Path; import sys; p=Path(sys.argv[1]); '
                'f=p.open("a"); f.write("native-symbolic-start\\n"); f.close()', str(sentinel)],
                output='screen')
            native_actions.append(action)
            return action
        return Node(**kwargs)

    module.Node = node_factory
    context = LaunchContext()
    # All budgets are fixture stimulus values, not an approved deployment budget.
    context.launch_configurations.update(interface_defer_until_mavros_ready='true',
                                         interface_startup_dependency_timeout_s='3.0')
    actions = module.launch_setup(context)
    gate = next(a for a in actions if isinstance(a, Node) and a.node_package == 'interface_bringup')
    handler = next(a for a in actions if isinstance(a, RegisterEventHandler))
    gate_exits = []

    def record_exit(event, launch_context):
        gate_exits.append(event.returncode)
        return []

    # Only the actual gate and actual approved event handler are admitted.
    # MAVROS, setpoint publisher, odometry conversion and native interface never run.
    launch = LaunchService()
    launch.include_launch_description(LaunchDescription([
        handler, RegisterEventHandler(OnProcessExit(target_action=gate, on_exit=record_exit)), gate]))
    thread = threading.Thread(target=publish_loop, name='fixture', daemon=True)
    thread.start()
    try:
        launch_code = launch.run()
    finally:
        stopped.set()
        thread.join(timeout=2.0)
        assert not thread.is_alive(), 'fixture thread cleanup failed'
        fixture.destroy_node()
        rclpy.shutdown()
    count = len(sentinel.read_text().splitlines()) if sentinel.exists() else 0
    expect_success = case in ('normal', 'delayed')
    record = dict(case=case, synthetic_budget_s=3.0, elapsed_s=time.monotonic()-started,
                  launch_exit=launch_code, gate_exits=gate_exits, sentinel_starts=count,
                  counters=counters, fixture_errors=errors, thread_joined=not thread.is_alive(),
                  native_process='symbolic ExecuteProcess only')
    print(json.dumps(record), flush=True)
    assert errors == [], errors
    assert gate_exits == ([0] if expect_success else [2]), record
    assert count == (1 if expect_success else 0), record
    assert counters['service_calls'] == 0, record
    assert launch_code == 0, record
    return record


def parent():
    records = []
    for case in CASES:
        start = datetime.datetime.now(datetime.timezone.utc).isoformat()
        command = [sys.executable, '-B', str(Path(__file__).resolve()), case]
        try:
            result = subprocess.run(command, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                    timeout=15, check=False)
            output, code = result.stdout, result.returncode
        except subprocess.TimeoutExpired as error:
            output, code = error.stdout or b'', 124
        (OUT/('fixture-'+case+'.log')).write_bytes(output)
        metadata = dict(case=case, command=command, started_utc=start,
                        finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),
                        timeout_s=15, exit_code=code, output_bytes=len(output))
        (OUT/('fixture-'+case+'.json')).write_text(json.dumps(metadata, indent=2)+'\n')
        records.append(metadata)
        print(json.dumps(metadata), flush=True)
        if code:
            print(output.decode(errors='replace'), flush=True)
            break
    (OUT/'ROS_FIXTURE_SUMMARY.json').write_text(json.dumps(records, indent=2)+'\n')
    return 0 if len(records) == len(CASES) and all(r['exit_code'] == 0 for r in records) else 1


if __name__ == '__main__':
    if len(sys.argv) == 2:
        run_case(sys.argv[1])
    else:
        raise SystemExit(parent())
