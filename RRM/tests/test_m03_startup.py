"""Deterministic M03 candidate/patch tests. No ROS/container/runtime execution."""
import ast
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import types
import unittest
from unittest.mock import patch
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
ENG = ROOT/'RRM/engineering/F00-STARTUP-M03'
REL = Path('robot/ros_ws/src/interface/interface_bringup')
PROPOSAL = ENG/'proposal'
SECOND = 1_000_000_000


def load(name, path):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


gate_module = load('m03_candidate', PROPOSAL/REL/'scripts/wait_for_mavros.py')
Gate = gate_module.DependencyGate
Guard = load('m03_guard_reference', ROOT/'RRM/engineering/M00-H/guard_reference.py').GuardReference


def safe(gate, now):
    gate.state(now, True, False)
    gate.ground(now, 1)


class DependencyTests(unittest.TestCase):
    def test_exact_get_and_set_types_both_required(self):
        required = {'/robot_1/interface/mavros/setpoint_raw/get_parameters': ['rcl_interfaces/srv/GetParameters'],
                    '/robot_1/interface/mavros/setpoint_raw/set_parameters': ['rcl_interfaces/srv/SetParameters']}
        self.assertTrue(gate_module.services_ready(required, dict(required)))
        for missing in required:
            self.assertFalse(gate_module.services_ready(required, {k:v for k,v in required.items() if k!=missing}))
        wrong = dict(required); wrong[next(iter(wrong))] = ['wrong/srv/Type']
        with self.assertRaises(ValueError): gate_module.services_ready(required, wrong)

    def test_normal_before_explicit_wait_deadline(self):
        gate = Gate(0, 60*SECOND)
        safe(gate, SECOND)
        self.assertEqual(gate.check(SECOND+1, True), 'DEPENDENCIES_READY')

    def test_late_after_dependency_budget_terminal(self):
        gate = Gate(0, 60*SECOND)
        self.assertEqual(gate.check(60*SECOND, False), 'DEPENDENCY_DEADLINE')
        safe(gate, 61*SECOND)
        self.assertEqual(gate.check(61*SECOND, True), 'DEPENDENCY_DEADLINE')

    def test_exact_boundary_does_not_start_interface(self):
        gate = Gate(0, SECOND)
        safe(gate, SECOND)
        self.assertEqual(gate.check(SECOND, True), 'DEPENDENCY_DEADLINE')

    def test_missing_each_dependency_never_grants(self):
        for missing in ['state', 'ground', 'service']:
            with self.subTest(missing=missing):
                gate = Gate(0, 2*SECOND)
                if missing != 'state': gate.state(SECOND, True, False)
                if missing != 'ground': gate.ground(SECOND, 1)
                self.assertIsNone(gate.check(SECOND, missing != 'service'))
                self.assertEqual(gate.check(2*SECOND, True), 'DEPENDENCY_DEADLINE')

    def test_repeated_events_do_not_extend_total_wait(self):
        gate = Gate(0, 5*SECOND)
        for now in range(1, 5):
            safe(gate, now*SECOND)
            self.assertIsNone(gate.check(now*SECOND, False))
        self.assertEqual(gate.check(5*SECOND, True), 'DEPENDENCY_DEADLINE')

    def test_out_of_order_receipt_fails_and_stays_terminal(self):
        gate = Gate(0, 5*SECOND)
        gate.state(SECOND, True, False)
        gate.ground(SECOND-1, 1)
        self.assertEqual(gate.check(SECOND+1, True), 'CLOCK_ORDER_ERROR')

    def test_duplicate_equal_time_events_cannot_skip_missing_service(self):
        gate = Gate(0, 5*SECOND)
        for _ in range(3): safe(gate, SECOND)
        self.assertIsNone(gate.check(SECOND, False))
        self.assertEqual(gate.check(SECOND, True), 'DEPENDENCIES_READY')

    def test_armed_history_cannot_be_cleared_by_later_safe_state(self):
        gate = Gate(0, 5*SECOND)
        gate.state(1, True, True)
        safe(gate, SECOND)
        self.assertEqual(gate.check(SECOND, True), 'UNSAFE_EVIDENCE')

    def test_air_takeoff_landing_evidence_blocks_gate(self):
        for landed in [2, 3, 4]:
            gate = Gate(0, 5*SECOND)
            gate.ground(1, landed)
            safe(gate, SECOND)
            self.assertEqual(gate.check(SECOND, True), 'UNSAFE_EVIDENCE')

    def test_unknown_ground_and_disconnected_are_not_ready(self):
        gate = Gate(0, 5*SECOND)
        gate.state(1, False, False); gate.ground(1, 0)
        self.assertIsNone(gate.check(2, True))

    def test_stale_receipts_require_both_inputs_refreshed(self):
        gate = Gate(0, 5*SECOND)
        safe(gate, SECOND)
        self.assertIsNone(gate.check(2*SECOND, True))
        gate.state(2*SECOND, True, False)
        self.assertIsNone(gate.check(2*SECOND, True))
        gate.ground(2*SECOND, 1)
        self.assertEqual(gate.check(2*SECOND, True), 'DEPENDENCIES_READY')

    def test_invalid_fields_and_budget_fail_closed(self):
        for budget in [0, -1, True, float('nan')]:
            with self.assertRaises(ValueError): Gate(0, budget)
        for connected, armed in [(1, False), (True, 0)]:
            gate = Gate(0, SECOND); gate.state(1, connected, armed)
            self.assertEqual(gate.check(2, True), 'INVALID_STATE')
        gate = Gate(0, SECOND); gate.ground(1, True)
        self.assertEqual(gate.check(2, True), 'INVALID_GROUND_STATE')


class GuardAndSequencingTests(unittest.TestCase):
    def test_delayed_dependency_counterfactual_preserves_guard_timeout(self):
        original = Guard(origin_ns=0)
        self.assertEqual(original.tick(10*SECOND), 'STARTUP_DEADLINE')
        original.state(29*SECOND, True); original.extended_state(29*SECOND, True)
        self.assertEqual(original.tick(29*SECOND, service_available=True,
                                      set_ok=True, typed_double_readback=True), 'STARTUP_DEADLINE')
        gate = Gate(0, 60*SECOND); safe(gate, 29*SECOND)
        self.assertEqual(gate.check(29*SECOND, True), 'DEPENDENCIES_READY')
        new_instance = Guard(origin_ns=29*SECOND)
        new_instance.state(29*SECOND+1, True); new_instance.extended_state(29*SECOND+1, True)
        self.assertEqual(new_instance.timeout, original.timeout)
        self.assertEqual(new_instance.tick(29*SECOND+2, service_available=True,
                                          set_ok=True, typed_double_readback=True), 'READY')
        self.assertFalse(original.initialized)  # Old failed guard was never reset.

    def test_gate_success_is_not_native_ready_and_cannot_bypass_unsafe(self):
        gate = Gate(0, 60*SECOND); safe(gate, SECOND)
        self.assertEqual(gate.check(SECOND, True), 'DEPENDENCIES_READY')
        native = Guard(origin_ns=SECOND)
        self.assertFalse(native.ready(SECOND))
        native.state(SECOND+1, True, armed=True); native.extended_state(SECOND+1, True)
        self.assertEqual(native.tick(SECOND+2, service_available=True,
                                    set_ok=True, typed_double_readback=True), 'UNSAFE_BEFORE_INITIALIZATION')

    def test_post_handoff_dependency_loss_still_deadlines_native(self):
        native = Guard(origin_ns=SECOND)
        native.state(SECOND+1, False); native.extended_state(SECOND+1, True)
        self.assertEqual(native.tick(11*SECOND), 'STARTUP_DEADLINE')
        native.recovery_observed('approved')
        self.assertEqual(native.reason, 'STARTUP_DEADLINE')


def symbol(name):
    return lambda *args, **kwargs: types.SimpleNamespace(kind=name, args=args, kwargs=kwargs)


def launch_module():
    modules = {name: types.ModuleType(name) for name in [
        'launch', 'launch.actions', 'launch.event_handlers', 'launch.launch_description_sources',
        'launch_ros', 'launch_ros.actions', 'launch_ros.substitutions']}
    modules['launch'].LaunchDescription = symbol('LaunchDescription')
    for name in ['DeclareLaunchArgument','GroupAction','IncludeLaunchDescription','OpaqueFunction',
                 'RegisterEventHandler','LogError']:
        setattr(modules['launch.actions'], name, symbol(name))
    modules['launch.event_handlers'].OnProcessExit = symbol('OnProcessExit')
    modules['launch.launch_description_sources'].AnyLaunchDescriptionSource = symbol('AnyLaunchDescriptionSource')
    for name in ['Node','PushRosNamespace']:
        setattr(modules['launch_ros.actions'], name, symbol(name))
    modules['launch_ros.substitutions'].FindPackageShare = symbol('FindPackageShare')
    with patch.dict(sys.modules, modules):
        return load('m03_launch_candidate', PROPOSAL/REL/'launch/interface.launch.py')


class ProposedLaunchTests(unittest.TestCase):
    def run_launch(self, **config):
        with patch.dict(os.environ, {'SIM_TYPE':'isaac','ROBOT_NAME':'robot_1','ROS_DOMAIN_ID':'1'}):
            return launch_module().launch_setup(types.SimpleNamespace(launch_configurations=config))

    def deferred(self):
        actions = self.run_launch(interface_defer_until_mavros_ready='true',
                                  interface_startup_dependency_timeout_s='60')
        handler = next(x.args[0] for x in actions if x.kind == 'RegisterEventHandler')
        return actions, handler

    def test_default_legacy_launch_not_changed(self):
        actions = self.run_launch()
        self.assertEqual(sum(x.kind=='Node' and x.kwargs['package']=='robot_interface' for x in actions), 2)
        self.assertFalse(any(x.kind=='RegisterEventHandler' for x in actions))

    def test_opt_in_withholds_interface_until_gate_exit_success(self):
        actions, handler = self.deferred()
        self.assertFalse(any(x.kind=='Node' and x.kwargs.get('executable')=='robot_interface_node' for x in actions))
        gate = handler.kwargs['target_action']
        self.assertEqual(gate.kwargs['executable'], 'wait_for_mavros.py')
        self.assertEqual(gate.kwargs['namespace'], '/robot_1/interface')
        self.assertLess(next(i for i,x in enumerate(actions) if x.kind=='RegisterEventHandler'), actions.index(gate))
        node = handler.kwargs['on_exit'](types.SimpleNamespace(returncode=0), None)[0]
        self.assertEqual(node.kwargs['executable'], 'robot_interface_node')
        self.assertEqual(node.kwargs['namespace'], '/robot_1/interface')
        self.assertNotIn('actuation_startup_timeout_s', node.kwargs['parameters'][0])
        self.assertEqual(handler.kwargs['on_exit'](types.SimpleNamespace(returncode=0), None), [])

    def test_gate_error_or_signal_never_launches_or_retries_interface(self):
        for code in [2, -9]:
            _, handler = self.deferred()
            result = handler.kwargs['on_exit'](types.SimpleNamespace(returncode=code), None)
            self.assertEqual([r.kind for r in result], ['LogError'])
            self.assertEqual(handler.kwargs['on_exit'](types.SimpleNamespace(returncode=0), None), [])

    def test_explicit_valid_budget_required_only_when_enabled(self):
        for value in ['', '0', '-1', 'nan', 'inf', 'bad']:
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.run_launch(interface_defer_until_mavros_ready='true',
                                interface_startup_dependency_timeout_s=value)
        self.run_launch(interface_startup_dependency_timeout_s='bad')  # Disabled legacy path.

    def test_simple_sim_and_invalid_boolean_cannot_enable_gate(self):
        with patch.dict(os.environ, {'SIM_TYPE':'simple','ROBOT_NAME':'robot_1'}):
            with self.assertRaises(ValueError):
                launch_module().launch_setup(types.SimpleNamespace(launch_configurations={
                    'interface_defer_until_mavros_ready':'true','interface_startup_dependency_timeout_s':'60'}))
        with self.assertRaises(ValueError): self.run_launch(interface_defer_until_mavros_ready='maybe')

    def test_gate_has_no_control_or_ROS_time_api_and_does_not_run_on_import(self):
        tree = ast.parse((PROPOSAL/REL/'scripts/wait_for_mavros.py').read_text())
        calls = {n.func.attr if isinstance(n.func,ast.Attribute) else n.func.id if isinstance(n.func,ast.Name) else ''
                 for n in ast.walk(tree) if isinstance(n,ast.Call)}
        self.assertFalse(calls.intersection({'create_publisher','create_client','create_service','publish',
                                           'send_goal_async','call_async','get_clock','sleep','system'}))
        self.assertIn('monotonic_ns', calls)
        self.assertIn('get_service_names_and_types', calls)

    def test_package_installs_gate_and_declares_its_dependencies(self):
        cmake = (PROPOSAL/REL/'CMakeLists.txt').read_text()
        self.assertIn('install(PROGRAMS scripts/wait_for_mavros.py DESTINATION lib/${PROJECT_NAME})', cmake)
        xml = ET.fromstring((PROPOSAL/REL/'package.xml').read_text())
        self.assertTrue({'rclpy','mavros_msgs'} <= {x.text for x in xml.findall('exec_depend')})

    def test_exact_patch_applies_only_to_isolated_RRM_copy(self):
        guard = ROOT/'robot/ros_ws/src/interface/mavros_interface/include/mavros_interface/px4_actuation_guard.hpp'
        before = hashlib.sha256(guard.read_bytes()).hexdigest()
        with tempfile.TemporaryDirectory(prefix='.patch-test-', dir=ROOT/'RRM/evidence/F00-STARTUP-M03') as tmp:
            target = Path(tmp)
            records = json.loads((ENG/'M03_PATCH_FILES.json').read_text())
            for r in records:
                source = ROOT/r['target']; dest = target/r['target']
                if source.is_file():
                    dest.parent.mkdir(parents=True, exist_ok=True); shutil.copy2(source, dest)
            cmd = ['git','apply','--directory='+str(target.relative_to(ROOT)),
                   str(ENG/'M03_PROPOSED_INTERFACE_STARTUP.patch')]
            result = subprocess.run(cmd, cwd=ROOT, capture_output=True, text=True)
            self.assertEqual(result.returncode, 0, result.stderr)
            for r in records:
                raw = (target/r['target']).read_bytes()
                self.assertEqual(hashlib.sha256(raw).hexdigest(), r['proposed_sha256'])
        self.assertEqual(hashlib.sha256(guard.read_bytes()).hexdigest(), before)


class TimelineTests(unittest.TestCase):
    def test_primary_intervals_recomputed_without_new_runtime(self):
        module = load('m03_timeline_test', ROOT/'RRM/scripts/m03_startup_timeline.py')
        _, summary = module.analyze()
        self.assertEqual(summary['E1_primary_recomputation']['heartbeat_after_deadline_s_exact_decimal'], '19.276162179')
        self.assertEqual(summary['E1_primary_recomputation']['px4_process_after_interface_s'], '21.62')
        self.assertEqual(summary['E2_docker_log_intervals_s']['application_complete_to_graph'], '61.717416094')

    def test_episode_and_clock_gaps_not_manufactured(self):
        module = load('m03_timeline_gap_test', ROOT/'RRM/scripts/m03_startup_timeline.py')
        rows, summary = module.analyze()
        e2 = [r for r in rows if r['episode']=='E2_2026-11-28']
        self.assertFalse(summary['E2_guard_transition_chronology_recovered'])
        self.assertTrue(any(r['event']=='guard_deadline_transition' and r['evidence_kind']=='MISSING'
                            and not r['timestamp_s'] for r in e2))
        self.assertTrue(any(r['clock_domain']=='ROS_SIM_HEADER' for r in e2))
        self.assertTrue(any(r['clock_domain']=='OBSERVER_RECEIPT_UTC' for r in e2))


if __name__ == '__main__':
    unittest.main()
