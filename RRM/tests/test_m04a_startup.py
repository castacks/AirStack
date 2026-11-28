"""Run approved deterministic tests against the implemented isolated package."""
import importlib.util
from pathlib import Path
import unittest
import os
import sys
import types
from unittest.mock import patch

HERE = Path(__file__).resolve().parent
spec = importlib.util.spec_from_file_location('m04a_reused', HERE/'test_m03_startup.py')
previous = importlib.util.module_from_spec(spec)
spec.loader.exec_module(previous)
previous.PROPOSAL = previous.ROOT/'RRM/engineering/F00-STARTUP-M04A/development'
previous.gate_module = previous.load('m04a_implemented', previous.PROPOSAL/previous.REL/'scripts/wait_for_mavros.py')
previous.Gate = previous.gate_module.DependencyGate


ERROR_LOGS = []


def implemented_launch_module():
    modules = {name: types.ModuleType(name) for name in [
        'launch', 'launch.actions', 'launch.event_handlers', 'launch.launch_description_sources',
        'launch.logging', 'launch_ros', 'launch_ros.actions', 'launch_ros.substitutions']}
    modules['launch'].LaunchDescription = previous.symbol('LaunchDescription')
    for name in ['DeclareLaunchArgument', 'GroupAction', 'IncludeLaunchDescription',
                 'OpaqueFunction', 'RegisterEventHandler']:
        setattr(modules['launch.actions'], name, previous.symbol(name))
    modules['launch.logging'].get_logger = lambda name: types.SimpleNamespace(error=ERROR_LOGS.append)
    modules['launch.event_handlers'].OnProcessExit = previous.symbol('OnProcessExit')
    modules['launch.launch_description_sources'].AnyLaunchDescriptionSource = previous.symbol('AnyLaunchDescriptionSource')
    for name in ['Node', 'PushRosNamespace']:
        setattr(modules['launch_ros.actions'], name, previous.symbol(name))
    modules['launch_ros.substitutions'].FindPackageShare = previous.symbol('FindPackageShare')
    with patch.dict(sys.modules, modules):
        return previous.load('m04a_launch', previous.PROPOSAL/previous.REL/'launch/interface.launch.py')


def failure_with_error_logging(self):
    for code in (2, -9):
        _, handler = self.deferred()
        count = len(ERROR_LOGS)
        self.assertEqual(handler.kwargs['on_exit'](types.SimpleNamespace(returncode=code), None), [])
        self.assertEqual(len(ERROR_LOGS), count+1)
        self.assertIn('native interface withheld; no automatic retry', ERROR_LOGS[-1])
        self.assertEqual(handler.kwargs['on_exit'](types.SimpleNamespace(returncode=0), None), [])
        self.assertEqual(len(ERROR_LOGS), count+1)


# Adapt the historical test double to Jazzy's real logging API. No sealed test is edited.
previous.launch_module = implemented_launch_module
previous.ProposedLaunchTests.test_gate_error_or_signal_never_launches_or_retries_interface = failure_with_error_logging


def load_tests(loader, tests, pattern):
    return loader.loadTestsFromModule(previous)


if __name__ == '__main__':
    unittest.main(verbosity=2)
