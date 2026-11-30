"""Offline only: no real Docker backend, ROS graph, SSH or process activation."""
import json
from pathlib import Path
import shlex
import subprocess
import sys
import tempfile
import unittest
from unittest.mock import patch

import terminate_target as target

ROOT = Path(__file__).resolve().parents[3]
R43 = ROOT / 'RRM/engineering/F00-SIL-M02-R43'
sys.path.insert(0, str(R43))
from offline_stage import stage
from initial_prefix import load_helper, make_plan, validate_binding, FILTER


def binding():
    return dict(pd_release=True, isolated_preflight=True, target=target.TARGET,
                workflow_uuid='a' * 32, daemon_id='fixture-new-private-daemon',
                namespaces={k: k + ':[fixture]' for k in ['pid', 'net', 'ipc', 'mnt']},
                containers=[dict(role=role, id=char * 64, init_pid=pid,
                                 init_start_ticks='1000', cgroup='/fixture/' + role)
                            for role, char, pid in [('robot', 'b', 123), ('isaac', 'c', 456)]])


class Clock:
    value = 0
    def now(self):
        return self.value
    def pause(self, seconds):
        self.value += max(1, int(seconds * 1e9))


class FixtureFilesystem:
    def __init__(self, b):
        self.b = b
        self.killed = False
        self.survivor = False
    def namespace(self, name):
        return self.b['namespaces'][name]
    def start(self, pid):
        return None if self.killed else '1000'
    def cgroup(self, pid):
        return next(c['cgroup'] for c in self.b['containers'] if c['init_pid'] == pid)
    def empty(self, path):
        return self.killed and not self.survivor


class FixtureBackend:
    def __init__(self, b, fs, clock):
        self.b, self.fs, self.clock = b, fs, clock
        self.kills = 0
        self.delay_kill = 0
        self.delay_inspect = 0
        self.wrong_owner = False
        self.wrong_pid = False
        self.error = None
        self.deadline = None
    def factory(self, deadline):
        self.deadline = deadline
        return self
    def daemon(self):
        return self.b['daemon_id']
    def inspect(self, ids):
        self.clock.value += self.delay_inspect
        return [dict(id=c['id'], running=not self.fs.killed,
                     pid=(0 if self.fs.killed else c['init_pid'] + int(self.wrong_pid)),
                     target=target.TARGET, workflow=('wrong' if self.wrong_owner else self.b['workflow_uuid']))
                for c in self.b['containers']]
    def kill(self, ids):
        self.kills += 1
        self.clock.value += self.delay_kill
        if self.error:
            raise self.error
        self.fs.killed = True


class Teardown(unittest.TestCase):
    def setUp(self):
        self.b = binding()
        self.clock = Clock()
        self.fs = FixtureFilesystem(self.b)
        self.backend = FixtureBackend(self.b, self.fs, self.clock)
    def run_stop(self):
        return target.terminate(self.b, self.backend.factory, self.fs,
                                self.clock.now, self.clock.pause)
    def test_success_uses_one_kill_and_never_claims_runtime_restoration(self):
        result = self.run_stop()
        self.assertEqual(result['outcome'], 'TARGET_COMPONENTS_ABSENT')
        self.assertEqual(self.backend.kills, 1)
        self.assertFalse(result['restored'])
        self.assertEqual(self.backend.deadline, 3_000_000_000)
    def test_protected_target_identities_reject_before_backend(self):
        for key, value in [('workflow_uuid', target.PROTECTED_WORKFLOW),
                           ('daemon_id', target.PROTECTED_DAEMON)]:
            with self.subTest(key=key), self.assertRaises(ValueError):
                b = binding(); b[key] = value; target.validate(b)
        for cid in target.PROTECTED_CONTAINERS:
            with self.subTest(container=cid), self.assertRaises(ValueError):
                b = binding(); b['containers'][0]['id'] = cid; target.validate(b)
        self.assertEqual(self.backend.kills, 0)
    def test_unreleased_and_unbound_targets_rejected(self):
        for key, value in [('pd_release', False), ('isolated_preflight', False),
                           ('workflow_uuid', None), ('target', 'other')]:
            with self.subTest(key=key), self.assertRaises((ValueError, TypeError)):
                b = binding(); b[key] = value; target.validate(b)
    def test_wrong_daemon_no_kill(self):
        self.backend.daemon = lambda: 'wrong'
        with self.assertRaisesRegex(ValueError, 'DAEMON_CHANGED'): self.run_stop()
        self.assertEqual(self.backend.kills, 0)
    def test_changed_workspace_namespace_no_backend(self):
        self.fs.namespace = lambda name: 'other'
        with self.assertRaisesRegex(ValueError, 'NAMESPACE'): self.run_stop()
        self.assertIsNone(self.backend.deadline)
    def test_wrong_container_owner_or_init_identity_no_kill(self):
        for attr in ['wrong_owner', 'wrong_pid']:
            setattr(self.backend, attr, True)
            with self.subTest(attr=attr), self.assertRaises(ValueError): self.run_stop()
            setattr(self.backend, attr, False)
        self.assertEqual(self.backend.kills, 0)
    def test_pid_reuse_or_changed_cgroup_before_dispatch_no_kill(self):
        old = self.fs.start
        self.fs.start = lambda pid: '1001'
        with self.assertRaisesRegex(ValueError, 'PROCESS_OR_CGROUP'): self.run_stop()
        self.fs.start = old; self.fs.cgroup = lambda pid: '/other'
        with self.assertRaisesRegex(ValueError, 'PROCESS_OR_CGROUP'): self.run_stop()
        self.assertEqual(self.backend.kills, 0)
    def test_no_graceful_stop_or_retry_on_rpc_timeout(self):
        self.backend.error = subprocess.TimeoutExpired('fixture', 3)
        with self.assertRaises(subprocess.TimeoutExpired): self.run_stop()
        self.assertEqual(self.backend.kills, 1)
    def test_delayed_rpc_cannot_pass_after_deadline(self):
        self.backend.delay_kill = 3_000_000_001
        with self.assertRaises(TimeoutError): self.run_stop()
        self.assertEqual(self.backend.kills, 1)
    def test_inspection_consumes_same_budget(self):
        self.backend.delay_inspect = 1_600_000_000
        with self.assertRaises(TimeoutError): self.run_stop()
        self.assertEqual(self.backend.kills, 1)
    def test_remaining_descendants_cannot_pass_docker_stopped_receipt(self):
        self.fs.survivor = True
        with self.assertRaises((TimeoutError, RuntimeError)): self.run_stop()
        self.assertEqual(self.backend.kills, 1)
    def test_cgroup_paths_full_ids_and_roles_are_bounded(self):
        for mutation in [lambda b: b['containers'][0].update(cgroup='/'),
                         lambda b: b['containers'][0].update(cgroup='/a/../b'),
                         lambda b: b['containers'][0].update(id='b' * 12),
                         lambda b: b['containers'][0].update(role='other')]:
            with self.assertRaises(ValueError):
                b = binding(); mutation(b); target.validate(b)
    def test_real_filesystem_checks_child_cgroups_and_comm_with_spaces(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d); proc = root/'proc'; cg = root/'cgroup'
            p = proc/'123'; p.mkdir(parents=True)
            (p/'stat').write_text('123 (fixture with spaces) S ' + ' '.join(['0'] * 18 + ['1000'] + ['0'] * 5))
            (p/'cgroup').write_text('0::/parent\n')
            child = cg/'parent/child'; child.mkdir(parents=True)
            (cg/'parent/cgroup.procs').write_text('')
            (child/'cgroup.procs').write_text('456\n')
            fs = target.Filesystem(proc, cg)
            self.assertEqual(fs.start(123), '1000')
            self.assertEqual(fs.cgroup(123), '/parent')
            self.assertFalse(fs.empty('/parent'))
            (child/'cgroup.procs').write_text('')
            self.assertTrue(fs.empty('/parent'))
            self.assertTrue(fs.empty('/already-removed'))
    def test_real_backend_uses_explicit_socket_and_exact_kill_only(self):
        with patch.object(target.subprocess, 'run', return_value=subprocess.CompletedProcess([], 0, b'', b'')) as call:
            backend = target.Backend(target.time.monotonic_ns() + target.STOP_NS)
            ids = [c['id'] for c in self.b['containers']]; backend.kill(ids)
            self.assertEqual(call.call_args.args[0], ['docker', '--host', target.SOCKET,
                              'container', 'kill', '--signal', 'KILL', *ids])
            self.assertLessEqual(call.call_args.kwargs['timeout'], 3)
            self.assertEqual(call.call_args.kwargs['env'], {'PATH': '/usr/bin:/bin'})
    def test_unreadable_cgroup_does_not_become_absence(self):
        with tempfile.TemporaryDirectory() as d:
            root = Path(d); (root/'target').mkdir()
            fs = target.Filesystem(cgroup_root=root)
            def unreadable(path, onerror):
                onerror(PermissionError('fixture unreadable subtree'))
                yield  # pragma: no cover
            with patch.object(target.os, 'walk', side_effect=unreadable):
                with self.assertRaises(PermissionError): fs.empty('/target')
    def test_cli_refuses_authority_and_exclusive_record_reuse(self):
        with tempfile.TemporaryDirectory() as d:
            b = Path(d)/'binding.json'; b.write_text(json.dumps(self.b))
            out = Path(d)/'result.jsonl'; args = ['tool', '--binding', str(b), '--output', str(out)]
            with patch('sys.argv', args), self.assertRaises(SystemExit), patch.object(target, 'terminate') as run:
                target.main()
            run.assert_not_called(); self.assertFalse(out.exists())
            out.write_text('INCOMPLETE')
            with patch('sys.argv', args + ['--authorized']), patch.object(target, 'terminate') as run:
                with self.assertRaises(FileExistsError): target.main()
                run.assert_not_called()


class StartupAndDelivery(unittest.TestCase):
    def test_frozen_livestream_ignores_autolaunch_but_overlay_never_starts_it(self):
        import yaml
        config = yaml.safe_load((Path(__file__).parent/'isolated.override.yaml').read_text())
        held = config['services']['isaac-sim-livestream']['command']
        source = (Path(__file__).parent/'frozen-livestream-command.txt').read_text()
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d); calls = folder/'calls'
            for name in ['tmux', 'sleep']:
                p = folder/name
                p.write_text('#!/bin/sh\nprintf "%s\\n" "$*" >> "$CALLS"\n')
                p.chmod(0o700)
            env = dict(PATH=d + ':/usr/bin:/bin', CALLS=str(calls), AUTOLAUNCH='false')
            subprocess.run(shlex.split(source), env=env, check=True, capture_output=True, timeout=2)
            self.assertIn('send-keys', calls.read_text())
            calls.unlink()
            subprocess.run(held, env=env, check=True, capture_output=True, timeout=2)
            self.assertEqual(calls.read_text(), 'infinity\n')
        self.assertEqual(held, ['bash', '-c', 'exec sleep infinity'])

    def test_new_config_is_exact_held_base_without_dataset_inputs(self):
        import yaml
        actual = yaml.safe_load((ROOT/'RRM/evidence/F00-SIL-M02-R42/actual-spec-public-projection.yaml').read_text())
        selected = yaml.safe_load((Path(__file__).parent/'held-workflow.yaml').read_text())
        self.assertEqual(selected['workflow']['name'], target.TARGET)
        a = actual['workflow']['groups'][0]['tasks'][0]
        b = selected['workflow']['groups'][0]['tasks'][0]
        self.assertEqual(a['image'], b['image']); self.assertEqual(a['command'], b['command'])
        self.assertEqual(a['args'], b['args']); self.assertEqual(a['credentials'], b['credentials'])
        self.assertEqual(actual['workflow']['resources'], selected['workflow']['resources'])
        self.assertEqual(b['environment']['OSMO_AIRSTACK_UP'], 'false')
        self.assertEqual(b['environment']['AUTOLAUNCH'], 'false')
        self.assertNotIn('inputs', b); self.assertNotIn('dataset', selected)
    def test_existing_stage_prefix_and_original_environment_reused(self):
        archive = ROOT/'RRM/evidence/F00-SIL-M02-R37/rrm-matched-r37-linux-x86_64.tar.gz'
        with tempfile.TemporaryDirectory() as d:
            prefix = Path(d)/'package'; self.assertEqual(stage(archive, prefix), 16)
            helper = load_helper(prefix)
            for role, executable in helper.ALLOWED.items():
                env = {'ROS_DOMAIN_ID': '1', 'UNCHANGED': 'fixture'}
                snap, plan = make_plan(helper, [executable], env, '/', prefix, 'R54fixture', 100, 101)
                self.assertIn('librrm_matched.so', plan['environment']['LD_PRELOAD'])
                self.assertEqual(plan['argv'], [executable])
                self.assertEqual(helper.plan(snap, prefix, 'R54fixture', 100, restored=True)['environment'], env)
            with self.assertRaisesRegex(ValueError, 'PREFIX_EXISTS'): stage(archive, prefix)
    def test_existing_adapter_refuses_hold_and_jazzy_filter_is_exact(self):
        from launch import LaunchContext
        from launch.descriptions import Executable
        with self.assertRaisesRegex(ValueError, 'UNRELEASED'): validate_binding({}, 'fixture')
        context = LaunchContext(); context.launch_configurations['launch-prefix'] = '/fixture/prefix'
        context.launch_configurations['launch-prefix-filter'] = FILTER
        for name, expected in [('mavros_node', True), ('robot_interface_node', True),
                               ('drone_safety_monitor', False), ('mavros_node_extra', False)]:
            exe = Executable(cmd=['/fixture/' + name]); exe.prepare(context, None)
            self.assertEqual(exe.final_cmd[0] == '/fixture/prefix', expected)


if __name__ == '__main__':
    unittest.main(verbosity=2)
