import copy
import hashlib
import json
from pathlib import Path
import re
import tarfile
import tempfile
import unittest
from unittest.mock import patch

from initial_prefix import (FILTER, PROTECTED_WORKFLOW, load_helper, make_plan, parameter_snapshot,
                            validate_binding)
from lifecycle_audit import PHASES, audit
from offline_stage import stage
from image_layers import apply_layer

ROOT = Path(__file__).resolve().parents[3]
R37 = ROOT / 'RRM/evidence/F00-SIL-M02-R37/rrm-matched-r37-linux-x86_64.tar.gz'
BASELINE = ROOT / 'RRM/evidence/F00-SIL-M02-R43/original-native-restoration.tar.gz'


class ArtifactAndPrefix(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.tmp = tempfile.TemporaryDirectory(prefix='rrm-r43-fixture-')
        cls.directory = Path(cls.tmp.name)
        cls.prefix = cls.directory / 'package'
        cls.member_count = stage(R37, cls.prefix)
        cls.helper = load_helper(cls.prefix)

    @classmethod
    def tearDownClass(cls):
        cls.tmp.cleanup()

    def test_actual_stage_verifies_all_sixteen_members(self):
        self.assertEqual(self.member_count, 16)

    def test_corrupt_artifact_leaves_no_prefix(self):
        bad = self.directory / 'bad.tar.gz'
        bad.write_bytes(R37.read_bytes()[:-1])
        dest = self.directory / 'bad-stage'
        with self.assertRaisesRegex(ValueError, 'ARCHIVE_HASH'):
            stage(bad, dest)
        self.assertFalse(dest.exists())

    def test_interrupted_stage_cleans_only_new_prefix(self):
        dest = self.directory / 'interrupted'
        def fail(path, content):
            path.write_bytes(content[:8])
            raise OSError('fixture interrupted write')
        with self.assertRaises(OSError):
            stage(R37, dest, write=fail)
        self.assertFalse(dest.exists())
        self.assertTrue(self.prefix.exists())

    def test_preexisting_stage_is_preserved(self):
        before = (self.prefix / 'SHA256SUMS').read_bytes()
        with self.assertRaisesRegex(ValueError, 'PREFIX_EXISTS'):
            stage(R37, self.prefix)
        self.assertEqual(before, (self.prefix / 'SHA256SUMS').read_bytes())

    def test_original_native_restoration_bytes(self):
        # Materialized known original bytes only, never a new container/runtime.
        with tarfile.open(BASELINE, 'r:gz') as tf:
            manifest = json.loads(tf.extractfile('baseline/MANIFEST.json').read())
            for name, meta in manifest['files'].items():
                data = tf.extractfile('baseline/files/' + name.lstrip('/')).read()
                self.assertEqual(hashlib.sha256(data).hexdigest(), meta['sha256'])
            original = manifest['files'][self.helper.ORIGINAL_PLUGIN]['sha256']
            instrumented = hashlib.sha256((self.prefix / 'lib/libmavros_interface.so').read_bytes()).hexdigest()
            self.assertEqual(original, '5173ece556bed1d09911c17c690f3702d42d4bcb1b95c9322a8d8d01e45e667b')
            self.assertNotEqual(original, instrumented)

    def test_actual_original_bytes_survive_overlay_and_restore_after_fixture_damage(self):
        with tarfile.open(BASELINE, 'r:gz') as tf:
            data = tf.extractfile('baseline/files/' + self.helper.ORIGINAL_PLUGIN.lstrip('/')).read()
        with tempfile.TemporaryDirectory() as d:
            original = Path(d) / 'original.so'
            original.write_bytes(data)
            expected = hashlib.sha256(data).hexdigest()
            prefix = Path(d) / 'overlay'
            stage(R37, prefix)
            self.assertEqual(self.helper.sha(original), expected)
            original.write_bytes(data[:-1])
            self.assertNotEqual(self.helper.sha(original), expected)
            original.write_bytes(data)
            self.assertEqual(self.helper.sha(original), expected)

    def test_proposed_configuration_retains_hold_and_exact_base(self):
        import yaml
        config = yaml.safe_load((ROOT / 'RRM/engineering/F00-SIL-M02-R43/held-workflow.proposed.yaml').read_text())
        self.assertEqual(config['workflow']['name'], 'airstack-live-replan-ore-proj-one-gpu')
        task = config['workflow']['groups'][0]['tasks'][0]
        self.assertEqual(task['environment']['OSMO_AIRSTACK_UP'], 'false')
        self.assertEqual(task['environment']['AUTOLAUNCH'], 'false')
        self.assertTrue(task['image'].endswith('sha256:a301f275a69cf74d837f41c17aa7ee7b515ab564a464467880422b3598f56965'))

    def test_first_start_plan_and_exact_original_environment_restoration(self):
        for role, exe in self.helper.ALLOWED.items():
            env = {'ROS_DOMAIN_ID': '1', 'UNCHANGED': 'fixture', 'LD_LIBRARY_PATH': '/original'}
            argv = [exe, '--ros-args', '-p', 'use_sim_time:=True']
            snapshot, plan = make_plan(self.helper, argv, env, '/fixture', self.prefix, 'R43fixture', 100, 101)
            self.assertEqual(plan['argv'], argv)
            self.assertEqual(plan['environment']['RRM_MATCHED_ROLE'], role)
            self.assertEqual(plan['environment']['UNCHANGED'], 'fixture')
            restored = self.helper.plan(snapshot, self.prefix, 'R43fixture', 100, restored=True)
            self.assertEqual(restored['environment'], env)
            self.assertNotIn('RRM_MATCHED_READBACK', env)

    def test_parameter_snapshot_preserves_real_bytes_and_rejects_unbounded_input(self):
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / 'params.yaml'
            data = b'fixture: true\n'
            path.write_bytes(data)
            result = parameter_snapshot(['fixture', '--params-file', str(path)])
            self.assertEqual(result[str(path)]['sha256'], hashlib.sha256(data).hexdigest())
            path.write_bytes(b'x' * 1_048_577)
            with self.assertRaisesRegex(ValueError, 'SNAPSHOT_LIMIT'):
                parameter_snapshot(['fixture', '--params-file=' + str(path)])

    def test_expired_or_future_anchor_rejects_before_start(self):
        for now in [99, 8_000_000_100]:
            with self.assertRaisesRegex(ValueError, 'CAPTURE_WINDOW'):
                make_plan(self.helper, [], {}, '/', self.prefix, 'fixture', 100, now)

    def test_other_executable_cannot_be_instrumented(self):
        with self.assertRaisesRegex(ValueError, 'UNEXPECTED_EXECUTABLE'):
            make_plan(self.helper, ['/bin/sh'], {}, '/', self.prefix, 'fixture', 100, 101)

    def test_actual_jazzy_prefix_selection_without_process_execution(self):
        from launch import LaunchContext
        from launch.descriptions import Executable
        context = LaunchContext()
        context.launch_configurations['launch-prefix'] = '/fixture/prefix --review'
        context.launch_configurations['launch-prefix-filter'] = FILTER
        for basename in ['mavros_node', 'robot_interface_node', 'drone_safety_monitor', 'mavros_node_extra']:
            exe = Executable(cmd=['/fixture/' + basename, '--unchanged'])
            exe.prepare(context, None)
            expected = bool(re.match(FILTER, basename))
            self.assertEqual(exe.final_cmd[0] == '/fixture/prefix', expected)


class TargetBinding(unittest.TestCase):
    def test_unreleased_main_refuses_before_staging_or_exec(self):
        from initial_prefix import main
        binding = ROOT / 'RRM/engineering/F00-SIL-M02-R43/target-release.UNRELEASED.json'
        argv = ['initial_prefix.py', '--binding', str(binding), '--prefix', '/not-used',
                '--private', '/not-used', '--run', 'fixture', '--anchor', '1', '--', '/not-used']
        with patch('sys.argv', argv), patch('initial_prefix.os.execve') as execute:
            with self.assertRaisesRegex(ValueError, 'UNRELEASED_OR_UNVERIFIED'):
                main()
            execute.assert_not_called()

    def test_missing_release_rejected(self):
        with self.assertRaises(ValueError):
            validate_binding({}, 'fixture')

    def test_protected_r40_rejected(self):
        binding = dict(pd_release=True, isolated_preflight=True, workflow_uuid=PROTECTED_WORKFLOW,
                       daemon_id='fixture', robot_id='fixture', robot_hostname='fixture')
        with self.assertRaisesRegex(ValueError, 'PROTECTED_R40'):
            validate_binding(binding, 'fixture')

    def test_wrong_robot_rejected(self):
        binding = dict(pd_release=True, isolated_preflight=True, workflow_uuid='fixture',
                       daemon_id='fixture', robot_id='fixture', robot_hostname='fixture')
        with self.assertRaisesRegex(ValueError, 'WRONG_ROBOT'):
            validate_binding(binding, 'other')


class ImageLayers(unittest.TestCase):
    def test_opaque_whiteout_preserves_files_added_in_same_layer(self):
        prior = {'opt/ros/old': 1, 'opt/ros/jazzy/new': 1, 'unrelated': 1}
        result = apply_layer(prior, ['opt/ros/.wh..wh..opq'], {'opt/ros/jazzy/new': 2})
        self.assertEqual(result, {'unrelated': 1, 'opt/ros/jazzy/new': 2})

    def test_file_or_directory_whiteout_removes_only_prior_contents(self):
        prior = {'folder/old': 1, 'folder/old/child': 1, 'folder/other': 1}
        result = apply_layer(prior, ['folder/.wh.old'], {'folder/old': 2})
        self.assertEqual(result, {'folder/other': 1, 'folder/old': 2})


def fixture():
    events = [dict(phase=phase, monotonic_ns=i*1_000_000_000, clock_id='synthetic-boot',
                   workflow_uuid='fixture-only', daemon_id='fixture-only') for i, phase in enumerate(PHASES)]
    events[0].update(OSMO_AIRSTACK_UP='false', AUTOLAUNCH='false')
    events[2]['verified_package'] = True
    events[5].update(mechanism='isolated_container_SIGKILL', container_ids=['fixture-robot', 'fixture-sim'])
    events[6].update(all_processes_absent=True, container_ids=events[5]['container_ids'])
    events[7]['all_hashes_match'] = True
    events[9].update(matched_mapping_present=False, state_reported=True)
    return events


class Lifecycle(unittest.TestCase):
    def test_complete_synthetic_contract(self):
        self.assertTrue(audit(fixture())['restored'])

    def test_partial_trace_never_restored(self):
        self.assertFalse(audit(fixture()[:4])['restored'])

    def test_hold_must_be_explicit(self):
        events=fixture();events[0]['OSMO_AIRSTACK_UP']='true'
        with self.assertRaisesRegex(ValueError,'HOLD'): audit(events)

    def test_no_stage_verification_no_release(self):
        events=fixture();events[2]['verified_package']=False
        with self.assertRaisesRegex(ValueError,'UNVERIFIED_STAGE'): audit(events)

    def test_acknowledgment_is_not_process_absence(self):
        events=fixture();events[6]['all_processes_absent']=False
        with self.assertRaisesRegex(ValueError,'ABSENCE'): audit(events)

    def test_stop_beyond_three_seconds_rejected(self):
        events=fixture();events[6]['monotonic_ns']=events[5]['monotonic_ns']+3_000_000_001
        with self.assertRaisesRegex(ValueError,'STOP_LIMIT'): audit(events)

    def test_exact_three_second_boundary(self):
        events=fixture()[:7];events[6]['monotonic_ns']=events[5]['monotonic_ns']+3_000_000_000
        self.assertFalse(audit(events)['restored'])

    def test_graceful_path_cannot_be_substituted(self):
        events=fixture();events[5]['mechanism']='R38_SIGINT'
        with self.assertRaisesRegex(ValueError,'UNSUPPORTED_STOP'): audit(events)

    def test_identity_change_rejected(self):
        events=fixture();events[6]['daemon_id']='other'
        with self.assertRaisesRegex(ValueError,'TARGET_CHANGED'): audit(events)

    def test_container_swap_rejected(self):
        events=fixture();events[6]['container_ids']=['other']
        with self.assertRaisesRegex(ValueError,'CONTAINER_IDENTITY'): audit(events)

    def test_protected_r40_container_rejected(self):
        from initial_prefix import PROTECTED_ROBOT
        events=fixture();events[5]['container_ids']=[PROTECTED_ROBOT,'fixture-sim']
        with self.assertRaisesRegex(ValueError,'UNSAFE_CONTAINER_SET'): audit(events)

    def test_clock_domain_mismatch_rejected(self):
        events=fixture();events[6]['clock_id']='other'
        with self.assertRaisesRegex(ValueError,'CLOCK_DOMAIN'): audit(events)

    def test_restoration_corruption_rejected(self):
        events=fixture();events[7]['all_hashes_match']=False
        with self.assertRaisesRegex(ValueError,'RESTORATION_BYTES'): audit(events)

    def test_instrumented_mapping_is_not_restored(self):
        events=fixture();events[9]['matched_mapping_present']=True
        with self.assertRaisesRegex(ValueError,'RUNTIME_UNVERIFIED'): audit(events)

    def test_critical_failure_is_identified_and_not_retried(self):
        events=fixture()[:6];stop=copy.deepcopy(events[-1]);stop['phase']='critical_stop';events.append(stop)
        self.assertEqual(audit(events)['outcome'],'INCOMPLETE_CRITICAL_STOP')
        with self.assertRaisesRegex(ValueError,'NO_RETRY'):
            audit(events+[copy.deepcopy(stop)])


if __name__ == '__main__':
    unittest.main(verbosity=2)
