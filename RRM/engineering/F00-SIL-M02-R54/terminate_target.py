"""One-shot disposable-target teardown, for a separately authorized R54 successor.

Never run against R40. No graceful stop, restart, retry, parameter or ROS API.
Binding is an operator gate, not independent proof of OSMO association/isolation.
"""
import argparse
import json
import os
from pathlib import Path, PurePosixPath
import re
import subprocess
import time

TARGET = 'rrm-f00-r54-matched-once'
PROTECTED_WORKFLOW = '731047909eaa4a4c97f9d98b432c4248'
PROTECTED_DAEMON = 'f833df17-2661-4dae-bbea-38b6be1550d0'
PROTECTED_CONTAINERS = {
    '94640be7feed29a3ada874b675317b58ff8b621fe8bd37f937502773a00080de',
    '0520ce17bc8e2f1a6734dcf189e5c2c98d45666b62780ba97f13a2a91ffda574',
}
STOP_NS = 3_000_000_000
SOCKET = 'unix:///var/run/docker.sock'


def validate(binding):
    if binding.get('pd_release') is not True or binding.get('isolated_preflight') is not True:
        raise ValueError('UNRELEASED_OR_UNVERIFIED')
    if binding.get('target') != TARGET:
        raise ValueError('WRONG_TARGET')
    workflow = binding.get('workflow_uuid', '')
    if not isinstance(workflow, str) or not re.fullmatch(r'[0-9a-f]{32}', workflow) or workflow == PROTECTED_WORKFLOW:
        raise ValueError('UNBOUND_OR_PROTECTED_WORKFLOW')
    if not binding.get('daemon_id') or binding['daemon_id'] == PROTECTED_DAEMON:
        raise ValueError('UNBOUND_OR_PROTECTED_DAEMON')
    if set(binding.get('namespaces', {})) != {'pid', 'net', 'ipc', 'mnt'}:
        raise ValueError('NAMESPACE_BINDING_REQUIRED')
    containers = binding.get('containers', [])
    if len(containers) != 2 or {c.get('role') for c in containers} != {'robot', 'isaac'}:
        raise ValueError('EXACT_TWO_ROLES_REQUIRED')
    ids = [c.get('id', '') for c in containers]
    if len(set(ids)) != 2 or any(not re.fullmatch(r'[0-9a-f]{64}', c) for c in ids):
        raise ValueError('FULL_DISTINCT_IDS_REQUIRED')
    if PROTECTED_CONTAINERS.intersection(ids):
        raise ValueError('PROTECTED_CONTAINER')
    for c in containers:
        if type(c.get('init_pid')) is not int or c['init_pid'] <= 1:
            raise ValueError('INIT_PID_REQUIRED')
        if not re.fullmatch(r'[0-9]+', str(c.get('init_start_ticks', ''))):
            raise ValueError('START_TICKS_REQUIRED')
        rel = c.get('cgroup', '')
        if not rel.startswith('/') or rel == '/' or '..' in PurePosixPath(rel).parts:
            raise ValueError('NONROOT_CGROUP_REQUIRED')
    return containers


class Backend:
    def __init__(self, deadline):
        self.deadline = deadline

    def command(self, args):
        remaining = (self.deadline - time.monotonic_ns()) / 1e9
        if remaining <= 0:
            raise TimeoutError('COMMON_STOP_DEADLINE')
        # Explicit local socket: ignore ambient DOCKER_HOST/context selection.
        result = subprocess.run(['docker', '--host', SOCKET, *args],
                                env={'PATH': '/usr/bin:/bin'}, capture_output=True,
                                timeout=remaining, check=False)
        if result.returncode or len(result.stdout) > 16_384:
            raise RuntimeError('BACKEND_FAILURE_OR_OUTPUT_BOUND')
        return result.stdout.decode()

    def daemon(self):
        return self.command(['info', '--format', '{{.ID}}']).strip()

    def inspect(self, ids):
        fmt = ('{"id":{{json .Id}},"running":{{json .State.Running}},'
               '"pid":{{json .State.Pid}},"target":{{json (index .Config.Labels "rrm.target")}},'
               '"workflow":{{json (index .Config.Labels "rrm.workflow_uuid")}}}')
        return [json.loads(line) for line in self.command(
            ['container', 'inspect', '--format', fmt, *ids]).splitlines()]

    def kill(self, ids):
        self.command(['container', 'kill', '--signal', 'KILL', *ids])


class Filesystem:
    def __init__(self, proc_root=Path('/proc'), cgroup_root=Path('/sys/fs/cgroup')):
        self.proc_root = proc_root
        self.cgroup_root = cgroup_root

    def namespace(self, name):
        return os.readlink(self.proc_root / 'self/ns' / name)

    def start(self, pid):
        try:
            return (self.proc_root / str(pid) / 'stat').read_text().rsplit(')', 1)[1].split()[19]
        except FileNotFoundError:
            return None

    def cgroup(self, pid):
        lines = (self.proc_root / str(pid) / 'cgroup').read_text().splitlines()
        unified = [line.removeprefix('0::') for line in lines if line.startswith('0::')]
        if len(unified) != 1:
            raise ValueError('UNSUPPORTED_CGROUP_LAYOUT')
        return unified[0]

    def empty(self, relative):
        # Recursively verify cgroup descendants; root cgroup.procs alone is insufficient.
        root = self.cgroup_root
        path = root / relative.lstrip('/')
        if not path.exists():
            return True
        if root.resolve() not in path.resolve().parents:
            raise ValueError('CGROUP_ESCAPE')
        entries = 0
        def refuse_unreadable(error):
            raise error
        for directory, dirs, _ in os.walk(path, onerror=refuse_unreadable):
            entries += 1
            if entries > 128:
                raise ValueError('CGROUP_SCAN_BOUND')
            if (Path(directory) / 'cgroup.procs').read_text().strip():
                return False
        return True


def terminate(binding, backend_factory=Backend, filesystem=None,
              now=time.monotonic_ns, pause=time.sleep):
    started = now()
    deadline = started + STOP_NS
    containers = validate(binding)
    fs = filesystem or Filesystem()
    for name, expected in binding['namespaces'].items():
        if not expected or fs.namespace(name) != expected:
            raise ValueError('WORKSPACE_NAMESPACE_CHANGED')
    backend = backend_factory(deadline)
    ids = [c['id'] for c in containers]

    def check_time():
        if now() > deadline:
            raise TimeoutError('COMMON_STOP_DEADLINE')

    def checked(rows):
        check_time()
        if len(rows) != 2 or {r['id'] for r in rows} != set(ids):
            raise ValueError('CONTAINER_SET_CHANGED')
        if any(r['target'] != TARGET or r['workflow'] != binding['workflow_uuid'] for r in rows):
            raise ValueError('CONTAINER_OWNERSHIP_CHANGED')
        return {r['id']: r for r in rows}

    if backend.daemon() != binding['daemon_id']:
        raise ValueError('DAEMON_CHANGED')
    rows = checked(backend.inspect(ids))
    for c in containers:
        row = rows[c['id']]
        if not row['running'] or row['pid'] != c['init_pid']:
            raise ValueError('INIT_IDENTITY_CHANGED')
        if fs.start(c['init_pid']) != str(c['init_start_ticks']) or fs.cgroup(c['init_pid']) != c['cgroup']:
            raise ValueError('PROCESS_OR_CGROUP_CHANGED')
    check_time()
    dispatched = now()
    backend.kill(ids)  # Exactly one request, never retry after timeout/failure.
    check_time()
    polls = 0
    while True:
        polls += 1
        if polls > 128:
            raise RuntimeError('ABSENCE_POLL_BOUND')
        rows = checked(backend.inspect(ids))
        absence = all(not rows[c['id']]['running'] and rows[c['id']]['pid'] == 0
                      and fs.start(c['init_pid']) != str(c['init_start_ticks'])
                      and fs.empty(c['cgroup']) for c in containers)
        check_time()
        if absence:
            completed = now()
            if completed > deadline:
                raise TimeoutError('COMMON_STOP_DEADLINE')
            return dict(outcome='TARGET_COMPONENTS_ABSENT', workflow_uuid=binding['workflow_uuid'],
                        daemon_id=binding['daemon_id'], container_ids=ids,
                        clock='CLOCK_MONOTONIC', started_ns=started,
                        kill_dispatch_ns=dispatched, completed_ns=completed,
                        stop_budget_ns=STOP_NS, polls=polls,
                        restored=False, scope='Absence only; original bytes/export/outer cleanup are separate checks')
        pause(min(.02, max(0, (deadline - now()) / 1e9)))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--binding', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--authorized', action='store_true')
    args = parser.parse_args()
    if not args.authorized:
        parser.error('FUTURE_TARGET_SPECIFIC_PD_AUTHORIZATION_REQUIRED')
    binding = json.loads(args.binding.read_text())
    validate(binding)
    # Exclusive record is a one-shot guard; incomplete/failed records never authorize retry.
    with args.output.open('x') as stream:
        stream.write(json.dumps({'outcome': 'IN_PROGRESS_DO_NOT_RETRY'}) + '\n')
        stream.flush()
        os.fsync(stream.fileno())
        try:
            result = terminate(binding)
        except Exception as error:
            result = dict(outcome='CRITICAL_UNKNOWN_NO_RETRY', restored=False,
                          error_class=type(error).__name__,
                          scope='Operation may have completed; no overlapping startup or automatic retry')
        stream.write(json.dumps(result) + '\n')
        stream.flush()
        os.fsync(stream.fileno())
    if result['outcome'] != 'TARGET_COMPONENTS_ABSENT':
        raise SystemExit(2)


if __name__ == '__main__':
    main()
