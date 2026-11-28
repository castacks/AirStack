#!/usr/bin/env python3
"""One-shot graph launch with passive launch events; never a diagnostic kill child.

Production entry requires a separately PD-approved release manifest. This file
has not launched an operational graph. Fixture tests use install_observers only.
"""
import json
import hashlib
import os
from pathlib import Path
import sys
import time
from capture import Records,marker,process_event


def install_observers(out):
    from launch.actions import RegisterEventHandler
    from launch.event_handlers import OnProcessStart,OnProcessExit,OnProcessIO
    writer=Records(out/'launch-events.jsonl',16*1024*1024)
    def handler(kind):
        def observed(event,context=None):
            try:
                process_event(writer,kind,event)
            except Exception as error:
                # Never propagate observer failure into LaunchService shutdown.
                try:marker(out/'observer-error.json',dict(error=repr(error),kind=kind))
                except Exception:pass
            return []
        return observed
    return writer,[RegisterEventHandler(OnProcessStart(on_start=handler('process_start'))),
                   RegisterEventHandler(OnProcessExit(on_exit=handler('process_exit'))),
                   RegisterEventHandler(OnProcessIO(on_stdout=handler('process_io'),on_stderr=handler('process_io')))]


def verify_release(release,out):
    required=['pd_execution_decision','workflow_id','submitted_specification_revision','outer_workspace_image_digest','robot_container_id','robot_image_id','native_executable_sha256','native_plugin_sha256','artifact_sha256','authority_evidence','truth_motion_evidence','intervention_evidence','transaction_evidence_method','native_build_provenance','startup_health_watch']
    if release.get('authorize_execution') is not True:raise ValueError('PD_EXECUTION_NOT_AUTHORIZED')
    if any(not isinstance(release.get(k),str) or not release[k].strip() or 'UNVERIFIED' in release[k].upper() for k in required):raise ValueError('UNRESOLVED_ENTRY_FIELD')
    if release.get('dependency_wait_s')!=180 or release.get('native_deadline_s')!=10:raise ValueError('BUDGET_MISMATCH')
    if os.environ.get('ROS_DOMAIN_ID')!='1' or os.environ.get('ROBOT_NAME')!='robot_1':raise ValueError('TARGET_ENVIRONMENT')
    if os.environ.get('AIRSTACK_STACK_ENTRY')!='f00_m04b':raise ValueError('STACK_SELECTION')
    files=release.get('installed_files',[])
    if not files:raise ValueError('INSTALLED_IDENTITIES_REQUIRED')
    for item in files:
        if hashlib.sha256(Path(item['path']).read_bytes()).hexdigest()!=item['sha256']:raise ValueError('INSTALLED_HASH_MISMATCH')
    ready=json.loads((out/'recorder-ready.json').read_text())
    if ready['domain']!=1 or not 0<=time.monotonic_ns()-ready['monotonic_ns']<=5_000_000_000:raise ValueError('RECORDER_NOT_FRESH')
    os.kill(ready['pid'],0)  # existence only, never sends a signal
    if (out/'observer-error.json').exists():raise ValueError('CAPTURE_UNHEALTHY')
    # Existing native instance is a blocker; passive /proc scan, no cancellation.
    for p in Path('/proc').iterdir():
        if p.name.isdigit():
            try:cmd=(p/'cmdline').read_bytes().split(b'\0')
            except (FileNotFoundError,PermissionError):continue
            if cmd and Path(os.fsdecode(cmd[0])).name in ('robot_interface_node','mavros_node'):raise ValueError('EXISTING_NATIVE_INTERFACE')
    marker(Path('/tmp/rrm-m04b1-global-launch-consumed'),dict(wall_ns=time.time_ns(),release=release['pd_execution_decision']))
    marker(out/'single-trial-consumed.json',dict(release=release,wall_ns=time.time_ns()))


def run(release,out):
    out=Path(out)
    verify_release(release,out)
    from launch import LaunchService,LaunchDescription
    from launch.actions import IncludeLaunchDescription
    from launch.launch_description_sources import AnyLaunchDescriptionSource
    from ament_index_python.packages import get_package_share_directory
    writer,observers=install_observers(out)
    source=Path(get_package_share_directory('desktop_bringup'))/'launch/robot.launch.xml'
    launch=LaunchService()
    launch.include_launch_description(LaunchDescription(observers+[IncludeLaunchDescription(AnyLaunchDescriptionSource(str(source)))]))
    try:return launch.run()
    finally:writer.close()


if __name__=='__main__':
    raise SystemExit(run(json.loads(Path(sys.argv[1]).read_text()),sys.argv[2]))
