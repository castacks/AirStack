#!/usr/bin/env python3
"""Bounded passive integration inventory. No ROS/OSMO/exec/mutation commands."""
import datetime
import hashlib
import json
import os
from pathlib import Path
import subprocess
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parents[2]
OUT = ROOT/'RRM/evidence/F00-STARTUP-M04B-0'
ROBOT = '389949c1a1c561e0bf2a3e54cb107563e353b35e27fc2814c9365d1626d335bb'
ISAAC = '8567ddc1faa98d76b919b25b492b62eac8085f3563c2896b19a0b75289993524'
GCS = 'e47c2d184327135730ef94631b499d4fc415c9ddd26c21210859304b0b8c9b08'
commands = []


def run(label, argv):
    start = datetime.datetime.now(datetime.timezone.utc).isoformat()
    result = subprocess.run(argv, capture_output=True, timeout=8, check=False)
    assert len(result.stdout)<=262144 and len(result.stderr)<=262144, 'passive output bound exceeded'
    (OUT/(label+'.stdout.txt')).write_bytes(result.stdout)
    (OUT/(label+'.stderr.txt')).write_bytes(result.stderr)
    commands.append(dict(label=label,argv=argv,started_utc=start,
        finished_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),exit_code=result.returncode,
        stdout_sha256=hashlib.sha256(result.stdout).hexdigest(),stderr_sha256=hashlib.sha256(result.stderr).hexdigest(),timeout_s=8,per_stream_limit_bytes=262144))
    assert result.returncode == 0, result.stderr.decode(errors='replace')
    return result.stdout.decode()


def file_record(path):
    p=Path(path)
    data=p.read_bytes()
    return dict(path=str(p),realpath=str(p.resolve()),bytes=len(data),sha256=hashlib.sha256(data).hexdigest())


fmt='{"Id":{{json .Id}},"Image":{{json .Image}},"ConfigImage":{{json .Config.Image}},"State":{{json .State}},"Cmd":{{json .Config.Cmd}},"Entrypoint":{{json .Config.Entrypoint}},"Mounts":{{json .Mounts}},"Labels":{{json .Config.Labels}},"NetworkMode":{{json .HostConfig.NetworkMode}}}'
robot=json.loads(run('robot-metadata',['docker','inspect','--format',fmt,ROBOT]))
assert robot['Id']==ROBOT and robot['Image']=='sha256:77e4cfc05630e9897b4146b50b8230bc0bd34efe9b363271e812e19dfedc5c33'
assert robot['State']['Running']
run('daemon',['docker','info','--format','{"Name":{{json .Name}},"ID":{{json .ID}},"DockerRootDir":{{json .DockerRootDir}}}'])
for label, identity in [('isaac-metadata',ISAAC),('gcs-metadata',GCS)]:
    run(label,['docker','inspect','--format','{"Id":{{json .Id}},"Image":{{json .Image}},"State":{{json .State}}}',identity])
run('robot-image',['docker','image','inspect','--format','{"Id":{{json .Id}},"RepoTags":{{json .RepoTags}},"RepoDigests":{{json .RepoDigests}},"Created":{{json .Created}}}',robot['Image']])
top=run('robot-processes',['docker','top',ROBOT,'-eo','pid,ppid,comm'])
pid=robot['State']['Pid']
robotroot=Path('/proc')/str(pid)/'root'
allow={'HOSTNAME','AIRSTACK_BRANCH','AUTOLAUNCH','NUM_ROBOTS','LAUNCH_PACKAGE','ROS_DOMAIN_ID','ROBOT_NAME','AIRSTACK_STACK_DIR','AIRSTACK_STACK_ENTRY','COMPOSE_PROFILES','SIM_TYPE','ROS2_WS_DIR'}
processes=[]
for process in ['1',str(pid)]+[line.split()[0] for line in top.splitlines()[1:] if line.split()[-1] in ('robot_interface','robot_interface_node','mavros_node','ros2','bash','tmux: server')]:
    p=Path('/proc')/process
    if not p.exists():
        continue
    env=dict(x.split(b'=',1) for x in (p/'environ').read_bytes().split(b'\0') if b'=' in x)
    cmdline=(p/'cmdline').read_bytes().replace(b'\0',b' ').decode(errors='replace')
    if len(cmdline)>16384:
        raise ValueError('commandline bound')
    item=dict(pid=int(process),cmdline=cmdline,selected_environment={k:env[k.encode()].decode(errors='replace') for k in allow if k.encode() in env})
    if 'robot_interface_node' in cmdline or 'mavros_node' in cmdline:
        maps=(p/'maps').read_text().splitlines()
        selected=sorted({s.split()[-1] for s in maps if any(x in s for x in ('libmavros','librobot_interface','librclcpp','libyaml-cpp','libpluginlib','libclass_loader')) and s.split()[-1].startswith('/')})
        item['loaded_files']=[file_record(p/'root'/f.lstrip('/')) for f in selected]
        item['executable']=file_record(p/'exe')
    processes.append(item)
(OUT/'SELECTED_PROCESS_IDENTITIES.json').write_text(json.dumps(processes,indent=2)+'\n')
files=['osmo/workspace/entrypoint.sh','osmo/workflows/airstack-live-replan-ore-proj.yaml','airstack.sh','.airstack/modules/config.sh','robot/docker/docker-compose.yaml','robot/docker/robot-base-docker-compose.yaml','robot/docker/.bashrc','common/ros_packages/desktop_bringup/launch/robot.launch.xml','robot/ros_ws/src/autonomy_bringup/launch/robot.launch.xml','stacks/full_default/launch/stack.launch.xml','robot/ros_ws/src/interface/interface_bringup/launch/interface.launch.py','robot/ros_ws/src/interface/interface_bringup/launch/mavros_px4.launch.xml','robot/ros_ws/src/interface/mavros_interface/include/mavros_interface/px4_actuation_guard.hpp','RRM/scripts/m02a_owned_client.py']
source=[file_record(ROOT/f) for f in files]
source.append(file_record('/usr/local/bin/entrypoint.sh'))
assert source[0]['sha256']==source[-1]['sha256']
(OUT/'SOURCE_IDENTITIES.json').write_text(json.dumps(source,indent=2)+'\n')
packages=[]
for name in ['rclpy','mavros_msgs','rcl_interfaces','launch','launch_ros','ament_index_python','mavros','std_msgs','rosbag2_transport','rosbag2_storage_mcap','rosbag2_py','service_msgs','tracetools','tracetools_launch','tracetools_read']:
    p=robotroot/'opt/ros/jazzy/share'/name/'package.xml'
    item=dict(name=name,path=str(p),present=p.is_file())
    if p.is_file():
        element=ET.fromstring(p.read_bytes());item.update(version=element.findtext('version'),sha256=file_record(p)['sha256'])
    packages.append(item)
for name, paths in {
 'robot_interface':['lib/robot_interface/robot_interface_node','share/robot_interface/package.xml'],
 'mavros_interface':['lib/libmavros_interface.so','share/mavros_interface/package.xml'],
 'interface_bringup':['share/interface_bringup/package.xml','share/interface_bringup/launch/interface.launch.py'],
 'desktop_bringup':['share/desktop_bringup/launch/robot.launch.xml'],
 'autonomy_bringup':['share/autonomy_bringup/launch/robot.launch.xml']}.items():
    base=robotroot/'root/AirStack/robot/ros_ws/install'/name
    for suffix in paths:
        p=base/suffix
        packages.append(dict(name=name,path=str(p),present=p.is_file(),identity=file_record(p) if p.is_file() else None))
(OUT/'DEPENDENCY_FILES.json').write_text(json.dumps(packages,indent=2)+'\n')
(OUT/'PASSIVE_COMMANDS.json').write_text(json.dumps(commands,indent=2)+'\n')
print(json.dumps(dict(commands=len(commands),source_files=len(source),packages_or_artifacts=len(packages),processes=len(processes),entrypoint_matches=True),indent=2))
