"""Rebuild isolated artifacts only. Does not load into or restart F00 processes."""
import argparse,subprocess,tarfile,io,shlex,re,hashlib,json
from pathlib import Path
p=argparse.ArgumentParser();p.add_argument('--container',required=True);p.add_argument('--build-root',required=True);a=p.parse_args()
assert re.fullmatch(r'/tmp/rrm-r37-[A-Za-z0-9_-]+',a.build_root)
root=Path(__file__).resolve().parents[3];g=Path(__file__).resolve().parent
sdk=subprocess.run(['docker','exec',a.container,'cat','/opt/ros/jazzy/include/rclcpp/rclcpp/client.hpp'],capture_output=True,check=True,timeout=5).stdout
client=g/'generated/installed-client-input.hpp';client.write_bytes(sdk)
subprocess.run(['python3','-B',str(g/'generate_candidate.py'),'--installed-client',str(client),'--output',str(g/'generated')],cwd=root,check=True)
subprocess.run(['python3','-B',str(g/'generate_differential.py')],cwd=root,check=True)
buf=io.BytesIO()
with tarfile.open(fileobj=buf,mode='w') as tar:
 for f in g.rglob('*'):
  if f.is_file() and '__pycache__' not in f.parts:tar.add(f,arcname='source/'+str(f.relative_to(g)))
 source=root/'robot/ros_ws/src/interface/mavros_interface'
 for f in source.rglob('*'):
  if f.is_file():tar.add(f,arcname='plugin-src/'+str(f.relative_to(source)))
 for f in ('px4_actuation_guard.hpp',):tar.add(g/'generated'/f,arcname='plugin-src/include/mavros_interface/'+f)
 for f in ('readback_trace.hpp','matched.h'):tar.add(g/'src'/f,arcname='plugin-src/include/mavros_interface/'+f)
base=a.build_root
code='from pathlib import Path;import sys,tarfile;p=Path('+repr(base)+');p.mkdir();tarfile.open(fileobj=sys.stdin.buffer,mode="r|").extractall(p,filter="data")'
subprocess.run(['docker','exec','-i',a.container,'python3','-B','-c',code],input=buf.getvalue(),check=True,timeout=10)
patch=f'''\ntarget_include_directories(mavros_interface BEFORE PRIVATE "{base}/source/generated/shadow" "{base}/source/src")
target_link_libraries(mavros_interface "{base}/package/lib/librrm_matched.so")
target_link_options(mavros_interface PRIVATE "-Wl,-Bsymbolic")
set_target_properties(mavros_interface PROPERTIES INSTALL_RPATH "$ORIGIN")\n'''
commands=[f'cmake -S {base}/source -B {base}/build -DCMAKE_INSTALL_PREFIX={base}/package',f'cmake --build {base}/build --parallel 2',f'cmake --install {base}/build']
setup='source /opt/ros/jazzy/setup.bash && source /root/AirStack/robot/ros_ws/install/setup.bash && '
for cmd in commands:subprocess.run(['docker','exec',a.container,'bash','--noprofile','--norc','-c',setup+cmd],check=True)
code='from pathlib import Path;p=Path('+repr(base+'/plugin-src/CMakeLists.txt')+');p.write_text(p.read_text()+'+repr(patch)+')'
subprocess.run(['docker','exec',a.container,'python3','-B','-c',code],check=True)
for cmd in [f'cmake -S {base}/plugin-src -B {base}/plugin-build -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX={base}/package',f'cmake --build {base}/plugin-build --parallel 1',f'cmake --install {base}/plugin-build']:
 subprocess.run(['docker','exec',a.container,'bash','--noprofile','--norc','-c',setup+cmd],check=True)
print('BUILT_OFFLINE_ONLY:',base+'/package','; execute the documented isolated qualification suite before any deployment-readiness claim')
