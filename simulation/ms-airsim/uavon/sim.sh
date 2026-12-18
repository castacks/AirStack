#!/bin/bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
# The image installs msgpack-python over msgpack, leaving only its slow
# fallback. Adapt the legacy RPC encoding keywords in a container-local copy.
cp -r /usr/local/lib/python3.12/dist-packages/msgpackrpc /tmp/
sed -i 's/encoding=encodings\[0\], //;s/encoding=encodings\[1\]/raw=False/' /tmp/msgpackrpc/transport/tcp.py
export PYTHONPATH="/tmp:/fast:$PYTHONPATH"
python3 -c 'import msgpack; assert "_cmsgpack" in msgpack.Unpacker.__module__'
config=/home/ms-airsim/Documents/AirSim
cp /ms/config/{generate_settings.py,settings.json.j2} "$config/"
python3 "$config/generate_settings.py"
python3 - "$config/settings.json" <<'PY'
import sys,json,os
path=sys.argv[1]
s=json.load(open(path))
e=json.load(open('/out/episode.json'))
x,y,z=e['start_pose']['start_position']
if 'ground_z' in e:
    z=e['ground_z']
s['Vehicles']['robot_1'].update(X=x,Y=y,Z=z,Yaw=e['yaw_deg'])
if os.getenv("UAVON_LIDAR") == "1":
    s["Vehicles"]["robot_1"]["Sensors"]["mighty_lidar"]=dict(
        SensorType=6, Enabled=True, NumberOfChannels=32, PointsPerSecond=100000,
        RotationsPerSecond=10, Range=25, VerticalFOVUpper=60, VerticalFOVLower=-60,
        HorizontalFOVStart=0, HorizontalFOVEnd=360, X=0, Y=0, Z=0,
        Roll=0, Pitch=0, Yaw=0, DataFrame="SensorLocalFrame", DrawDebugPoints=False)
# AirStack requests DepthPlanar (1). The stock template configures DepthPerspective (2).
for camera in s["Vehicles"]["robot_1"]["Cameras"].values():
    camera["CaptureSettings"].append(dict(camera["CaptureSettings"][1],ImageType=1))
s['ViewMode']='SpringArmChase'
s['CameraDirector']=dict(X=x-3,Y=y,Z=z-2,FollowDistance=-1.8)
json.dump(s,open(path,'w'),indent=2)
PY
cp "$config/settings.json" /out/
args=(-windowed -ResX=1280 -ResY=800 -WinX=2000 -WinY=730 -NoSound -NoVSync '-ExecCmds=t.MaxFPS 60')
if [[ ${MS_AIRSIM_HEADLESS:-false} = true ]]; then
  args=(-RenderOffscreen -NoSound)
else
  install -m 600 -o ms-airsim /run/xauth /tmp/ue.auth
fi
cd /scene
setpriv --reuid=ms-airsim --regid=ms-airsim --init-groups env HOME=/home/ms-airsim XAUTHORITY=/tmp/ue.auth \
  bash "/scene/$(cat /out/launcher)" "${args[@]}" -settings="$config/settings.json" >/out/ue.log 2>&1 &
ue=$!
sleep 4
kill -0 "$ue" || { cat /out/ue.log; exit 1; }
mkdir -p /root/px4_instance_1
cd /root/px4_instance_1
PX4_SIM_MODEL=none_iris /root/PX4-Autopilot/build/px4_sitl_default/bin/px4 -d /root/PX4-Autopilot/ROMFS/px4fmu_common \
  -s /root/PX4-Autopilot/ROMFS/px4fmu_common/init.d-posix/rcS -i 1 > /out/px4.log 2>&1 &
px=$!
drivers=()
if [[ ${UAVON_LIDAR:-0} == 1 ]]; then
    python3 -u /ms/uavon/lidar.py >/out/lidar.log 2>&1 &
    drivers+=("$!")
fi
PYTHONPATH=/ms/ros_ws/src/ms_airsim_ros_bridge:$PYTHONPATH python3 -u -c "from ms_airsim_ros_bridge.bridge_node import main; main()" >/out/bridge.log 2>&1 &
wait -n "$ue" "$px" "$!" "${drivers[@]}"
