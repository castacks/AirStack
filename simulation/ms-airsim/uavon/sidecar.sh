#!/bin/bash
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export PYTHONPATH="/workspace/RayFronts:/workspace/LVLM:/models/build:/models/deps:$PYTHONPATH"
export OMP_NUM_THREADS=3 PYTHONDONTWRITEBYTECODE=1 HYDRA_FULL_ERROR=1
export PYTORCH_ALLOC_CONF=expandable_segments:True
python3 -c 'import rayfronts,importlib.util; print("RAVEN imports",rayfronts.__file__,importlib.util.find_spec("internvl3").origin)'
CUDA_VISIBLE_DEVICES=${LVLM_GPU:-0} python3 -u /tool/lvlm.py >/logs/lvlm.log 2>&1 &
lvlm=$!
CUDA_VISIBLE_DEVICES=${RAYFRONTS_GPU:-0} python3 -u /tool/raven.py >/logs/raven.log 2>&1 &
rf=$!
wait -n "$lvlm" "$rf"
