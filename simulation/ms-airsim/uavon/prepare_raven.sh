#!/bin/bash
# Runs inside the pinned RayFronts GPU image with the model cache mounted at /models.
set -eo pipefail
cd /models
export HF_HUB_DISABLE_XET=1 HF_HUB_DOWNLOAD_TIMEOUT=300 CMAKE_INSTALL_PREFIX=/usr/local
clone_at() {
    if [[ ! -d $3/.git ]]; then
        git clone --no-checkout "https://github.com/$1.git" "$3"
        git -C "$3" checkout --detach "$2"
    fi
    test "$(git -C "$3" rev-parse HEAD)" = "$2"
}
clone_at castacks/RAVEN 8b12b247c9714a261133a88acc6ec903af7a0c2c RAVEN
git -C RAVEN submodule update --init RayFronts LVLM
mkdir -p cold-cache/torch/hub
clone_at NVlabs/RADIO 4ffaf15d0ff48197c194e306772bdb5fb92db230 cold-cache/torch/hub/NVlabs_RADIO_main
python3 -m pip install --target deps --no-deps timm==0.9.16 msgpack==1.1.1 accelerate==1.7.0 bitsandbytes==0.49.2 decord==0.6.0
cmake -S RAVEN/RayFronts/rayfronts/csrc -B build
cmake --build build -j4
python3 - <<'PY'
from huggingface_hub import snapshot_download
snapshot_download('OpenGVLab/InternVL3-2B',revision='899155015275a9b7338c7f4677e19c784e0e5a21',
    local_dir='internvl',allow_patterns=['*.py','*.json','*.safetensors','merges.txt'])
PY
