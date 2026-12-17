#!/bin/bash
set -eo pipefail
# Keep secrets out of the daemon, build and download subprocesses.
export -n AIRLAB_STORAGE_USER AIRLAB_STORAGE_PASS AIRLAB_STORAGE_HOST AIRLAB_REGISTRY_USER AIRLAB_REGISTRY_PASS
export GIT_LFS_SKIP_SMUDGE=1 GIT_TERMINAL_PROMPT=0 MS_AIRSIM_HEADLESS=true
export UAVON_CACHE=/osmo/run/bench
mkdir -p "$UAVON_CACHE"
cd /root
git clone -q --single-branch --branch UAV-ON --no-checkout https://github.com/castacks/AirStack.git AirStack
cd AirStack
git checkout -q --detach "$STACK_REV"
echo "AirStack $STACK_REV $SCENE"
# Use AirStack's inner Docker setup without launching its interactive workspace.
log() { echo "$*"; }
fail() { echo "$*" >&2; exit 1; }
sed -n '/^# .*2\. Inner dockerd/,/^# .*3\. Clone AirStack/p' osmo/workspace/entrypoint.sh >/tmp/daemon.sh
source /tmp/daemon.sh
docker info >/dev/null
auth_dir=$(mktemp -d /dev/shm/uavon-docker.XXXXXXXX)
cleanup_login() {
    rm -f "$auth_dir/config.json"
    rmdir "$auth_dir"
}
trap cleanup_login EXIT
echo '{"credHelpers":{"airlab-docker.andrew.cmu.edu":"uavon"}}' > "$auth_dir/config.json"
if ! command -v sshpass; then apt-get update -qq && apt-get install -y -qq sshpass; fi
echo "GPU inventory"
nvidia-smi --query-gpu=uuid,name --format=csv,noheader
echo "Allocation ${NVIDIA_VISIBLE_DEVICES:-unset}"
tool=simulation/ms-airsim/uavon
source .env
repo="$PROJECT_DOCKER_REGISTRY/$PROJECT_NAME:v$VERSION"
rf=$(sed -n 's/^rf_image=//p' "$tool/launch.sh")
prepare() {
    local tag=$1
    export AIRLAB_REGISTRY_USER AIRLAB_REGISTRY_PASS
    DOCKER_CONFIG="$auth_dir" PATH="$PWD/osmo/uavon:$PATH" docker pull "$tag" >"/tmp/pull-$2.log" || { tail -12 "/tmp/pull-$2.log"; return 1; }
    echo "Pulled $tag"
}
prepare "${repo}_ms-airsim" sim & sim=$!
prepare "$rf" rf & mapper=$!
prepare "${repo}_robot-x86-64_${DOCKER_IMAGE_BUILD_MODE}" robot & robot=$!
unset AIRLAB_REGISTRY_USER AIRLAB_REGISTRY_PASS
# Download and verify once before the episode loop.
python3 "$tool/data.py" "$UAVON_CACHE" "$SCENE" 0 "$UAVON_CACHE/preflight" & scene=$!
wait "$robot"
bash "$tool/build.sh" >/tmp/robot-build.log 2>&1 & build=$!
wait "$mapper"
mkdir -p "$UAVON_CACHE/models"
docker run --rm -v "$UAVON_CACHE/models:/models" -v "$PWD/$tool:/tool:ro" --entrypoint bash "$rf" /tool/prepare_raven.sh >/tmp/prepare-models.log 2>&1 & models=$!
wait "$sim"
cleanup_login
trap - EXIT
wait "$scene"
wait "$build" || { tail -40 /tmp/robot-build.log; exit 1; }
echo "AirStack and MIGHTY built"
wait "$models" || { tail -40 /tmp/prepare-models.log; exit 1; }
echo "Models prepared"
if [[ "$WAIT_FOR_REVISION" = 1 ]]; then
    echo "Waiting for evaluated revision"
    for i in $(seq 1 300); do test -s /tmp/eval-revision && break; sleep 5; done
    rev=$(cat /tmp/eval-revision)
    [[ "$rev" =~ ^[a-f0-9]{40}$ ]]
    git fetch -q origin UAV-ON
    git merge-base --is-ancestor "$rev" FETCH_HEAD
    git checkout -q --detach "$rev"
fi
export AIRLAB_STORAGE_USER AIRLAB_STORAGE_PASS AIRLAB_STORAGE_HOST
exec bash osmo/uavon/batch.sh
