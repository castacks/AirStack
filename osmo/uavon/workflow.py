"""Render one static UAV-ON 1.0 scene per AirStack workspace."""

import argparse
import json
import subprocess
from pathlib import Path

import yaml

root = Path(__file__).resolve().parent
stack = root.parents[1]
scenes = json.loads((stack / "simulation/ms-airsim/uavon/checksums.json").read_text())


def render(scene, revision, wait=False, prior_collisions=()):
    task = dict(
        name="workspace",
        lead=True,
        privileged=True,
        image="airlab-docker.andrew.cmu.edu/airstack/airstack-osmo-workspace:latest",
        command=["bash"],
        args=["/tmp/uavon/bootstrap.sh"],
        files=[
            dict(path="/tmp/uavon/" + name, contents=(root / name).read_text())
            for name in ("bootstrap.sh", "nas_known_hosts")
        ],
        environment=dict(
            RUN_ID="{{workflow_id}}",
            SCENE=scene,
            PRIOR_COLLISIONS=" ".join(map(str, sorted(set(prior_collisions)))),
            STACK_REV=revision,
            WAIT_FOR_REVISION=str(int(wait)),
            NVIDIA_DRIVER_CAPABILITIES="all",
        ),
        credentials={
            "airlab-docker-login": dict(
                AIRLAB_REGISTRY_USER="username", AIRLAB_REGISTRY_PASS="password"
            ),
            "airlab-storage": dict(
                AIRLAB_STORAGE_USER="username",
                AIRLAB_STORAGE_PASS="password",
                AIRLAB_STORAGE_HOST="host",
            ),
        },
    )
    return dict(
        workflow=dict(
            name="raven-static-" + scene.lower(),
            groups=[dict(name="eval", tasks=[task])],
            resources=dict(
                default=dict(
                    platform="rtxpro5000", gpu=2, cpu=16, memory="96Gi", storage="400Gi"
                )
            ),
            timeout=dict(exec_timeout="100h"),
        )
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("scene", choices=sorted(scenes))
    p.add_argument("--wait-for-revision", action="store_true")
    p.add_argument("--prior-collisions", nargs="+", type=int, default=[])
    args = p.parse_args()
    revision = subprocess.check_output(
        ["git", "rev-parse", "HEAD"], cwd=stack, text=True
    ).strip()
    print(
        yaml.safe_dump(
            render(args.scene, revision, args.wait_for_revision, args.prior_collisions),
            sort_keys=False,
        )
    )
