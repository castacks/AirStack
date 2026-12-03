"""Check the isolated Isaac Python environment without constructing a SimulationApp."""

from hashlib import sha256
import json
import math
import os
from pathlib import Path
import sys
import tempfile

RESEARCH = Path(__file__).resolve().parents[2]
FRESH = RESEARCH / "physics-sil" / "fresh-geometry"
sys.path.insert(0, str(FRESH))

from capture import HERE, RESEARCH as CAPTURE_RESEARCH
from capture_one_r3 import attach_writers
from capture_r4 import initialize_camera
from isaacsim import SimulationApp
from pxr import Usd, UsdGeom
from readiness import DEPTH, INSTANCE, writer_packet
from verify import FIXTURE, FIXTURE_SHA256, K, M04, M04_SHA256, POSE, SLOTS, STAGE_SHA256


def require(value, description):
    if not value:
        raise RuntimeError(description)


def check_configuration():
    require(HERE == FRESH and CAPTURE_RESEARCH == RESEARCH, "imports resolved outside the staged package")
    require(all(callable(item) for item in (attach_writers, initialize_camera, SimulationApp, writer_packet)),
            "required worker imports did not expose their entry points")
    stage_file = FRESH / "stage.usda"
    pins = {stage_file: STAGE_SHA256, FIXTURE: FIXTURE_SHA256, M04 / "geometry.py": M04_SHA256}
    for path, digest in pins.items():
        require(sha256(path.read_bytes()).hexdigest() == digest, f"frozen input mismatch: {path.name}")
    fixture = json.loads(FIXTURE.read_bytes())
    require(fixture == json.loads((RESEARCH / "fixture.json").read_bytes()), "launcher fixture copies differ")
    require([distance for _, distance in SLOTS] == [5, 15, 5], "wrong geometry sequence")

    stage = Usd.Stage.Open(str(stage_file))
    camera = UsdGeom.Camera.Get(stage, fixture["camera_prim"])
    quad = UsdGeom.Mesh.Get(stage, fixture["target_prim"])
    require(UsdGeom.GetStageMetersPerUnit(stage) == 1 and str(UsdGeom.GetStageUpAxis(stage)) == "Z",
            "wrong pinhole fixture units or axes")
    require(list(quad.GetFaceVertexCountsAttr().Get()) == [4] and
            list(quad.GetFaceVertexIndicesAttr().Get()) == [0, 1, 2, 3] and
            [list(point) for point in quad.GetPointsAttr().Get()] ==
            [[-2, 15, -1], [2, 15, -1], [2, 15, 3], [-2, 15, 3]],
            "wrong authored target geometry")
    width, height = (fixture["intrinsics"][key] for key in ("width", "height"))
    focal = camera.GetFocalLengthAttr().Get()
    intrinsics = [[width*focal/camera.GetHorizontalApertureAttr().Get(), 0, width/2],
                  [0, height*focal/camera.GetVerticalApertureAttr().Get(), height/2], [0, 0, 1]]
    require(intrinsics == K, "wrong authored camera intrinsics")
    pose = camera.ComputeLocalToWorldTransform(Usd.TimeCode.Default())
    require(all(abs(actual - expected) <= 64*math.ulp(10.)
                for actual_row, expected_row in zip(pose, POSE, strict=True)
                for actual, expected in zip(actual_row, expected_row, strict=True)), "wrong authored camera pose")


def check_output(output):
    signature = b"M11-SIL-T16 worker-context write/read check\n"
    with tempfile.NamedTemporaryFile(dir=output, prefix=".worker-preflight-") as probe:
        probe.write(signature)
        probe.flush()
        os.fsync(probe.fileno())
        require(Path(probe.name).read_bytes() == signature, "output-directory readback differs")


if __name__ == "__main__":
    require((os.getuid(), os.getgid()) == (1234, 1234) and set(os.getgroups()) <= {1234},
            "unexpected worker identity")
    check_configuration()
    check_output(Path("/capture-output"))
    print(json.dumps({"status": "PASS", "uid": os.getuid(), "gid": os.getgid(),
                      "python": sys.version.split()[0], "usd": Usd.GetVersion(),
                      "writer_imports": [DEPTH, INSTANCE, "ReferenceTime"],
                      "isaac_bootstrap_import": SimulationApp.__module__,
                      "frozen_configuration": "verified", "output_write_readback": "verified"},
                     sort_keys=True))
