"""Convert AirStack's Iris USD to a self-contained glTF for Foxglove."""

import sys
from pathlib import Path

import numpy as np
import trimesh
from pxr import Usd, UsdGeom


def export(path):
    asset = (
        Path(__file__).resolve().parents[2]
        / "isaac-sim/assets/robots/iris_with_sensors.robot.usd"
    )
    stage = Usd.Stage.Open(str(asset))
    cache = UsdGeom.XformCache()
    base = stage.GetPrimAtPath("/Root/drone/base_link")
    inv = cache.GetLocalToWorldTransform(base).GetInverse()
    scene = trimesh.Scene()
    for prim in Usd.PrimRange(base):
        if not prim.IsA(UsdGeom.Mesh) or "ViewportCameraMesh" in str(prim.GetPath()):
            continue
        mesh = UsdGeom.Mesh(prim)
        vertices = np.asarray(mesh.GetPointsAttr().Get())
        transform = np.asarray(cache.GetLocalToWorldTransform(prim) * inv)
        points = vertices @ transform[:3, :3] + transform[3, :3]
        # glTF uses Y up. Foxglove rotates into ROS FLU.
        points = points[:, [0, 2, 1]] * [1, 1, -1]
        indices = np.asarray(mesh.GetFaceVertexIndicesAttr().Get())
        faces = []
        start = 0
        for n in mesh.GetFaceVertexCountsAttr().Get():
            faces.extend(
                (indices[start], indices[j], indices[j + 1])
                for j in range(start + 1, start + n - 1)
            )
            start += n
        part = trimesh.Trimesh(vertices=points, faces=faces, process=False)
        part.visual.vertex_colors = (
            [50, 99, 152, 255] if "rotor" in str(prim.GetPath()) else [92, 94, 98, 255]
        )
        scene.add_geometry(part)
    if len(scene.geometry) < 5:
        raise ValueError("Iris geometry missing from USD")
    print("Iris dimensions (m)", scene.extents)
    path.write_bytes(scene.export(file_type="glb"))


if __name__ == "__main__":
    export(Path(sys.argv[1]))
