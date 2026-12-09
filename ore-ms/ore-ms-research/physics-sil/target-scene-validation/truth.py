"""Project scene truth directly from the authored USD with the standalone USD runtime."""

from hashlib import sha256
import json
from pathlib import Path

from pxr import Gf, Usd, UsdGeom

HERE = Path(__file__).resolve().parent
TARGET = "/World/ReceiptTarget"
CAMERA = "/World/ReceiptCamera"
WIDTH, HEIGHT = 33, 25


def hit(origin, ray, points):
    normal = Gf.Cross(points[1] - points[0], points[2] - points[0])
    denominator = Gf.Dot(normal, ray)
    if denominator >= 0:
        return None
    depth = Gf.Dot(normal, points[0] - origin) / denominator
    point = origin + depth * ray
    edges = zip(points, points[1:] + points[:1], strict=True)
    if all(Gf.Dot(Gf.Cross(b - a, point - a), normal) >= 0 for a, b in edges):
        return depth
    return None


def inspect(condition):
    scene = HERE / f"{condition}.usda"
    stage = Usd.Stage.Open(str(scene))
    if UsdGeom.GetStageMetersPerUnit(stage) != 1 or UsdGeom.GetStageUpAxis(stage) != "Z":
        raise ValueError("unexpected stage geometry units")
    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    camera = UsdGeom.Camera.Get(stage, CAMERA)
    transform = cache.GetLocalToWorldTransform(camera.GetPrim())
    settings = camera.GetCamera(Usd.TimeCode.Default())
    if (settings.projection != Gf.Camera.Perspective or settings.horizontalApertureOffset != 0
            or settings.verticalApertureOffset != 0):
        raise ValueError("only the centered perspective aperture is qualified")
    fx = settings.focalLength * WIDTH / settings.horizontalAperture
    fy = settings.focalLength * HEIGHT / settings.verticalAperture
    cx, cy = (WIDTH - 1) / 2, (HEIGHT - 1) / 2
    origin = transform.ExtractTranslation()
    near, far = settings.clippingRange.min, settings.clippingRange.max

    geometry = {}
    for prim in stage.Traverse():
        if not prim.IsA(UsdGeom.Mesh):
            continue
        mesh = UsdGeom.Mesh(prim)
        if list(mesh.GetFaceVertexCountsAttr().Get()) != [4]:
            raise ValueError("only planar quads are qualified in this fixture")
        matrix = cache.GetLocalToWorldTransform(prim)
        points = mesh.GetPointsAttr().Get()
        indices = mesh.GetFaceVertexIndicesAttr().Get()
        geometry[str(prim.GetPath())] = {
            "world_pose": [list(row) for row in matrix],
            "world_vertices_m": [list(matrix.Transform(Gf.Vec3d(points[i]))) for i in indices],
            "visibility": str(mesh.ComputeVisibility()),
            "single_sided": not mesh.GetDoubleSidedAttr().Get(),
        }
    target = stage.GetPrimAtPath(TARGET)
    present = bool(target and target.IsActive() and target.IsDefined())
    if present != (condition == "present") or (present and TARGET not in geometry):
        raise ValueError(f"{condition}: authored target presence mismatch")
    if any(not record["single_sided"] for record in geometry.values()):
        raise ValueError("unexpected double-sided geometry")
    surfaces = {path: [Gf.Vec3d(*point) for point in record["world_vertices_m"]]
                for path, record in geometry.items() if record["visibility"] != "invisible"}

    support, depth_rows, first_hits = [], [], []
    for y in range(HEIGHT):
        depth_row, hit_row = [], []
        for x in range(WIDTH):
            ray = transform.TransformDir(Gf.Vec3d((x - cx) / fx, (cy - y) / fy, -1))
            hits = [(z, path) for path, points in surfaces.items()
                    if (z := hit(origin, ray, points)) is not None and near <= z <= far]
            depth, path = min(hits, default=(None, None))
            if path == TARGET:
                support.append([x, y])
            depth_row.append(depth)
            hit_row.append(path)
        depth_rows.append(depth_row)
        first_hits.append(hit_row)
    if bool(support) != present:
        raise ValueError(f"{condition}: independent visibility mismatch")
    return {
        "root_layer": scene.name,
        "layers": {Path(layer.realPath).name: sha256(Path(layer.realPath).read_bytes()).hexdigest()
                   for layer in stage.GetUsedLayers() if layer.realPath},
        "camera": {"prim": CAMERA, "world_pose": [list(row) for row in transform],
                   "fx": fx, "fy": fy, "cx": cx, "cy": cy, "resolution": [WIDTH, HEIGHT],
                   "clipping_m": [near, far]},
        "target_path": TARGET, "target_present": present, "explicit_absence": not present,
        "geometry": geometry,
        "target_center_world_m": [sum(axis) / len(axis)
                                  for axis in zip(*geometry[TARGET]["world_vertices_m"])] if present else None,
        "target_pixels_xy": support,
        "target_centroid_xy": [sum(axis) / len(axis) for axis in zip(*support)] if support else None,
        "first_hit_paths": first_hits, "axial_depth_m": depth_rows,
    }


if __name__ == "__main__":
    print(json.dumps({condition: inspect(condition) for condition in ("present", "absent")},
                     indent=2, sort_keys=True, allow_nan=False))
