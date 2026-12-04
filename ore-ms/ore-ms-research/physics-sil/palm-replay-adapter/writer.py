"""Author a single PALM revision, then attach its layer to a scratch stage."""
import struct

from pxr import Gf, Sdf, Usd, UsdGeom

from contract import FIELD, HEADER, ROOT, words_to_bytes


def author(prim, schema, data, ordinal):
    arrays = {"indices": Gf.Vec3i, "points": Gf.Vec3d}
    for name, kind in schema.items():
        if name == "values":
            raw = words_to_bytes(data["words"])
            value = struct.unpack(f"<{len(raw) // 4}f", raw)
        elif name in arrays:
            value = [arrays[name](*row) for row in data[name]]
        else:
            value = data[name]
        attr = prim.CreateAttribute(f"palm:{name}", getattr(Sdf.ValueTypeNames, kind), custom=True)
        if not attr.Set(value, Usd.TimeCode(ordinal)):
            raise RuntimeError(f"cannot author revision attribute {attr.GetPath()}")


def attach(stage, candidate):
    layer = Sdf.Layer.CreateAnonymous("palm-revision.usda")
    staging = Usd.Stage.Open(layer)
    ordinal = candidate["header"]["ordinal"]
    root = UsdGeom.Xform.Define(staging, ROOT).GetPrim()
    author(root, HEADER, candidate["header"], ordinal)
    for name, field in candidate["fields"].items():
        prim = UsdGeom.Xform.Define(staging, f"{ROOT}/{name}").GetPrim()
        author(prim, FIELD, field, ordinal)
    stage.GetSessionLayer().subLayerPaths = [layer.identifier]
    return layer
