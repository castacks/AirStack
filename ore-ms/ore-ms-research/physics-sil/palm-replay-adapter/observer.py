"""Resolve stage values without reading writer inputs or the fixture."""
from hashlib import sha256
import math
import struct

from pxr import Gf, Sdf, Usd, UsdGeom

from contract import FIELD, FIELDS, HEADER, ROOT, Rejected


def attributes(prim, schema, ordinal, layer):
    result = {}
    for name, kind in schema.items():
        attr = prim.GetAttribute(f"palm:{name}")
        tc = Usd.TimeCode(ordinal)
        if not attr or attr.GetTypeName() != getattr(Sdf.ValueTypeNames, kind):
            raise Rejected("attribute_schema")
        if attr.GetTimeSamples() != [float(ordinal)]:
            raise Rejected("exact_sample")
        stack = attr.GetPropertyStack(tc)
        if len(stack) != 1 or stack[0].layer.identifier != layer:
            raise Rejected("effective_layer")
        value = attr.Get(tc)
        if value is None:
            raise Rejected("unresolved_sample")
        if name in ("indices", "points"):
            value = [list(row) for row in value]
        elif kind.endswith("Array"):
            value = list(value)
        result[name] = value
    return result


def observe(stage):
    if not stage or stage.GetInterpolationType() != Usd.InterpolationTypeHeld:
        raise Rejected("stage_binding")
    if (UsdGeom.GetStageUpAxis(stage) != UsdGeom.Tokens.z
            or UsdGeom.GetStageMetersPerUnit(stage) != 1):
        raise Rejected("stage_units")
    layers = list(stage.GetSessionLayer().subLayerPaths)
    if len(layers) != 1:
        raise Rejected("replay_layer_count")
    layer = layers[0]
    root = stage.GetPrimAtPath(ROOT)
    if not root or {p.GetName() for p in root.GetChildren()} != set(FIELDS):
        raise Rejected("field_roster")
    marker = root.GetAttribute("palm:ordinal")
    samples = marker.GetTimeSamples() if marker else []
    if len(samples) != 1 or samples[0] not in (0., 1., 2.):
        raise Rejected("revision_key")
    ordinal = int(samples[0])
    header = attributes(root, HEADER, ordinal, layer)
    cache = UsdGeom.XformCache(Usd.TimeCode(ordinal))
    fields = {}
    for name in FIELDS:
        prim = stage.GetPrimAtPath(f"{ROOT}/{name}")
        data = attributes(prim, FIELD, ordinal, layer)
        values = data.pop("values")
        if len(values) != 6 or not all(math.isfinite(v) for v in values):
            raise Rejected("node_count_or_finite")
        payload = struct.pack("<6f", *values)
        data["words"] = [f"{word:08x}" for word in struct.unpack("<6I", payload)]
        data["node_sha256"] = sha256(payload).hexdigest()
        transform = cache.GetLocalToWorldTransform(prim)
        data["matrix"] = [list(row) for row in transform]
        data["world_points"] = [list(transform.Transform(Gf.Vec3d(*point))) for point in data["points"]]
        fields[name] = data
    return {"header": header, "time_code": ordinal, "fields": fields, "layer": layer}
