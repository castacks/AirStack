"""Retain live USD layer differences and check the effective static scene."""

from copy import deepcopy
from hashlib import sha256
import json


CAMERA = "/World/ReceiptCamera"
TARGET = "/World/ReceiptTarget"
TRANSLATION = "xformOp:translate"


def sha_text(text):
    return sha256(text.encode()).hexdigest()


def info(spec):
    return {key: str(spec.GetInfo(key)) for key in sorted(spec.ListInfoKeys())}


def layer_fields(layer):
    from pxr import Sdf

    paths = []
    layer.Traverse(Sdf.Path.absoluteRootPath, paths.append)
    return {str(path): info(layer.GetObjectAtPath(path)) for path in paths}


def effective_world(stage):
    from pxr import Usd

    result = {}
    for prim in stage.TraverseAll():
        path = str(prim.GetPath())
        if path != "/World" and not path.startswith("/World/"):
            continue
        props = {}
        for prop in prim.GetAuthoredProperties():
            metadata = {k: str(v) for k, v in prop.GetAllAuthoredMetadata().items() if k != "default"}
            if isinstance(prop, Usd.Relationship):
                props[prop.GetName()] = {"targets": [str(v) for v in prop.GetTargets()], "metadata": metadata}
            else:
                props[prop.GetName()] = {"value": str(prop.Get()), "metadata": metadata,
                                         "samples": prop.GetTimeSamples(),
                                         "connections": [str(v) for v in prop.GetConnections()]}
        result[path] = {"type": str(prim.GetTypeName()), "active": prim.IsActive(),
                        "metadata": {k: str(v) for k, v in prim.GetAllAuthoredMetadata().items()}, "props": props}
    return result


def runtime_prim(path, type_name):
    if path == "/Render" or path.startswith("/Render/"):
        return True
    if path == "/physicsScene":
        return type_name == "PhysicsScene"
    if path.startswith("/physicsScene/"):
        return type_name in {"Material", "Shader", "Scope"}
    return path.startswith("/OmniverseKit_") and type_name == "Camera"


class SceneWitness:
    def __init__(self, source):
        from pxr import Sdf, Usd

        self.source = source
        self.source_hash = sha256(source.read_bytes()).hexdigest()
        baseline = Sdf.Layer.OpenAsAnonymous(str(source))
        self.root = layer_fields(baseline)
        self.world = effective_world(Usd.Stage.Open(baseline))

    def record(self, stage, folder, label, distance):
        from pxr import UsdGeom

        root = stage.GetRootLayer()
        root_text = root.ExportToString()
        session_text = stage.GetSessionLayer().ExportToString()
        (folder / f"root-{label}.usda").write_text(root_text)
        (folder / f"session-{label}.usda").write_text(session_text)
        actual = layer_fields(root)
        differences = {path: {"authored": self.root.get(path), "runtime": actual.get(path)}
                       for path in sorted(self.root.keys() | actual.keys()) if self.root.get(path) != actual.get(path)}
        world = effective_world(stage)
        translation = world.get(TARGET, {}).get("props", {}).get(TRANSLATION, {}).get("value")
        expected = deepcopy(self.world)
        expected[TARGET]["props"][TRANSLATION]["value"] = f"(0, {distance - 15}, 0)"
        primitives = {str(prim.GetPath()): str(prim.GetTypeName()) for prim in stage.TraverseAll() if prim.IsActive()}
        errors = []
        meters = UsdGeom.GetStageMetersPerUnit(stage)
        axis = str(UsdGeom.GetStageUpAxis(stage))
        if (root.realPath != str(self.source) or sha256(self.source.read_bytes()).hexdigest() != self.source_hash
                or meters != 1 or axis != "Z" or root.subLayerPaths or stage.GetSessionLayer().subLayerPaths):
            errors.append("wrong frozen root file, units, axis or layer stack")
        if world != expected:
            errors.append("unexplained effective World property or geometry change")
        extra = {path: kind for path, kind in primitives.items() if path not in self.world}
        unexpected = [path for path, kind in extra.items() if not runtime_prim(path, kind)]
        if unexpected:
            errors.append(f"unrecognized composed prims outside the frozen scene: {unexpected}")
        for path, change in differences.items():
            if path == "/":
                changed_keys = {k for k in change["authored"].keys() | change["runtime"].keys()
                                if change["authored"].get(k) != change["runtime"].get(k)}
                # The pinned World writes this exact rate for rendering_dt=.1.
                if changed_keys != {"timeCodesPerSecond"} or stage.GetTimeCodesPerSecond() != 10:
                    errors.append(f"unexplained stage metadata change: {sorted(changed_keys)}")
            else:
                prim = path.split(".", 1)[0]
                if change["authored"] is not None or prim not in extra or not runtime_prim(prim, extra[prim]):
                    errors.append(f"unexplained authored root edit: {path}")
        if stage.GetTimeCodesPerSecond() != 10:
            errors.append("effective USD time codes per second differ from frozen World initialization")
        all_renderables = [str(prim.GetPath()) for prim in stage.Traverse() if prim.IsA(UsdGeom.Gprim)]
        if all_renderables != [TARGET]:
            errors.append(f"unexpected renderable geometry: {all_renderables}")
        report = {"authored_sha256": self.source_hash, "root_sha256": sha_text(root_text),
                  "session_sha256": sha_text(session_text), "root_differences": differences,
                  "world": world, "extra_prims": extra, "distance_m": distance,
                  "target_translation": translation, "time_codes_per_second": stage.GetTimeCodesPerSecond(),
                  "errors": errors}
        (folder / f"scene-{label}.json").write_text(json.dumps(report, indent=2, sort_keys=True) + "\n")
        return report


def require_scene(before, after=None):
    if before["errors"]:
        raise ValueError(before["errors"][0])
    if after is not None:
        require_scene(after)
        if before["world"] != after["world"] or before["root_sha256"] != after["root_sha256"]:
            raise ValueError("effective World or authored runtime root changed within the capture bracket")
