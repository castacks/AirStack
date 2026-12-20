"""Attach bounded NVIDIA Flow effects to a CityKit stage at launch.

Selection and USD authoring also run with ordinary OpenUSD. The only Kit
dependency is in enable_flow(), invoked once for a nonempty selection.
"""
import json
from math import hypot, isfinite
from pathlib import Path
from random import Random

from pxr import Gf, Sdf, Usd, UsdGeom

ROOT = "/World/DisasterWorldFire"
PRESET = Path(__file__).resolve().with_name("flow_settings.usda")
DEFAULT_SITES = 2
DEFAULT_BLOCKS = 4096


def _select(data, limit):
    """Prefer hot openings, then maximize coverage across distinct buildings."""
    if data.get("version") != 1:
        raise ValueError("Unknown dw_fire metadata version")
    candidates = []
    for s in data["sites"]:
        x, y, z = s["xyz"]
        if not all(map(isfinite, (x, y, z))):
            raise ValueError("Invalid fire source position")
        if s["kind"] == "opening":
            nx, ny = s["normal"]
            heat = s["heat"]
            if (not .50 <= heat <= 1 or not .999 <= hypot(nx, ny) <= 1.001
                    or not all(isfinite(s[k]) and s[k] > 0 for k in ("width", "height"))):
                raise ValueError("Invalid opening in dw_fire")
        elif s["kind"] == "vehicle":
            heat = .81
        else:
            raise ValueError("Unknown fire source kind")
        key = f"{data['seed']}/{s['site']}/{s.get('region', 0)}"
        score = heat + Random(key + "/rank").uniform(-.075, .075)
        candidates.append((-score, key, s))
    chosen = []
    used = set()
    for repeat in (False, True):
        for _, key, s in sorted(candidates, key=lambda row: row[:2]):
            if len(chosen) >= limit:
                return chosen
            if (s["site"] in used) != repeat:
                continue
            # Keep plumes apart. An upper floor above the same shaft is
            # cheaper and more coherent as one plume.
            x, y, _ = s["xyz"]
            if any(hypot(x - q["xyz"][0], y - q["xyz"][1]) < 10. for _, q in chosen):
                continue
            chosen.append((key, s))
            used.add(s["site"])
    return chosen


def _boxes(key, source):
    """The urban benchmark used a row of hot jets across each window head."""
    x, y, z = source["xyz"]
    if source["kind"] == "vehicle":
        # Keep the baseline suburban flame + cold smoke pair small enough
        # for a gutted vehicle. No fixed road offsets on sloping terrain.
        yield (x, y, z + .85), (.82, .82, .58), (0., 0., 1.3), .85, True
        yield (x, y, z + 1.45), (.75, .75, .48), (0., 0., 1.), .75, False
        return
    rng = Random(key + "/window")
    w, h, heat = source["width"], source["height"], source["heat"]
    nx, ny = source["normal"]
    n = min(3, max(1, int(w / .38)))
    for i in range(n):
        along = w * ((i + .5) / n - .5)
        position = (x + .42 * nx - along * ny, y + .42 * ny + along * nx,
                    z + h * rng.uniform(.16, .38))
        hw = min(.40, .675 * w / n)
        size = (hw, hw, min(.16 + .22 * heat, .34 * h))
        velocity = (.9 * nx * rng.uniform(.7, 1.3), .9 * ny * rng.uniform(.7, 1.3),
                    2.6 * rng.uniform(.85, 1.2))
        scale = .44 * (.6 + .7 * heat) * rng.uniform(.75, 1.25)
        yield position, size, velocity, scale, True


def _overlay(chosen, transform, blocks):
    """Build the complete layer before attaching it to the running scene."""
    overlay = Usd.Stage.CreateInMemory("dw-fire.usda")
    overlay.OverridePrim("/World")
    settings = Sdf.Layer.FindOrOpen(str(PRESET))
    if not settings or not Sdf.CopySpec(settings, "/Fire", overlay.GetRootLayer(), ROOT):
        raise RuntimeError("Failed to load DisasterWorld Flow settings")
    render = overlay.GetPrimAtPath(ROOT + "/flowRender/renderSettings")
    render.GetAttribute("maxBlocks").Set(blocks)
    types = Sdf.ValueTypeNames
    count = 0
    for i, (key, source) in enumerate(chosen):
        for j, (position, size, velocity, scale, hot) in enumerate(_boxes(key, source)):
            prim = overlay.DefinePrim(f"{ROOT}/site_{i:03d}_{j}", "FlowEmitterBox")
            attrs = (
                ("layer", types.Int, 3),
                ("enabled", types.Bool, True),
                ("position", types.Float3, Gf.Vec3f(transform.Transform(Gf.Vec3d(*position)))),
                ("halfSize", types.Float3, Gf.Vec3f(*size)),
                ("velocity", types.Float3, Gf.Vec3f(transform.TransformDir(Gf.Vec3d(*velocity)))),
                ("velocityIsWorldSpace", types.Bool, True),
                ("coupleRateFuel", types.Float, 2.),
                ("coupleRateSmoke", types.Float, 2.),
                ("fuel", types.Float, .35 * scale if hot else 0.),
                ("smoke", types.Float, (.85 if hot else 1.) * scale),
                ("temperature", types.Float, 1.6 if hot else 0.),
                ("coupleRateTemperature", types.Float, 2. if hot else 0.),
            )
            for name, kind, value in attrs:
                prim.CreateAttribute(name, kind, custom=False).Set(value)
            prim.CreateAttribute("userProperties:fire_source", types.String).Set(key)
            count += 1
    return overlay, count


def enable_flow(blocks):
    """Set the renderer pool as well as the FlowRenderSettingsParams prim."""
    import carb
    import omni.kit.app
    manager = omni.kit.app.get_app().get_extension_manager()
    if not manager.is_extension_enabled("omni.flowusd"):
        manager.set_extension_enabled_immediate("omni.flowusd", True)
    if not manager.is_extension_enabled("omni.flowusd"):
        raise RuntimeError("Enable omni.flowusd or set simulation.fire.max_sites to 0")
    settings = carb.settings.get_settings()
    for name in ("enabled", "rayTracedReflectionsEnabled", "rayTracedTranslucencyEnabled", "pathTracingEnabled"):
        settings.set_bool("/rtx/flow/" + name, True)
    settings.set_int("/rtx/flow/maxBlocks", blocks)


def attach(stage, *, max_sites=DEFAULT_SITES, max_blocks=DEFAULT_BLOCKS, activate=enable_flow):
    """Add fire once in the session layer, with no changes to the dataset.

    Pass activate=None to inspect the authored layer offline with OpenUSD.
    Coordinates are already in the environment root's metre frame.
    """
    if type(max_sites) is not int or max_sites < 0 or type(max_blocks) is not int or max_blocks <= 0:
        raise ValueError("Expected nonnegative integer max_sites and positive integer max_blocks")
    if not max_sites or stage.GetPrimAtPath(ROOT):
        return 0
    root = stage.GetPrimAtPath("/World/stage") or stage.GetDefaultPrim()
    if not root or root.GetAttribute("userProperties:disaster").Get() != "fire":
        return 0
    payload = root.GetAttribute("userProperties:dw_fire").Get()
    if not payload or root.GetChild("flow") or root.GetChild("flow_blockage"):
        return 0
    chosen = _select(json.loads(payload), max_sites)
    if not chosen:
        return 0
    if UsdGeom.GetStageUpAxis(stage) != "Z" or abs(UsdGeom.GetStageMetersPerUnit(stage) - 1.) > 1e-6:
        raise ValueError("DisasterWorld fire requires a Z-up stage in metres")
    world = stage.GetPrimAtPath("/World")
    xform = UsdGeom.XformCache()
    transform = xform.GetLocalToWorldTransform(root) * xform.GetLocalToWorldTransform(world).GetInverse()
    if (abs(transform.GetDeterminant() - 1.) > 1e-5 or
            (transform.TransformDir(Gf.Vec3d(0., 0., 1.)) - Gf.Vec3d(0., 0., 1.)).GetLength() > 1e-5):
        raise ValueError("Expected a metric environment with no pitch or roll")
    if activate is not None:
        activate(max_blocks)
    overlay, count = _overlay(chosen, transform, max_blocks)
    stage.GetSessionLayer().subLayerPaths.insert(0, overlay.GetRootLayer().identifier)
    print(f"DisasterWorld Flow: {len(chosen)} locations, {count} emitters, {max_blocks} shared blocks", flush=True)
    return count
