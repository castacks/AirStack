"""Bounded, fog-free diagnostic of native RTX export and frame association."""
from copy import deepcopy
import faulthandler
import json
import traceback
from pathlib import Path
import time

from isaacsim import SimulationApp

OUTPUT = Path("/evidence")
SIZE = (99, 25)
DRIVES = (0.0, 0.125, 0.25, 0.5, 1.0, 2.0, 8.0, 64.0, 512.0)
EXPOSURE = "/rtx/post/tonemap/exposureTime"
TONEMAP = "/rtx/post/tonemap/op"
BASE = {
    EXPOSURE: 0.01,
    TONEMAP: 1,
    "/rtx/post/tonemap/enableSrgbToGamma": False,
    "/rtx/post/tonemap/ocio/enabled": False,
    "/rtx/post/histogram/enabled": False,
    "/rtx/post/colorcorr/enabled": False,
    "/rtx/post/colorgrad/enabled": False,
    "/rtx/post/aa/op": 0,
    "/rtx/raytracing/globalVolumetricEffects/enabled": False,
}
SLOTS = (
    ("base", {}, False),
    ("exposure", {EXPOSURE: 0.04}, False),
    ("tone", {TONEMAP: 2}, False),
    ("repeat", {}, False),
    ("foreground", {}, True),
)
PRODUCTS = {"hdr": "HdrColor", "ldr": "LdrColor", "depth": "distance_to_image_plane",
            "instances": "instance_id_segmentation"}


def write_json(name, value):
    (OUTPUT / name).write_text(json.dumps(value, indent=2, sort_keys=True) + "\n")


def target(stage, name, x, z, rgb):
    from pxr import Gf, Sdf, UsdGeom, UsdShade

    path = f"/Probe/{name}"
    mesh = UsdGeom.Mesh.Define(stage, path)
    mesh.CreatePointsAttr([(x - .4, -.6, z), (x + .4, -.6, z),
                           (x + .4, .6, z), (x - .4, .6, z)])
    mesh.CreateFaceVertexCountsAttr([4])
    mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    mesh.CreateSubdivisionSchemeAttr("none")
    mat = UsdShade.Material.Define(stage, f"{path}/Material")
    shader = UsdShade.Shader.Define(stage, f"{path}/Material/Preview")
    shader.CreateIdAttr("UsdPreviewSurface")
    shader.CreateInput("diffuseColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(0))
    shader.CreateInput("emissiveColor", Sdf.ValueTypeNames.Color3f).Set(Gf.Vec3f(*rgb))
    mat.CreateSurfaceOutput().ConnectToSource(shader.ConnectableAPI(), "surface")
    UsdShade.MaterialBindingAPI.Apply(mesh.GetPrim()).Bind(mat)
    return mesh


def attach(rep, product):
    writers = {}
    for label, annotator in PRODUCTS.items():
        class PacketWriter(rep.Writer):
            def __init__(self):
                self.data_structure = "legacy"
                self.packets = []
                params = {"colorize": False} if annotator == PRODUCTS["instances"] else {}
                self.add_annotator(rep.AnnotatorRegistry.get_annotator(annotator, init_params=params),
                                   name=annotator)
                self.add_annotator(rep.AnnotatorRegistry.get_annotator("ReferenceTime"), name="ReferenceTime")

            def write(self, data):
                self.packets.append((time.monotonic_ns(), deepcopy(data)))

        PacketWriter.__name__ = f"T04{label.title()}Writer"
        rep.WriterRegistry.register(PacketWriter)
        writer = rep.WriterRegistry.get(PacketWriter.__name__)
        writer.initialize()
        writer.attach([str(product.path)])
        writers[label] = writer
    return writers


def record_packets(slot, writers, witness):
    result = {}
    for label, writer in writers.items():
        entries = []
        for index, (observed_ns, packet) in enumerate(writer.packets):
            payload = packet.get(PRODUCTS[label])
            array = payload.get("data") if isinstance(payload, dict) else payload
            info = payload.get("info", {}) if isinstance(payload, dict) else {}
            clock = packet.get("ReferenceTime", {})
            ref = [clock.get("referenceTimeNumerator"), clock.get("referenceTimeDenominator")]
            entry = {"received_ns": observed_ns, "reference": ref, "writer_ref": packet.get("reference_time"),
                     "resolved_hex": witness.resolve(ref) if None not in ref and ref[1] > 0 else None,
                     "labels": info.get("idToLabels"), "keys": sorted(packet)}
            if array is not None:
                file = f"{slot}-{label}-{index}.raw"
                (OUTPUT / file).write_bytes(array.tobytes())
                entry.update({"file": file, "shape": list(array.shape), "dtype": array.dtype.str})
            entries.append(entry)
        result[label] = entries
    return result


def run(app):
    import carb
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.core.api import World
    from pxr import Gf, Sdf, UsdGeom
    from witness import Witness

    manager = app.app.get_extension_manager()
    for name in ("isaacsim.ros2.bridge", "pegasus.simulator", "omni.kit.livestream.core"):
        if manager.get_enabled_extension_id(name):
            raise RuntimeError(f"operational extension enabled: {name}")
    settings = carb.settings.get_settings()
    context = omni.usd.get_context()
    stage = context.get_stage()
    UsdGeom.SetStageMetersPerUnit(stage, 1.0)
    UsdGeom.Xform.Define(stage, "/Probe")
    camera = UsdGeom.Camera.Define(stage, "/Probe/Camera")
    camera.CreateFocalLengthAttr(20)
    camera.CreateHorizontalApertureAttr(99)
    camera.CreateVerticalApertureAttr(25)
    for index, drive in enumerate(DRIVES):
        target(stage, f"Patch{index}", index - 4, -2, (drive,) * 3)
    foreground = target(stage, "Foreground", 0, -1, (.25, .5, 1.0))
    translation = foreground.AddTranslateOp()
    translation.Set(Gf.Vec3d(20, 0, 0))
    rep.orchestrator.set_capture_on_play(False)
    world = World()
    world.reset()
    timeline = omni.timeline.get_timeline_interface()
    timeline.pause()
    timeline.commit()
    product = rep.create.render_product("/Probe/Camera", SIZE, force_new=True, name="T04Probe")
    aa_token = "omni:rtx:post:aa:op"
    for path in (str(product.path), "/Render/OmniverseGlobalRenderSettings"):
        prim = stage.GetPrimAtPath(path)
        prim.CreateAttribute(aa_token, Sdf.ValueTypeNames.Token).Set("none")
    app.update()

    stage.GetRootLayer().Export(str(OUTPUT / "probe-stage.usda"))
    write_json("design.json", {"size": SIZE, "drives": DRIVES, "base": BASE, "slots": SLOTS,
                               "render_product": str(product.path), "products": PRODUCTS})
    witness = Witness(context, stage, str(product.path))
    writers = attach(rep, product)
    for slot, override, visible in SLOTS:
        for writer in writers.values():
            writer.packets.clear()
        witness.events.clear()
        before = witness.snapshot(BASE, translation)
        for key, value in (BASE | override).items():
            settings.set(key, value)
        translation.Set(Gf.Vec3d(0 if visible else 20, 0, 0))
        app.update()
        committed = witness.snapshot(BASE, translation)
        reset_begin_ns = time.monotonic_ns()
        context.reset_renderer_accumulation()
        reset_return_ns = time.monotonic_ns()
        rep.orchestrator.step(rt_subframes=1, delta_time=0.0, pause_timeline=True, wait_for_render=True)
        completed = witness.snapshot(BASE, translation)
        packets = record_packets(slot, writers, witness)
        write_json(f"{slot}.json", {"before": before, "committed": committed, "completed": completed,
                                   "reset_begin_ns": reset_begin_ns, "reset_return_ns": reset_return_ns,
                                   "events": witness.events, "packets": packets})
        print("T04_SLOT", slot, {key: len(values) for key, values in packets.items()}, flush=True)
    for writer in writers.values():
        writer.detach()
    product.destroy()


if __name__ == "__main__":
    faulthandler.dump_traceback_later(100)
    app = SimulationApp(
        {
            "headless": True, "disable_viewport_updates": True, "multi_gpu": False, "active_gpu": 0,
            "renderer": "RaytracedLighting", "anti_aliasing": 0, "sync_loads": True,
            "extra_args": ["--portable-root", "/tmp/t04/portable", "--/app/extensions/registryEnabled=false",
                           "--/app/livestream/enabled=false", "--/app/settings/persistent=false"],
        },
        experience="/isaac-sim/apps/isaacsim.exp.base.python.kit",
    )
    try:
        run(app)
        faulthandler.cancel_dump_traceback_later()
    except Exception:
        error = traceback.format_exc()
        (OUTPUT / "exception.txt").write_text(error)
        print(error, flush=True)
        raise
    finally:
        app.close()
