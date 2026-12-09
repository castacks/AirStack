"""Capture an isolated two-condition Isaac Replicator scene using the installed app."""

import argparse
from hashlib import sha256
import json
from pathlib import Path
import sys
import time

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent / "render-provenance"))
sys.path[:0] = [str(HERE.parents[1] / name) for name in ("static-isaac-annotator-r3", "static-isaac-recorder-r2")]
from product_witness import completion_record, writer_receipt
from readiness import writer_packet

CAMERA = "/World/ReceiptCamera"
RESOLUTION = (33, 25)
SENSORS = {"rgb": "uint8", "distance_to_image_plane": "float32", "instance_id_segmentation": "uint32"}


def save(path, data):
    path.write_text(json.dumps(data, indent=2, sort_keys=True, allow_nan=False, default=str) + "\n")


def capture(app, output):
    import numpy as np
    import omni.graph.core as og
    import omni.replicator.core as rep
    import omni.syntheticdata._syntheticdata as native_sd
    import omni.usd
    from pxr import Usd
    from isaacsim.core.utils.render_product import get_camera_prim_path, get_resolution

    manager = app.app.get_extension_manager()
    forbidden = ("isaacsim.ros2.bridge", "pegasus.simulator", "omni.kit.livestream.core")
    if any(manager.get_enabled_extension_id(name) for name in forbidden):
        raise RuntimeError("operational extension enabled in capture process")
    context = omni.usd.get_context()
    decoder = native_sd.acquire_syntheticdata_interface().parse_rendered_simulation_event
    rep.orchestrator.set_capture_on_play(False)

    for condition in ("present", "absent"):
        destination = output / condition
        destination.mkdir()
        scene = HERE / f"{condition}.usda"
        if not context.open_stage(str(scene)):
            raise RuntimeError(f"Stage open failed: {condition}")
        app.update()
        stage = context.get_stage()
        if stage.GetRootLayer().realPath != str(scene):
            raise RuntimeError("Stage root mismatch")
        source_layers = {Path(layer.realPath).name: sha256(Path(layer.realPath).read_bytes()).hexdigest()
                         for layer in stage.GetUsedLayers() if layer.realPath}
        stage.SetEditTarget(Usd.EditTarget(stage.GetSessionLayer()))
        product = rep.create.render_product(CAMERA, RESOLUTION, force_new=True, name=f"T58_{condition}")
        product_path = str(product.path)
        save(destination / "scene.json", {
            "condition": condition, "root_layer": scene.name, "layers": source_layers,
            "product": product_path, "camera": str(get_camera_prim_path(product_path)),
            "resolution": [int(value) for value in get_resolution(product_path)],
            "isaac_version": Path("/isaac-sim/VERSION").read_text().strip(),
            "usd_version": list(Usd.GetVersion()),
        })
        active = None

        def rendered(event):
            if active is not None:
                stamp = time.monotonic_ns()
                active["events"].append(completion_record(event.payload, stamp, decoder))

        def dispatcher():
            node = og.get_node_by_path("/Render/PostProcess/SDGPipeline/PostProcessDispatcher")
            if not node or not node.is_valid():
                raise ValueError("native dispatcher not ready")
            return {
                "products": [str(path) for path in node.get_attribute("outputs:renderProductPaths").get()],
                "reference": [int(node.get_attribute(f"outputs:referenceTime{part}").get())
                              for part in ("Numerator", "Denominator")],
            }

        class FrameWriter(rep.Writer):
            def initialize(self):
                self.data_structure = "legacy"
                for name in (*SENSORS, "ReferenceTime"):
                    params = {"colorize": False} if name == "instance_id_segmentation" else {}
                    self.add_annotator(rep.AnnotatorRegistry.get_annotator(name, init_params=params), name=name)

            def write(self, data):
                if active is None:
                    return
                self.packet = data
                try:
                    record = {
                        "arrival_ns": time.monotonic_ns(), "writer": writer_receipt(self),
                        "dispatcher": dispatcher(), "sensors": {},
                        "metadata": {key: {"camera": str(value["camera"]), "resolution": list(value["resolution"])}
                                     for key, value in data.items() if key.startswith("rp_")},
                    }
                    number = len(active["packets"])
                    for name, dtype in SENSORS.items():
                        packet = writer_packet(data, name)
                        array = packet.array
                        if array is None or array.dtype.name != dtype or not array.size:
                            raise ValueError(f"Missing or malformed {name}")
                        path = destination / f'{active["index"]}-{number}-{name}.npy'
                        np.save(path, array, allow_pickle=False)
                        record["sensors"][name] = {
                            "path": path.name, "sha256": sha256(path.read_bytes()).hexdigest(),
                            "reference": packet.reference, "dtype": dtype, "shape": list(array.shape),
                            "labels": packet.labels,
                        }
                    active["packets"].append(record)
                except Exception as error:
                    active["errors"].append(f"{type(error).__name__}: {error}")
                finally:
                    self.packet = {}

        writer_type = type(f"T58_{condition}_writer", (FrameWriter,), {})
        rep.WriterRegistry.register(writer_type)
        writer = rep.WriterRegistry.get(writer_type.__name__)
        writer.initialize()
        writer.attach([product_path])
        subscription = context.get_rendering_event_stream().create_subscription_to_pop_by_type(
            int(omni.usd.StageRenderingEventType.NEW_FRAME), rendered)
        steps = []
        try:
            for index in range(5):
                active = {"index": index, "begin_ns": time.monotonic_ns(),
                          "events": [], "packets": [], "errors": []}
                steps.append(active)
                try:
                    rep.orchestrator.step(rt_subframes=1, pause_timeline=True, delta_time=0.1,
                                          wait_for_render=True)
                finally:
                    active["end_ns"] = time.monotonic_ns()
                    active = None
                    save(destination / "steps.json", steps)
        finally:
            subscription = None
            writer.detach()
            product.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    args.output.mkdir()
    sys.argv[:] = sys.argv[:1]
    from isaacsim import SimulationApp

    app = SimulationApp({
        "headless": True, "renderer": "RaytracedLighting", "disable_viewport_updates": True,
        "multi_gpu": False, "sync_loads": True,
        "extra_args": ["--portable-root", str(args.output.parent / "kit"),
                       "--/app/extensions/registryEnabled=false"],
    })
    try:
        capture(app, args.output)
    finally:
        app.close()


if __name__ == "__main__":
    main()
