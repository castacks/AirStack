"""Observe two products over two static startup steps without scoring geometry."""

import argparse
from hashlib import sha256
import json
import os
from pathlib import Path
import sys
import time
import traceback


PHYSICS = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(PHYSICS / folder) for folder in ("kit-evidence", "kit-bootstrap", "render-provenance")]
from finalize import write_report
from product_witness import completion_record, writer_receipt

NAMES = ("T13Geometry", "T22Distractor")


def save(path, data):
    path.write_text(json.dumps(data, indent=2, sort_keys=True, default=str, allow_nan=False) + "\n")


def observe(app, output, stage_file):
    from isaacsim.core.api import World
    from isaacsim.core.utils.render_product import get_camera_prim_path, get_resolution
    import omni.graph.core as og
    import omni.replicator.core as rep
    import omni.syntheticdata._syntheticdata as native_sd
    import omni.usd
    from pxr import Usd, UsdGeom, UsdRender
    from readiness import DEPTH, INSTANCE, payload_status, writer_packet
    from verify import FIXTURE, require

    context = omni.usd.get_context()
    require(context.open_stage(str(stage_file)), "failed to open frozen static stage")
    app.update()
    stage = context.get_stage()
    require(stage.GetRootLayer().realPath == str(stage_file), "wrong effective root stage")
    before = stage.GetRootLayer().ExportToString()
    fixture = json.loads(FIXTURE.read_bytes())
    camera = fixture["camera_prim"]
    size = [fixture["intrinsics"][key] for key in ("width", "height")]

    def geometry_state():
        target = stage.GetPrimAtPath(fixture["target_prim"])
        cache = UsdGeom.XformCache(Usd.TimeCode.Default())
        return {"vertices": [list(point) for point in UsdGeom.Mesh(target).GetPointsAttr().Get()],
                "target_pose": [list(row) for row in cache.GetLocalToWorldTransform(target)],
                "camera_pose": [list(row) for row in cache.GetLocalToWorldTransform(stage.GetPrimAtPath(camera))]}

    initial_geometry = geometry_state()
    # Keep transient simulation setup and product definitions outside the root layer.
    stage.SetEditTarget(Usd.EditTarget(stage.GetSessionLayer()))
    world = World(physics_dt=.1, rendering_dt=.1, stage_units_in_meters=1.0)
    world.reset()
    products = []
    writers = []
    subscription = None
    steps = []
    active = None
    rep.orchestrator.set_capture_on_play(False)
    synthetic = native_sd.acquire_syntheticdata_interface()

    def dispatcher_sample():
        dispatcher = og.get_node_by_path("/Render/PostProcess/SDGPipeline/PostProcessDispatcher")
        require(dispatcher and dispatcher.is_valid(), "native postprocess dispatcher missing")
        return {
            "ns": time.monotonic_ns(),
            "paths": [str(path) for path in dispatcher.get_attribute("outputs:renderProductPaths").get()],
            "reference": [int(dispatcher.get_attribute(f"outputs:referenceTime{key}").get())
                          for key in ("Numerator", "Denominator")],
        }

    def on_frame(event):
        if active is None:
            return
        dispatched = time.monotonic_ns()
        try:
            record = completion_record(event.payload, dispatched, synthetic.parse_rendered_simulation_event)
            active["events"].append(dict(decoded=record, raw=event.payload.get_dict()))
        except Exception as error:
            active["callback_errors"].append(f"NEW_FRAME: {type(error).__name__}: {error}")

    class QualificationWriter(rep.Writer):
        def initialize(self, sensor, product_path):
            self.sensor = sensor
            self.product_path = product_path
            self.data_structure = "legacy"
            params = {"colorize": False} if sensor == INSTANCE else {}
            self.add_annotator(rep.AnnotatorRegistry.get_annotator(sensor, init_params=params), name=sensor)
            self.add_annotator(rep.AnnotatorRegistry.get_annotator("ReferenceTime"), name="ReferenceTime")

        def write(self, data):
            if active is None:
                return
            arrived = time.monotonic_ns()
            try:
                self.packet = data
                packet = writer_packet(data, self.sensor)
                status = payload_status(packet, "float32" if self.sensor == DEPTH else "uint32")
                metadata = {key: {"camera": str(row["camera"]), "resolution": [int(v) for v in row["resolution"]]}
                            for key, row in data.items() if key.startswith("rp_")}
                active["packets"].append({"arrival_ns": arrived, "sensor": self.sensor,
                                          "intended_product": self.product_path, "receipt": writer_receipt(self),
                                          "payload": status, "metadata": metadata})
                active["dispatcher"].append(dispatcher_sample())
            except Exception as error:
                active["callback_errors"].append(f"writer {self.sensor}: {type(error).__name__}: {error}")
            finally:
                self.packet = {}

    try:
        config = {"stage": str(stage_file), "stage_sha256": sha256(stage_file.read_bytes()).hexdigest(),
                  "camera": camera, "resolution": size, "products": []}
        for name in NAMES:
            product = rep.create.render_product(camera, size, force_new=True, name=name)
            products.append(product)
            path = str(product.path)
            prim = stage.GetPrimAtPath(path)
            config["products"].append(dict(name=name, path=path, valid=bool(prim),
                                            type=str(prim.GetTypeName()) if prim else None,
                                            is_render_product=bool(prim and prim.IsA(UsdRender.Product)),
                                            camera=str(get_camera_prim_path(path)),
                                            resolution=[int(value) for value in get_resolution(path)]))
        config["render_products"] = sorted(str(prim.GetPath()) for prim in stage.TraverseAll()
                                           if prim.IsActive() and prim.IsA(UsdRender.Product))
        save(output / "configuration.json", config)

        for product_index, product in enumerate(products):
            path = str(product.path)
            for sensor_index, sensor in enumerate((DEPTH, INSTANCE)):
                name = f"T22Product{product_index}Sensor{sensor_index}Writer"
                rep.WriterRegistry.register(type(name, (QualificationWriter,), {}))
                writer = rep.WriterRegistry.get(name)
                writer.initialize(sensor, path)
                writer.attach([path])
                writers.append(writer)
        subscription = context.get_rendering_event_stream().create_subscription_to_pop_by_type(
            int(omni.usd.StageRenderingEventType.NEW_FRAME), on_frame)

        for _ in range(2):
            active = {"events": [], "packets": [], "dispatcher": [], "callback_errors": [],
                      "begin_ns": time.monotonic_ns()}
            steps.append(active)
            try:
                rep.orchestrator.step(rt_subframes=1, pause_timeline=True, delta_time=.1, wait_for_render=True)
                active["dispatcher"].append(dispatcher_sample())
            finally:
                active["end_ns"] = time.monotonic_ns()
                active = None
                save(output / "steps.json", steps)
        save(output / "scene-check.json", {"root_layer_equal": before == stage.GetRootLayer().ExportToString(),
                                           "stage_sha256": sha256(stage_file.read_bytes()).hexdigest(),
                                           "geometry_before": initial_geometry, "geometry_after": geometry_state(),
                                           "steps": len(steps)})
    finally:
        subscription = None
        for writer in writers:
            writer.detach()
        for product in products:
            product.destroy()


def main():
    from bootstrap import FRESH, KIT_CONFIG, check_runtime, check_worker

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--approval", required=True)
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    report = dict(schema="M11-SIL-T19/bootstrap-v1", mode="--smoke", approval=args.approval,
                  run_id=args.run_id, uid=os.getuid(), gid=os.getgid(), filesystem="FAIL", python_kit="NOT_RUN",
                  usd_imports="NOT_VERIFIED", authored_stage="NOT_VERIFIED", usd_version=None, stage_sha256=None,
                  native_acquisition="NOT_RUN", error=None)
    app = None
    try:
        check_worker(args.output)
        report["filesystem"] = "PASS"
        report["python_kit"] = "FAIL"
        sys.argv[:] = sys.argv[:1]
        from isaacsim import SimulationApp

        app = SimulationApp(KIT_CONFIG)
        report["python_kit"] = "PASS"
        report["usd_version"] = check_runtime(app)
        stage = FRESH / "stage.usda"
        report["stage_sha256"] = sha256(stage.read_bytes()).hexdigest()
        report["usd_imports"] = report["authored_stage"] = "PASS"
        observe(app, args.output, stage)
    except Exception as error:
        report["error"] = f"{type(error).__name__}: {error}"
        traceback.print_exc()
        raise
    finally:
        try:
            if report["filesystem"] == "PASS":
                write_report(args.output, report)
        finally:
            if app is not None:
                app.close()


if __name__ == "__main__":
    main()
