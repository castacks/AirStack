"""Live entry point. Launch only after the separate T13 authorization."""

import argparse
from collections.abc import Mapping
import json
from pathlib import Path
import shutil
import sys
import time

from verify import (FIXTURE, FIXTURE_SHA256, HERE, HEIGHT, K, RESEARCH, SLOTS,
                    STAGE_SHA256, TARGET, WIDTH, admit, check_survey, digest,
                    reference, require, write)

for directory in ("static-isaac-geometry-r4", "static-isaac-annotator-r3", "static-isaac-recorder-r2"):
    sys.path.insert(0, str(RESEARCH / directory))


def survey_stage(stage, camera, mesh, product):
    """Read the composed USD scene independently of the annotation callbacks."""
    from isaacsim.core.utils.render_product import get_camera_prim_path, get_resolution
    from pxr import Gf, Usd, UsdGeom, UsdRender

    cache = UsdGeom.XformCache(Usd.TimeCode.Default())
    products = [str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdRender.Product)]
    require(products == [product], "completion event cannot be bound to one render product")
    w, h = get_resolution(product)
    focal = camera.GetFocalLengthAttr().Get()
    require((w, h) == (WIDTH, HEIGHT) and
            camera.GetHorizontalApertureOffsetAttr().Get() == camera.GetVerticalApertureOffsetAttr().Get() == 0
            and not any("LensDistortion" in schema for schema in camera.GetPrim().GetAppliedSchemas())
            and not camera.TransformMightBeTimeVarying()
            and not mesh.TransformMightBeTimeVarying() and not mesh.GetPointsAttr().ValueMightBeTimeVarying(),
            "unsupported effective camera or time-varying geometry")
    matrix = cache.GetLocalToWorldTransform(mesh.GetPrim())
    return {
        "meters_per_unit": UsdGeom.GetStageMetersPerUnit(stage),
        "up_axis": str(UsdGeom.GetStageUpAxis(stage)),
        "renderable_prims": [str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdGeom.Gprim)],
        "camera": str(camera.GetPath()),
        "camera_product": str(get_camera_prim_path(product)),
        "render_product": product,
        "projection": str(camera.GetProjectionAttr().Get()),
        "clipping_m": [round(float(v), 7) for v in camera.GetClippingRangeAttr().Get()],
        "intrinsics_native": [[w*focal/camera.GetHorizontalApertureAttr().Get(), 0, w/2],
                              [0, h*focal/camera.GetVerticalApertureAttr().Get(), h/2], [0, 0, 1]],
        "camera_local_to_world_usd": [list(row) for row in cache.GetLocalToWorldTransform(camera.GetPrim())],
        "vertices_m": [list(matrix.Transform(Gf.Vec3d(*p))) for p in mesh.GetPointsAttr().Get()],
    }


def on_native_capture(app, output, approval, run_id):
    from capture_one_r3 import attach_writers
    from readiness import DEPTH, INSTANCE, payload_status, writer_packet
    from capture_r4 import initialize_camera
    import omni.graph.core as og
    import omni.replicator.core as rep
    import omni.timeline
    import omni.usd
    from isaacsim.core.api import World
    from pxr import Gf, Usd, UsdGeom

    manager = app.app.get_extension_manager()
    for name in ("isaacsim.ros2.bridge", "pegasus.simulator", "omni.kit.livestream.core"):
        require(not manager.get_enabled_extension_id(name), f"operational extension enabled: {name}")
    context = omni.usd.get_context()
    scene = HERE / "stage.usda"
    require(context.open_stage(str(scene)), "isolated USD stage failed to open")
    app.update()
    world = World(physics_dt=.1, rendering_dt=.1, stage_units_in_meters=1.0)

    def create_product(path, resolution):
        world.reset()
        return rep.create.render_product(path, resolution=resolution, force_new=True, name="T13Geometry")

    from isaacsim.core.utils.render_product import get_camera_prim_path, get_resolution

    stage, camera, product, intrinsics = initialize_camera(
        output, json.loads(FIXTURE.read_bytes()), scene, context.get_stage, UsdGeom.Camera.Get,
        create_product, get_camera_prim_path, get_resolution,
    )
    require(intrinsics == K, "wrong effective intrinsics")
    product_path = str(product.path)
    mesh = UsdGeom.Mesh.Get(stage, TARGET)
    stage.SetEditTarget(Usd.EditTarget(stage.GetSessionLayer()))
    translation = mesh.GetPrim().GetAttribute("xformOp:translate")
    rep.orchestrator.set_capture_on_play(False)
    timeline = omni.timeline.get_timeline_interface()
    writers = attach_writers(rep, product_path, record_receipt_time=True)
    events = []

    def observe(event):
        if event.type == 0:  # NEW_FRAME on the pinned Kit build, as observed in T04.
            payload = event.payload.get_dict()
            if "swh_frame_number" in payload:
                events.append({
                    "ns": time.monotonic_ns(), "numerator": int(payload["swh_frame_number"]),
                    "product_handle": int(payload["product_path_handle"]),
                    "status": int(payload["render_status"]), "progression": int(payload["progression"]),
                })

    subscription = context.get_rendering_event_stream().create_subscription_to_pop(observe)

    def step():
        events.clear()
        for writer in writers:
            writer.packet = {}
            writer.received_at_ns = None
        start = time.monotonic_ns()
        rep.orchestrator.step(rt_subframes=1, pause_timeline=True, delta_time=.1, wait_for_render=True)
        end = time.monotonic_ns()
        depth, instances = (writer_packet(writer.packet, kind)
                            for writer, kind in zip(writers, (DEPTH, INSTANCE), strict=True))
        arrivals = [writer.received_at_ns for writer in writers]
        return start, end, depth, instances, arrivals, list(events)

    try:
        # Two fixed startup steps at 5 m. No retry or selection among measured slots.
        translation.Set(Gf.Vec3d(0, -10, 0))
        warmups = []
        for _ in range(2):
            start, end, depth, ids, arrivals, completion = step()
            warmups.append({"begin_ns": start, "end_ns": end, "depth_reference": depth.reference,
                            "instance_reference": ids.reference, "arrivals": arrivals, "events": completion})
        write(output / "warmup.json", warmups)
        refs = [list(r) for entry in warmups for r in (entry["depth_reference"], entry["instance_reference"]) if r]
        require(refs, "startup produced no native watermark")
        watermark = max(refs, key=reference)
        write(output / "run.json", {
            "source": "isaac-native", "approval": approval, "run_id": run_id,
            "stage_sha256": STAGE_SHA256, "warmup_watermark": watermark,
            "renderer": "RaytracedLighting", "step_delta_s": .1,
            "annotators": [DEPTH, INSTANCE, "ReferenceTime"], "host_clock": "monotonic_ns",
        })
        previous, handle, previous_end = reference(watermark), None, warmups[-1]["end_ns"]
        for name, distance in SLOTS:
            folder = output / name
            folder.mkdir()
            translation.Set(Gf.Vec3d(0, distance - 15, 0))
            before = survey_stage(stage, camera, mesh, product_path)
            write(folder / "survey-before.json", before)
            check_survey(before, distance)
            start, end, depth, ids, arrivals, completion = step()
            dispatcher = og.get_node_by_path("/Render/PostProcess/SDGPipeline/PostProcessDispatcher")
            require(dispatcher and dispatcher.is_valid(), "missing completed dispatcher reference")
            raw_labels = json.loads(ids.labels) if isinstance(ids.labels, str) else ids.labels
            statuses = [payload_status(depth, "float32"), payload_status(ids, "uint32")]
            frame = {
                "step_begin_ns": start, "step_end_ns": end, "writer_arrival_ns": arrivals,
                "new_frame_events": completion, "depth_reference": depth.reference,
                "instance_reference": ids.reference, "render_product": product_path,
                "dispatcher_reference": [int(dispatcher.get_attribute(f"outputs:referenceTime{suffix}").get())
                                         for suffix in ("Numerator", "Denominator")],
                "timeline_s": timeline.get_current_time(), "payload_status": statuses,
                "id_to_labels": {str(k): v for k, v in raw_labels.items()} if isinstance(raw_labels, Mapping) else None,
            }
            write(folder / "frame.json", frame)
            write(folder / "survey-after.json", survey_stage(stage, camera, mesh, product_path))
            require(all(status["status"] == "valid" for status in statuses) and isinstance(raw_labels, Mapping),
                    "native writer packet missing or malformed")
            for packet, filename, dtype in ((depth, "depth.f32le", "<f4"), (ids, "instances.u32le", "<u4")):
                (folder / filename).write_bytes(packet.array.astype(dtype, copy=False).tobytes())
            frame["buffer_sha256"] = {filename: digest(folder / filename)
                                      for filename in ("depth.f32le", "instances.u32le")}
            write(folder / "frame.json", frame)
            previous, handle, previous_end, _, _ = admit(folder, distance, previous, handle, previous_end)
        write(output / "acquisition.json", {"status": "three_slots_admitted", "run_id": run_id})
    finally:
        del subscription
        for writer in writers:
            writer.detach()
        product.destroy()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--approval", required=True, help="recorded separate live approval identifier")
    parser.add_argument("--run-id", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    require(args.approval.strip() and args.run_id.strip(), "live approval and run identifier required")
    require(digest(HERE / "stage.usda") == STAGE_SHA256 and digest(FIXTURE) == FIXTURE_SHA256,
            "input pin mismatch")
    args.output.mkdir()
    shutil.copyfile(HERE / "stage.usda", args.output / "stage.usda")
    # Keep Kit's argument parser separate from this worker's arguments.
    sys.argv[:] = sys.argv[:1]
    from isaacsim import SimulationApp

    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting",
                         "disable_viewport_updates": True, "multi_gpu": False, "sync_loads": True,
                         "extra_args": ["--portable-root", "/tmp/t13-portable",
                                        "--/app/extensions/registryEnabled=false"]})
    try:
        on_native_capture(app, args.output, args.approval, args.run_id)
    finally:
        app.close()


if __name__ == "__main__":
    main()
