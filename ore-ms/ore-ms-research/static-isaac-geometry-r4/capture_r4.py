"""Bounded stationary geometry capture with R3 native writer and shutdown evidence."""
import argparse
import json
import math
from pathlib import Path
import struct
import time

from capture_one_r3 import attach_writers
from clock_probe_r4 import create_graph, subscribe
from readiness import acquire, DEPTH, INSTANCE, writer_packet
from recorder import CAMERA, HEIGHT, TARGET, WIDTH, append_record, checkpoint, phase, write_artifact, write_json
from supervise_r3 import complete_acquisition
from review_r4 import raw_hashes, validate_controls

INPUT = Path("/capture-input")
OUTPUT = Path("/capture-output")
SPEC = json.loads((INPUT / "fixture.json").read_text()) if INPUT.exists() else None
NS = 1_000_000_000


# Same binary64 roundoff allowance as the frozen receipt verifier.
POSE_ROUNDOFF = 64 * math.ulp(10.0)


def read_camera_matrix(camera):
    matrix = [list(row) for row in camera.ComputeLocalToWorldTransform(0)]
    if (len(matrix) != 4 or any(len(row) != 4 for row in matrix)
            or any(not math.isfinite(value) for row in matrix for value in row)):
        raise ValueError("camera world transform is invalid")
    return matrix


def compare_pose(actual, expected, context):
    if any(abs(a - b) > POSE_ROUNDOFF
           for row_a, row_b in zip(actual, expected, strict=True)
           for a, b in zip(row_a, row_b, strict=True)):
        raise ValueError(f"{context} camera pose differs from the frozen fixture or authored pose")


def get_stage_camera(get_stage, camera_at, root_path, camera_path):
    stage = get_stage()
    if stage is None or stage.GetRootLayer().realPath != str(root_path):
        raise RuntimeError("active USD stage does not use the pinned root layer")
    camera = camera_at(stage, camera_path)
    if not camera or not camera.GetPrim().IsValid() or not camera.GetPrim().IsActive():
        raise RuntimeError(f"missing or invalid active USD camera {camera_path}")
    if camera.TransformMightBeTimeVarying():
        raise ValueError("camera pose is time-varying")
    return stage, camera


def initialize_camera(output, fixture, root_path, get_stage, camera_at, create_product,
                      product_camera, product_resolution):
    """Bind the existing authored camera and verify the effective configuration."""
    diagnostics = output / "camera-setup"
    diagnostics.mkdir()
    path = fixture["camera_prim"]
    k = fixture["intrinsics"]
    expected = (k["width"], k["height"])
    with phase(diagnostics, "authored_camera"):
        _, authored = get_stage_camera(get_stage, camera_at, root_path, path)
        authored_matrix = read_camera_matrix(authored)
        # USD world matrices store basis vectors in rows. The optical frame
        # reverses USD camera Y and Z, and the receipt stores axes by columns.
        axes = fixture["optical_to_stage"]
        expected_matrix = [[sign * row[i] for row in axes] + [0]
                           for i, sign in enumerate((1, -1, -1))]
        expected_matrix.append(fixture["origin_m"] + [1])
        write_json(diagnostics / "authored.json", {"root": str(root_path), "camera": path,
                   "usd_local_to_world": authored_matrix, "expected_usd_local_to_world": expected_matrix})
        compare_pose(authored_matrix, expected_matrix, "authored")
        del authored

    with phase(diagnostics, "initialize_render_product"):
        product = create_product(path, expected)
        product_path = str(product.path)
        if not product_path.startswith("/"):
            raise RuntimeError("camera render product has no valid USD path")

    with phase(diagnostics, "effective_camera_pose"):
        stage, effective = get_stage_camera(get_stage, camera_at, root_path, path)
        effective_matrix = read_camera_matrix(effective)
        write_json(diagnostics / "effective-pose.json", {"root": str(root_path), "camera": path,
                   "product": product_path, "usd_local_to_world": effective_matrix})
        compare_pose(effective_matrix, authored_matrix, "effective")
        compare_pose(effective_matrix, expected_matrix, "effective")

    with phase(diagnostics, "effective_camera_intrinsics"):
        attached = str(product_camera(product_path))
        resolution = tuple(product_resolution(product_path))
        projection = str(effective.GetProjectionAttr().Get())
        focal = effective.GetFocalLengthAttr().Get()
        apertures = [effective.GetHorizontalApertureAttr().Get(),
                     effective.GetVerticalApertureAttr().Get()]
        offsets = [effective.GetHorizontalApertureOffsetAttr().Get(),
                   effective.GetVerticalApertureOffsetAttr().Get()]
        has_lens_distortion = any("LensDistortion" in schema for schema in effective.GetPrim().GetAppliedSchemas())
        write_json(diagnostics / "effective-camera.json", {"camera": attached, "resolution": resolution,
                   "projection": projection, "focal_length": repr(focal),
                   "apertures": [repr(value) for value in apertures],
                   "aperture_offsets": [repr(value) for value in offsets],
                   "lens_distortion_schema": has_lens_distortion})
        if attached != path or resolution != expected:
            raise ValueError("render product camera or resolution differs from the fixture")
        if (projection != "perspective" or offsets != [0, 0] or has_lens_distortion
                or any(value is None or not math.isfinite(value) or value <= 0
                       for value in (focal, *apertures))):
            raise ValueError("invalid stationary pinhole camera parameters")
        width, height = resolution
        intrinsics = [[width * focal / apertures[0], 0, width / 2],
                      [0, height * focal / apertures[1], height / 2], [0, 0, 1]]
        expected_k = [[k["fx"], 0, k["cx"] + .5], [0, k["fy"], k["cy"] + .5], [0, 0, 1]]
        if intrinsics != expected_k:
            raise ValueError("effective camera intrinsics differ from the frozen fixture")
        checkpoint(diagnostics, "effective_camera_intrinsics", "verified", intrinsics_native=intrinsics)
    return stage, effective, product, intrinsics


def write_frame(folder, native, camera_matrix, survey, *, product, intrinsics, mode):
    write_artifact(folder / "depth.f32le", native.depth)
    write_artifact(folder / "instances.u32le", native.instances)
    write_json(folder / "frame.json", {
        "schema": 2, "source": mode, "width": WIDTH, "height": HEIGHT,
        "rendering_time_s": native.association["rendering_time_s"],
        "frame_association": native.association, "render_product": product,
        "camera_prim": CAMERA, "target_prim": TARGET,
        "stage_meters_per_unit": survey["meters_per_unit"], "stage_up_axis": survey["up_axis"],
        "intrinsics_native": intrinsics, "camera_local_to_world_usd": [list(row) for row in camera_matrix],
        "depth_annotator": DEPTH, "instance_annotator": INSTANCE,
        "depth_native_dtype": "float32", "instance_native_dtype": "uint32", "id_to_labels": native.labels,
    })
    write_json(folder / "survey.json", survey)
    complete_acquisition(folder, mode)


def capture(app, *, sealed_lock=None, lock_sha=None, writer_probe=False):
    witnessed = sealed_lock is not None or writer_probe
    with phase(OUTPUT, "stage_camera_writers"):
        import omni.usd
        import omni.replicator.core as rep
        from isaacsim.core.api import World
        from isaacsim.core.nodes.bindings import _isaacsim_core_nodes
        from isaacsim.core.utils.render_product import get_camera_prim_path, get_resolution
        from pxr import Gf, UsdGeom
        context = omni.usd.get_context()
        if not context.open_stage(str(INPUT / "stage.usda")):
            raise RuntimeError("cannot open isolated stage")
        app.update()
        world = World(physics_dt=.1, rendering_dt=.1, stage_units_in_meters=1.0)
        if witnessed:
            import omni.physx
            from capture_sealed_r4 import capture_controls, capture_sealed
            from physics_witness_r4 import PostStepLog
            witness = PostStepLog(OUTPUT, omni.physx.get_physx_interface())

        def create_product(path, resolution):
            world.reset()
            return rep.create.render_product(path, resolution=resolution)

        stage, camera_prim, render_product, camera_native = initialize_camera(
            OUTPUT, SPEC, INPUT / "stage.usda", context.get_stage, UsdGeom.Camera.Get,
            create_product, get_camera_prim_path, get_resolution,
        )
        product = str(render_product.path)
        rep.orchestrator.set_capture_on_play(False)
        depth_writer, id_writer = attach_writers(rep, product, record_receipt_time=witnessed)
        timestamp = _isaacsim_core_nodes.acquire_interface().get_sim_time_at_time
        mesh = UsdGeom.Mesh.Get(stage, TARGET)
        translation = mesh.GetPrim().GetAttribute("xformOp:translate")
        if mesh.TransformMightBeTimeVarying() or mesh.GetPointsAttr().ValueMightBeTimeVarying():
            raise RuntimeError("nonstationary fixture transform")

    def render_pair(**settings):
        depth_writer.packet = {}
        id_writer.packet = {}
        depth_writer.received_at_ns = id_writer.received_at_ns = None
        rep.orchestrator.step(**settings)
        return (writer_packet(depth_writer.packet, DEPTH), writer_packet(id_writer.packet, INSTANCE),
                (depth_writer.received_at_ns, id_writer.received_at_ns))

    def step():
        return render_pair(rt_subframes=1, pause_timeline=True, delta_time=.1, wait_for_render=True)[:2]

    previous_ref = None

    def store_frame(folder, native, clock=None):
        simulation_s = native.association["rendering_time_s"]
        at = simulation_s if clock is None else clock() / NS
        sample_time = at * stage.GetTimeCodesPerSecond()
        camera_matrix = camera_prim.ComputeLocalToWorldTransform(sample_time)
        target_matrix = mesh.ComputeLocalToWorldTransform(sample_time)
        survey = {
            "meters_per_unit": UsdGeom.GetStageMetersPerUnit(stage), "up_axis": str(UsdGeom.GetStageUpAxis(stage)),
            "usd_time_code": sample_time, "simulation_clock_ns": None if clock is None else clock(),
            "vertices_m": [list(target_matrix.Transform(Gf.Vec3d(*p)))
                           for p in mesh.GetPointsAttr().Get(sample_time)],
            "renderable_prims": [str(p.GetPath()) for p in stage.Traverse() if p.IsA(UsdGeom.Gprim)],
            "used_layers": [layer.identifier for layer in stage.GetUsedLayers()],
        }
        if sealed_lock is not None:
            survey["pose_native_time_s"] = at
        write_frame(folder, native, camera_matrix, survey, product=product, intrinsics=camera_native, mode="isaac")
        return camera_matrix

    def save(name, collect, clock=None):
        nonlocal previous_ref
        folder = OUTPUT / name
        folder.mkdir()
        with phase(OUTPUT, name):
            native = acquire(folder, collect, timestamp)
            reference = native.association["depth_reference"]
            if previous_ref is not None and reference[0] * previous_ref[1] <= previous_ref[0] * reference[1]:
                raise RuntimeError("stale or reordered native render reference")
            previous_ref = reference
            return store_frame(folder, native, clock), native.association["rendering_time_s"]

    def position_target(metres):
        translation.Set(Gf.Vec3d(0, metres - SPEC["target_center_m"][1], 0))

    if witnessed:
        capture_controls(OUTPUT, SPEC, position_target, step, timestamp, store_frame)
    else:
        for metres in (5, 15):
            position_target(metres)
            save(f"control-{metres}", step)
            with phase(OUTPUT, f"control-{metres}-analytic"):
                validate_controls(OUTPUT, SPEC, (metres,))
        position_target(SPEC["target_center_m"][1])

    with phase(OUTPUT, "ros_clock_setup"):
        from isaacsim.core.utils.extensions import enable_extension
        enable_extension("isaacsim.ros2.bridge")
        app.update()
        import omni.graph.core as og
        import omni.timeline
        import rclpy
        from geometry_msgs.msg import TransformStamped
        from rclpy.time import Time
        from rosgraph_msgs.msg import Clock
        from tf2_ros import Buffer, TransformBroadcaster, TransformListener
        create_graph(og)
        rclpy.init()
        node = rclpy.create_node("ore_r4_isolated_receipt")
        timeline = omni.timeline.get_timeline_interface()
        def current_step():
            return world.current_time_step_index

        physics_index = current_step if witnessed else None
        probe = subscribe(OUTPUT, og, timeline, rclpy, node, Clock, physics_index=physics_index)
        clock_messages = probe.samples
        tf_node = node if sealed_lock is None else rclpy.create_node("ore_r4_isolated_tf")
        if not writer_probe:
            broadcaster = TransformBroadcaster(tf_node)
            buffer = Buffer()
            listener = TransformListener(buffer, tf_node)

    def wait_for(predicate, what, spin_node):
        deadline = time.monotonic() + 3
        while not predicate() and time.monotonic() < deadline:
            rclpy.spin_once(spin_node, timeout_sec=.02)
        if not predicate():
            raise RuntimeError(f"timed out waiting for {what}")

    def clock_step():
        return probe.step(step)

    def query_tf(measured, source_stamp):
        axis = [list(measured.TransformDir(Gf.Vec3d(*xyz))) for xyz in
                ((1, 0, 0), (0, -1, 0), (0, 0, -1))]
        origin = list(measured.Transform(Gf.Vec3d(0, 0, 0)))
        quat = Gf.Matrix3d(*(v for row in axis for v in row)).ExtractRotation().GetQuat()
        stamp = Time(nanoseconds=source_stamp)
        msg = TransformStamped()
        msg.header.stamp, msg.header.frame_id = stamp.to_msg(), SPEC["stage_frame"]
        msg.child_frame_id = SPEC["camera_frame"]
        tr = msg.transform.translation
        tr.x, tr.y, tr.z = origin
        rot = msg.transform.rotation
        rot.x, rot.y, rot.z = quat.GetImaginary()
        rot.w = quat.GetReal()
        broadcaster.sendTransform(msg)
        args = (msg.header.frame_id, msg.child_frame_id, stamp)
        wait_for(lambda: buffer.can_transform(*args), "exact-time camera TF", tf_node)
        got = buffer.lookup_transform(*args)

        def transform(value):
            tr, rot = value.transform.translation, value.transform.rotation
            matrix = Gf.Matrix3d(Gf.Quatd(rot.w, Gf.Vec3d(rot.x, rot.y, rot.z))).GetTranspose()
            return {"parent": value.header.frame_id, "child": value.child_frame_id,
                    "stamp_ns": value.header.stamp.sec * NS + value.header.stamp.nanosec,
                    "pose": {"origin_m": [tr.x, tr.y, tr.z],
                             "optical_to_stage": [list(row) for row in matrix]}}

        result = transform(got)
        rot = got.transform.rotation
        return {"parent": result["parent"], "child": result["child"], "stamp_ns": result["stamp_ns"],
                **result["pose"], "quaternion_xyzw": [rot.x, rot.y, rot.z, rot.w],
                "requested_stamp_ns": source_stamp, "published": transform(msg)}

    try:
        if witnessed:
            from isaacsim.core.simulation_manager import SimulationManager
            from isaacsim.core.simulation_manager.impl import acquire_simulation_manager_interface

            native_manager = acquire_simulation_manager_interface()

            def snapshot():
                clock = probe.snapshot()
                events, invalid = witness.counters()
                return {"clock": clock, "monotonic_ns": time.monotonic_ns(),
                        "native_count": events, "invalid_count": invalid,
                        "world_count": clock.get("physics_step_index"),
                        "manager_count": SimulationManager.get_num_physics_steps(),
                        "native_time_s": SimulationManager.get_simulation_time(),
                        "native_monotonic_s": native_manager.get_simulation_time_monotonic(),
                        "playing": timeline.is_playing(), "auto_update": timeline.is_auto_updating()}

            def resume():
                timeline.play()
                timeline.commit()

            from explicit_clock_r4 import prime_clock
            prime_clock(probe, snapshot, resume, lambda: render_pair(
                rt_subframes=1, pause_timeline=True, delta_time=0.0, wait_for_render=True))

            if writer_probe:
                from native_writer_r4 import capture_single_writer

                with phase(OUTPUT, "native_writer"):
                    return capture_single_writer(
                        OUTPUT, probe=probe, snapshot=snapshot, resume=resume,
                        step=lambda: world.step(render=False), native_event=witness.latest,
                        render_pair=render_pair, resolve_time=timestamp, render_product=product)
            with phase(OUTPUT, "sealed_geometry"):
                return capture_sealed(
                    OUTPUT, SPEC, sealed_lock, lock_sha, probe=probe, snapshot=snapshot,
                    resume=resume, step=lambda: world.step(render=False), native_event=witness.latest,
                    render_pair=render_pair, resolve_time=timestamp, store_frame=store_frame,
                    query_tf=query_tf, render_product=product)
        with phase(OUTPUT, "clock_epoch"):
            clock_step()
            epoch = clock_messages[-1]
        samples = []
        with phase(OUTPUT, "timed_geometry"):
            for tick in range(1, SPEC["target_tick"] + 1):
                expected_ns = epoch + tick * SPEC["tick_period_ns"]
                name = {SPEC["issue_tick"]: "issue", SPEC["target_tick"]: "target"}.get(tick)
                if name is None:
                    clock_step()
                else:
                    def collect():
                        if len(clock_messages) > tick:
                            raise RuntimeError("native pair unavailable at the exact scheduled tick")
                        return clock_step()

                    measured, native_s = save(name, collect, lambda: clock_messages[-1])
                    # The R3 binding returns a native floating timestamp. Require
                    # exact f32 representation of the witnessed ROS stamp, plus
                    # the independently checked integer clock cadence.
                    if native_s != struct.unpack("<f", struct.pack("<f", clock_messages[-1] / NS))[0]:
                        raise RuntimeError("native writer reference does not resolve to the witnessed clock stamp")
                    transform = query_tf(measured, clock_messages[-1])
                    del transform["requested_stamp_ns"], transform["published"]
                    write_json(OUTPUT / name / "tf.json", transform)
                current = clock_messages[-1]
                if current != expected_ns:
                    append_record(OUTPUT / "clock-checks.jsonl",
                                  {"tick": tick, "expected_ns": expected_ns, "actual_ns": current})
                    raise RuntimeError(f"nonexact /clock cadence at tick {tick}: {current} vs {expected_ns}")
                append_record(OUTPUT / "clock-checks.jsonl", {"tick": tick, "actual_ns": current})
                if tick >= SPEC["issue_tick"]:
                    samples.append(current)
            write_json(OUTPUT / "clock.json", {"source": "IsaacReadSimulationTime:/clock", "epoch_ns": epoch,
                       "period_ns": SPEC["tick_period_ns"], "samples_ns": samples})
    finally:
        if tf_node is not node:
            tf_node.destroy_node()
        node.destroy_node()
        rclpy.shutdown()

    checkpoint(OUTPUT, "sequence", "captured", sha256=raw_hashes(OUTPUT))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--sealed-lock", type=Path, help="independently pinned frozen capture lock")
    parser.add_argument("--lock-sha256")
    parser.add_argument("--native-writer-probe", action="store_true")
    args = parser.parse_args()
    if (args.sealed_lock is None) != (args.lock_sha256 is None):
        parser.error("--sealed-lock and --lock-sha256 must be supplied together")
    if args.native_writer_probe and args.sealed_lock is not None:
        parser.error("writer probe and sealed capture are mutually exclusive")
    if args.sealed_lock is not None:
        from capture_sealed_r4 import receipt

        kind, _ = receipt.read_lock(args.sealed_lock, args.lock_sha256, SPEC)
        receipt.require(kind == "isaac_capture", "sealed capture requires an Isaac lock")
        lock = receipt.read_json(args.sealed_lock)
        receipt.require(receipt.digest((INPUT / "fixture.json").read_bytes()) == lock["fixture_sha256"],
                        "capture lock did not pin the active fixture")
        for role, path in (("stage", INPUT / "stage.usda"), ("exporter", Path(__file__))):
            receipt.require((args.sealed_lock.parent / lock["files"][role]["path"]).resolve() == path.resolve(),
                            f"capture lock did not pin the active {role}")
    with phase(OUTPUT, "isaac_startup"):
        from isaacsim import SimulationApp
        app = SimulationApp({"headless": True, "renderer": "RaytracedLighting"})
    try:
        capture(app, sealed_lock=args.sealed_lock, lock_sha=args.lock_sha256,
                writer_probe=args.native_writer_probe)
    finally:
        with phase(OUTPUT, "shutdown"):
            app.close()


if __name__ == "__main__":
    main()
