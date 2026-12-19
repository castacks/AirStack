"""One kinematic Isaac Sim RGB and metric-depth trajectory."""
from copy import deepcopy
import json
from pathlib import Path
import sys

import numpy as np
from PIL import Image

WIDTH, HEIGHT = 640, 480
CAMERA = "/World/ReceiptCamera"
BOXES = [
    ([0, 7, -.12], [18, 22, .24], [.28, .31, .36]),
    ([0, 15, 3], [18, .25, 6], [.36, .42, .5]),
    ([-3, 5, 1.15], [1.35, 1.1, 2.3], [.75, .24, .13]),
    ([-.65, 7.8, 1.5], [1.1, 1.2, 3], [.21, .59, .35]),
    ([1.7, 5.8, .72], [1.25, 1.4, 1.44], [.24, .39, .76]),
    ([3.45, 9.5, 1.72], [.95, 1.35, 3.44], [.79, .64, .21]),
    ([-2.65, 10.8, .52], [2.3, 1.1, 1.04], [.46, .23, .65]),
    ([.4, 11.8, 1.15], [.75, .9, 2.3], [.65, .34, .24]),
]


def pose(t):
    position = np.array([-.85 + 1.75*t/12, -.35+.65*t/12, 1.42+.14*np.sin(t/4)])
    target = np.array([-.6 + .24*t, 8., 1.55])
    z = target-position
    z /= np.linalg.norm(z)
    x = np.cross(z, [0, 0, 1])
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.stack((x, y, z), axis=1), position


def main(source, out):
    from isaacsim import SimulationApp
    out.mkdir()
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting", "anti_aliasing": 0})
    try:
        import omni.replicator.core as rep
        import omni.timeline
        import omni.usd
        from pxr import Gf, UsdGeom, UsdLux
        context = omni.usd.get_context()
        if not context.open_stage(str(source)):
            raise RuntimeError("Cannot open R1 stage")
        stage = context.get_stage()
        stage.RemovePrim("/World/ReceiptTarget")
        camera = UsdGeom.Camera.Get(stage, CAMERA)
        camera.CreateHorizontalApertureAttr(32.)
        camera.CreateVerticalApertureAttr(24.)
        camera.CreateFocalLengthAttr(24.)
        camera.CreateClippingRangeAttr(Gf.Vec2f(.1, 40.))
        transform = UsdGeom.Xformable(camera)
        transform.ClearXformOpOrder()
        op = transform.AddTransformOp()
        light = UsdLux.DomeLight.Define(stage, "/World/Light")
        light.CreateIntensityAttr(500.)
        rng = np.random.default_rng(105)
        boxes = list(BOXES)
        for center, extent, _ in BOXES[1:]:
            for _ in range(21):
                w, h = rng.uniform(.035, .14, 2)*np.asarray(extent)[[0, 2]]
                x = center[0]+float(rng.uniform(-.41,.41))*extent[0]
                z = center[2]+float(rng.uniform(-.41,.41))*extent[2]
                boxes.append(([x, center[1]-extent[1]/2-.005, z], [w,.01,h],
                              rng.uniform(.05,.88,3).tolist()))
        for i, (center, extent, rgb) in enumerate(boxes):
            cube = UsdGeom.Cube.Define(stage, f"/World/Block{i:03}")
            cube.CreateSizeAttr(1.)
            cube.AddTranslateOp().Set(Gf.Vec3d(*center))
            cube.AddScaleOp().Set(Gf.Vec3f(*extent))
            cube.CreateDisplayColorPrimvar().Set([Gf.Vec3f(*rgb)])
        stage.SetEndTimeCode(780)
        timeline = omni.timeline.get_timeline_interface()
        timeline.set_end_time(13.)
        rep.orchestrator.set_capture_on_play(False)
        product = rep.create.render_product(CAMERA, (WIDTH, HEIGHT))

        class T105Writer(rep.Writer):
            def __init__(self):
                self.data_structure = "legacy"
                self.packets = []
                for name in ("rgb", "distance_to_image_plane", "ReferenceTime"):
                    self.add_annotator(rep.AnnotatorRegistry.get_annotator(name), name=name)

            def write(self, data):
                self.packets.append(deepcopy(data))

        rep.WriterRegistry.register(T105Writer)
        writer = rep.WriterRegistry.get("T105Writer")
        writer.initialize()
        writer.attach([product])
        stage.GetRootLayer().Export(str(out/"scene.usda"))
        fx = WIDTH*camera.GetFocalLengthAttr().Get()/camera.GetHorizontalApertureAttr().Get()
        fy = HEIGHT*camera.GetFocalLengthAttr().Get()/camera.GetVerticalApertureAttr().Get()
        meta = {"camera": CAMERA, "width": WIDTH, "height": HEIGHT,
                "K": [[fx,0,(WIDTH-1)/2],[0,fy,(HEIGHT-1)/2],[0,0,1]],
                "world": "USD Z up, meters", "camera_axes": "right, down, forward",
                "pose": "column-vector world_from_optical", "depth": "optical-axis meters",
                "boxes": [list(b[:2]) for b in boxes]}
        (out/"calibration.json").write_text(json.dumps(meta, indent=2)+"\n")
        app.update()
        def render(i):
            t = i/10
            axes, origin = pose(t)
            usd = np.eye(4)
            usd[:3,:3] = (axes @ np.diag([1,-1,-1])).T
            usd[3,:3] = origin
            op.Set(Gf.Matrix4d(*usd.ravel().tolist()))
            timeline.set_current_time(t)
            timeline.commit()
            writer.packets.clear()
            rep.orchestrator.step(rt_subframes=1, pause_timeline=True, delta_time=0.,
                                  wait_for_render=True)
            rep.orchestrator.wait_until_complete()
            if len(writer.packets) != 1:
                raise RuntimeError(f"Expected one writer packet at frame {i}: {len(writer.packets)}")
            data = writer.packets[0]
            actual = timeline.get_current_time()
            if abs(actual-t) > .001:
                raise RuntimeError(f"Timeline changed during capture: {t} -> {actual}")
            def array(name):
                payload = data[name]
                return np.asarray(payload["data"] if isinstance(payload, dict) else payload)
            rgb, depth = array("rgb"), array("distance_to_image_plane").squeeze()
            assert rgb.shape[:2] == depth.shape == (HEIGHT, WIDTH)
            ref = data["ReferenceTime"]
            actual_pose = np.array(camera.ComputeLocalToWorldTransform(0)).T @ np.diag([1,-1,-1,1])
            assert np.allclose(actual_pose[:3,:3], axes) and np.allclose(actual_pose[:3,3], origin)
            Image.fromarray(rgb[:,:,:3]).save(out/f"{i:06}.png", compress_level=1)
            np.save(out/f"{i:06}.npy",depth.astype("<f4"),allow_pickle=False)
            return {"id": i, "timeline_seconds": actual,
                    "reference": [int(ref["referenceTimeNumerator"]),int(ref["referenceTimeDenominator"])],
                    "world_from_optical": actual_pose.tolist()}
        with (out/"frames.jsonl").open("w") as ledger:
            for i in range(121):
                ledger.write(json.dumps(render(i), allow_nan=False)+"\n")
                ledger.flush()
                if i%20 == 0:
                    print(f"T105 recorded frame {i}", flush=True)
        stage.GetRootLayer().Export(str(out/"scene.usda"))
        writer.detach()
        product.destroy()
    finally:
        app.close()


if __name__ == "__main__":
    main(*(Path(arg).resolve() for arg in sys.argv[1:3]))
