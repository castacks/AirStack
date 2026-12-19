"""Capture the three frozen WP03 placements without asserting paired physics time."""
from copy import deepcopy
import json
from pathlib import Path
import sys

import numpy as np


def capture(stage_path, out):
    from isaacsim import SimulationApp
    out.mkdir()
    app = SimulationApp({"headless": True, "renderer": "RaytracedLighting", "anti_aliasing": 0})
    try:
        import omni.replicator.core as rep
        import omni.usd
        from pxr import Gf, UsdGeom
        context = omni.usd.get_context()
        if not context.open_stage(str(stage_path)):
            raise RuntimeError("Cannot open frozen R1 stage")
        stage = context.get_stage()
        blocker = UsdGeom.Mesh.Define(stage,"/World/Blocker")
        blocker.CreatePointsAttr([Gf.Vec3f(x,5,z) for x,z in
                                  [(-.81,-.13),(.81,-.13),(.81,2.13),(-.81,2.13)]])
        blocker.CreateFaceVertexCountsAttr([4])
        blocker.CreateFaceVertexIndicesAttr([0,1,2,3])
        blocker.CreateSubdivisionSchemeAttr("none")
        offset = blocker.AddTranslateOp()
        product = rep.create.render_product("/World/ReceiptCamera",(33,25))
        rep.orchestrator.set_capture_on_play(False)
        class WP03Writer(rep.Writer):
            def __init__(self):
                self.data_structure = "legacy"
                self.packets = []
                for key in ("distance_to_image_plane","instance_id_segmentation","ReferenceTime"):
                    params = {"colorize":False} if key=="instance_id_segmentation" else {}
                    self.add_annotator(rep.AnnotatorRegistry.get_annotator(key,init_params=params),name=key)

            def write(self,data):
                self.packets.append(deepcopy(data))

        rep.WriterRegistry.register(WP03Writer)
        writer = rep.WriterRegistry.get("WP03Writer")
        writer.initialize()
        writer.attach([product])
        app.update()
        for t in (0,2,5):
            offset.Set(Gf.Vec3d(-2.83+t,0,0))
            stage.GetRootLayer().Export(str(out/f"case-{t}.usda"))
            writer.packets.clear()
            rep.orchestrator.step(rt_subframes=1, pause_timeline=True, delta_time=0.,wait_for_render=True)
            rep.orchestrator.wait_until_complete()
            if len(writer.packets)!=1:
                raise RuntimeError("Expected one synchronous render packet")
            packet = writer.packets[0]
            depth = packet["distance_to_image_plane"]
            if isinstance(depth,dict):
                depth = depth["data"]
            instance = packet["instance_id_segmentation"]
            labels = instance["info"]["idToLabels"]
            if isinstance(labels,str):
                labels = json.loads(labels)
            ref = packet["ReferenceTime"]
            metadata = {"time_case":t,"reference":[int(ref["referenceTimeNumerator"]),
                                                   int(ref["referenceTimeDenominator"])],
                        "labels":{str(k):v for k,v in labels.items()}}
            np.savez(out/f"case-{t}.npz",depth=np.asarray(depth).squeeze(),
                     ids=np.asarray(instance["data"]).squeeze())
            (out/f"case-{t}.json").write_text(json.dumps(metadata,indent=2)+"\n")
        writer.detach()
        product.destroy()
    finally:
        app.close()


if __name__=="__main__":
    capture(*(Path(arg).resolve() for arg in sys.argv[1:3]))
