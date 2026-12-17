"""Independent axis-aligned intersection and frozen T96 forensic checks."""
import json
from pathlib import Path
import sys

import numpy as np

HERE = Path(__file__).resolve().parent
T96 = HERE.parent/"tide-t96"
sys.path.insert(0,str(T96))
import fixture as f
import geometric as g


def points(uv, sign, occluded):
    cam = f.camera(sign)
    axes, origin = np.asarray(cam.axes), np.asarray(cam.origin)
    rays = np.c_[(uv-f.K[:2,2])/f.K[0,0],np.ones(len(uv))] @ axes
    xyz = np.full((len(uv),3),np.nan)
    depth = np.full(len(uv),np.inf)
    for obj,_ in f.surfaces(occluded):
        scale = (obj.center[2]-origin[2])/rays[:,2]
        hit = origin+scale[:,None]*rays
        use = (scale>0)&(scale<depth)&(np.abs(hit[:,:2]-obj.center[:2])<=obj.half).all(axis=1)
        xyz[use],depth[use] = hit[use],scale[use]
    return xyz


def reference(uv, sign, occluded):
    xyz = points(uv,0,occluded)
    cam = f.camera(sign)
    camera_xyz = (xyz-cam.origin) @ np.asarray(cam.axes).T
    image = camera_xyz @ f.K.T
    target = image[:,:2]/image[:,2:]
    visible = ((target>=0)&(target<[f.W,f.H])).all(axis=1)
    visible &= np.linalg.norm(points(target,sign,occluded)-xyz,axis=1)<1e-6
    return target,visible


def run():
    rows = [json.loads(line) for line in (T96/"paired-results.jsonl").read_text().splitlines()]
    totals,oracle,offsets = {},{},{}
    for row in rows:
        sign = row["sign"]
        for condition, modalities in row["conditions"].items():
            for mode, value in modalities.items():
                p,q = (np.asarray(value[key]) for key in ("points0_uv","points1_uv"))
                target,visible = reference(p,sign,condition=="fog_occlusion")
                np.testing.assert_array_equal(visible,[x is not None for x in value["reference_endpoint_px"]])
                error = np.linalg.norm(q-target,axis=1)
                np.testing.assert_allclose(error[visible],np.array(value["reference_endpoint_px"])[visible].astype(float),
                                           atol=3e-5,rtol=0)
                flow,mask,cov = g.matcher_fields(p,q)
                u,v = p.T.astype(int)
                np.testing.assert_allclose(flow[0,:,v,u],q-p,atol=1e-6)
                assert mask.sum()==len(p) and cov is None
                key = f"{mode}/{condition}"
                totals[key] = totals.get(key,0)+len(p)
                if row["id"] in (11000000,11000001) and condition=="clear":
                    offsets[f"{mode}/{sign}"] = np.median((q-target)[visible],axis=0).tolist()
    for sign in (-1,1):
        uv = np.array([(u,v) for u in range(9,112,8) for v in range(9,82,8)],dtype=float)
        target,visible = reference(uv,sign,False)
        depths = np.unique(points(uv[visible],0,False)[:,2])
        assert len(depths)==3
        fit,_ = g.pose_fit(uv[visible],target[visible])
        rot,t,_ = fit
        expected = np.asarray(f.camera(sign).axes)
        direction = -expected @ f.camera(sign).origin
        np.testing.assert_allclose(rot,expected,atol=1e-5)
        np.testing.assert_allclose(t,direction/np.linalg.norm(direction),atol=1e-5)
        oracle[str(sign)] = {"points":int(visible.sum()),"depths_m":depths.tolist(),
                             "max_rotation_matrix_error":float(np.max(np.abs(rot-expected))),
                             "unit_translation_error":float(np.linalg.norm(t-direction/np.linalg.norm(direction)))}
    return {"audited_tracks":totals,"oracle_only":oracle,"first_clear_signed_offsets_px":offsets,
            "rgb_wall_dominant_horizontal_period_px":float(2*np.pi/8.1*120/10)}

if __name__=="__main__":
    print(json.dumps(run(),indent=2,allow_nan=False))
