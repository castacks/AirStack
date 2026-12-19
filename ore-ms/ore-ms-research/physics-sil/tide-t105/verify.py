"""Verify a T105 capture from recorded frames, not the running simulator."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
import sys

import cv2
import numpy as np


def rays(depth, k):
    h, w = depth.shape
    v, u = np.mgrid[8:h:16, 8:w:16]
    uv = np.column_stack((u.ravel(), v.ravel()))
    return uv, np.c_[uv, np.ones(len(uv))] @ np.linalg.inv(k).T


def expected_depth(orig, directions, boxes):
    nearest = np.full(len(directions), np.inf)
    for center, size in boxes:
        lower = np.asarray(center)-np.asarray(size)/2
        upper = np.asarray(center)+np.asarray(size)/2
        parallel = directions == 0
        div = np.where(parallel, 1, directions)
        a, b = (lower-orig)/div, (upper-orig)/div
        enter = np.where(parallel, -np.inf, np.minimum(a, b)).max(axis=1)
        leave = np.where(parallel, np.inf, np.maximum(a, b)).min(axis=1)
        hit = (~(parallel & ((orig < lower)|(orig > upper))).any(axis=1)
               & (leave >= enter) & (enter >= .1) & (enter <= 40))
        nearest = np.minimum(nearest, np.where(hit, enter, np.inf))
    return nearest


def overlap(first, second, k, a, b):
    uv, direction = rays(first[1], k)
    z = first[1][uv[:,1], uv[:,0]]
    valid = np.isfinite(z) & (z > 0)
    points = (direction[valid]*z[valid,None]) @ a[:3,:3].T + a[:3,3]
    target = (points-b[:3,3]) @ b[:3,:3]
    h, w = second[1].shape
    positive = np.isfinite(target).all(axis=1) & (target[:,2] > .1)
    target = target[positive]
    pixels = target @ k.T
    p = np.rint(pixels[:,:2]/pixels[:,2,None]).astype(int)
    inside = ((p >= 0)&(p < [w,h])).all(axis=1)
    u, v = p[inside].T
    errors = np.abs(second[1][v,u]-target[inside,2])
    images = [cv2.cvtColor(f[0], cv2.COLOR_BGR2GRAY) for f in (first, second)]
    corners = cv2.goodFeaturesToTrack(images[0], 200, .01, 7)
    tracks = 0
    if corners is not None:
        end, ok, _ = cv2.calcOpticalFlowPyrLK(*images, corners, None)
        back, reverse, _ = cv2.calcOpticalFlowPyrLK(*images[::-1], end, None)
        tracks = int(((ok[:,0]>0)&(reverse[:,0]>0)&
                      (np.linalg.norm(back[:,0]-corners[:,0], axis=1)<=1)).sum())
    return {"in_frame": int(inside.sum()), "depth_agree_5cm": int((errors<=.05).sum()),
            "round_trip_rgb_tracks": tracks}


def main(root, result):
    cv2.setNumThreads(1)
    config = json.loads((root/"calibration.json").read_text())
    rows = [json.loads(line) for line in (root/"frames.jsonl").read_text().splitlines()]
    shape = (config["height"], config["width"])
    k = np.array(config["K"])
    assert np.isfinite(k).all() and k[0,0]>0 and k[1,1]>0 and np.linalg.det(k)>0
    assert config["depth"] == "optical-axis meters"
    counts = Counter(r["id"] for r in rows)
    refs = Counter(tuple(r["reference"]) for r in rows)
    time = np.array([r["timeline_seconds"] for r in rows])
    poses = np.array([r["world_from_optical"] for r in rows])
    rot, pos = poses[:,:3,:3], poses[:,:3,3]
    assert np.isfinite(poses).all()
    assert np.allclose(rot @ rot.transpose(0,2,1), np.eye(3))
    assert np.allclose(np.linalg.det(rot), 1)
    angles = np.degrees(np.arccos(np.clip((np.trace(rot[0].T @ rot, axis1=1, axis2=2)-1)/2,-1,1)))
    motion = float(np.linalg.norm(pos-pos[0],axis=1).max())
    matches, spread, control_counts, saved = [], [], [], {}
    for r, pose in zip(rows,poses,strict=True):
        i = r["id"]
        rgb = cv2.imread(str(root/f"{i:06}.png"), cv2.IMREAD_COLOR)
        depth = np.load(root/f"{i:06}.npy", allow_pickle=False)
        assert rgb is not None and rgb.shape == shape+(3,) and depth.shape == shape
        assert depth.dtype == np.float32 and not np.isnan(depth).any()
        uv, direction = rays(depth,k)
        truth = expected_depth(pose[:3,3], direction @ pose[:3,:3].T,config["boxes"])
        seen = depth[uv[:,1],uv[:,0]]
        finite = np.isfinite(truth)
        control_counts.append(int(finite.sum()))
        matches.append(float(np.mean(np.abs(seen[finite]-truth[finite])<=.05)))
        valid = np.isfinite(seen)&(seen>0)
        spread.append(float(np.diff(np.quantile(seen[valid],[.1,.9]))[0]))
        if i in (35,45):
            saved[i]=(rgb,depth,pose)
    a,b = saved[35],saved[45]
    cross = overlap(a,b,k,a[2],b[2])
    intervals = np.diff(time)
    missing = len(set(range(121))-counts.keys())
    duplicates = len(rows)-len(counts)
    reference_duplicates = len(rows)-len(refs)
    checks = {
        "complete": len(rows)==121 and missing==duplicates==reference_duplicates==0,
        "time": 10<=time[-1]-time[0]<=30 and np.all(intervals>0) and max(intervals)<=.25,
        "motion": motion>.5 and max(angles)>5,
        "multidepth": min(spread)>=1,
        "ray_geometry": min(matches)>=.95,
        "overlap": cross["depth_agree_5cm"]>=100 and cross["round_trip_rgb_tracks"]>=30,
    }
    checks = {key:bool(value) for key,value in checks.items()}
    summary = {"checks":checks,"usable":all(checks.values()),"frames":len(rows),
               "size_wh":[shape[1],shape[0]],"missing":missing,"duplicated_ids":duplicates,
               "duplicated_native_references":reference_duplicates,
               "start_s":float(time[0]),"end_s":float(time[-1]),"duration_s":float(time[-1]-time[0]),
               "intervals_s":intervals.tolist(), "max_displacement_m":motion,
               "path_length_m":float(np.linalg.norm(np.diff(pos,axis=0),axis=1).sum()),
               "max_rotation_deg":float(max(angles)), "minimum_10_to_90_depth_span_m":min(spread),
               "minimum_ray_hit_samples":min(control_counts),"minimum_ray_match_fraction_5cm":min(matches),
               "overlap_frames":[35,45],"overlap":cross,
               "files_sha256":{p.name:sha256(p.read_bytes()).hexdigest()
                              for p in sorted(root.iterdir()) if p.is_file()}}
    result.write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n")


if __name__ == "__main__":
    main(*(Path(arg) for arg in sys.argv[1:]))
