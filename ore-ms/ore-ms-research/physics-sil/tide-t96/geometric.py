"""Measured sparse temporal flow and calibrated monocular two-view scoring."""
import cv2
import numpy as np

from fixture import H, W, K, camera, first_point


def track(a,b):
    corners = cv2.goodFeaturesToTrack(a,200,.01,5)
    if corners is None:
        empty = np.empty((0,2),dtype=np.float32)
        return 0,empty,empty
    q,s,_ = cv2.calcOpticalFlowPyrLK(a,b,corners,None,winSize=(21,21),maxLevel=3)
    back,sb,_ = cv2.calcOpticalFlowPyrLK(b,a,q,None,winSize=(21,21),maxLevel=3)
    p,q = corners[:,0],q[:,0]
    valid = ((s[:,0]>0) & (sb[:,0]>0) & (np.linalg.norm(back[:,0]-p,axis=1)<=1) &
             (q>=0).all(axis=1) & (q<[W,H]).all(axis=1))
    return len(p),p[valid],q[valid]


def matcher_fields(p,q):
    """NumPy representation of the IMatcher temporal fields at measured anchors."""
    if not (len(p)==len(q) and np.isfinite(p).all() and np.isfinite(q).all() and
            np.array_equal(p,np.rint(p)) and ((p>=0)&(p<[W,H])).all() and
            ((q>=0)&(q<[W,H])).all() and len(np.unique(p,axis=0))==len(p)):
        raise ValueError("Matcher export requires distinct integer source pixel anchors")
    u,v = p.T.astype(int)
    flow = np.full((1,2,H,W),np.nan,dtype=np.float32)
    mask = np.zeros((1,1,H,W),dtype=bool)
    flow[0,:,v,u] = q-p
    mask[0,0,v,u] = True
    return flow,mask,None


def skew(x):
    a,b,c = x
    return np.array([[0,-c,b],[c,0,-a],[-b,a,0]])


def rays(pixel):
    return np.column_stack((pixel,np.ones(len(pixel)))) @ np.linalg.inv(K).T


def pose_fit(p,q):
    if len(p)<8:
        return None,0
    cv2.setRNGSeed(9600)
    model,mask = cv2.findEssentialMat(p,q,K,cv2.RANSAC,.999,1.,1000)
    if model is None:
        return None,0
    count = int(np.count_nonzero(mask))
    candidates = [cv2.recoverPose(e,p,q,K,mask=mask.copy()) for e in model.reshape(-1,3,3)]
    n,r,t,accepted = max(candidates,key=lambda c:c[0])
    return ((r,t[:,0],accepted[:,0]>0) if n>=8 else None),count


def reference(p,q,sign,occluded):
    visible, errors = [], []
    for a,b in zip(p,q,strict=True):
        xyz,_,_ = first_point(camera(0),*a,occluded)
        uv = np.asarray(camera(sign).project(xyz))
        valid = ((uv>=0)&(uv<[W,H])).all()
        if valid:
            hit,_,_ = first_point(camera(sign),*uv,occluded)
            valid = np.linalg.norm(hit-xyz)<1e-6
        visible.append(bool(valid))
        errors.append(float(np.linalg.norm(b-uv)) if valid else None)
    return visible,errors


def geometry_metrics(p,q,rotation,t):
    a,b = rays(p),rays(q)
    e = skew(t) @ rotation
    ea,etb = a @ e.T,b @ e
    numerator = np.sum(b*ea,axis=1)
    sampson = np.abs(numerator) / np.sqrt(np.sum(ea[:,:2]**2+etb[:,:2]**2,axis=1))*K[0,0]
    proj0 = K @ np.column_stack((np.eye(3),np.zeros(3)))
    proj1 = K @ np.column_stack((rotation,t))
    points = cv2.triangulatePoints(proj0,proj1,p.T.astype(float),q.T.astype(float))
    errors = []
    for proj,pixels in ((proj0,p),(proj1,q)):
        image = proj @ points
        errors.extend(np.linalg.norm(image[:2].T/image[2,:,None]-pixels,axis=1))

    # Linearize normalized-bearing epipolar constraints for 3 rotation directions
    # and 2 tangent directions on the unit translation sphere.
    unit_a = a/np.linalg.norm(a,axis=1,keepdims=True)
    unit_b = b/np.linalg.norm(b,axis=1,keepdims=True)
    tangent = np.linalg.svd(t[None,:],full_matrices=True)[2][1:]
    rotated = unit_a @ rotation.T
    deriv = [np.sum(unit_b*np.cross(t,np.cross(axis,rotated)),axis=1) for axis in np.eye(3)]
    deriv.extend(np.sum(unit_b*np.cross(axis,rotated),axis=1) for axis in tangent)
    values = np.linalg.svd(np.column_stack(deriv),compute_uv=False)
    return {"sampson_median_px": float(np.median(sampson)),
            "triangulated_reprojection_median_px": float(np.median(errors)),
            "epipolar_jacobian_singular_values": values.tolist(),
            "conditioning_min_over_max": float(values[-1]/values[0])}


def evaluate(a,b,sign,occluded):
    detected,p,q = track(a,b)
    measured,mask,_ = matcher_fields(p,q)
    u,v = p.T.astype(int)
    np.testing.assert_allclose(measured[0,:,v,u]+p,q,atol=1e-6,rtol=0)
    assert mask.sum()==len(p)
    fit,ransac = pose_fit(p,q)
    visible,errors = reference(p,q,sign,occluded)
    occupied = len({(int(x*8/W),int(y*4/H)) for x,y in p})
    valid = [e for e in errors if e is not None]
    result = {"detected":detected,"tracked":len(p),"cells":occupied,
              "visible":sum(visible),"consistent":sum(e<=2 for e in valid),
              "endpoint_median_px":float(np.median(valid)) if valid else None,
              "ransac_inliers":ransac,"ransac_fraction":ransac/len(p) if len(p) else None,
              "pose":None,"status":"insufficient_pose_support",
              "points0_uv":p.tolist(),"points1_uv":q.tolist(),
              "reference_endpoint_px":errors}
    if fit is not None:
        r,t,inliers = fit
        truth_r = np.asarray(camera(sign).axes)
        truth_t = -truth_r @ np.asarray(camera(sign).origin)
        truth_t /= np.linalg.norm(truth_t)
        angle = lambda value: float(np.degrees(np.arccos(np.clip(value,-1,1))))
        result["pose"] = geometry_metrics(p[inliers],q[inliers],r,t) | {
            "rotation_deg": angle((np.trace(r @ truth_r.T)-1)/2),
            "translation_direction_deg": angle(t @ truth_t),
            "rotation_10":r.tolist(),"unit_translation_10":t.tolist(),
            "cheirality_mask":inliers.tolist()}
        result["status"] = "estimated"
    return result
