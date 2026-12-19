"""A small metric pairwise pose graph with a frozen linear Gaussian prior."""
from dataclasses import dataclass

import numpy as np
from scipy.spatial.transform import Rotation


def matrix(x):
    out = np.eye(4)
    out[:3, :3] = Rotation.from_rotvec(x[3:]).as_matrix()
    out[:3, 3] = x[:3]
    return out


def chart(pose):
    return np.r_[pose[:3, 3], Rotation.from_matrix(pose[:3, :3]).as_rotvec()]


def rigid_inverse(x):
    out = np.eye(4)
    out[:3, :3] = x[:3, :3].T
    out[:3, 3] = -out[:3, :3] @ x[:3, 3]
    return out


def normal_factor(measurement, x, y):
    inv = rigid_inverse(measurement)

    def error(a, b):
        residual = inv @ rigid_inverse(matrix(b)) @ matrix(a)
        return chart(residual) / [.04, .04, .04, .025, .025, .025]

    r = error(x, y)
    eps = 1e-6
    jacobian = np.column_stack(
        [(error(x+t, y)-r)/eps for t in eps*np.eye(6)] +
        [(error(x, y+t)-r)/eps for t in eps*np.eye(6)]
    )
    norm = np.linalg.norm(r)
    weight = min(1., 2.5 / max(norm, 1e-15))
    return weight * (jacobian.T @ jacobian), weight * (jacobian.T @ r)


def schur(h, g, remove):
    """Reduce a PSD normal system; reject forcing in unobservable directions."""
    keep = np.delete(np.arange(len(g)), remove)
    a = h[np.ix_(remove, remove)]
    b = h[np.ix_(remove, keep)]
    values, u = np.linalg.eigh((a+a.T)/2)
    tol = max(1e-10, np.max(np.abs(values), initial=0)*1e-10)
    if np.any(values < -tol):
        raise ValueError("Indefinite eliminated block")
    good = values > tol
    rhs = np.column_stack((b, g[remove]))
    projected = u.T @ rhs
    if np.linalg.norm(projected[~good]) > 1e-8 * max(1., np.linalg.norm(rhs)):
        raise ValueError("Nullspace carries nonzero coupling or gradient")
    solve = u[:, good] @ (projected[good] / values[good, None])
    reduced = h[np.ix_(keep, keep)] - b.T @ solve[:, :-1]
    gradient = g[keep] - b.T @ solve[:, -1]
    return (reduced+reduced.T)/2, gradient


@dataclass
class Prior:
    ids: list
    center: np.ndarray
    h: np.ndarray
    g: np.ndarray


class Graph:
    def __init__(self):
        self.poses = {}
        self.edges = []
        self.prior = None

    def normal(self, edges):
        ids = sorted(i for i in self.poses if i != 0)
        slots = {i: np.arange(6) + 6*n for n, i in enumerate(ids)}
        size = len(ids)*6
        h, g = np.zeros((size,size)), np.zeros(size)
        if self.prior is not None:
            prior = self.prior
            ix = np.asarray([j for i in prior.ids for j in slots[i]], dtype=int)
            x = np.concatenate([self.poses[i] for i in prior.ids]) if prior.ids else np.empty(0)
            h[np.ix_(ix,ix)] += prior.h
            g[ix] += prior.g + prior.h @ (x-prior.center)
        for i, j, measurement in edges:
            hh, gg = normal_factor(measurement,self.poses[i],self.poses[j])
            source = np.r_[np.arange(6) if i else [], np.arange(6,12) if j else []].astype(int)
            dest = np.r_[slots.get(i, []),slots.get(j, [])].astype(int)
            h[np.ix_(dest,dest)] += hh[np.ix_(source,source)]
            g[dest] += gg[source]
        return ids,h,g

    def optimize(self):
        for _ in range(3):
            ids,h,g = self.normal(self.edges)
            if not ids:
                return
            eigen = np.linalg.eigvalsh(h)
            if eigen[0] <= max(1e-10, eigen[-1]*1e-10):
                raise ValueError("Unobservable active pose system")
            step = np.linalg.solve(h,-g).reshape(-1,6)
            for i, delta in zip(ids,step,strict=True):
                self.poses[i] += delta

    def evict(self, idx):
        used = [e for e in self.edges if idx in e[:2]]
        ids,h,g = self.normal(used)
        if idx != 0:
            h,g = schur(h,g,6*ids.index(idx)+np.arange(6))
            ids.remove(idx)
        center = np.concatenate([self.poses[i] for i in ids]) if ids else np.empty(0)
        self.prior = Prior(ids,center,h,g)
        self.edges = [e for e in self.edges if idx not in e[:2]]
        del self.poses[idx]
        return {"consumed_factors":len(used),"prior_rank":int(np.linalg.matrix_rank(h)) if h.size else 0,
                "h_norm":float(np.linalg.norm(h)),"g_norm":float(np.linalg.norm(g))}
