"""Conditional local photometric and normalized pose information."""
import numpy as np

LENGTH_M = 10.
RESIDUAL_SD = np.sqrt(2) * .01
RANK_RTOL = 1e-9


def local_information(gradients, residual_covariance):
    """Whiten by the SPD residual covariance and return GᵀΣ⁻¹G."""
    g = np.asarray(gradients)
    covariance = np.asarray(residual_covariance)
    if covariance.ndim == 0:
        if not np.isfinite(covariance) or covariance <= 0:
            raise ValueError("Residual variance must be finite and positive")
        whitened = g / np.sqrt(covariance)
    else:
        if (not np.isfinite(covariance).all()
                or not np.allclose(covariance, covariance.T, atol=0, rtol=1e-12)):
            raise ValueError("Residual covariance must be finite and symmetric")
        whitened = np.linalg.solve(np.linalg.cholesky(covariance), g)
    return whitened.swapaxes(-1, -2) @ whitened


def patch_information(code):
    """The trailing axes are rows and columns, in normalized luminance."""
    u = (code[..., 1:-1, 2:] - code[..., 1:-1, :-2]) / 2
    v = (code[..., 2:, 1:-1] - code[..., :-2, 1:-1]) / 2
    g = np.stack((u, v), axis=-1).reshape(*u.shape[:-2], u.shape[-2]*u.shape[-1], 2)
    return local_information(g, RESIDUAL_SD**2)


def pose_jacobian(points, k):
    """∂π/∂q at X in the destination optical frame, twist order t then r."""
    x, y, z = np.moveaxis(np.asarray(points, dtype=float), -1, 0)
    if not np.isfinite(points).all() or np.any(z <= 0):
        raise ValueError("Points must be finite and in front of the camera")
    normalized = np.stack((x/z, y/z), axis=-1)
    project = np.concatenate((
        np.broadcast_to(np.eye(2), normalized.shape[:-1] + (2, 2)),
        -normalized[..., None],
    ), axis=-1)
    project = (k[:2, :2] @ project) / z[..., None, None]
    zero = np.zeros_like(x)
    negative_cross = np.stack((zero, z, -y, -z, zero, x, y, -x, zero), axis=-1)
    negative_cross = negative_cross.reshape(z.shape + (3, 3))
    return np.concatenate((LENGTH_M*project, project @ negative_cross), axis=-1)


def lift(pixel_information, jacobians):
    return jacobians.swapaxes(-1, -2) @ pixel_information @ jacobians


def spectrum(matrix):
    return np.maximum(0., np.linalg.eigvalsh((matrix + matrix.swapaxes(-1, -2))/2))


def rank(eigenvalues):
    return int(np.count_nonzero(eigenvalues > RANK_RTOL * eigenvalues[-1]))


def covariance(matrix):
    """Covariance only when every parameter direction is numerically identified."""
    eig = spectrum(matrix)
    if rank(eig) != len(eig):
        return None
    lower = np.linalg.cholesky(matrix)
    inverse_lower = np.linalg.solve(lower, np.eye(len(eig)))
    return inverse_lower.T @ inverse_lower


def marginal_spectrum(kept, nuisance, cross):
    eig = spectrum(nuisance)
    if rank(eig) != len(eig):
        return None
    whitened = np.linalg.solve(np.linalg.cholesky(nuisance), cross.T)
    return spectrum(kept - whitened.T @ whitened).tolist()


def diagnostics(matrix):
    symmetric = (matrix + matrix.T)/2
    values, vectors = np.linalg.eigh(symmetric)
    values = np.maximum(values, 0.)
    observed = rank(values)
    t, r, tr = symmetric[:3, :3], symmetric[3:, 3:], symmetric[:3, 3:]
    weakest = values <= values[0] + RANK_RTOL*values[-1]
    directions = vectors[:, weakest]
    return {
        "eigenvalues": values.tolist(),
        "rank": observed,
        "condition": float(values[-1]/values[0]) if observed == 6 else None,
        "weakest_projector": (directions @ directions.T).tolist(),
        "coupling_frobenius": float(np.linalg.norm(tr)),
        "translation_with_rotation_nuisance": marginal_spectrum(t, r, tr),
        "rotation_with_translation_nuisance": marginal_spectrum(r, t, tr.T),
    }
