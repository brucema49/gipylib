"""Low-level mounting rotation parameterizations shared by INS and motion."""
import numpy as np


def rotation_error_basis(angles_rad) -> tuple[np.ndarray, np.ndarray]:
    """Return ``Rz(yaw) Ry(pitch)`` and its two vehicle-frame error axes."""
    angles = np.asarray(angles_rad, dtype=np.float64)
    if angles.shape != (2,) or not np.all(np.isfinite(angles)):
        raise ValueError("pitch/yaw mounting residual must be a finite 2-vector")
    pitch, yaw = map(float, angles)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    basis = np.column_stack((rz[:, 1], np.array([0.0, 0.0, 1.0])))
    return rz @ ry, basis


def _project_to_so3(matrix) -> np.ndarray:
    matrix = np.asarray(matrix, dtype=np.float64)
    if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
        raise ValueError("rotation matrix must be a finite 3x3 matrix")
    u, _, vt = np.linalg.svd(matrix)
    result = u @ vt
    if np.linalg.det(result) < 0.0:
        u[:, -1] *= -1.0
        result = u @ vt
    return result


def rotation_from_pitch_yaw(reference, angles_rad) -> np.ndarray:
    """Compose two local residual angles with a full SO(3) reference."""
    reference = _project_to_so3(reference)
    local, _ = rotation_error_basis(angles_rad)
    return _project_to_so3(local @ reference)
