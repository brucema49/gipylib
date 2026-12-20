"""SO(3) helpers and observability gates for vehicle extrinsic states."""
from collections import deque

import numpy as np

from src.core.ins.transfer_matrix import rodrigues
from src.core.ins.mounting_rotation import (
    rotation_error_basis,
    rotation_from_pitch_yaw,
)


def rotation_from_rpy_degrees(rpy_deg) -> np.ndarray:
    """作用：Build a body-to-vehicle DCM as ``Rz(yaw) Ry(pitch) Rx(roll)``.

参数说明：
    rpy_deg: 调用方传入的 rpy_deg 数据，供当前处理流程使用。

输出说明：
    返回 np.ndarray 类型的结果。"""
    rpy = np.asarray(rpy_deg, dtype=np.float64)
    if rpy.shape != (3,) or not np.all(np.isfinite(rpy)):
        raise ValueError("vehicle rotation RPY prior must contain three finite degrees")
    roll, pitch, yaw = np.radians(rpy)
    cr, sr = np.cos(roll), np.sin(roll)
    cp, sp = np.cos(pitch), np.sin(pitch)
    cy, sy = np.cos(yaw), np.sin(yaw)
    rx = np.array([[1.0, 0.0, 0.0], [0.0, cr, -sr], [0.0, sr, cr]])
    ry = np.array([[cp, 0.0, sp], [0.0, 1.0, 0.0], [-sp, 0.0, cp]])
    rz = np.array([[cy, -sy, 0.0], [sy, cy, 0.0], [0.0, 0.0, 1.0]])
    return rz @ ry @ rx


def project_to_so3(matrix) -> np.ndarray:
    """作用：Project a finite 3x3 matrix to its nearest proper rotation.

参数说明：
    matrix: 调用方传入的 matrix 数据，供当前处理流程使用。

输出说明：
    返回 np.ndarray 类型的结果。"""
    matrix = np.asarray(matrix, dtype=np.float64)
    if matrix.shape != (3, 3) or not np.all(np.isfinite(matrix)):
        raise ValueError("rotation matrix must be a finite 3x3 matrix")
    u, _, vt = np.linalg.svd(matrix)
    rotation = u @ vt
    if np.linalg.det(rotation) < 0.0:
        u[:, -1] *= -1.0
        rotation = u @ vt
    return rotation


def inject_rotation(rotation, delta) -> np.ndarray:
    """作用：Apply a left-multiplicative SO(3) error and restore orthogonality.

参数说明：
    rotation: 调用方传入的 rotation 数据，供当前处理流程使用。
    delta: 调用方传入的 delta 数据，供当前处理流程使用。

输出说明：
    返回 np.ndarray 类型的结果。"""
    delta = np.asarray(delta, dtype=np.float64)
    if delta.shape != (3,) or not np.all(np.isfinite(delta)):
        raise ValueError("rotation correction must be a finite 3-vector")
    return project_to_so3(rodrigues(delta) @ np.asarray(rotation, dtype=np.float64))


class VehicleExtrinsicsController:
    """Release only excited extrinsic directions supported by healthy GNSS."""

    def __init__(self, config: dict, *, parameter="rotation"):
        """作用：初始化对象并保存后续处理所需的参数。

参数说明：
    config (dict): 运行配置字典，包含当前模块所需的选项。
    parameter: 调用方传入的 parameter 数据，供当前处理流程使用。

输出说明：
    无返回值；函数执行结果为 None。"""
        cfg = (config or {}).get("vehicle_extrinsics", {}) or {}
        self.parameter = str(parameter).strip().lower()
        if self.parameter not in {"rotation", "translation"}:
            raise ValueError("extrinsic controller parameter must be rotation or translation")
        rotation_model = str(
            cfg.get("rotation_model", "so3")).strip().lower()
        self.parameter_dim = (
            2 if self.parameter == "rotation" and rotation_model == "pitch_yaw"
            else 3)
        self.window_s = float(cfg.get("calibration_window_s", 30.0))
        if self.parameter == "rotation":
            self.min_signal = float(cfg.get("calibration_min_speed_mps", 3.0))
            self.low_signal_reason = "low_speed"
        else:
            self.min_signal = float(
                cfg.get("calibration_min_angular_rate_rad_s", 0.05))
            self.low_signal_reason = "low_angular_rate"
        self.min_ratio = float(cfg.get("singular_value_ratio_min", 1e-3))
        self.minimum_effective_singular_value = float(
            cfg.get("minimum_effective_singular_value", 1.0))
        self.minimum_samples = int(cfg.get("minimum_samples", 3))
        self.release_steps = int(cfg.get("release_steps", 3))
        self.minimum_sample_interval_s = float(cfg.get(
            "calibration_min_sample_interval_s",
            1.0 if self.parameter == "rotation" else 0.0))
        if not np.isfinite(self.window_s) or self.window_s <= 0.0:
            raise ValueError("vehicle_extrinsics.calibration_window_s must be positive")
        if not np.isfinite(self.min_signal) or self.min_signal < 0.0:
            raise ValueError("vehicle extrinsic calibration signal threshold must be nonnegative")
        if not np.isfinite(self.min_ratio) or not 0.0 < self.min_ratio <= 1.0:
            raise ValueError("vehicle_extrinsics.singular_value_ratio_min must be in (0, 1]")
        if (not np.isfinite(self.minimum_effective_singular_value)
                or self.minimum_effective_singular_value <= 0.0):
            raise ValueError(
                "vehicle_extrinsics.minimum_effective_singular_value must be positive")
        if self.minimum_samples < 1:
            raise ValueError("vehicle_extrinsics.minimum_samples must be positive")
        if self.release_steps < 1:
            raise ValueError("vehicle_extrinsics.release_steps must be positive")
        if (not np.isfinite(self.minimum_sample_interval_s)
                or self.minimum_sample_interval_s < 0.0):
            raise ValueError(
                "vehicle_extrinsics.calibration_min_sample_interval_s "
                "must be finite and nonnegative")
        self._history = deque()
        self.release_fraction = 0.0
        self.projector = np.zeros(
            (self.parameter_dim, self.parameter_dim), dtype=np.float64)
        self.last_report = {
            "rank": 0, "projector": self.projector.copy(),
            "release_fraction": self.release_fraction,
            "released_rank": 0.0,
            "singular_values": [], "sample_count": 0,
            "reason": "not_enough_motion",
        }

    def update(self, timestamp, independent_H, R, gnss_health, *,
               state_covariance=None, parameter_index=None,
               consider_jacobian=None, consider_cross_covariance=None,
               consider_variance=None):
        """作用：Update the rolling whitened-Jacobian subspace.

``independent_H`` may be the selected extrinsic's three columns, or a
full-state Jacobian accompanied by its prior covariance and
``parameter_index``. In the latter case, marginalize navigation and
other state uncertainty before measuring effective extrinsic
information. For rotation, the signal threshold is speed; for
translation it is turn rate. A weak effective information level keeps
the corresponding gain directions frozen even when GNSS is recent.

参数说明：
    timestamp: 数据对应的时间戳，单位由调用方约定。
    independent_H: 调用方传入的 independent_H 数据，供当前处理流程使用。
    R: 观测噪声协方差矩阵。
    gnss_health: 调用方传入的 gnss_health 数据，供当前处理流程使用。
    state_covariance: 调用方传入的 state_covariance 数据，供当前处理流程使用。
    parameter_index: 调用方传入的 parameter_index 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        timestamp = float(timestamp)
        H = np.asarray(independent_H, dtype=np.float64)
        R = np.asarray(R, dtype=np.float64)
        if not np.isfinite(timestamp):
            raise ValueError("vehicle extrinsic observation time must be finite")
        if H.ndim != 2 or not np.all(np.isfinite(H)):
            raise ValueError("independent_H must be a finite matrix")
        if (state_covariance is None) != (parameter_index is None):
            raise ValueError(
                "state_covariance and parameter_index must be provided together")
        consider_values = (consider_jacobian, consider_cross_covariance,
                           consider_variance)
        if any(value is not None for value in consider_values):
            if (state_covariance is None
                    or any(value is None for value in consider_values)):
                raise ValueError(
                    "Schmidt consideration requires H, cross-covariance, "
                    "variance, and full state covariance")
            Hc = np.asarray(consider_jacobian, dtype=np.float64)
            cross = np.asarray(
                consider_cross_covariance, dtype=np.float64).reshape(-1)
            variance = float(consider_variance)
            P_active = np.asarray(state_covariance, dtype=np.float64)
            if Hc.ndim == 1:
                Hc = Hc[:, None]
            if (Hc.shape != (H.shape[0], 1)
                    or cross.shape != (P_active.shape[0],)
                    or not np.all(np.isfinite(Hc))
                    or not np.all(np.isfinite(cross))
                    or not np.isfinite(variance) or variance < 0.0):
                raise ValueError("invalid fixed-roll Schmidt consideration inputs")
            H = np.column_stack((H, Hc))
            state_covariance = np.block([
                [P_active, cross[:, None]],
                [cross[None, :], np.array([[variance]], dtype=np.float64)],
            ])
        if state_covariance is None:
            if H.shape[1] != self.parameter_dim:
                raise ValueError(
                    f"independent_H must have {self.parameter_dim} columns "
                    "without state covariance")
            H_effective = H
            R_effective = R
        else:
            P = np.asarray(state_covariance, dtype=np.float64)
            index = int(parameter_index)
            if (P.shape != (H.shape[1], H.shape[1])
                    or not np.all(np.isfinite(P))
                    or not np.allclose(P, P.T, atol=1e-8)):
                raise ValueError(
                    "state_covariance must be a finite symmetric square matrix matching H")
            if index < 0 or index + self.parameter_dim > H.shape[1]:
                raise ValueError("parameter_index is outside the state Jacobian")
            H_effective, R_effective = self._marginalize_state_uncertainty(
                H, R, P, index, self.parameter_dim)
        if (R_effective.shape != (H.shape[0], H.shape[0])
                or not np.all(np.isfinite(R_effective))):
            raise ValueError(
                "effective measurement covariance dimensions must match H")
        if not np.allclose(R_effective, R_effective.T, atol=1e-8):
            raise ValueError("effective measurement covariance must be symmetric")
        H_extrinsic = (H[:, parameter_index:parameter_index + self.parameter_dim]
                       if state_covariance is not None else H)
        if not np.allclose(R, R.T, atol=1e-10):
            raise ValueError("extrinsic covariance must be symmetric")

        if not gnss_health:
            return self._freeze("gnss_unhealthy")
        implied_signal = float(
            np.linalg.norm(H_extrinsic, ord="fro") / np.sqrt(2.0))
        if implied_signal < self.min_signal:
            return self._freeze(self.low_signal_reason)
        try:
            whitened = np.linalg.solve(
                np.linalg.cholesky(R_effective), H_effective)
        except np.linalg.LinAlgError as exc:
            raise ValueError(
                "effective extrinsic measurement covariance must be positive definite") from exc
        if self._history and timestamp < self._history[-1][0]:
            raise ValueError("vehicle extrinsic calibration timestamps must be monotonic")
        if (self._history and self.minimum_sample_interval_s > 0.0
                and timestamp - self._history[-1][0]
                < self.minimum_sample_interval_s):
            return self.last_report
        self._history.append((timestamp, whitened))
        while self._history and timestamp - self._history[0][0] > self.window_s:
            self._history.popleft()

        return self._evaluate_history(advance_release=True)

    def _evaluate_history(self, *, advance_release, stale=False):
        """作用：Rebuild the observable subspace from the currently valid window.

参数说明：
    advance_release: 调用方传入的 advance_release 数据，供当前处理流程使用。
    stale: 调用方传入的 stale 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        if len(self._history) < self.minimum_samples:
            return self._freeze(
                "stale_excitation" if stale else "not_enough_samples",
                keep_history=True,
            )
        matrix = np.vstack([item[1] for item in self._history])
        _, singular_values, vt = np.linalg.svd(matrix, full_matrices=False)
        if singular_values.size == 0 or singular_values[0] <= 1e-12:
            return self._freeze(
                "stale_excitation" if stale else "no_rotation_information",
                keep_history=True,
            )
        if singular_values[0] < self.minimum_effective_singular_value:
            reason = "stale_excitation" if stale else "weak_effective_information"
            report = self._freeze(reason, keep_history=True)
            report["singular_values"] = singular_values.tolist()
            self.last_report = report
            return report
        threshold = max(self.minimum_effective_singular_value,
                        singular_values[0] * self.min_ratio)
        observable = singular_values >= threshold
        rank = int(np.count_nonzero(observable))
        if rank == 0:
            return self._freeze(
                "stale_excitation" if stale else "no_rotation_information",
                keep_history=True,
            )
        basis = vt[observable, :]
        if advance_release:
            self.release_fraction = min(
                1.0, self.release_fraction + 1.0 / self.release_steps)
        self.projector = self.release_fraction * (basis.T @ basis)
        self.last_report = {
            "rank": rank,
            "projector": self.projector.copy(),
            "release_fraction": self.release_fraction,
            "released_rank": float(np.trace(self.projector)),
            "singular_values": singular_values.tolist(),
            "sample_count": len(self._history),
            "reason": ("stale_window_pruned" if stale else
                       "observable_subspace" if rank == 3 else
                       "partial_observability"),
        }
        return self.last_report

    @staticmethod
    def _marginalize_state_uncertainty(
            H, R, P, parameter_index, parameter_dim=3):
        """作用：Form the measurement model conditional on the extrinsic block.

The remaining state is a nuisance parameter. Its conditional prior
covariance is added to measurement noise, and its conditional mean
contribution is included in the effective extrinsic Jacobian.

参数说明：
    H: 观测模型的设计矩阵。
    R: 观测噪声协方差矩阵。
    P: 状态误差协方差矩阵。
    parameter_index: 调用方传入的 parameter_index 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        index = int(parameter_index)
        parameter_dim = int(parameter_dim)
        extrinsic_indices = np.arange(index, index + parameter_dim)
        nuisance_indices = np.concatenate((
            np.arange(0, index),
            np.arange(index + parameter_dim, H.shape[1])))
        H_extrinsic = H[:, extrinsic_indices]
        if nuisance_indices.size == 0:
            return H_extrinsic, R.copy()

        H_nuisance = H[:, nuisance_indices]
        P_ee = 0.5 * (P[np.ix_(extrinsic_indices, extrinsic_indices)]
                      + P[np.ix_(extrinsic_indices, extrinsic_indices)].T)
        P_ne = P[np.ix_(nuisance_indices, extrinsic_indices)]
        P_nn = P[np.ix_(nuisance_indices, nuisance_indices)]
        inverse_ee = np.linalg.pinv(P_ee, rcond=1e-12)
        conditional_map = P_ne @ inverse_ee
        conditional_covariance = P_nn - conditional_map @ P_ne.T
        conditional_covariance = 0.5 * (
            conditional_covariance + conditional_covariance.T)
        eigenvalues, eigenvectors = np.linalg.eigh(conditional_covariance)
        conditional_covariance = (
            eigenvectors * np.maximum(eigenvalues, 0.0)) @ eigenvectors.T
        H_effective = H_extrinsic + H_nuisance @ conditional_map
        R_effective = R + H_nuisance @ conditional_covariance @ H_nuisance.T
        R_effective = 0.5 * (R_effective + R_effective.T)
        return H_effective, R_effective

    def state_gain_projector(self, dimension: int, rotation_index: int) -> np.ndarray:
        """作用：Embed the observable rotation projector in the full EKF state.

参数说明：
    dimension (int): int 类型的 dimension 输入，供本函数执行对应处理。
    rotation_index (int): int 类型的 rotation_index 输入，供本函数执行对应处理。

输出说明：
    返回 np.ndarray 类型的结果。"""
        dimension = int(dimension)
        rotation_index = int(rotation_index)
        parameter_dim = self.parameter_dim
        if (dimension < 0 or rotation_index < 0
                or rotation_index + parameter_dim > dimension):
            raise ValueError("vehicle rotation index is outside the state vector")
        result = np.eye(dimension, dtype=np.float64)
        result[rotation_index:rotation_index + parameter_dim,
               rotation_index:rotation_index + parameter_dim] = self.projector
        return result

    def expire(self, timestamp):
        """作用：Prune stale samples and refresh the supported gain subspace.

参数说明：
    timestamp: 数据对应的时间戳，单位由调用方约定。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        timestamp = float(timestamp)
        if not np.isfinite(timestamp):
            raise ValueError("vehicle extrinsic expiry time must be finite")
        if not self._history:
            return self.last_report
        removed = False
        while self._history and timestamp - self._history[0][0] > self.window_s:
            self._history.popleft()
            removed = True
        if not removed:
            return self.last_report
        return self._evaluate_history(advance_release=False, stale=True)

    def freeze(self, reason="gnss_unhealthy"):
        """作用：Clear the active rotation subspace when its supporting data expires.

参数说明：
    reason: 调用方传入的 reason 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        return self._freeze(str(reason))

    def _freeze(self, reason, *, keep_history=False):
        """作用：处理freeze并返回对应结果。

参数说明：
    reason: 调用方传入的 reason 数据，供当前处理流程使用。
    keep_history: 调用方传入的 keep_history 数据，供当前处理流程使用。

输出说明：
    返回函数计算、转换或整理后的结果。"""
        self.release_fraction = 0.0
        self.projector = np.zeros(
            (self.parameter_dim, self.parameter_dim), dtype=np.float64)
        if not keep_history:
            self._history.clear()
        self.last_report = {
            "rank": int(round(float(np.trace(self.projector)))),
            "projector": self.projector.copy(),
            "release_fraction": self.release_fraction,
            "released_rank": 0.0,
            "singular_values": self.last_report.get("singular_values", []),
            "sample_count": len(self._history),
            "reason": reason,
        }
        return self.last_report
