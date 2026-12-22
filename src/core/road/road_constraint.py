"""道路伪量测线性化。

按 ECEF 误差状态和 FRD 安装参数构造横向、航向 Z/H/R，检查边界死区与 NIS。使用当前 si.dim 分配列，Joseph 更新及反馈由调用方执行。
"""

from __future__ import annotations

import math
from typing import TYPE_CHECKING

import numpy as np

from src.core.ins.earth_param import llh2ecef
from src.core.ins.mounting_rotation import rotation_error_basis
from src.core.ins.transfer_matrix import skew

from .road_config import RoadConfig
from .road_geometry import uses_vehicle_extrinsics, vehicle_geometry
from .road_types import RoadConstraintResult, RoadMeasurement, RoadRow

if TYPE_CHECKING:
    from src.core.ins.lc_estimator import LcEstimator


class RoadConstraint:
    def __init__(self, config: RoadConfig):
        self.config = config

    def build(
        self, estimator: LcEstimator, measurement: RoadMeasurement
    ) -> RoadConstraintResult:
        """按预测减观测构造 Z，门控使用 Z - H @ x。"""
        reasons = list(measurement.reasons)
        if not measurement.eligible_rows:
            return RoadConstraintResult(None, (), None, tuple(reasons))

        state = estimator.state
        si = estimator.si
        n = int(si.dim)
        x = np.asarray(estimator.x, dtype=np.float64).reshape(-1)
        P = np.asarray(estimator.P, dtype=np.float64)
        if x.shape != (n,) or P.shape != (n, n) or not (
            np.all(np.isfinite(x)) and np.all(np.isfinite(P))
        ):
            return RoadConstraintResult(
                None, (), None, self._append_reason(reasons, "invalid_state")
            )

        try:
            B = np.asarray(measurement.frame.ecef_to_enu, dtype=np.float64)
            segment = measurement.segment_lonlat
            anchor_e = llh2ecef(
                math.radians(float(segment[0][1])),
                math.radians(float(segment[0][0])),
                0.0,
            )
            normal = np.asarray(measurement.normal_en, dtype=np.float64)
            normal_norm = float(np.linalg.norm(normal))
            if B.shape != (3, 3) or normal.shape != (2,) \
                    or not np.all(np.isfinite(B)) \
                    or not np.all(np.isfinite(normal)) \
                    or normal_norm < 1e-12:
                raise ValueError("invalid road geometry")
            normal = normal / normal_norm
            horizontal = B[:2, :]
            state_pos = np.asarray(state.pos_e, dtype=np.float64)
            C_b_e = np.asarray(state.C_b_e, dtype=np.float64)
            if state_pos.shape != (3,) or C_b_e.shape != (3, 3) \
                    or not np.all(np.isfinite(state_pos)) \
                    or not np.all(np.isfinite(C_b_e)):
                raise ValueError("invalid INS state geometry")
        except (AttributeError, IndexError, TypeError, ValueError):
            return RoadConstraintResult(
                None, (), None, self._append_reason(reasons, "invalid_geometry")
            )

        Z_rows: list[float] = []
        H_rows: list[np.ndarray] = []
        variance_rows: list[float] = []
        row_labels: list[RoadRow] = []
        use_extrinsics = uses_vehicle_extrinsics(si)
        try:
            R_b_v, imu_leverarm = vehicle_geometry(state, si)
        except (AttributeError, TypeError, ValueError):
            return RoadConstraintResult(None, (), None, self._append_reason(reasons, "invalid_state"))
        if R_b_v.shape != (3, 3) or not np.all(np.isfinite(R_b_v)):
            return RoadConstraintResult(None, (), None, self._append_reason(reasons, "invalid_state"))
        if imu_leverarm.shape != (3,) or not np.all(np.isfinite(imu_leverarm)):
            return RoadConstraintResult(
                None, (), None, self._append_reason(reasons, "invalid_state")
            )
        lever_e = C_b_e @ imu_leverarm
        lateral_gradient = normal @ horizontal

        for row, target, variance in zip(
            measurement.eligible_rows, measurement.targets, measurement.variances
        ):
            if row == "lateral":
                if measurement.lateral_mode == "boundary":
                    width = measurement.half_width_m
                    if width is None or not math.isfinite(width) or width <= 0.0:
                        self._append_reason_in_place(reasons, "lateral:unknown_width")
                        continue
                point_c = state_pos + lever_e
                lateral = float(
                    normal @ (horizontal @ (point_c - anchor_e))
                )
                if not math.isfinite(lateral):
                    self._append_reason_in_place(reasons, "lateral:invalid")
                    continue
                if (measurement.lateral_mode == "boundary"
                        and abs(lateral) <= float(measurement.half_width_m)):
                    self._append_reason_in_place(reasons, "lateral:inside")
                    continue

                H_row = np.zeros(n, dtype=np.float64)
                H_row[si.pos:si.pos + 3] = lateral_gradient
                H_row[si.att:si.att + 3] = -lateral_gradient @ skew(lever_e)
                if use_extrinsics and si.has_vehicle_translation():
                    H_row[si.vehicle_translation:si.vehicle_translation + 3] = lateral_gradient @ C_b_e
                elif not use_extrinsics and si.has_imu_leverarm():
                    H_row[si.imu_leverarm:si.imu_leverarm + 3] = \
                        lateral_gradient @ C_b_e
                Z_rows.append(lateral - float(target))
                H_rows.append(H_row)
                variance_rows.append(float(variance))
                row_labels.append(row)
                continue

            if row == "heading":
                forward_e = C_b_e @ R_b_v.T @ np.array([1.0, 0.0, 0.0])
                forward_u = B @ forward_e
                q_forward = float(forward_u[0] ** 2 + forward_u[1] ** 2)
                if not math.isfinite(q_forward) or q_forward < 1e-6:
                    self._append_reason_in_place(reasons, "heading:degenerate")
                    continue

                heading = math.atan2(float(forward_u[0]), float(forward_u[1]))
                Z_rows.append(self._wrap_angle(heading - float(target)))
                g = np.array([
                    forward_u[1] / q_forward,
                    -forward_u[0] / q_forward,
                    0.0,
                ], dtype=np.float64)
                H_row = np.zeros(n, dtype=np.float64)
                H_row[si.att:si.att + 3] = -g @ B @ skew(forward_e)
                if use_extrinsics and si.has_vehicle_rotation():
                    # R_b_v receives a left rotation correction. H is the
                    # negative derivative under closed-loop feedback.
                    J = -g @ B @ C_b_e @ R_b_v.T @ skew(np.array([1.0, 0.0, 0.0]))
                    index = si.vehicle_rotation
                    if si.vehicle_rotation_dim == 2:
                        _, basis = rotation_error_basis(state.vehicle_mounting_residual_rad)
                        H_row[index:index + 2] = J @ basis
                    else:
                        H_row[index:index + 3] = J
                elif not use_extrinsics and si.has_imu_angle():
                    D = np.column_stack((
                        R_b_v[:, 1], np.array([0.0, 0.0, 1.0]),
                    ))
                    H_row[si.imu_angle:si.imu_angle + 2] = -g @ B @ C_b_e \
                        @ R_b_v.T @ skew(np.array([1.0, 0.0, 0.0])) @ D
                H_rows.append(H_row)
                variance_rows.append(float(variance))
                row_labels.append(row)
                continue

            self._append_reason_in_place(reasons, f"{row}:unsupported")

        if not row_labels:
            return RoadConstraintResult(None, (), None, tuple(reasons))

        Z = np.asarray(Z_rows, dtype=np.float64)
        H = np.asarray(H_rows, dtype=np.float64)
        R = np.diag(np.asarray(variance_rows, dtype=np.float64))
        if (Z.shape != (len(row_labels),)
                or H.shape != (len(row_labels), n)
                or not np.all(np.isfinite(Z))
                or not np.all(np.isfinite(H))
                or not np.all(np.isfinite(R))
                or np.any(np.diag(R) <= 0.0)):
            return RoadConstraintResult(
                None, (), None, self._append_reason(reasons, "invalid_measurement")
            )

        P = 0.5 * (P + P.T)
        S_raw = H @ P @ H.T + R
        S = 0.5 * (S_raw + S_raw.T)
        innovation = Z - H @ x
        if not np.all(np.isfinite(S)) or not np.all(np.isfinite(innovation)) \
                or np.any(np.diag(S) <= 0.0):
            return RoadConstraintResult(
                None, (), None, self._append_reason(reasons, "invalid_innovation")
            )

        try:
            initial_nis = float(innovation @ np.linalg.solve(S, innovation))
        except np.linalg.LinAlgError:
            return RoadConstraintResult(
                None, (), None, self._append_reason(reasons, "singular_innovation")
            )
        if not math.isfinite(initial_nis):
            return RoadConstraintResult(
                None, (), None, self._append_reason(reasons, "invalid_innovation")
            )

        gate_1d = self._gate("nis_gate_1d", 6.63)
        row_nis = innovation * innovation / np.diag(S)
        keep = [i for i, value in enumerate(row_nis) if value <= gate_1d]
        for i, value in enumerate(row_nis):
            if i not in keep:
                self._append_reason_in_place(reasons, f"{row_labels[i]}:nis")
        if not keep:
            return RoadConstraintResult(None, (), initial_nis, tuple(reasons))

        keep_array = np.asarray(keep, dtype=int)
        Z_keep = Z[keep_array]
        H_keep = H[keep_array, :]
        R_keep = R[np.ix_(keep_array, keep_array)]
        S_keep_raw = H_keep @ P @ H_keep.T + R_keep
        S_keep = 0.5 * (S_keep_raw + S_keep_raw.T)
        innovation_keep = Z_keep - H_keep @ x
        try:
            nis = float(innovation_keep @ np.linalg.solve(S_keep, innovation_keep))
        except np.linalg.LinAlgError:
            return RoadConstraintResult(
                None, (), initial_nis,
                self._append_reason(reasons, "singular_innovation")
            )
        gate = self._gate("nis_gate_2d", 9.21) if len(keep) == 2 else gate_1d
        if not math.isfinite(nis) or nis > gate:
            self._append_reason_in_place(reasons, "joint_nis")
            return RoadConstraintResult(None, (), nis, tuple(reasons))

        kept_labels = tuple(row_labels[i] for i in keep)
        return RoadConstraintResult(
            (Z_keep, H_keep, R_keep), kept_labels, nis, tuple(reasons)
        )

    @staticmethod
    def _wrap_angle(angle: float) -> float:
        return math.atan2(math.sin(angle), math.cos(angle))

    def _gate(self, name: str, default: float) -> float:
        value = float(getattr(self.config, name, default))
        return value if math.isfinite(value) and value > 0.0 else default

    @staticmethod
    def _append_reason(reasons: list[str], reason: str) -> tuple[str, ...]:
        RoadConstraint._append_reason_in_place(reasons, reason)
        return tuple(reasons)

    @staticmethod
    def _append_reason_in_place(reasons: list[str], reason: str) -> None:
        if reason not in reasons:
            reasons.append(reason)
