"""松组合 EKF 估计器 (单滤波, StateIndex 参数块管理)。

参考:
- ignav ins-gnss.cc (H 矩阵 + 序贯 Joseph form)
- GINav ins_time_updata.m (中间值法 P 传播)

状态向量 (N = si.dim):
  固定 15 维: [δr^e, δv^e, δψ^e, δb_g, δb_a] (ψ-error, E 系)
  可选: lever_arm(3), imu_angle(2), imu_leverarm(3), time_sync(1)
"""
import dataclasses
import logging
from typing import Optional

import numpy as np

from src.core.data_types import GnssSolution, ImuMeasurement, InsState
from src.core.ins.attitude import dcm2euler, dcm2quat
from src.core.ins.earth_param import cal_Ce2n, ecef2llh
from src.core.ins.ins_update import InsUpdate
from src.core.ins.state_index import StateIndex
from src.core.ins.transfer_matrix import TransferMatrix, rodrigues, skew
from src.core.motion.vehicle_extrinsics import (
    inject_rotation,
    rotation_from_pitch_yaw,
)
from src.core.robust.robust_estimator import (
    build_innovation_monitor,
    build_robust_estimator,
)

logger = logging.getLogger(__name__)


def _so3_left_jacobian(rotation_vector):
    """SO(3) 左雅可比 (用于外参反馈后的协方差重参数化)。"""
    rotation_vector = np.asarray(rotation_vector, dtype=np.float64)
    angle = float(np.linalg.norm(rotation_vector))
    skew_vector = skew(rotation_vector)
    if angle < 1e-5:
        return (np.eye(3) + 0.5 * skew_vector
                + (skew_vector @ skew_vector) / 6.0)
    return (np.eye(3)
            + ((1.0 - np.cos(angle)) / angle ** 2) * skew_vector
            + ((angle - np.sin(angle)) / angle ** 3)
            * (skew_vector @ skew_vector))


class LcEstimator:
    """松组合 EKF 估计器 (单滤波, StateIndex 参数块管理)。

    参考 GREAT-MSF (block 矩阵操作)。
    算法参考 ignav (H 矩阵公式, ψ-error 模型)。
    """

    def __init__(self, state: InsState, P: np.ndarray, config: dict):
        self.ins_update = InsUpdate(state)
        self.si = StateIndex.from_config(config)
        self.tm = TransferMatrix(config, self.si)
        self.P = P.copy().astype(np.float64)
        mounting_uncertainty = getattr(
            state, "vehicle_mounting_uncertainty", None)
        self.mounting_uncertainty = (
            None if mounting_uncertainty is None else
            mounting_uncertainty.copy())
        if self.mounting_uncertainty is not None:
            self.mounting_uncertainty.resize(self.si.dim)
        self.x = np.zeros(self.si.dim, dtype=np.float64)
        # 增益投影矩阵: 对称且特征值 ∈ [0,1], 0 冻结对应方向, 1 完全放开。
        self._gain_projector = np.eye(self.si.dim, dtype=np.float64)
        ext_cfg = (config or {}).get("vehicle_extrinsics", {}) or {}
        default_rotation_step_deg = (
            5.0 if self.si.vehicle_rotation_dim == 2 else 1.0)
        self._max_rotation_step_rad = np.radians(float(
            ext_cfg.get("max_rotation_step_deg", default_rotation_step_deg)))
        self._max_mounting_residual_rad = np.radians(float(
            ext_cfg.get("max_mounting_residual_deg", 20.0)))
        self._max_leverarm_step_m = float(
            ext_cfg.get("max_leverarm_step_m", 0.02))
        if (not np.isfinite(self._max_rotation_step_rad)
                or self._max_rotation_step_rad <= 0.0):
            raise ValueError(
                "vehicle_extrinsics.max_rotation_step_deg must be positive")
        if (not np.isfinite(self._max_mounting_residual_rad)
                or self._max_mounting_residual_rad <= 0.0):
            raise ValueError(
                "vehicle_extrinsics.max_mounting_residual_deg must be positive")
        if (not np.isfinite(self._max_leverarm_step_m)
                or self._max_leverarm_step_m <= 0.0):
            raise ValueError(
                "vehicle_extrinsics.max_leverarm_step_m must be positive")
        self.last_update_rejection = None
        # 可选矩阵诊断：保留最近一次时间更新、量测更新以及闭环反馈增量。
        # 这些值只用于离线对比 KF-GINS，不参与滤波计算。
        self.last_time_update_diag = None
        self.last_meas_update_diag = None
        self.meas_update_diags = []
        self.last_feedback_x = np.zeros(self.si.dim, dtype=np.float64)
        self.robust = build_robust_estimator(config, stage="lc")
        self.innovation_monitor = build_innovation_monitor(config, stage="lc")
        self._innovation_attempt = 0

        ins_cfg = config.get("ins", {})
        self._gnss_pos_std = {
            1: 0.3,    # SOLQ_FIX (RTK fix): RTK 平面精度~0.3m, 增大给 EKF 惯性平滑偶发跳变
            2: 0.3,    # SOLQ_FLOAT (RTK float): RTK FLOAT 平面精度~0.22m, sigma=0.3 给 EKF 适当惯性
            4: 1.0,    # SOLQ_DGPS
            5: 1.0,    # SOLQ_SINGLE (SPP): SPP 平面精度~0.8m, sigma=1.0 信任平面 GNSS
            0: 1.0,    # SOLQ_NONE (fallback)
        }
        # RTK (Q=1/2) 不使用 rtklib 报的 sd (偏大保守, FLOAT sd 可达 2-9m, 实际精度 0.22m);
        # SPP (Q=5) sd 较可靠, 用 max(base_sigma, sd)。
        self._use_gnss_sd_qualities = {4, 5}  # DGPS / SPP 使用 max(sigma, sd)
        self._use_reported_gnss_sd = bool(ins_cfg.get("use_reported_gnss_sd", False))
        self._gnss_sd_scale = float(ins_cfg.get("gnss_sd_scale", 1.0))
        if self._gnss_sd_scale <= 0.0:
            raise ValueError("ins.gnss_sd_scale must be positive")
        self._gnss_sd_axis_scale = np.asarray(
            ins_cfg.get("gnss_sd_axis_scale", [1.0, 1.0, 1.0]),
            dtype=np.float64)
        if self._gnss_sd_axis_scale.shape != (3,) \
                or np.any(self._gnss_sd_axis_scale <= 0.0):
            raise ValueError("ins.gnss_sd_axis_scale must contain three positive values")
        # 垂直 sigma 放大因子: SPP 高程有系统性偏差(~3m), 需放大高程 sigma 让 EKF 不信任
        # RTK 高程精度好(~0.3m), 不需放大。因子作用于 NED 的 Down 分量
        self._vertical_sigma_factor = float(ins_cfg.get("vertical_sigma_factor", 1.0))
        self._gnss_time_sync_noise_s = float(ins_cfg.get("gnss_time_sync_noise_s", 0.005))
        self._gnss_vel_std = ins_cfg.get("gnss_vel_std", 0.5)
        # GREAT closes the INS error state at the same GNSS epoch.  Temporal
        # allocation of a position feedback is therefore deliberately not a
        # supported estimator mode: accepting a fraction would change the
        # state semantics and hide the underlying P/Q/R mismatch.  Keep the
        # attributes as immutable compatibility markers for old callers, but
        # always perform full immediate feedback below.
        self._feedback_pos_enabled = False
        self._feedback_pos_fraction = 1.0
        self._innov_reject_threshold = float(ins_cfg.get("innov_reject_threshold", 0.0))
        self._innov_reject_warmup = int(ins_cfg.get("innov_reject_warmup", 100))
        self._gnss_update_count = 0
        # 历史 GNSS 位置 (用于位置差分计算速度, 当 GNSS 无速度输出时)
        self._prev_gnss_pos: Optional[np.ndarray] = None
        self._prev_gnss_ts: Optional[float] = None

    @property
    def state(self) -> InsState:
        return self.ins_update.state

    def set_gain_projector(self, projector: np.ndarray) -> None:
        """设置对称增益投影 (特征值 0 冻结、1 放开), 在 Joseph 更新前作用。"""
        projector = np.asarray(projector, dtype=np.float64)
        if projector.shape != (self.si.dim, self.si.dim) \
                or not np.all(np.isfinite(projector)):
            raise ValueError("gain projector must be a finite state-dimension square matrix")
        if not np.allclose(projector, projector.T, atol=1e-8):
            raise ValueError("gain constraint must be symmetric")
        eigenvalues = np.linalg.eigvalsh(projector)
        if (np.any(eigenvalues < -1e-8)
                or np.any(eigenvalues > 1.0 + 1e-8)):
            raise ValueError(
                "gain constraint eigenvalues must be within [0, 1]")
        self._gain_projector = projector.copy()

    # ===== 时间更新 =====

    def time_update(self, imu: ImuMeasurement) -> None:
        """IMU 机械编排 + P 协方差传播。

        P: Φ·(P+0.5Q)·Φ^T + 0.5Q (GINav 中间值法)
        """
        # KF-GINS forms F/G from the state and attitude at the beginning of
        # the interval (pvapre), while the nominal mechanization then advances
        # to the current IMU epoch.  Keep that same linearization point.
        prev_C_b_e = self.ins_update.state.C_b_e.copy()
        prev_pos_e = self.ins_update.state.pos_e.copy()
        self.ins_update.update(imu)

        if not self.ins_update.last_update_accepted:
            return

        # InsUpdate is the source of truth for the accepted segment interval:
        # native increments use payload.dt, while rate inputs retain their
        # timestamp-delta semantics.
        dt = float(self.ins_update.last_dt)
        if dt <= 0.0:
            return

        P_before = self.P.copy()
        C_b_e = prev_C_b_e
        f_b = self.ins_update.f_b
        w_b_ib = self.ins_update.w_b_ib
        pos_e = prev_pos_e

        F = self.tm.build_F(C_b_e, f_b, w_b_ib, pos_e)
        Phi = self.tm.build_Phi(F, dt)
        Q = self.tm.build_Q(dt, C_b_e)
        P0 = self.P + 0.5 * Q
        Q_effective = 0.5 * (Phi @ Q @ Phi.T + Q)
        self.P = Phi @ P0 @ Phi.T + 0.5 * Q
        if self.mounting_uncertainty is not None:
            self.mounting_uncertainty.propagate(Phi)
        # Normally x is zero after closed-loop feedback.  A configured
        # partial position feedback retains a mean error; propagate it with
        # the same transition matrix as the covariance.
        if np.any(self.x):
            self.x = Phi @ self.x
        self.P = 0.5 * (self.P + self.P.T)
        self.last_time_update_diag = {
            "timestamp": float(imu.timestamp),
            "dt": float(dt),
            "imu_data_form": self.ins_update.last_data_form,
            "raw_dtheta": self.ins_update.last_raw_dtheta.copy(),
            "raw_dvel": self.ins_update.last_raw_dvel.copy(),
            "segment_dt": float(self.ins_update.last_dt),
            "F": F.copy(),
            "Phi": Phi.copy(),
            # Q is the discrete noise actually used by the covariance
            # propagation; Q_base is the pre-symmetrization GQG^T term.
            "Q": Q_effective,
            "Q_base": Q.copy(),
            "P_before": P_before,
            "P_after": self.P.copy(),
        }

    # ===== 量测更新 =====

    def meas_update_pos(self, gnss: GnssSolution) -> None:
        """GNSS 位置量测更新 (3 维, Joseph form)。

        H 矩阵参考 ignav build_HVR:
          pos: I(3)
          lever_arm: -C_b_e (jacobian: H[ila,pos]=-Cbe)
          time_sync: C_b_e @ skew(w_b_ib) @ lever + v_e (jacobian_p_dt)

        当位置创新范数超过 innov_reject_threshold 时跳过量测更新,
        防止 INS 跟随 GNSS 系统偏差; 速度更新不受影响。
        """
        state = self.ins_update.state
        si = self.si
        lever_e = state.C_b_e @ state.leverarm
        fixed_lever = (np.linalg.norm(state.leverarm) > 1e-12
                        and not si.has_lever_arm())
        if fixed_lever:
            Z = state.pos_e + lever_e - gnss.position
        else:
            Z = state.pos_e - gnss.position

        self._gnss_update_count += 1
        if self._innov_reject_threshold > 0 and self._gnss_update_count > self._innov_reject_warmup:
            innov_norm = float(np.linalg.norm(Z - self.x[si.pos:si.pos+3]))
            if innov_norm > self._innov_reject_threshold:
                logger.debug(
                    "pos update rejected: innov=%.3fm > %.3fm, epoch=%d, Q=%d, ns=%d",
                    innov_norm, self._innov_reject_threshold,
                    self._gnss_update_count, gnss.quality, gnss.num_sv
                )
                return

        H = np.zeros((3, si.dim), dtype=np.float64)
        H[:, si.pos:si.pos+3] = np.eye(3)

        if fixed_lever:
            # The project attitude error is the negative of KF-GINS' phi
            # state (both use left multiplication, with opposite feedback
            # sign).  Keep the GNSS lever-arm Jacobian in that convention.
            H[:, si.att:si.att+3] = -skew(lever_e)

        if si.has_lever_arm():
            H[:, si.lever_arm:si.lever_arm+3] = -state.C_b_e

        if si.has_time_sync():
            lever = state.leverarm
            dt1 = state.C_b_e @ skew(self.ins_update.w_b_ib) @ lever + state.vel_e
            H[:, si.time_sync] = dt1

        R0 = self._build_pos_R(gnss)
        innovation = Z - H @ self.x
        attempt_id = self._observe_gnss_innovation(
            innovation, H, R0, "position", gnss.timestamp)
        R = self._adjust_gnss_R(
            innovation, H, R0, "position", gnss.timestamp)
        if R is None:
            self._finalize_innovation(attempt_id, False)
            return
        accepted = self.joseph_update(
            Z, H, R, update_kind="position",
            update_timestamp=gnss.timestamp)
        self._finalize_innovation(attempt_id, accepted)

    def _adjust_gnss_R(self, innovation, H, R, kind, timestamp):
        """按鲁棒估计器调整 GNSS 位置/速度量测噪声 R。

        GLM/MADR-GLM (method 6/7) 需要分组迭代 EKF, 松组合单步更新拒绝使用。
        Returns:
            调整后的 R; 估计器拒绝该量测时返回 None。
        """
        if self.robust is None or not self.robust.applies_to("gnss"):
            return R
        if self.robust.method in {"glm", "madr_glm"}:
            raise ValueError(
                "robust methods 6/7 require a grouped iterative EKF and are "
                "not supported by LC position/velocity updates")
        adjusted = self.robust.adjust_R(
            innovation, H, R, self.P, source="gnss",
            context={"stage": "lc", "kind": kind, "timestamp": timestamp},
            return_info=True,
        )
        return adjusted.R if adjusted.usable else None

    def _observe_gnss_innovation(self, innovation, H, R, kind, timestamp):
        """向创新监控器记录一次 GNSS 更新尝试, 返回 attempt_id。"""
        monitor = self.innovation_monitor
        if monitor is None:
            return None
        self._innovation_attempt += 1
        attempt_id = f"lc:{kind}:{self._innovation_attempt}"
        monitor.observe(
            epoch_id=timestamp, attempt_id=attempt_id, stage="lc", mode="lc",
            source="gnss", timestamp=timestamp, innovation=innovation,
            H=H, R=R, P=self.P,
            observations=[{"row_id": f"{kind}:{index}", "kind": kind,
                           "unit": "m" if kind == "position" else "m/s"}
                          for index in range(len(innovation))],
        )
        return attempt_id

    def _finalize_innovation(self, attempt_id, accepted):
        """结束一次创新监控记录并标记接受/拒绝状态。"""
        if attempt_id is None or self.innovation_monitor is None:
            return
        method = self.robust.method if self.robust is not None else "none"
        self.innovation_monitor.finalize(
            attempt_id, status="accepted" if accepted else "rejected",
            method=method)

    def _build_pos_R(self, gnss: GnssSolution) -> np.ndarray:
        """构造位置量测噪声协方差 (自适应 sigma + 全协方差矩阵 + 各向异性高程)。

        对角线: max(fixed_sigma, rtk_sd) — 良好历元 rtk_sd 很小, sigma 取固定值;
        偏差历元 rtk_sd 增大, sigma 随之增大以降低 K。
        非对角线: 从 RTK 全协方差矩阵 gnss.cov 提取, 捕获轴向相关性,
        使 EKF 能针对性降低偏差方向上的 Kalman 增益。

        各向异性高程: SPP 高程有系统性偏差(~3m), 需放大 Down 方向 sigma 让 EKF
        不信任高程, 依赖 INS 加速度计积分。通过 NED 旋转实现:
          R_ned = C_e^n @ R_ecef @ (C_e^n)^T
          R_ned[2,2] *= vertical_sigma_factor²  (Down 分量放大)
          R_ecef = (C_e^n)^T @ R_ned @ C_e^n

        time_sync 未估计时, R 中加入时间偏差不确定性 (speed × dt_offset)。
        time_sync 估计时, 时间偏差由状态处理, R 不含 timing 项。
        """
        base_sigma = self._gnss_pos_std.get(gnss.quality, 0.5)
        sigma = np.array([base_sigma] * 3, dtype=np.float64)

        # 仅对 DGPS/SPP 使用 max(sigma, gnss.sd): 这些模式 sd 较可靠;
        # RTK (Q=1/2) 的 rtklib sd 偏大保守 (FLOAT sd 可达 2-9m, 实际 0.22m),
        # 用 base_sigma 即可, 避免 K 过低致 INS 自由漂移。
        if (self._use_reported_gnss_sd and gnss.sd is not None
                and np.all(gnss.sd > 0)):
            sigma = gnss.sd * self._gnss_sd_scale * self._gnss_sd_axis_scale
        elif (gnss.quality in self._use_gnss_sd_qualities
                and gnss.sd is not None and np.all(gnss.sd > 0)):
            sigma = np.maximum(sigma, gnss.sd)

        R = np.diag(sigma ** 2).astype(np.float64)

        if gnss.cov is not None:
            cov_off_diag = gnss.cov - np.diag(np.diag(gnss.cov))
            axis = self._gnss_sd_scale * self._gnss_sd_axis_scale
            R = R + (axis[:, None] * cov_off_diag * axis[None, :])

        # 各向异性高程: 在 NED 系放大 Down 分量 (SPP 高程偏差大)
        if self._vertical_sigma_factor != 1.0:
            lat, lon, _ = ecef2llh(self.ins_update.state.pos_e)
            C_e_n = cal_Ce2n(lat, lon)  # ECEF → NED
            R_ned = C_e_n @ R @ C_e_n.T
            R_ned[2, 2] *= self._vertical_sigma_factor ** 2
            R = C_e_n.T @ R_ned @ C_e_n

        if not self.si.has_time_sync() and self._gnss_time_sync_noise_s > 0.0:
            speed = float(np.linalg.norm(self.ins_update.state.vel_e))
            dt_offset = self._gnss_time_sync_noise_s
            sigma_timing = speed * dt_offset
            R = R + (sigma_timing ** 2) * np.eye(3) / 3.0

        return 0.5 * (R + R.T)

    def meas_update_vel(self, gnss: GnssSolution) -> None:
        """GNSS 速度量测更新 (3 维, Joseph form)。

        H 矩阵参考 ignav build_HVR:
          vel: I(3)
          att: -skew(C_b_e @ lever) (杆臂姿态贡献)
          lever_arm: skew(w_ie_e) @ C_b_e - C_b_e @ skew(w_b_ib) (jacobian_v_dla)
          time_sync: C_b_e @ skew(w_b_ib)² @ lever + a_e (jacobian_v_dt)
        """
        if gnss.velocity is None:
            return
        state = self.ins_update.state
        si = self.si
        Z = state.vel_e - gnss.velocity
        H = np.zeros((3, si.dim), dtype=np.float64)
        H[:, si.vel:si.vel+3] = np.eye(3)

        if np.linalg.norm(state.leverarm) > 1e-9:
            H[:, si.att:si.att+3] = -skew(state.C_b_e @ state.leverarm)

        if si.has_lever_arm():
            dla = skew(self.tm.w_ie_e) @ state.C_b_e \
                - state.C_b_e @ skew(self.ins_update.w_b_ib)
            H[:, si.lever_arm:si.lever_arm+3] = dla

        if si.has_time_sync():
            lever = state.leverarm
            w_skew = skew(self.ins_update.w_b_ib)
            dt2 = state.C_b_e @ w_skew @ w_skew @ lever + self.ins_update.a_e
            H[:, si.time_sync] = dt2

        R0 = self._build_vel_R(gnss)
        innovation = Z - H @ self.x
        attempt_id = self._observe_gnss_innovation(
            innovation, H, R0, "velocity", gnss.timestamp)
        R = self._adjust_gnss_R(
            innovation, H, R0, "velocity", gnss.timestamp)
        if R is None:
            self._finalize_innovation(attempt_id, False)
            return
        accepted = self.joseph_update(
            Z, H, R, update_kind="velocity",
            update_timestamp=gnss.timestamp)
        self._finalize_innovation(attempt_id, accepted)

    def _build_vel_R(self, gnss: GnssSolution) -> np.ndarray:
        """构造速度量测噪声协方差。

        RTK relpos 的 vel_sd 可能极大 (如 20+ m/s), 导致 K≈0 速度更新无效。
        对此类情况 cap 到 _gnss_vel_std, 使 EKF 能有效利用速度量测。
        """
        if gnss.vel_sd is not None and np.all(gnss.vel_sd > 0):
            vel_sd = np.minimum(gnss.vel_sd, self._gnss_vel_std)
            R = np.diag(vel_sd ** 2).astype(np.float64)
        else:
            R = np.diag([self._gnss_vel_std ** 2] * 3).astype(np.float64)
        return 0.5 * (R + R.T)

    def joseph_update(self, Z: np.ndarray, H: np.ndarray,
                      R: np.ndarray, innov_clip: float = 0.0,
                      update_kind: str = "generic",
                      update_timestamp: Optional[float] = None,
                      H_consider: Optional[np.ndarray] = None) -> bool:
        """Joseph form 量测更新 (单滤波, N = si.dim)。

        对应 ignav filter(): 供 GNSS 量测更新和 Constraints 模块调用。

        innov_clip > 0 时启用创新自适应降权: 当创新范数超过 innov_clip
        时, 按比例放大 R 以降低 Kalman 增益, 防止滤波器跟随持续偏差。
        外参单步更新超过配置限值时放大 R (二分搜索最小可行噪声倍率),
        仍不满足则拒绝本次量测更新并返回 False, 不修改状态与协方差。
        """
        n = self.si.dim
        innov = Z - H @ self.x
        if self.mounting_uncertainty is not None:
            Hc = (np.zeros((H.shape[0], 1), dtype=np.float64)
                  if H_consider is None else
                  np.asarray(H_consider, dtype=np.float64))
            if Hc.ndim == 1:
                Hc = Hc[:, None]
            if Hc.shape != (H.shape[0], 1) or not np.all(np.isfinite(Hc)):
                raise ValueError("H_consider must be a finite one-column matrix")
        else:
            Hc = None
            if H_consider is not None and np.any(np.asarray(H_consider) != 0.0):
                raise ValueError(
                    "a nonzero H_consider requires mounting consider covariance")

        if innov_clip > 0:
            innov_norm = float(np.linalg.norm(innov))
            if innov_norm > innov_clip:
                scale = (innov_norm / innov_clip) ** 2
                R = R * scale

        P_before = self.P.copy()

        def solve_candidate(noise_scale, *, suppress_rotation=False):
            """按给定噪声倍率构造一次候选更新并检查外参步长约束。"""
            R_scaled = R * noise_scale
            if self.mounting_uncertainty is None:
                S_scaled = H @ P_before @ H.T + R_scaled
                K_unconstrained = np.linalg.solve(
                    S_scaled, H @ P_before).T
                K_scaled = self._gain_projector @ K_unconstrained
            else:
                S_scaled = self.mounting_uncertainty.innovation_covariance(
                    P_before, H, Hc, R_scaled)
                K_scaled = self.mounting_uncertainty.active_gain(
                    P_before, H, Hc, S_scaled,
                    projector=self._gain_projector)
            if suppress_rotation and self.si.has_vehicle_rotation():
                index = self.si.vehicle_rotation
                dimension = self.si.vehicle_rotation_dim
                K_scaled[index:index + dimension, :] = 0.0
            candidate = self.x + K_scaled @ innov
            violations = {}
            if self.si.has_vehicle_rotation():
                index = self.si.vehicle_rotation
                dimension = self.si.vehicle_rotation_dim
                step = float(np.linalg.norm(candidate[index:index + dimension]))
                chart_exceeded = False
                chart_total = step
                if dimension == 2:
                    current = np.asarray(
                        self.state.vehicle_mounting_residual_rad,
                        dtype=np.float64)
                    chart_total = float(np.linalg.norm(
                        current + candidate[index:index + dimension]))
                    chart_exceeded = (
                        step > self._max_rotation_step_rad
                        or chart_total > self._max_mounting_residual_rad)
                if chart_exceeded or step > self._max_rotation_step_rad:
                    violations["rotation"] = {
                        "step": step, "limit": self._max_rotation_step_rad,
                        "total_residual": chart_total,
                        "residual_limit": self._max_mounting_residual_rad,
                    }
            if self.si.has_vehicle_translation():
                index = self.si.vehicle_translation
                step = float(np.linalg.norm(candidate[index:index + 3]))
                if step > self._max_leverarm_step_m:
                    violations["translation"] = {
                        "step": step, "limit": self._max_leverarm_step_m}
            return R_scaled, S_scaled, K_scaled, candidate, violations

        noise_scale = 1.0
        R_used, S, K, candidate_x, over_limit = solve_candidate(noise_scale)
        mounting_update_rejected = None
        suppress_rotation = False
        if (over_limit and self.si.has_vehicle_rotation()
                and self.si.vehicle_rotation_dim == 2
                and "rotation" in over_limit):
            suppressed = solve_candidate(
                noise_scale, suppress_rotation=True)
            if "rotation" not in suppressed[4]:
                R_used, S, K, candidate_x, over_limit = suppressed
                mounting_update_rejected = "mounting_local_chart_limit"
                suppress_rotation = True
        if over_limit:
            lower, upper = 1.0, 2.0
            found_scale = False
            while upper <= 1e12:
                trial = solve_candidate(
                    upper, suppress_rotation=suppress_rotation)
                if not trial[4]:
                    found_scale = True
                    break
                lower = upper
                upper *= 2.0
            if found_scale:
                for _ in range(48):
                    middle = 0.5 * (lower + upper)
                    if solve_candidate(
                            middle, suppress_rotation=suppress_rotation)[4]:
                        lower = middle
                    else:
                        upper = middle
                noise_scale = upper
                R_used, S, K, candidate_x, over_limit = solve_candidate(
                    noise_scale, suppress_rotation=suppress_rotation)
        if over_limit:
            self.last_update_rejection = {
                "reason": "extrinsic_step_limit",
                "kind": str(update_kind),
                "timestamp": (float(update_timestamp)
                              if update_timestamp is not None else None),
                "blocks": over_limit,
            }
            return False
        self.last_update_rejection = None
        self.x = candidate_x
        if self.mounting_uncertainty is None:
            I_KH = np.eye(n) - K @ H
            self.P = I_KH @ P_before @ I_KH.T + K @ R_used @ K.T
        else:
            self.P = self.mounting_uncertainty.joseph_update(
                P_before, H, Hc, R_used, K)
        self.P = 0.5 * (self.P + self.P.T)
        diag = {
            "kind": str(update_kind),
            "timestamp": (float(update_timestamp)
                          if update_timestamp is not None else None),
            "H": H.copy(),
            "R": R_used.copy(),
            "noise_scale": float(noise_scale),
            "S": S.copy(),
            "K": K.copy(),
            "innovation": innov.copy(),
            "Z": np.asarray(Z, dtype=np.float64).copy(),
            "P_before": P_before,
            "P_after": self.P.copy(),
            "H_consider": None if Hc is None else Hc.copy(),
            "mounting_update_rejected_reason": mounting_update_rejected,
        }
        self.last_meas_update_diag = diag
        self.meas_update_diags.append(diag)
        # 仅保留最近的少量更新，避免长时间运行时无限增长。
        if len(self.meas_update_diags) > 8:
            del self.meas_update_diags[:-8]
        return True

    def joseph_candidate(self, Z: np.ndarray, H: np.ndarray, R: np.ndarray,
                         x_prior: np.ndarray, P_prior: np.ndarray):
        """在给定先验上试算一次受限 Joseph 更新, 不改变估计器实际状态。

        TC 抗差迭代用它评估候选更新; 返回 (x, P, R_used)。
        """
        x_saved, P_saved = self.x, self.P
        rejection_saved = self.last_update_rejection
        update_saved = self.last_meas_update_diag
        history_saved = self.meas_update_diags
        consider_saved = (None if self.mounting_uncertainty is None else
                          self.mounting_uncertainty.snapshot())
        self.x = np.asarray(x_prior, dtype=np.float64).copy()
        self.P = np.asarray(P_prior, dtype=np.float64).copy()
        self.meas_update_diags = list(history_saved)
        try:
            if not self.joseph_update(Z, H, R):
                raise ValueError("Joseph candidate rejected by its state constraints")
            diag = self.last_meas_update_diag or {}
            return (self.x.copy(), self.P.copy(),
                    np.asarray(diag.get("R", R), dtype=np.float64).copy())
        finally:
            self.x, self.P = x_saved, P_saved
            self.last_update_rejection = rejection_saved
            self.last_meas_update_diag = update_saved
            self.meas_update_diags = history_saved
            if consider_saved is not None:
                self.mounting_uncertainty.restore(consider_saved)

    # ===== 反馈 =====

    def feedback(self) -> None:
        """统一反馈校正 (ψ-error + 可选参数块)。"""
        # 闭环反馈前保存完整误差向量，供 458699 等历元的离线对比使用。
        self.last_feedback_x = self.x.copy()
        state = self.ins_update.state
        si = self.si

        # 基础 15 维 (ψ-error, 对齐 ignav lcclp)
        delta_pos = self.x[si.pos:si.pos+3].copy()
        delta_vel = self.x[si.vel:si.vel+3]
        delta_psi = self.x[si.att:si.att+3]
        delta_bg = self.x[si.gyro_bias:si.gyro_bias+3]
        delta_ba = self.x[si.accel_bias:si.accel_bias+3]
        delta_gs = (self.x[si.gyro_scale:si.gyro_scale+3]
                    if si.has_imu_scale() else np.zeros(3))
        delta_as = (self.x[si.accel_scale:si.accel_scale+3]
                    if si.has_imu_scale() else np.zeros(3))

        # Immediate closed-loop correction (no deferred/time-distributed part).
        new_pos = state.pos_e - delta_pos
        new_vel = state.vel_e - delta_vel
        C_b_e_new = rodrigues(-delta_psi) @ state.C_b_e
        U, _, Vt = np.linalg.svd(C_b_e_new)
        C_b_e_new = U @ Vt
        lat, lon, _ = ecef2llh(new_pos)
        C_e_n = cal_Ce2n(lat, lon)
        C_b_n_new = C_e_n @ C_b_e_new
        att_rpy = dcm2euler(C_b_n_new)

        new_state = dataclasses.replace(state)
        new_state.pos_e = new_pos
        new_state.vel_e = new_vel
        new_state.C_b_e = C_b_e_new
        new_state.q_b_e = dcm2quat(C_b_e_new)
        new_state.att_rpy = att_rpy
        new_state.gyro_bias = state.gyro_bias + delta_bg
        new_state.accel_bias = state.accel_bias + delta_ba
        new_state.gyro_scale = state.gyro_scale + delta_gs
        new_state.accel_scale = state.accel_scale + delta_as

        rotation_reset = None
        if si.has_vehicle_rotation():
            i = si.vehicle_rotation
            rotation_reset = np.eye(si.dim)
            if self.mounting_uncertainty is not None:
                rotation_reset[si.att:si.att + 3,
                               si.att:si.att + 3] = _so3_left_jacobian(
                                   -delta_psi)
            if si.vehicle_rotation_dim == 2:
                delta_mounting = self.x[i:i + 2].copy()
                new_state.vehicle_mounting_residual_rad = (
                    state.vehicle_mounting_residual_rad + delta_mounting)
                new_state.vehicle_rotation_reference_b_v = (
                    state.vehicle_rotation_reference_b_v.copy())
                new_state.vehicle_rotation_b_v = rotation_from_pitch_yaw(
                    new_state.vehicle_rotation_reference_b_v,
                    new_state.vehicle_mounting_residual_rad)
                # 固定局部 chart 中误差为加性, 重置为单位阵。
                rotation_reset[i:i + 2, i:i + 2] = np.eye(2)
            else:
                delta_rotation = self.x[i:i+3].copy()
                new_state.vehicle_rotation_b_v = inject_rotation(
                    state.vehicle_rotation_b_v, delta_rotation)
                # R_new = Exp(delta) R_old, 重置左 SO(3) 误差的雅可比。
                reset_block = _so3_left_jacobian(delta_rotation)
                rotation_reset[i:i+3, i:i+3] = reset_block

        # 车辆参考点杆臂误差 δl = l_est - l_true, 反馈减
        if si.has_vehicle_translation():
            i = si.vehicle_translation
            new_state.vehicle_leverarm_b = (
                state.vehicle_leverarm_b - self.x[i:i+3])

        # 可选: GNSS 杆臂 (δlever = lever_true - lever_est, 反馈加)
        if si.has_lever_arm():
            new_state.leverarm = state.leverarm + self.x[si.lever_arm:si.lever_arm+3]

        # 可选: 安装角 (δangle = angle_true - angle_est, 反馈加)
        if si.has_imu_angle():
            new_state.imu_angle = state.imu_angle + self.x[si.imu_angle:si.imu_angle+2]

        # 可选: IMU 杆臂 (δlever = lever_est - lever_true, 反馈减)
        if si.has_imu_leverarm():
            new_state.imu_leverarm = state.imu_leverarm - self.x[si.imu_leverarm:si.imu_leverarm+3]

        # 可选: 时间对齐 (δt = t_true - t_est, 反馈加)
        if si.has_time_sync():
            new_state.time_sync = state.time_sync + float(self.x[si.time_sync])

        self.ins_update.state = new_state
        if rotation_reset is not None:
            self.P = rotation_reset @ self.P @ rotation_reset.T
            self.P = 0.5 * (self.P + self.P.T)
            if self.mounting_uncertainty is not None:
                self.mounting_uncertainty.propagate(rotation_reset)
        self.x[:] = 0.0

    def innovation_covariance(self, H, R, H_consider=None,
                              state_covariance=None):
        """返回含固定 roll consider 不确定性的新息协方差。"""
        P = self.P if state_covariance is None else np.asarray(
            state_covariance, dtype=np.float64)
        H = np.asarray(H, dtype=np.float64)
        R = np.asarray(R, dtype=np.float64)
        if self.mounting_uncertainty is None:
            return H @ P @ H.T + R
        Hc = (np.zeros((H.shape[0], 1), dtype=np.float64)
              if H_consider is None else np.asarray(H_consider, dtype=np.float64))
        if Hc.ndim == 1:
            Hc = Hc[:, None]
        return self.mounting_uncertainty.innovation_covariance(P, H, Hc, R)
