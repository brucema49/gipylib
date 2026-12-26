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
        # 位置量测噪声下限 (1σ, m)：按解算质量分级的 floor。前端 sd/cov 有效时
        # 取 max(前端精度, floor)；前端不可信（非有限/非正/超最大限）时，
        # Q1/Q2/Q4 直接拒绝本次位置量测，Q5 可回退对角先验。
        self._pos_sd_floor_q1 = float(ins_cfg.get("gnss_pos_sd_floor_q1_m", 0.10))
        self._pos_sd_floor_q2 = float(ins_cfg.get("gnss_pos_sd_floor_q2_m", 0.30))
        self._pos_sd_floor_other = float(ins_cfg.get("gnss_pos_sd_floor_other_m", 1.0))
        for floor_value in (self._pos_sd_floor_q1, self._pos_sd_floor_q2,
                            self._pos_sd_floor_other):
            if not np.isfinite(floor_value) or floor_value <= 0.0:
                raise ValueError("ins.gnss_pos_sd_floor_*_m must be positive and finite")
        # 前端位置 sd 超过该限 (m) 视为不可信；Q1/Q2/Q4 拒绝, Q5 回退对角。
        self._gnss_pos_max_front_sd_m = float(
            ins_cfg.get("gnss_pos_max_front_sd_m", 100.0))
        if self._gnss_pos_max_front_sd_m <= 0.0:
            raise ValueError("ins.gnss_pos_max_front_sd_m must be positive")
        # 位置 R 的最小可接受特征值 (SPD 守卫)。
        self._gnss_pos_pd_min_eig = float(
            ins_cfg.get("gnss_pos_pd_min_eig", 1e-9))
        if self._gnss_pos_pd_min_eig <= 0.0:
            raise ValueError("ins.gnss_pos_pd_min_eig must be positive")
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
        # time-sync 等效速度上限 (m/s)：坏状态速度 (如失控 1e5 m/s) 不得经
        # (speed*dt_offset)²/3 把 R 撑到 1e5 m²；仅有限速度参与该项。
        self._gnss_time_sync_max_speed_mps = float(
            ins_cfg.get("gnss_time_sync_max_speed_mps", 50.0))
        if self._gnss_time_sync_max_speed_mps < 0.0:
            raise ValueError("ins.gnss_time_sync_max_speed_mps must be nonnegative")
        # 速度量测噪声下限 (1σ, m/s) 与健康门限。
        self._gnss_vel_std = float(ins_cfg.get("gnss_vel_std", 0.5))
        if self._gnss_vel_std <= 0.0:
            raise ValueError("ins.gnss_vel_std must be positive")
        self._gnss_vel_max_sd = float(ins_cfg.get("gnss_vel_max_sd", 2.0))
        if self._gnss_vel_max_sd <= 0.0:
            raise ValueError("ins.gnss_vel_max_sd must be positive")
        self._gnss_vel_max_norm_mps = float(
            ins_cfg.get("gnss_vel_max_norm_mps", 100.0))
        if self._gnss_vel_max_norm_mps <= 0.0:
            raise ValueError("ins.gnss_vel_max_norm_mps must be positive")
        # 速度量测更新防御性开关（与 lc_integration 同名）：默认 True=使用前端
        # 非差分速度；False 时 meas_update_vel 直接 return，不写 innovation/日志。
        self._use_gnss_velocity_update = bool(
            ins_cfg.get("use_gnss_velocity_update", True))
        # 兼容保留键：新位置 R 逻辑始终采用前端 sd/cov，不再按质量屏蔽前端；
        # 该键仅读取以兼容历史 YAML，不再改变行为。
        self._use_reported_gnss_sd = bool(
            ins_cfg.get("use_reported_gnss_sd", False))
        # NIS 门限与位置恢复（recovery）参数。
        self._nis_gate_enable = bool(ins_cfg.get("nis_gate_enable", True))
        self._nis_gate_threshold = float(
            ins_cfg.get("nis_gate_threshold", 16.27))  # χ²(3) 99.9%
        if self._nis_gate_threshold <= 0.0:
            raise ValueError("ins.nis_gate_threshold must be positive")
        self._nis_warmup_updates = int(ins_cfg.get("nis_warmup_updates", 10))
        self._nis_recovery_gap_s = float(
            ins_cfg.get("nis_recovery_gap_s", 5.0))
        self._nis_recovery_consecutive_rejects = int(
            ins_cfg.get("nis_recovery_consecutive_rejects", 3))
        self._nis_recovery_updates = int(
            ins_cfg.get("nis_recovery_updates", 3))
        self._nis_recovery_prior_sigma_m = float(
            ins_cfg.get("nis_recovery_prior_sigma_m", 30.0))
        if self._nis_recovery_prior_sigma_m <= 0.0:
            raise ValueError("ins.nis_recovery_prior_sigma_m must be positive")
        self._gnss_pos_recovery_max_sd_m = float(
            ins_cfg.get("gnss_pos_recovery_max_sd_m", 10.0))
        if self._gnss_pos_recovery_max_sd_m <= 0.0:
            raise ValueError("ins.gnss_pos_recovery_max_sd_m must be positive")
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
        # 位置更新 NIS 门限 / recovery 状态跟踪。
        self._pos_accept_count = 0
        self._pos_consecutive_rejects = 0
        self._last_pos_accept_ts: Optional[float] = None
        self._recovery_updates_remaining = 0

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

        流程: 构造 Z/H -> 前端 sd/cov 构造 R0 (无效则记录 attempt 后拒绝) ->
        鲁棒 R 调整 -> S  SPD 守卫 -> NIS 门限 (warmup 内/恢复窗口内放行) ->
        Joseph 更新。坏创新在可信健康 GNSS 上可触发位置块 recovery 重置,
        只放大/解耦位置块协方差, 不修改速度状态与速度协方差。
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
                self._reject_pos_update(None, "innov_norm_threshold", gnss.timestamp)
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

        R0, r_reason = self._build_pos_R(gnss)
        innovation = Z - H @ self.x
        attempt_id = self._observe_gnss_innovation(
            innovation, H, R0, "position", gnss.timestamp)

        if r_reason is not None:
            self._reject_pos_update(attempt_id, r_reason, gnss.timestamp)
            return

        R = self._adjust_gnss_R(
            innovation, H, R0, "position", gnss.timestamp)
        if R is None:
            self._reject_pos_update(attempt_id, "robust_rejected", gnss.timestamp)
            return

        S = self.innovation_covariance(H, R)
        if not self._is_spd(S):
            self._reject_pos_update(
                attempt_id, "non_positive_definite_S", gnss.timestamp)
            return

        nis = float(innovation @ np.linalg.solve(S, innovation))
        in_recovery = self._recovery_updates_remaining > 0
        # 仅窗口内且满足可信条件的 GNSS 才免 NIS 门限; 窗口内不可信历元仍走
        # 正常门限/拒绝, 且不消耗恢复次数。
        recovery_bypass = in_recovery and self._pos_recovery_eligible(gnss, R)
        gate_open = self._pos_accept_count >= self._nis_warmup_updates
        gate_tripped = (self._nis_gate_enable and gate_open and not recovery_bypass
                        and nis > self._nis_gate_threshold)
        recovery_due = (
            self._last_pos_accept_ts is None
            or gnss.timestamp - self._last_pos_accept_ts
            > self._nis_recovery_gap_s
            or self._pos_consecutive_rejects
            >= self._nis_recovery_consecutive_rejects)

        if gate_tripped and self._pos_recovery_eligible(gnss, R) and recovery_due:
            # 可信健康 GNSS 上的坏创新: 位置块协方差重置后再更新, 跳过本次
            # NIS 门限; 速度状态/速度协方差不动。
            self._apply_position_recovery_reset()
            self._recovery_updates_remaining = self._nis_recovery_updates
            accepted = self.joseph_update(
                Z, H, R, update_kind="position",
                update_timestamp=gnss.timestamp)
            if accepted:
                self._register_pos_accepted(gnss.timestamp)
                self._finalize_innovation(
                    attempt_id, True, "recovery_position_reset")
            else:
                self._reject_pos_update(
                    attempt_id, self._joseph_reject_reason(), gnss.timestamp)
            return

        if gate_tripped:
            self._reject_pos_update(attempt_id, "nis_gate", gnss.timestamp)
            return

        accepted = self.joseph_update(
            Z, H, R, update_kind="position",
            update_timestamp=gnss.timestamp)
        if accepted:
            reason = "recovery_position_reset" if recovery_bypass else ""
            self._register_pos_accepted(gnss.timestamp)
            self._finalize_innovation(attempt_id, True, reason)
            if recovery_bypass:
                self._recovery_updates_remaining -= 1
        else:
            self._reject_pos_update(
                attempt_id, self._joseph_reject_reason(), gnss.timestamp)

    def _pos_recovery_eligible(self, gnss: GnssSolution, R: np.ndarray) -> bool:
        """判断坏创新历元是否满足位置 recovery 的可信 GNSS 条件。"""
        if gnss.quality not in (1, 2):
            return False
        R_arr = np.asarray(R, dtype=np.float64)
        if R_arr.shape != (3, 3) or not np.all(np.isfinite(R_arr)):
            return False
        if not self._is_spd(R_arr):
            return False
        sd_diag = np.sqrt(np.maximum(np.diag(R_arr), 0.0))
        return bool(np.max(sd_diag) <= self._gnss_pos_recovery_max_sd_m)

    def _apply_position_recovery_reset(self) -> None:
        """位置块协方差先验放大 + 位置与其余状态交叉协方差清零。

        只动位置块 (pos 3 维) 与其交叉项; 速度状态、速度协方差及其余
        参数块一律保持原值, 避免 recovery 把惯性速度链路一并清零。
        """
        si = self.si
        pos_sl = slice(si.pos, si.pos + 3)
        prior_var = self._nis_recovery_prior_sigma_m ** 2
        pos_diag = np.maximum(np.diag(self.P[pos_sl, pos_sl]), prior_var)
        self.P[pos_sl, :] = 0.0
        self.P[:, pos_sl] = 0.0
        self.P[pos_sl, pos_sl] = np.diag(pos_diag)

    def _register_pos_accepted(self, timestamp: float) -> None:
        """记录一次被接受的位置更新, 重置连续拒绝计数与时间戳。"""
        self._pos_accept_count += 1
        self._pos_consecutive_rejects = 0
        self._last_pos_accept_ts = float(timestamp)

    def _joseph_reject_reason(self) -> str:
        """Joseph 拒绝时的落盘原因: 优先用守卫记录的具体原因, 兜底 joseph_rejected。"""
        rej = self.last_update_rejection
        if isinstance(rej, dict) and rej.get("reason"):
            return str(rej["reason"])
        return "joseph_rejected"

    def _reject_pos_update(self, attempt_id, reason: str,
                           timestamp: float) -> None:
        """记录一次位置更新拒绝: 连续拒绝计数 + 诊断原因 + monitor 收尾。"""
        self._pos_consecutive_rejects += 1
        self.last_update_rejection = {
            "reason": str(reason),
            "kind": "position",
            "timestamp": (float(timestamp)
                          if timestamp is not None else None),
        }
        self._finalize_innovation(attempt_id, False, str(reason))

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

    def _finalize_innovation(self, attempt_id, accepted,
                             fallback_reason: str = ""):
        """结束一次创新监控记录并标记接受/拒绝状态, 写入拒绝原因。"""
        if attempt_id is None or self.innovation_monitor is None:
            return
        method = self.robust.method if self.robust is not None else "none"
        self.innovation_monitor.finalize(
            attempt_id, status="accepted" if accepted else "rejected",
            method=method, fallback_reason=fallback_reason)

    def _is_spd(self, matrix: np.ndarray,
                min_eig: Optional[float] = None) -> bool:
        """对称正定守卫: 有限、对称、最小特征值 > 阈值 (默认位置 R 下限)。"""
        mat = np.asarray(matrix, dtype=np.float64)
        if mat.ndim != 2 or mat.shape[0] != mat.shape[1]:
            return False
        if not np.all(np.isfinite(mat)):
            return False
        if not np.allclose(mat, mat.T, atol=1e-10):
            return False
        floor = self._gnss_pos_pd_min_eig if min_eig is None else float(min_eig)
        try:
            return float(np.linalg.eigvalsh(mat).min()) > floor
        except np.linalg.LinAlgError:
            return False

    @staticmethod
    def _prepare_spd_covariance(P: np.ndarray,
                                floor: float = 1e-12):
        """对称化并修复数值负零协方差, 返回 ``(P_fixed, ok)``。

        - 非有限 / 形状异常 → ``ok=False``。
        - 相对容差 ``tol = 1e-10 * max(1.0, max|eig|)``: 最小特征值
          ``min_eig <= -tol`` 属结构性非 PD, ``ok=False`` 不得进入更新;
          ``-tol < min_eig < floor`` 为数值负零, 把特征值 clip 到 ``floor``
          后特征分解重建, 保证返回 P 严格 SPD。
        """
        mat = np.asarray(P, dtype=np.float64)
        if mat.ndim != 2 or mat.shape[0] != mat.shape[1] \
                or not np.all(np.isfinite(mat)):
            return mat, False
        mat = 0.5 * (mat + mat.T)
        try:
            eigvals, eigvecs = np.linalg.eigh(mat)
        except np.linalg.LinAlgError:
            return mat, False
        max_abs = float(np.max(np.abs(eigvals)))
        tol = 1e-10 * max(1.0, max_abs)
        min_eig = float(eigvals[0])
        if min_eig <= -tol:
            return mat, False
        if min_eig < floor:
            eigvals = np.clip(eigvals, floor, None)
            mat = (eigvecs * eigvals) @ eigvecs.T
            mat = 0.5 * (mat + mat.T)
        return mat, True

    def _build_pos_R(self, gnss: GnssSolution):
        """构造位置量测噪声协方差, 返回 ``(R, reason)``。

        ``reason is None`` 表示 R 有效可进入 Joseph; 否则 R 为对角先验兜底
        (仅供创新监控记录 attempt), 本次位置量测必须被拒绝。

        构造规则:
          - 前端 sd/cov 有效时取 max(前端精度, 质量分级 floor), 不再用固定
            σ 无条件覆盖对角线; 前端 cov 存在时保留其相关结构 (相关矩阵 ×
            有效外方差), 避免固定对角 + 巨大 off-diag 合成非 PD R。
          - Q1/Q2/Q4: 前端 sd 非有限/非正/超最大限, 或前端 cov 存在但
            非有限/对角非正/相关矩阵非 SPD, 一律标记 invalid 拒绝。
          - Q5 (SPP): 前端不可信时回退对角先验 (无相关项)。
          - 各向异性高程在 NED 系放大 Down 分量; time-sync 未估计时加入
            时间偏差不确定性, 速度先经上限截断, 坏状态速度不得撑大 R。
        """
        quality = gnss.quality
        if quality == 1:
            floor = self._pos_sd_floor_q1
        elif quality == 2:
            floor = self._pos_sd_floor_q2
        else:
            floor = self._pos_sd_floor_other
        floor_vec = np.full(3, floor, dtype=np.float64)

        sd_front = self._finite_3_vector(gnss.sd)
        cov_front = self._finite_3x3(gnss.cov)
        sd_valid = (sd_front is not None
                    and np.all(sd_front > 0.0)
                    and np.all(sd_front <= self._gnss_pos_max_front_sd_m))

        # Q5: 前端不可信时回退对角先验, 不携带相关结构。
        if quality == 5:
            sd_eff = np.maximum(
                sd_front if sd_valid else np.ones(3, dtype=np.float64), 1.0)
            R = np.diag(
                (sd_eff * self._gnss_sd_scale * self._gnss_sd_axis_scale) ** 2)
            return self._finalize_pos_R(R), None

        # Q1/Q2/Q4 必须有有效前端 sd。
        if not sd_valid:
            R = np.diag(floor_vec ** 2)
            return self._finalize_pos_R(R), "invalid_front_sd"

        if cov_front is not None:
            sd_cov = np.sqrt(np.maximum(np.diag(cov_front), 0.0))
            # cov 对角等价 1σ 也必须可信: sd 字段可能偏小而 cov 对角巨大, 直接
            # 采用会把 R 撑成超大阻塞更新; 超限/非正/非有限一律拒绝。
            if (not np.all(np.isfinite(sd_cov)) or np.any(sd_cov <= 0.0)
                    or np.any(sd_cov > self._gnss_pos_max_front_sd_m)):
                R = np.diag(floor_vec ** 2)
                return self._finalize_pos_R(R), "invalid_gnss_covariance"
            corr, corr_ok = self._correlation_matrix(cov_front)
            if not corr_ok:
                R = np.diag(floor_vec ** 2)
                return self._finalize_pos_R(R), "invalid_gnss_covariance"
            sd_eff = (np.maximum(sd_cov, floor_vec)
                      * self._gnss_sd_scale * self._gnss_sd_axis_scale)
            if np.any(sd_eff > self._gnss_pos_max_front_sd_m):
                R = np.diag(floor_vec ** 2)
                return self._finalize_pos_R(R), "invalid_gnss_covariance"
            R = corr * np.outer(sd_eff, sd_eff)
        else:
            sd_eff = (np.maximum(sd_front, floor_vec)
                      * self._gnss_sd_scale * self._gnss_sd_axis_scale)
            if np.any(sd_eff > self._gnss_pos_max_front_sd_m):
                R = np.diag(floor_vec ** 2)
                return self._finalize_pos_R(R), "invalid_front_sd"
            R = np.diag(sd_eff ** 2)

        R = self._finalize_pos_R(R)
        if not self._is_spd(R):
            R = self._finalize_pos_R(np.diag(floor_vec ** 2))
            return R, "non_positive_definite_R"
        return R, None

    @staticmethod
    def _finite_3_vector(value) -> Optional[np.ndarray]:
        """返回有限 3 维向量; 形状/有限性不满足时返回 None。"""
        if value is None:
            return None
        arr = np.asarray(value, dtype=np.float64)
        if arr.shape != (3,) or not np.all(np.isfinite(arr)):
            return None
        return arr

    @staticmethod
    def _finite_3x3(value) -> Optional[np.ndarray]:
        """返回有限 3×3 矩阵; 形状/有限性不满足时返回 None。"""
        if value is None:
            return None
        arr = np.asarray(value, dtype=np.float64)
        if arr.shape != (3, 3) or not np.all(np.isfinite(arr)):
            return None
        return 0.5 * (arr + arr.T)

    @staticmethod
    def _correlation_matrix(cov: np.ndarray):
        """由前端协方差构造相关矩阵; 返回 ``(corr, ok)``。

        对角非正或相关矩阵非 SPD (eig_min <= 1e-6) 时 ``ok=False``。
        """
        diag = np.diag(cov)
        if not np.all(diag > 0.0):
            return None, False
        d = np.sqrt(diag)
        corr = cov / d[:, None] / d[None, :]
        np.fill_diagonal(corr, 1.0)
        # 先在原始相关系数上做 SPD 判定, 再裁剪 off-diag; 否则把越界相关
        # 裁到 0.99 会掩盖前端协方差本身的非正定性。
        try:
            eig_min = float(np.linalg.eigvalsh(corr).min())
        except np.linalg.LinAlgError:
            return None, False
        if eig_min <= 1e-6:
            return None, False
        off_diag = ~np.eye(3, dtype=bool)
        corr[off_diag] = np.clip(corr[off_diag], -0.99, 0.99)
        return corr, True

    def _finalize_pos_R(self, R: np.ndarray) -> np.ndarray:
        """高程各向异性放大 + time-sync 等效速度截断项 + 对称化。"""
        R = 0.5 * (R + R.T)
        # 各向异性高程: 在 NED 系放大 Down 分量 (SPP 高程偏差大)
        if self._vertical_sigma_factor != 1.0:
            lat, lon, _ = ecef2llh(self.ins_update.state.pos_e)
            C_e_n = cal_Ce2n(lat, lon)  # ECEF → NED
            R_ned = C_e_n @ R @ C_e_n.T
            R_ned[2, 2] *= self._vertical_sigma_factor ** 2
            R = C_e_n.T @ R_ned @ C_e_n

        if not self.si.has_time_sync() and self._gnss_time_sync_noise_s > 0.0:
            speed = float(np.linalg.norm(self.ins_update.state.vel_e))
            if not np.isfinite(speed) or speed < 0.0:
                speed_eff = 0.0
            else:
                speed_eff = min(speed, self._gnss_time_sync_max_speed_mps)
            sigma_timing = speed_eff * self._gnss_time_sync_noise_s
            R = R + (sigma_timing ** 2) * np.eye(3) / 3.0

        return 0.5 * (R + R.T)

    def meas_update_vel(self, gnss: GnssSolution) -> None:
        """GNSS 速度量测更新 (3 维, Joseph form)。

        H 矩阵参考 ignav build_HVR:
          vel: I(3)
          att: -skew(C_b_e @ lever) (杆臂姿态贡献)
          lever_arm: skew(w_ie_e) @ C_b_e - C_b_e @ skew(w_b_ib) (jacobian_v_dla)
          time_sync: C_b_e @ skew(w_b_ib)² @ lever + a_e (jacobian_v_dt)

        健康门在构造创新/监控记录**之前**执行: 速度或缺测、vel_sd 缺测/
        形状不符/非有限/非正/超阈、速度模非有限或超上限, 一律安静返回,
        不写 innovation/attempt/日志。不接受任何历元间位置差分速度。
        """
        if not self._use_gnss_velocity_update:
            return
        vel = self._finite_3_vector(gnss.velocity)
        vel_sd = self._finite_3_vector(gnss.vel_sd)
        if vel is None or vel_sd is None:
            return
        if np.any(vel_sd <= 0.0):
            return
        if float(np.max(vel_sd)) > self._gnss_vel_max_sd:
            return
        speed = float(np.linalg.norm(vel))
        if not np.isfinite(speed) or speed > self._gnss_vel_max_norm_mps:
            return
        state = self.ins_update.state
        si = self.si
        Z = state.vel_e - vel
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
        """构造速度量测噪声协方差 (对角)。

        进入本函数前健康门已保证 vel_sd 有限、3 维、全正且未超阈; 这里只
        以 ``gnss_vel_std`` 作为下限 floor (不再把超阈 vel_sd 截断到 0.5,
        超阈历元已在门外被跳过)。
        """
        vel_sd = np.maximum(
            np.asarray(gnss.vel_sd, dtype=np.float64), self._gnss_vel_std)
        R = np.diag(vel_sd ** 2).astype(np.float64)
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

        # ---- 全局有限性 / SPD 守卫: 非有限或非 PD 输入一律不得进入候选解 ----
        Z_arr = np.asarray(Z, dtype=np.float64)
        H_arr = np.asarray(H, dtype=np.float64)
        R_arr = np.asarray(R, dtype=np.float64)
        P_arr = np.asarray(self.P, dtype=np.float64)
        rejection_meta = {
            "kind": str(update_kind),
            "timestamp": (float(update_timestamp)
                          if update_timestamp is not None else None),
        }
        if (Z_arr.ndim != 1 or H_arr.ndim != 2
                or R_arr.ndim != 2 or P_arr.ndim != 2
                or H_arr.shape[0] != Z_arr.size
                or R_arr.shape != (Z_arr.size, Z_arr.size)
                or H_arr.shape[1] != n
                or P_arr.shape != (n, n)):
            self.last_update_rejection = {
                "reason": "invalid_dimensions", **rejection_meta}
            return False
        if not (np.all(np.isfinite(Z_arr)) and np.all(np.isfinite(H_arr))
                and np.all(np.isfinite(R_arr))
                and np.all(np.isfinite(P_arr))):
            self.last_update_rejection = {
                "reason": "non_finite_input", **rejection_meta}
            return False
        R_sym = 0.5 * (R_arr + R_arr.T)
        # R/S 是测量噪声与创新协方差, 要求严格正下界; P 允许被冻结/极小先验
        # 方差, 并修复数值负零, 仅结构性非 PD (负特征值超相对容差) 才拒绝。
        if not self._is_spd(R_sym, min_eig=1e-12):
            self.last_update_rejection = {
                "reason": "non_positive_definite_R", **rejection_meta}
            return False
        P_fixed, p_ok = self._prepare_spd_covariance(P_arr)
        if not p_ok:
            self.last_update_rejection = {
                "reason": "non_positive_definite_P", **rejection_meta}
            return False
        P_arr = P_fixed
        self.P = P_fixed
        S_guard = H_arr @ P_arr @ H_arr.T + R_sym
        if not self._is_spd(S_guard, min_eig=1e-12):
            self.last_update_rejection = {
                "reason": "non_positive_definite_S", **rejection_meta}
            return False

        P_before = P_arr.copy()
        x_before = self.x.copy()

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
        P_after, p_after_ok = self._prepare_spd_covariance(self.P)
        if not p_after_ok:
            # 结构性非正定: 回滚状态与协方差, 不提交本次更新。
            self.x = x_before
            self.P = P_before
            self.last_update_rejection = {
                "reason": "non_positive_definite_P_after", **rejection_meta}
            return False
        self.P = P_after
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
