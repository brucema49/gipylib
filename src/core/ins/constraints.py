"""NHC/ZUPT/ZARU/里程计 约束量测更新 (独立模块, 参考 ignav 分离架构)。

参考:
- ignav ins-nhc.cc (bldnhc + nhc): NHC 量测构造 + 滤波
- ignav ins-zvu.cc  (detstc + zvu): 静态检测 + 零速更新
- ignav ins-zaru.cc (zaru):         零角速率更新
- ignav ins-odo.cc  (ve2vr + odoHVR + odofilt): 里程计前向速度约束
- gici-open nhc_error.cpp:          NHC 残差/协方差由安装角不确定度传播
- GREAT-MSF gins.cpp motion_state(): 约束触发的运动学判据
- gipylib-plus constraints.py:      SO(3) 车辆安装旋转、地球自转/比例因子/杆臂补偿

架构 (参考 ignav 分离模式):
  本模块 = 约束逻辑 (guards + Z/H/R 构造 + filter 调用)
  LcEstimator.joseph_update = 滤波步骤 (对应 ignav filter())
  LcEstimator.feedback      = 反馈校正 (对应 ignav clp())

约束互斥 (参考 ignav postpos.cc):
  静态 → ZUPT + ZARU
  运动 → NHC + 里程计 (两者正交: 里程计约束前向速度, NHC 约束侧向/垂向)

符号约定 (本模块所有 H 矩阵都遵守):
  Z = h(x̂) - z        h=预测函数, z=量测值 (NHC/ZUPT 的 z=0, ZARU 的 z=imu.gyro,
                       里程计的 z=scale·v_odo)
  H = -M⁻¹·∂h/∂x_true  M 为反馈映射: pos/vel/imu_leverarm 为 -I, bias/imu_angle 为 +I
  ξ = K·Z, K = P Hᵀ (H P Hᵀ + R)⁻¹   (LcEstimator.joseph_update)
  施加反馈后 r(new) = h(new) - z ≈ Z - H·ξ
"""
import math

import numpy as np

from src.core.data_types import ImuMeasurement, InsState, OdometerMeasurement
from src.core.ins.earth_param import EARTH_ROTATION_RATE
from src.core.ins.mounting_rotation import rotation_error_basis
from src.core.ins.state_index import StateIndex
from src.core.ins.transfer_matrix import skew


def _build_R_b_v(pitch: float, yaw: float) -> np.ndarray:
    """IMU 安装角 [pitch, yaw] → R_b^v (b→v 旋转矩阵, roll=0)。

    R_b^v = R_z(yaw) · R_y(pitch)  (ZYX 顺序, roll=0)
    """
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    Rz = np.array([[cy, -sy, 0.0],
                   [sy,  cy, 0.0],
                   [0.0, 0.0, 1.0]], dtype=np.float64)
    Ry = np.array([[cp, 0.0, sp],
                   [0.0, 1.0, 0.0],
                   [-sp, 0.0, cp]], dtype=np.float64)
    return Rz @ Ry


class Nhc:
    """NHC 量测构造 (v 系下, 单 H 矩阵)。

    对应 ignav bldnhc: 构造 Z/H/R, 不含 guards 和滤波。
    v 系 = 车辆坐标系 (前-右-下, FRD), b 系 = IMU 坐标系。
    默认由 IMU 安装角 [pitch, yaw] 构造 R_b^v (roll=0);
    启用 vehicle_extrinsics 后改用状态中的 SO(3) 旋转 R_b_v 与固定杆臂。

    NHC 约束: 车体侧向/垂向速度为零
      ω_ib = (gyro - b_g)/(1 + s_g)
      ω_eb = ω_ib - C_e^b · ω_ie^e
      v^v = R_b^v · (C_e^b · v^e + [ω_eb^b ×] · l_imu^b)
      Z_nhc = v^v[1:3]  (右向 right + 向下 down, 期望为 0)

    R 矩阵 (参考 gici-open nhc_error.cpp):
      R = diag(nhc_std²) + σ_att² · J_att · J_attᵗ
      J_att = (R_b^v · C_e^b · [v^e ×]
               + R_b^v · [l_imu^b ×] · C_e^b · [ω_ie^e ×])[1:3, :]
    安装角项只用配置先验 σ_att, 不使用滤波器当前 P_att/P_vel —— 若用 P,
    NHC 把 P 压小后会反过来把 R 压小, 形成正反馈直至滤波器发散。
    """

    def __init__(self, config: dict):
        ins_cfg = config.get("ins", {}) if config else {}
        ext_cfg = (config or {}).get("vehicle_extrinsics", {}) or {}
        self.use_vehicle_extrinsics = bool(ext_cfg.get("enabled", False))
        self.nhc_std = float(ins_cfg.get("nhc_std", 0.1))  # m/s
        # 安装角不确定度 [rad] → NHC 自适应 R (gici body_to_imu_rotation_std)
        self.attitude_std = math.radians(float(
            ins_cfg.get("nhc_attitude_std_deg", 3.0)))
        # 约束分量: "2d"=侧向+垂向 (ignav/gici), "lateral"=仅侧向
        self.axis_mode = str(ins_cfg.get("nhc_axis", "2d")).lower()
        if self.axis_mode not in {"2d", "lateral"}:
            raise ValueError("ins.nhc_axis must be '2d' or 'lateral'")
        if not np.isfinite(self.nhc_std) or self.nhc_std <= 0.0:
            raise ValueError("ins.nhc_std must be positive")
        self.R_b_v = np.eye(3, dtype=np.float64)
        self.imu_angle = np.zeros(2, dtype=np.float64)
        self.imu_leverarm = np.zeros(3, dtype=np.float64)

    @property
    def rows(self) -> np.ndarray:
        """被约束的 v^v 分量下标。"""
        return np.array([1] if self.axis_mode == "lateral" else [1, 2],
                        dtype=int)

    def update_from_state(self, state: InsState) -> None:
        """从 InsState 刷新 R_b^v / imu_angle / imu_leverarm。"""
        if self.use_vehicle_extrinsics:
            self.R_b_v = np.asarray(
                state.vehicle_rotation_b_v, dtype=np.float64).copy()
            self.imu_leverarm = np.asarray(
                state.vehicle_leverarm_b, dtype=np.float64).copy()
            if (self.R_b_v.shape != (3, 3)
                    or not np.all(np.isfinite(self.R_b_v))):
                raise ValueError(
                    "vehicle_rotation_b_v must be a finite 3x3 matrix")
            if (self.imu_leverarm.shape != (3,)
                    or not np.all(np.isfinite(self.imu_leverarm))):
                raise ValueError(
                    "vehicle_leverarm_b must be a finite 3-vector")
        else:
            self.imu_angle = state.imu_angle.copy()
            self.imu_leverarm = state.imu_leverarm.copy()
            self.R_b_v = _build_R_b_v(self.imu_angle[0], self.imu_angle[1])

    def build_meas(self, state: InsState,
                   imu: ImuMeasurement, si: StateIndex,
                   *, exclude_axes=None, include_consider=False,
                   velocity_frd=None, reference_point=None) -> tuple:
        """构造 NHC 量测 (单 H 矩阵, N = si.dim)。

        使用补偿后角速度 w_ib = (imu.gyro - gyro_bias)/(1 + gyro_scale),
        再扣除地球自转得到 ω_eb。零偏和比例因子 Jacobian 对引角速度一致。

        Returns:
            (Z[n], H[n, N], R[n,n])  n = 1 (lateral) 或 2 (2d)
        """
        self.update_from_state(state)

        C_b_e = state.C_b_e
        C_e_b = C_b_e.T
        v_e = state.vel_e
        gyro = imu.rate_view().gyro
        scale_denominator = 1.0 + state.gyro_scale
        if np.any(np.abs(scale_denominator) < 1e-9):
            raise ValueError("IMU gyro scale makes NHC angular rate singular")
        w_b_ib = (gyro - state.gyro_bias) / scale_denominator
        omega_ie_e = np.array([0.0, 0.0, EARTH_ROTATION_RATE])
        omega_eb_b = w_b_ib - C_e_b @ omega_ie_e
        # 虚拟参考点/手机 IMU 点观测不复用车辆参考点的固定杆臂
        uses_leverarm = reference_point != "phone_imu"
        l_imu_b = self.imu_leverarm if uses_leverarm else np.zeros(3)
        rows = self.rows
        excluded = set(exclude_axes or ())
        if "lateral" in excluded:
            rows = rows[rows != 1]
        if "vertical" in excluded:
            rows = rows[rows != 2]

        # v^v = R_b^v · (C_e^b · v^e + [ω_eb^b ×] · l_imu^b)
        Rbv_Ceb = self.R_b_v @ C_e_b
        v_v = Rbv_Ceb @ v_e + self.R_b_v @ skew(omega_eb_b) @ l_imu_b
        Z = v_v[rows].copy()
        if velocity_frd is not None:
            measured = np.asarray(velocity_frd, dtype=np.float64)
            if measured.shape != (3,) or not np.all(np.isfinite(measured)):
                raise ValueError("virtual NHC velocity_frd must be a finite 3-vector")
            Z -= measured[rows]

        H = np.zeros((rows.size, si.dim), dtype=np.float64)

        # --- 基础 15 维 ---
        # H[:, vel] = (R_b^v · C_e^b)[rows, :]
        H[:, si.vel:si.vel + 3] = Rbv_Ceb[rows, :]
        # H[:, att]: 含 C_e^b 随姿态误差旋转, 以及地球自转在 b 系的耦合项
        J_att = (
            Rbv_Ceb @ skew(v_e)
            + self.R_b_v @ skew(l_imu_b) @ C_e_b @ skew(omega_ie_e)
        )[rows, :]
        H[:, si.att:si.att + 3] = J_att
        # H[:, gyro_bias]: 零偏反馈为加性, 含比例因子补偿
        H[:, si.gyro_bias:si.gyro_bias + 3] = \
            -(self.R_b_v @ skew(l_imu_b)
              @ np.diag(1.0 / scale_denominator))[rows, :]

        if si.has_imu_scale():
            scale_map = (gyro - state.gyro_bias) / (scale_denominator ** 2)
            H[:, si.gyro_scale:si.gyro_scale + 3] = \
                -(self.R_b_v @ skew(l_imu_b)
                  @ np.diag(scale_map))[rows, :]

        # --- 可选: 安装角 (δangle = angle_true - angle_est, 反馈加) ---
        # R_b^v(θ+Δ) = (I + [η×]) R_b^v,  η = ẑ·Δyaw + (R_b^v ŷ)·Δpitch
        # ∂v^v/∂Δ = η × v^v = -[v^v ×] η
        # 反馈加 ⇒ H = -∂h/∂x_true = +[v^v ×] [R_b^v ŷ, ẑ]
        if si.has_imu_angle() and not self.use_vehicle_extrinsics:
            J_angle = skew(v_v) @ np.column_stack(
                (self.R_b_v[:, 1], np.array([0.0, 0.0, 1.0])))
            H[:, si.imu_angle:si.imu_angle + 2] = J_angle[rows, :]

        # --- 可选: IMU 杆臂 (δl = l_est - l_true, 反馈减 ⇒ H = +∂h/∂l_true) ---
        if si.has_imu_leverarm() and not self.use_vehicle_extrinsics and uses_leverarm:
            H[:, si.imu_leverarm:si.imu_leverarm + 3] = \
                (self.R_b_v @ skew(omega_eb_b))[rows, :]

        # --- 可选: SO(3) 车辆安装旋转块 (左乘误差, 反馈加) ---
        # R_new = Exp(δφ) R_b_v ⇒ v^v_new ≈ v^v + δφ × v^v = v^v - [v^v ×] δφ
        # 反馈加 ⇒ H = +[v^v ×]
        if self.use_vehicle_extrinsics:
            if si.has_vehicle_rotation():
                index = si.vehicle_rotation
                if si.vehicle_rotation_dim == 2:
                    _, basis = rotation_error_basis(
                        state.vehicle_mounting_residual_rad)
                    H[:, index:index + 2] = (skew(v_v) @ basis)[rows, :]
                else:
                    H[:, index:index + 3] = skew(v_v)[rows, :]
            if si.has_vehicle_translation() and uses_leverarm:
                H[:, si.vehicle_translation:si.vehicle_translation + 3] = \
                    (self.R_b_v @ skew(omega_eb_b))[rows, :]

        # --- R: 固定项 + 安装角不确定度传播项 (gici) ---
        R = np.eye(rows.size) * self.nhc_std ** 2
        if self.attitude_std > 0.0:
            R = R + (self.attitude_std ** 2) * (J_att @ J_att.T)
        if include_consider:
            if (getattr(state, "vehicle_mounting_uncertainty", None) is not None
                    and self.use_vehicle_extrinsics
                    and si.vehicle_rotation_dim == 2):
                roll_axis = np.array([1.0, 0.0, 0.0])
                H_consider = (skew(v_v) @ roll_axis)[rows, None]
            else:
                H_consider = np.zeros((rows.size, 1), dtype=np.float64)
            return Z, H, R, H_consider
        return Z, H, R


class Odometer:
    """里程计前向速度量测构造 (v 系, 单行 H)。

    对应 ignav ins-odo.cc ``ve2vr`` + ``odoHVR`` 的 1 维版本。与 ignav 的
    差异只在参数化方式, 不在物理模型:

    ignav 在车体后轴系 r 与 IMU b 系之间显式维护 ``Cbr``/``rbl``/``os`` 并
    估计比例因子; 本项目沿用 NHC 已有的 v 系约定 (``R_b^v`` 由 IMU 安装角
    ``[pitch, yaw]`` 构造, 杆臂用状态里的 ``imu_leverarm``), 里程计与 v 系
    x 轴对齐, 比例因子作为**配置常数** ``odometer_scale`` 使用
    (``odometer_scale_std`` 只进入 R, 不新增状态)。

    量测方程::

        v^v = R_b^v · C_e^b · v^e + R_b^v · [ω_ib^b ×] · l_imu^b
        h(x) = v^v[0]                    (前向速度预测)
        z    = odometer_scale · v_odo    (里程计前向速度观测)
        Z    = h(x̂) - z

    R (1×1, 速度相关项):
      R = odometer_std² + (odometer_scale_std · |z|)²
    第二项把"比例因子/滑移随速度增长"的误差归一化成噪声: 静止时几乎为 0,
    高速时 R 自动放大, 不需要按速度分段调阈值。
    """

    def __init__(self, config: dict):
        ins_cfg = config.get("ins", {}) if config else {}
        ext_cfg = (config or {}).get("vehicle_extrinsics", {}) or {}
        self.use_vehicle_extrinsics = bool(ext_cfg.get("enabled", False))
        self.std = float(ins_cfg.get("odometer_std", 0.2))          # m/s
        self.scale = float(ins_cfg.get("odometer_scale", 1.0))     # 无量纲
        self.scale_std = float(ins_cfg.get("odometer_scale_std", 0.02))
        if self.std <= 0.0:
            raise ValueError("ins.odometer_std must be positive")
        if self.scale <= 0.0:
            raise ValueError("ins.odometer_scale must be positive")
        if self.scale_std < 0.0:
            raise ValueError("ins.odometer_scale_std must be nonnegative")
        self.R_b_v = np.eye(3, dtype=np.float64)
        self.imu_angle = np.zeros(2, dtype=np.float64)
        self.imu_leverarm = np.zeros(3, dtype=np.float64)

    def update_from_state(self, state: InsState) -> None:
        """从 InsState 刷新 R_b^v / imu_angle / imu_leverarm (与 Nhc 一致)。"""
        if self.use_vehicle_extrinsics:
            self.R_b_v = np.asarray(
                state.vehicle_rotation_b_v, dtype=np.float64).copy()
            self.imu_leverarm = np.asarray(
                state.vehicle_leverarm_b, dtype=np.float64).copy()
        else:
            self.imu_angle = state.imu_angle.copy()
            self.imu_leverarm = state.imu_leverarm.copy()
            self.R_b_v = _build_R_b_v(self.imu_angle[0], self.imu_angle[1])

    def build_meas(self, state: InsState, imu: ImuMeasurement,
                   si: StateIndex, odometer: OdometerMeasurement) -> tuple:
        """构造里程计量测 (单行, N = si.dim)。

        Returns:
            (Z[1], H[1, N], R[1, 1])
        """
        self.update_from_state(state)

        C_e_b = state.C_b_e.T
        v_e = state.vel_e
        w_b_ib = imu.rate_view().gyro - state.gyro_bias
        l_imu_b = self.imu_leverarm

        Rbv_Ceb = self.R_b_v @ C_e_b
        v_v = Rbv_Ceb @ v_e + self.R_b_v @ skew(w_b_ib) @ l_imu_b

        z = self.scale * odometer.forward_speed
        Z = np.array([v_v[0] - z], dtype=np.float64)

        H = np.zeros((1, si.dim), dtype=np.float64)

        # --- 基础 15 维 ---
        H[0, si.vel:si.vel + 3] = Rbv_Ceb[0, :]
        H[0, si.att:si.att + 3] = (Rbv_Ceb @ skew(v_e))[0, :]
        H[0, si.gyro_bias:si.gyro_bias + 3] = \
            -(self.R_b_v @ skew(l_imu_b))[0, :]

        # --- 可选: 安装角 (与 Nhc 相同的 η × v^v 传播) ---
        if si.has_imu_angle() and not self.use_vehicle_extrinsics:
            J_angle = skew(v_v) @ np.column_stack(
                (self.R_b_v[:, 1], np.array([0.0, 0.0, 1.0])))
            H[0, si.imu_angle:si.imu_angle + 2] = J_angle[0, :]

        # --- 可选: IMU 杆臂 ---
        if si.has_imu_leverarm() and not self.use_vehicle_extrinsics:
            H[0, si.imu_leverarm:si.imu_leverarm + 3] = \
                (self.R_b_v @ skew(w_b_ib))[0, :]

        # --- 可选: SO(3) 车辆安装旋转 ---
        if self.use_vehicle_extrinsics and si.has_vehicle_rotation():
            index = si.vehicle_rotation
            if si.vehicle_rotation_dim == 2:
                _, basis = rotation_error_basis(
                    state.vehicle_mounting_residual_rad)
                H[0, index:index + 2] = (skew(v_v) @ basis)[0, :]
            else:
                H[0, index:index + 3] = skew(v_v)[0, :]

        R = np.array([[
            self.std ** 2 + (self.scale_std * abs(z)) ** 2
        ]], dtype=np.float64)
        return Z, H, R


class Constraints:
    """NHC/ZUPT/ZARU/里程计 约束更新器 (独立于 LcEstimator)。

    参考 ignav ins-nhc.cc / ins-zvu.cc / ins-zaru.cc 的分离架构:
    - 约束逻辑 (guards + Z/H/R 构造) 在本模块
    - 滤波步骤 (Joseph update) 由 LcEstimator.joseph_update 提供
    - 反馈校正 (close-loop) 由 LcEstimator.feedback 提供

    用法:
        constraints = Constraints(config)
        if constraints.nhc(estimator, imu):
            estimator.feedback()
    """

    def __init__(self, config: dict):
        ins_cfg = config.get("ins", {}) if config else {}
        self._nhc = Nhc(config)
        self._odometer = Odometer(config)

        # NHC guards (ignav bldnhc: MAXVEL=0.5 m/s, MAXGYRO=30°/s)
        self.nhc_max_vel = float(ins_cfg.get("nhc_max_vel", 0.5))
        self.nhc_max_gyro = float(ins_cfg.get("nhc_max_gyro", 30.0)) * math.pi / 180.0
        self.nhc_min_vel = float(ins_cfg.get("nhc_min_vel", 0.0))

        # ZUPT guards (ignav zvu: MAXVEL=0.1 m/s, MAXGYRO=10°/s)
        self.zupt_std = float(ins_cfg.get("zupt_std", 0.05))
        self.zupt_max_vel = float(ins_cfg.get("zupt_max_vel", 0.1))
        self.zupt_max_gyro = float(ins_cfg.get("zupt_max_gyro", 10.0)) * math.pi / 180.0

        # ZARU (ignav zaru: MAXVEL=0.1 m/s, MAXGYRO=5°/s, VARARE=SQR(1°/s))
        self.zaru_std = float(ins_cfg.get("zaru_std", 1.0 * math.pi / 180.0))
        self.zaru_max_vel = float(ins_cfg.get("zaru_max_vel", 0.1))
        self.zaru_max_gyro = float(ins_cfg.get("zaru_max_gyro", 5.0)) * math.pi / 180.0

        # 里程计 guards (ignav odofilt: γ>30°/s 时跳过; MAXINOV 限创新)
        self.odometer_max_gyro = (
            float(ins_cfg.get("odometer_max_gyro", 30.0)) * math.pi / 180.0)
        self.odometer_max_innov = float(ins_cfg.get("odometer_max_innov", 5.0))

    @property
    def nhc_builder(self) -> Nhc:
        """NHC 量测构造器 (对应 ignav bldnhc)。"""
        return self._nhc

    @property
    def odometer_builder(self) -> Odometer:
        """里程计量测构造器 (对应 ignav odoHVR)。"""
        return self._odometer

    def build_nhc(self, estimator, imu: ImuMeasurement, *, exclude_axes=None,
                  include_consider=False, velocity_frd=None,
                  reference_point=None, return_axes=False):
        """NHC 的 guards + 量测构造，**不做**滤波更新。

        供 MotionConstraintManager 使用（它需要拿到 (Z, H, R) 以便做残差记录
        与抗差调整）；单独使用时用 :meth:`nhc`。

        Returns:
            (Z, H, R) 或 None（guard 未通过）；return_axes=True 时追加保留轴名
        """
        gyro_norm = float(np.linalg.norm(estimator.ins_update.w_b_ib))
        if gyro_norm >= self.nhc_max_gyro:
            return None
        vel_norm = float(np.linalg.norm(estimator.state.vel_e))
        if vel_norm < self.nhc_min_vel:
            return None
        built = self._nhc.build_meas(
            estimator.state, imu, estimator.si, exclude_axes=exclude_axes,
            include_consider=include_consider, velocity_frd=velocity_frd,
            reference_point=reference_point)
        axes = [name for row, name in ((1, "lateral"), (2, "vertical"))
                if row in self._nhc.rows and name not in set(exclude_axes or ())]
        if include_consider:
            Z, H, R, H_consider = built
        else:
            Z, H, R = built
            H_consider = None
        # 单维速度 guard: 逐维检查 |Z[i]|, 超阈剔除该维 (ignav bldnhc)
        keep = np.abs(Z) < self.nhc_max_vel
        if not np.any(keep):
            return None
        if not np.all(keep):
            Z = Z[keep]
            H = H[keep, :]
            R = R[np.ix_(keep, keep)]
            if H_consider is not None:
                H_consider = H_consider[keep, :]
        axes = [axis for axis, retained in zip(axes, keep) if retained]
        if H_consider is not None:
            result = (Z, H, R, H_consider)
        else:
            result = (Z, H, R)
        return (*result, axes) if return_axes else result

    def nhc(self, estimator, imu: ImuMeasurement) -> bool:
        """NHC 量测更新 (参考 ignav nhc/bldnhc + gici addNHCResidualBlock)。

        等价于 ``build_nhc`` + ``estimator.joseph_update``。

        Guards:
          - ‖ω‖ < nhc_max_gyro (剧烈转弯跳过整个 NHC, ignav)
          - ‖v^e‖ >= nhc_min_vel (低速不施加, gici car_motion_min_velocity)
          - 单维 |Z[i]| < nhc_max_vel (逐维检查, 超阈剔除该维, ignav)

        Returns:
            True=已执行更新, False=guards 未通过
        """
        include_consider = getattr(estimator, "mounting_uncertainty", None) is not None
        built = self.build_nhc(
            estimator, imu, include_consider=include_consider)
        if built is None:
            return False
        if len(built) == 4:
            Z, H, R, H_consider = built
        else:
            Z, H, R = built
            H_consider = None
        return estimator.joseph_update(
            Z, H, R, H_consider=H_consider) is not False

    def build_zupt(self, estimator):
        """ZUPT 的 guards + 量测构造，不做滤波更新（同 :meth:`build_nhc`）。"""
        state = estimator.state
        si = estimator.si
        vel_norm = float(np.linalg.norm(state.vel_e))
        gyro_norm = float(np.linalg.norm(estimator.ins_update.w_b_ib))
        if vel_norm >= self.zupt_max_vel or gyro_norm >= self.zupt_max_gyro:
            return None
        Z = state.vel_e.copy()
        H = np.zeros((3, si.dim), dtype=np.float64)
        H[:, si.vel:si.vel + 3] = np.eye(3)
        R = np.diag([self.zupt_std ** 2] * 3).astype(np.float64)
        return Z, H, R

    def zupt(self, estimator) -> bool:
        """ZUPT 量测更新 (3 维速度约束, 参考 ignav zvu)。

        Z = v^e (z = 0), H[:, vel] = I(3), R = diag(zupt_std²)。
        Returns:
            True=已执行更新, False=guards 未通过
        """
        built = self.build_zupt(estimator)
        if built is None:
            return False
        Z, H, R = built
        return estimator.joseph_update(Z, H, R) is not False

    def build_zaru(self, estimator, imu: ImuMeasurement, *,
                   gyro_mean=None, n_samples: int = 1):
        """ZARU 的 guards + 量测构造，不做滤波更新（同 :meth:`build_nhc`）。"""
        state = estimator.state
        si = estimator.si
        gyro = (np.asarray(imu.rate_view().gyro, dtype=np.float64)
                if gyro_mean is None
                else np.asarray(gyro_mean, dtype=np.float64).reshape(3))
        n_eff = max(1, int(n_samples))
        vel_norm = float(np.linalg.norm(state.vel_e))
        omega = gyro - state.gyro_bias
        gyro_norm = float(np.linalg.norm(omega))
        if vel_norm >= self.zaru_max_vel or gyro_norm >= self.zaru_max_gyro:
            return None
        Z = state.gyro_bias - gyro
        H = np.zeros((3, si.dim), dtype=np.float64)
        H[:, si.gyro_bias:si.gyro_bias + 3] = -np.eye(3)
        # 静止窗均值把白噪声压低 sqrt(N), R 按 1/N 收缩
        R = np.diag([self.zaru_std ** 2 / n_eff] * 3).astype(np.float64)
        return Z, H, R

    def zaru(self, estimator, imu: ImuMeasurement) -> bool:
        """ZARU 量测更新 (3 维 gyro_bias 约束, 参考 ignav zaru)。

        静止时 ω_true = 0 ⇒ imu.gyro = b_g。预测 h(x) = b_g, 量测 z = imu.gyro:
          Z = h(x̂) - z = gyro_bias - imu.gyro
          H[:, gyro_bias] = -I(3)   (bias 块反馈为 "+", 故 H = -∂h/∂x_true)
          R = diag(zaru_std² × 3)
        Returns:
            True=已执行更新, False=guards 未通过
        """
        built = self.build_zaru(estimator, imu)
        if built is None:
            return False
        Z, H, R = built
        return estimator.joseph_update(Z, H, R) is not False

    # ===== 里程计 =====

    def build_odometer(self, estimator, imu: ImuMeasurement,
                       odometer: OdometerMeasurement):
        """里程计的 guards + 量测构造，不做滤波更新（同 :meth:`build_nhc`）。

        Guards (ignav odofilt):
          - ‖ω‖ < odometer_max_gyro: 剧烈转弯时轮速与车体速度关系不再成立
          - |Z| < odometer_max_innov: 创新超限说明里程计失效/打滑或解算发散

        Returns:
            (Z, H, R) 或 None（guard 未通过）
        """
        if odometer is None:
            return None
        gyro_norm = float(np.linalg.norm(imu.rate_view().gyro))
        if gyro_norm >= self.odometer_max_gyro:
            return None
        Z, H, R = self._odometer.build_meas(
            estimator.state, imu, estimator.si, odometer)
        if not np.all(np.isfinite(Z)) or abs(float(Z[0])) >= self.odometer_max_innov:
            return None
        return Z, H, R

    def odometer(self, estimator, imu: ImuMeasurement,
                 odometer: OdometerMeasurement) -> bool:
        """里程计前向速度量测更新 (参考 ignav ins-odo.cc odo)。"""
        built = self.build_odometer(estimator, imu, odometer)
        if built is None:
            return False
        Z, H, R = built
        return estimator.joseph_update(Z, H, R) is not False
