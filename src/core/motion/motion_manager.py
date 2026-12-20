"""运动约束管理器（松紧组合共用）。

把原先在 ``LcIntegration._apply_constraints`` 与 ``TcIntegration._apply_constraints``
里**逐字重复两份**的调度逻辑抽到一处：使能开关、decimation、静态检测、互斥选择、
NHC warmup、残差记录、抗差接入、里程计时间戳队列。

约束算法本身仍在 ``src/core/ins/constraints.py``（``Constraints``），
零速检测仍在 ``src/core/ins/static_detect.py``（``StaticDetect``），本模块只负责编排。

里程计与 IMU **频率解耦**：``push_odometer`` 只把观测放进按时间戳排序的队列，
每个 IMU 历元（含 GVINS 插值出来的历元）消费"不晚于该历元的最新一条"。
因此 100 Hz 与 IMU 同频、10 Hz、1 Hz 的里程计走同一条路径，不需要重采样。

用法::

    self.motion = MotionConstraintManager(config, nhc_warmup=30)
    ...
    self.motion.push_imu(imu)
    self.motion.push_odometer(odo)
    if self.motion.apply_constraints(imu, self.est, meas_count=self._meas_count):
        self.est.feedback()
        self.last_qins = 3
"""
from __future__ import annotations

import collections
import json
import logging
import math
import time
from pathlib import Path

import numpy as np

from src.core.data_types import ImuMeasurement, OdometerMeasurement
from src.core.ins.constraints import Constraints
from src.core.ins.static_detect import StaticDetect
from src.core.motion.decimation_counter import DecimationCounter
from src.core.motion.vehicle_extrinsics import VehicleExtrinsicsController
from src.core.motion.motion_residuals import (
    ConstraintResidualLog,
    ConstraintResidualSnapshot,
    standardized_residual,
)
from src.core.robust.robust_estimator import build_robust_estimator

logger = logging.getLogger(__name__)

# 里程计队列上限：里程计文件远长于 IMU（或 IMU 提前结束时）防止无界增长。
# 超限时丢弃最旧的样本——最旧样本本来也会被"最新一条"规则out掉。
_ODOMETER_QUEUE_LIMIT = 2000


def _road_enabled_requested(config: dict) -> bool:
    section = (config or {}).get("road")
    if not isinstance(section, dict):
        return False
    value = section.get("enabled", False)
    if isinstance(value, str):
        return value.strip().lower() in {"1", "true", "yes", "on"}
    return bool(value)


def _create_road_components(config: dict):
    """Create the optional road stack without importing it on the old path.

    The map service is owned by the motion manager because LC and TC both
    consume road observations from the same per-integration lifecycle.  The
    provider remains a callable adapter, so the matching implementation can
    change without changing the estimator-facing call site.
    """
    from src.core.road.road_config import RoadConfig

    road_config = RoadConfig.from_config(config)
    if not road_config.enabled:
        return None

    from src.core.road.road_map_service import RoadMapService

    constraint_enabled = bool(
        getattr(road_config, "constraint_enable", True)
        and (getattr(road_config, "heading_enable", True)
             or getattr(road_config, "lateral_enable", True))
    )
    display_enabled = bool(
        getattr(road_config, "display_match_enable", True))
    if not (constraint_enabled or display_enabled):
        return None

    service = RoadMapService(road_config)
    provider = None
    generator = None
    display = None
    road_constraint_cls = None
    road_diagnostics_cls = None
    try:
        # Local/offline loading is synchronous at this boundary.  Online
        # prefetch, if configured, remains the map service/provider concern.
        service.open()
        if display_enabled:
            from src.core.road.road_display import RoadDisplayMatcher
            display = RoadDisplayMatcher(road_config, service)

        if constraint_enabled:
            from src.core.road.road_constraint import RoadConstraint
            from src.core.road.road_diagnostics import RoadDiagnostics
            from src.core.road.road_matcher import RoadMatchProvider
            from src.stream.factory import SensorFactory
            road_constraint_cls = RoadConstraint
            road_diagnostics_cls = RoadDiagnostics
            provider = RoadMatchProvider(road_config, service)
            generator = SensorFactory.create_road_generator(
                config, match_provider=provider)
            if generator is None:
                close = getattr(provider, "close", None)
                if close is not None:
                    close()
                provider = None
                constraint_enabled = False

        if not (constraint_enabled or display is not None):
            service.close()
            return None

        return (
            generator,
            road_constraint_cls(road_config) if generator is not None else None,
            road_diagnostics_cls(road_config) if generator is not None else None,
            provider,
            service,
            display,
        )
    except Exception:
        if display is not None:
            try:
                display.close()
            except Exception:
                logger.debug("road display close failed during setup",
                             exc_info=True)
        if provider is not None:
            try:
                close = getattr(provider, "close", None)
                if close is not None:
                    close()
            except Exception:
                logger.debug("road provider close failed during setup",
                             exc_info=True)
        try:
            service.close()
        except Exception:
            logger.debug("road map service close failed during setup",
                         exc_info=True)
        raise


class MotionConstraintManager:
    """运动约束管理器（松紧组合共用）。

    互斥逻辑 (参考 ignav postpos.cc, skills/NHC_ZUPT.md §3):
        静态 → ZUPT (+ ZARU)
        运动 → NHC + 里程计

    NHC 与里程计不互斥: 两者约束同一条 v^v 的不同分量（NHC 取侧向/垂向，
    里程计取前向），同时施加不会互相压制。静态时跳过里程计——零速已由
    ZUPT 以更小的 σ 覆盖，重复约束只会让同一条信息被计两次。

    Args:
        config: 完整配置字典（读 ``ins`` 段与 ``robust`` 段）
        nhc_warmup: 至少经过多少次 GNSS 量测更新后才施加 NHC
            （LC 默认 1，TC 默认 30；等待航向收敛）
    """

    def __init__(self, config: dict, *, nhc_warmup: int = 1):
        self.config = config or {}
        ins_cfg = (config or {}).get("ins", {}) or {}
        self.nhc_enable = int(ins_cfg.get("nhc_enable", 0))
        self.zupt_enable = int(ins_cfg.get("zupt_enable", 0))
        self.zaru_enable = int(ins_cfg.get("zaru_enable", 0))
        self.odometer_enable = int(ins_cfg.get("odometer_enable", 0))
        # 里程计预热: 默认 1 次 GNSS 更新后才施加 (与 NHC 一致), 避免用
        # 未收敛的初始速度场把里程计观测"吸收"进错误的状态
        self.odometer_warmup = int(ins_cfg.get("odometer_warmup", 1))
        # 里程计观测的最大可用时延: 超过即丢弃。里程计文件可能早于 IMU
        # (或 IMU 中断后突然追赶), 若把几百秒前保存的车速当成当前观测,
        # 会以很小的 R 污染速度状态。默认 2 s 兼容 1 Hz 里程计。
        self.odometer_max_age_s = float(ins_cfg.get("odometer_max_age_s", 2.0))
        self.nhc_warmup = int(nhc_warmup)

        self._nhc_counter = DecimationCounter(
            int(ins_cfg.get("nhc_decimation", 1)))
        self._zupt_counter = DecimationCounter(
            int(ins_cfg.get("zupt_min_count", 15)))
        self._zaru_counter = DecimationCounter(
            int(ins_cfg.get("zaru_min_count", 100)))
        self._odometer_counter = DecimationCounter(
            # 里程计用"周期"语义: odometer_decimation=1 表示每个 IMU 历元都施加。
            # DecimationCounter 复刻 ignav 的 `nc++ > n` 判据 (n=0 时每历元触发),
            # 因此这里减 1; NHC/ZUPT/ZARU 保持各自既有语义不变。
            int(ins_cfg.get("odometer_decimation", 1)) - 1)

        # ZARU 静止窗均值: >0 时对同一静止段最近 N 个陀螺样本取均值,
        # R 按 1/N 收缩以压低 MEMS 静止样本噪声。
        self.zaru_average_samples = int(
            ins_cfg.get("zaru_average_samples", 0))
        if self.zaru_average_samples < 0:
            raise ValueError("ins.zaru_average_samples must be nonnegative")
        self._zaru_gyro_buffer = collections.deque(
            maxlen=self.zaru_average_samples) if self.zaru_average_samples else None

        # 算法层（本模块只编排，不含公式）
        self.detector = StaticDetect(config)
        self.constraints = Constraints(config)

        # 残差输出（默认关闭）+ 抗差估计（默认关闭）
        self.residuals = ConstraintResidualLog(config)
        self.robust = build_robust_estimator(config, stage="motion")

        # 车辆安装外参可观测性控制 (仅显式配置 vehicle_extrinsics 时启用):
        # 旋转/杆臂的增益方向只有在 GNSS 健康且存在独立激励时才逐步放开。
        ext_cfg = (config or {}).get("vehicle_extrinsics", {}) or {}
        rotation_source_enabled = bool(self.nhc_enable)
        leverarm_source_enabled = bool(self.odometer_enable or self.nhc_enable)
        self.rotation_extrinsics_controller = (
            VehicleExtrinsicsController(config)
            if (rotation_source_enabled
                and ext_cfg.get("enabled", False)
                and ext_cfg.get("estimate_rotation", False)) else None)
        self.leverarm_extrinsics_controller = (
            VehicleExtrinsicsController(config, parameter="translation")
            if (leverarm_source_enabled
                and ext_cfg.get("enabled", False)
                and ext_cfg.get("estimate_leverarm", False)) else None)
        self._ext_diag_path = str(ext_cfg.get("diagnostics_path", "") or "")
        self._ext_diag_file = None

        # Road is an optional, synchronous derived observation.  Do not
        # import any map/matching implementation until the section is enabled.
        self.road_generator = None
        self.road_constraint = None
        self.road_diagnostics = None
        self.road_provider = None
        self.road_service = None
        self.road_display = None
        self._last_road_display_prefetch_timestamp: float | None = None
        self.last_gnss_update_time: float | None = None
        self._last_is_static = False
        if _road_enabled_requested(config):
            components = _create_road_components(config)
            if components is not None:
                self.road_generator = components[0]
                self.road_constraint = components[1]
                self.road_diagnostics = components[2]
                self.road_provider = components[3]
                self.road_service = components[4]
                if len(components) > 5:
                    self.road_display = components[5]

        # 里程计待消费队列（按时间戳升序；由 formator 保证输入有序）
        self.pending_odometers: collections.deque = collections.deque()

        self.applied_counts = {
            "nhc": 0, "zupt": 0, "zaru": 0, "odometer": 0, "osm": 0,
        }
        self.static_count = 0
        self.detect_count = 0
        self._closed = False

    # ---- 状态查询 ----

    @property
    def enabled(self) -> bool:
        return bool(self.nhc_enable or self.zupt_enable or self.zaru_enable
                    or self.odometer_enable or self.road_generator is not None)

    def open(self) -> None:
        """打开可选的残差转储文件。"""
        self._closed = False
        self.residuals.open()
        if ((self.rotation_extrinsics_controller is not None
             or self.leverarm_extrinsics_controller is not None)
                and self._ext_diag_path):
            path = Path(self._ext_diag_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            self._ext_diag_file = path.open("w", encoding="utf-8")
        if self.road_generator is not None:
            self.road_generator.open()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
        if self._ext_diag_file is not None:
            self._ext_diag_file.close()
            self._ext_diag_file = None
        try:
            if self.road_generator is not None:
                self.road_generator.close()
        finally:
            try:
                if self.road_diagnostics is not None:
                    self.road_diagnostics.close()
            finally:
                try:
                    if self.road_provider is not None:
                        close = getattr(self.road_provider, "close", None)
                        if close is not None:
                            close()
                finally:
                    try:
                        if self.road_display is not None:
                            close = getattr(self.road_display, "close", None)
                            if close is not None:
                                close()
                    finally:
                        try:
                            if self.road_service is not None:
                                self.road_service.close()
                        finally:
                            self.residuals.close()

    def reset(self, reason: str = "reset") -> None:
        """Reset the road matcher/generator for a new navigation generation."""
        if self.road_provider is not None:
            reset = getattr(self.road_provider, "reset", None)
            if reset is not None:
                reset()
        if self.road_generator is not None:
            self.road_generator.reset(reason)
        if self.road_display is not None:
            reset = getattr(self.road_display, "reset", None)
            if reset is not None:
                reset()
        self._last_road_display_prefetch_timestamp = None

    def set_last_gnss_update_time(self, timestamp: float | None) -> None:
        self.last_gnss_update_time = (
            None if timestamp is None else float(timestamp))

    def initialize_estimator(self, estimator) -> None:
        """初始化时冻结外参块, 直到出现独立可观测激励才逐步放开。

        必须在首次量测更新前调用; 外参先验 P 保留 (由 NHC 逐渐收敛),
        但 Kalman 增益在外参方向被投影为 0。
        """
        if (self.rotation_extrinsics_controller is not None
                or self.leverarm_extrinsics_controller is not None):
            estimator.set_gain_projector(
                self._extrinsic_gain_projector(estimator))

    def freeze_extrinsics(self, timestamp, estimator, *,
                          reason: str = "gnss_unhealthy") -> None:
        """冻结外参增益并记录健康驱动的状态转换。"""
        state = estimator.state
        P = estimator.P
        si = estimator.si
        blocks = (
            (self.rotation_extrinsics_controller, "rotation",
             si.vehicle_rotation, si.has_vehicle_rotation(),
             state.vehicle_rotation_b_v, si.vehicle_rotation_dim),
            (self.leverarm_extrinsics_controller, "translation",
             si.vehicle_translation, si.has_vehicle_translation(),
             state.vehicle_leverarm_b, 3),
        )
        changed = False
        for controller, parameter, index, present, estimate, dimension in blocks:
            if controller is None or not present:
                continue
            previous = controller.last_report
            needs_record = (
                previous.get("reason") != reason
                or int(previous.get("sample_count", 0)) > 0
                or float(np.trace(controller.projector)) > 1e-12)
            report = controller.freeze(reason)
            changed = True
            if needs_record:
                self._write_extrinsic_diagnostic(
                    timestamp, parameter, report, False, estimate,
                    np.diag(P[index:index + dimension,
                              index:index + dimension]))
        if changed:
            estimator.set_gain_projector(
                self._extrinsic_gain_projector(estimator))

    def _extrinsic_gain_projector(self, estimator) -> np.ndarray:
        """把旋转/杆臂可观测子空间投影嵌入完整状态空间。"""
        si = estimator.si
        projector = np.eye(si.dim, dtype=np.float64)
        blocks = (
            (self.rotation_extrinsics_controller,
             si.vehicle_rotation, si.has_vehicle_rotation(),
             si.vehicle_rotation_dim),
            (self.leverarm_extrinsics_controller,
             si.vehicle_translation, si.has_vehicle_translation(), 3),
        )
        for controller, index, present, dimension in blocks:
            if controller is not None and present:
                projector[index:index + dimension,
                          index:index + dimension] = controller.projector
        return projector

    def expire_extrinsics(self, timestamp, estimator, *,
                          gnss_health: bool = False) -> None:
        """激励窗口过期时收缩对应外参增益方向。"""
        if (getattr(self, "rotation_extrinsics_controller", None) is None
                and getattr(self, "leverarm_extrinsics_controller", None) is None):
            return
        state = estimator.state
        P = estimator.P
        si = estimator.si
        blocks = (
            (self.rotation_extrinsics_controller, "rotation",
             si.vehicle_rotation, si.has_vehicle_rotation(),
             state.vehicle_rotation_b_v, si.vehicle_rotation_dim),
            (self.leverarm_extrinsics_controller, "translation",
             si.vehicle_translation, si.has_vehicle_translation(),
             state.vehicle_leverarm_b, 3),
        )
        changed = False
        for controller, parameter, index, present, estimate, dimension in blocks:
            if controller is None or not present:
                continue
            previous_projector = controller.projector.copy()
            report = controller.expire(timestamp)
            projector_changed = not np.allclose(
                previous_projector, report["projector"], atol=1e-12, rtol=0.0)
            if projector_changed:
                self._write_extrinsic_diagnostic(
                    timestamp, parameter, report, gnss_health, estimate,
                    np.diag(P[index:index + dimension,
                              index:index + dimension]))
                changed = True
        if changed:
            estimator.set_gain_projector(
                self._extrinsic_gain_projector(estimator))

    # ---- IMU 侧 ----

    def push_imu(self, imu: ImuMeasurement) -> None:
        """把 IMU 样本喂给零速检测滑动窗口。"""
        self.detector.push(imu)
        if self._zaru_gyro_buffer is not None:
            self._zaru_gyro_buffer.append(
                np.asarray(imu.rate_view().gyro, dtype=np.float64).copy())

    def push_odometer(self, odometer: OdometerMeasurement | None) -> None:
        """把一条里程计观测放入待消费队列（不做时间对齐、不做重采样）。"""
        if odometer is None or not self.odometer_enable:
            return
        self.pending_odometers.append(odometer)
        while len(self.pending_odometers) > _ODOMETER_QUEUE_LIMIT:
            self.pending_odometers.popleft()

    def _pop_odometer(self, timestamp: float) -> OdometerMeasurement | None:
        """取出不晚于 ``timestamp`` 的最新一条里程计观测，丢弃更旧的。

        里程计频率高于 IMU 时，同一 IMU 历元内会积压多条；只保留最新的
        一条（最接近该历元的车速），旧样本不再有信息增量。

        若最新一条仍然比 ``timestamp`` 早得超过 ``odometer_max_age_s``，
        说明输入流已远离当前解算时刻（例如里程计文件起点远早于 IMU 起点，
        或 IMU 中断后追赶），此时返回 None，避免把过期车速当成观测。
        """
        latest = None
        while (self.pending_odometers
               and self.pending_odometers[0].timestamp <= timestamp):
            latest = self.pending_odometers.popleft()
        if (latest is None
                or latest.timestamp < timestamp - self.odometer_max_age_s):
            return None
        return latest

    def apply_constraints(self, imu: ImuMeasurement, estimator,
                          *, meas_count: int = 0,
                          exclude_nhc_axes=None,
                          gnss_health: bool = False) -> bool:
        """对当前 IMU 历元应用约束，返回是否执行了更新。

        返回 True 时调用方负责 ``estimator.feedback()``（约束层不做反馈，
        与 skills/NHC_ZUPT.md §7.3 一致）。

        Args:
            exclude_nhc_axes: 外部诊断排除的 NHC 轴名 ("lateral"/"vertical")
            gnss_health: GNSS 健康标志, 不健康时冻结车辆外参增益
        """
        self._maybe_prefetch_road_display(imu, estimator)
        timestamp = float(getattr(imu, "timestamp", 0.0) or 0.0)
        self.expire_extrinsics(
            timestamp, estimator, gnss_health=gnss_health)
        if not self.enabled:
            return False

        state = estimator.state

        # 静止判据 = IMU 窗口检验 AND 速度判据 (NHC_ZUPT.md §2.4)
        is_static = bool(self.detector.detect(state.pos_e, state.vel_e))
        self.detect_count += 1
        self.static_count += 1 if is_static else 0
        self._last_is_static = is_static
        zaru_buffer = getattr(self, "_zaru_gyro_buffer", None)
        if not is_static and zaru_buffer is not None:
            # 均值只允许含同一静止段的样本，离开静止立即清空
            zaru_buffer.clear()

        # 里程计按时间戳消费: 静态历元的观测直接丢弃 (零速已由 ZUPT 覆盖),
        # 避免它们在队列里积压到下一个运动历元被"过期使用"。
        odometer = None
        if self.odometer_enable:
            odometer = self._pop_odometer(timestamp)
            if is_static:
                odometer = None

        applied = False
        excluded = set(exclude_nhc_axes or ())
        all_nhc_axes_excluded = False
        constraints = getattr(self, "constraints", None)
        if self.nhc_enable and constraints is not None:
            nhc_indices = set(int(i) for i in constraints.nhc_builder.rows)
            axis_indices = {"lateral": 1, "vertical": 2}
            excluded_indices = {axis_indices[a] for a in excluded
                                if a in axis_indices}
            all_nhc_axes_excluded = bool(nhc_indices) and nhc_indices.issubset(
                excluded_indices)
        if is_static:
            if self.zupt_enable and self._zupt_counter.should_trigger():
                applied |= self._inject(
                    "zupt", estimator, timestamp,
                    lambda est: self.constraints.build_zupt(est))
            if self.zaru_enable and self._zaru_counter.should_trigger():
                gyro_mean, n_samples = self._zaru_window_mean()
                applied |= self._inject(
                    "zaru", estimator, timestamp,
                    lambda est: self.constraints.build_zaru(
                        est, imu, gyro_mean=gyro_mean, n_samples=n_samples))
        else:
            if (odometer is not None
                    and meas_count >= self.odometer_warmup
                    and self._odometer_counter.should_trigger()):
                applied |= self._inject(
                    "odometer", estimator, timestamp,
                    lambda est: self.constraints.build_odometer(
                        est, imu, odometer))
            if (self.nhc_enable and not all_nhc_axes_excluded
                    and self._nhc_counter.should_trigger()
                    and meas_count >= self.nhc_warmup):
                def build_nhc(est):
                    built = self.constraints.build_nhc(
                        est, imu, exclude_axes=excluded)
                    rotation_controller = getattr(
                        self, "rotation_extrinsics_controller", None)
                    leverarm_controller = getattr(
                        self, "leverarm_extrinsics_controller", None)
                    if (built is not None
                            and rotation_controller is not None
                            and est.si.has_vehicle_rotation()):
                        if not gnss_health:
                            self.freeze_extrinsics(
                                timestamp, est, reason="gnss_unhealthy")
                        else:
                            _, H_nhc, R_nhc = built[:3]
                            index = est.si.vehicle_rotation
                            dimension = est.si.vehicle_rotation_dim
                            report = rotation_controller.update(
                                timestamp, H_nhc, R_nhc,
                                gnss_health=True,
                                state_covariance=est.P,
                                parameter_index=index)
                            self._write_extrinsic_diagnostic(
                                timestamp, "rotation", report, True,
                                est.state.vehicle_rotation_b_v,
                                np.diag(est.P[index:index + dimension,
                                              index:index + dimension]))
                            est.set_gain_projector(
                                self._extrinsic_gain_projector(est))
                    if (built is not None
                            and leverarm_controller is not None
                            and est.si.has_vehicle_translation()):
                        if not gnss_health:
                            self.freeze_extrinsics(
                                timestamp, est, reason="gnss_unhealthy")
                        else:
                            _, H_nhc, R_nhc = built[:3]
                            index = est.si.vehicle_translation
                            report = leverarm_controller.update(
                                timestamp, H_nhc, R_nhc,
                                gnss_health=True,
                                state_covariance=est.P,
                                parameter_index=index)
                            self._write_extrinsic_diagnostic(
                                timestamp, "translation", report, True,
                                est.state.vehicle_leverarm_b,
                                np.diag(est.P[index:index + 3,
                                              index:index + 3]))
                            est.set_gain_projector(
                                self._extrinsic_gain_projector(est))
                    return built

                applied |= self._inject(
                    "nhc", estimator, timestamp, build_nhc)

        return applied

    def _maybe_prefetch_road_display(self, imu: ImuMeasurement,
                                     estimator) -> None:
        """Prefetch maps for display-only mode at accepted IMU epochs."""
        if (self.road_display is None
                or self.road_generator is not None
                or self.road_service is None):
            return

        try:
            state = estimator.state
            accepted = bool(estimator.ins_update.last_update_accepted)
            state_timestamp = float(getattr(state, "timestamp", None))
            imu_timestamp = float(getattr(imu, "timestamp", None))
        except (AttributeError, TypeError, ValueError):
            return
        if (not accepted
                or not math.isfinite(state_timestamp)
                or not math.isfinite(imu_timestamp)
                or not math.isclose(
                    state_timestamp, imu_timestamp, rel_tol=0.0, abs_tol=1e-6)):
            return

        display_config = getattr(self.road_display, "config", None)
        interval_value = getattr(display_config, "display_interval_s", 0.5)
        try:
            interval = float(interval_value)
        except (TypeError, ValueError):
            interval = 0.5
        if not math.isfinite(interval) or interval <= 0.0:
            interval = 0.5
        previous = getattr(
            self, "_last_road_display_prefetch_timestamp", None)
        if (previous is not None
                and state_timestamp - previous + 1e-6 < interval):
            return

        self._last_road_display_prefetch_timestamp = state_timestamp
        try:
            self.road_service.ensure_coverage(state.pos_e)
        except Exception as exc:
            logger.warning(
                "road display coverage prefetch failed at t=%.6f: %s",
                state_timestamp, exc)

    def apply_road_constraints(self, imu: ImuMeasurement, estimator, *,
                               meas_count: int = 0,
                               is_static: bool | None = None) -> bool:
        """Generate and apply one road packet after motion feedback.

        ``apply_constraints`` deliberately keeps its existing public return
        contract and only dispatches the ordinary motion branch.  The
        integration layer feeds back that branch, then calls this method so
        the road packet is linearized against the post-motion state and gets
        its own feedback boundary.
        """
        if self.road_generator is None or self.road_constraint is None:
            return False
        if is_static is None:
            is_static = self._last_is_static
        if is_static:
            return False

        road_packet = self._generate_road_packet(
            imu, estimator, is_static=bool(is_static), meas_count=meas_count)
        return self._apply_road(
            imu, estimator, is_static=bool(is_static),
            meas_count=meas_count, road_packet=road_packet)

    def _generate_road_packet(self, imu: ImuMeasurement, estimator, *,
                              is_static: bool, meas_count: int):
        if self.road_generator is None:
            return False

        try:
            return self.road_generator.generate_from_imu(
                estimator,
                imu,
                is_static=is_static,
                meas_count=meas_count,
                last_gnss_update_time=self.last_gnss_update_time,
            )
        except Exception as exc:
            logger.warning("road packet generation skipped at t=%.6f: %s",
                           float(getattr(imu, "timestamp", 0.0)), exc)
            return None

    def _apply_road(self, imu: ImuMeasurement, estimator, *, is_static: bool,
                    meas_count: int, road_packet=None) -> bool:
        if self.road_generator is None or road_packet is None:
            return False

        started = time.perf_counter()
        measurement = None
        result = None
        accepted_rows = ()
        applied = False
        try:
            measurement = getattr(road_packet, "road", None)
            if measurement is None:
                return False

            if measurement.eligible_rows:
                result = self.road_constraint.build(estimator, measurement)
                built = getattr(result, "measurement", None)
                row_labels = tuple(getattr(result, "row_labels", ()))
                if built is not None and row_labels:
                    info = {
                        "row_labels": row_labels,
                        "snapshot_id": getattr(measurement, "snapshot_id", None),
                        "edge_id": getattr(
                            getattr(getattr(measurement, "match", None),
                                    "candidate", None),
                            "edge_id", None),
                    }
                    applied = self._inject(
                        "osm", estimator, float(measurement.timestamp),
                        lambda _est, built=built: built,
                        info=info,
                    )
                    if applied:
                        accepted_rows = row_labels

            # A pending eligible packet is consumed exactly once, including
            # the NIS-rejected case where no row was accepted.
            if measurement.eligible_rows:
                try:
                    self.road_generator.commit(measurement, accepted_rows)
                except Exception as exc:
                    # The EKF update already happened.  Preserve the applied
                    # flag so the integration layer still performs feedback;
                    # retrying commit here could consume the same packet twice.
                    logger.warning("road packet commit failed at t=%.6f: %s",
                                   float(measurement.timestamp), exc)
            return applied
        except Exception as exc:
            logger.warning("road constraint skipped at t=%.6f: %s",
                           float(getattr(imu, "timestamp", 0.0)), exc)
            # Do not leave an eligible packet pending after a failed build or
            # update; the next propagation must be able to continue normally.
            if measurement is not None and measurement.eligible_rows:
                try:
                    self.road_generator.commit(measurement, ())
                except Exception:
                    logger.debug("road packet cleanup failed", exc_info=True)
            return False
        finally:
            if measurement is not None and self.road_diagnostics is not None:
                try:
                    elapsed = time.perf_counter() - started
                    self.road_diagnostics.record(
                        measurement, result, accepted_rows, elapsed)
                except Exception:
                    logger.debug("road diagnostic record failed", exc_info=True)

    # ---- 内部: 单次伪量测注入 ----

    def _inject(self, source: str, estimator, timestamp: float, build,
                *, info: dict | None = None) -> bool:
        """构造 → (抗差) → joseph_update → 残差记录。"""
        built = build(estimator)
        if built is None:
            return False
        if len(built) == 4:
            Z, H, R, H_consider = built
        else:
            Z, H, R = built
            H_consider = None
        Z = np.asarray(Z, dtype=np.float64)
        if Z.size == 0:
            return False

        x_prior = estimator.x.copy()
        P_prior = estimator.P.copy()
        innov = Z - H @ x_prior

        R_used = R
        if self.robust is not None and self.robust.applies_to(source):
            robust_H, robust_P = H, P_prior
            if (getattr(estimator, "mounting_uncertainty", None) is not None
                    and H_consider is not None):
                robust_H = np.column_stack((H, H_consider))
                robust_P = estimator.mounting_uncertainty.augmented_covariance(
                    P_prior)
            R_used = self.robust.adjust_R(
                innov, robust_H, R, robust_P, source)

        if H_consider is None:
            accepted = estimator.joseph_update(
                Z, H, R_used, update_kind=source,
                update_timestamp=timestamp)
        else:
            accepted = estimator.joseph_update(
                Z, H, R_used, update_kind=source,
                update_timestamp=timestamp, H_consider=H_consider)
        if accepted is False:
            return False
        update_diag = getattr(estimator, "last_meas_update_diag", None) or {}
        R_filter = np.asarray(update_diag.get("R", R_used), dtype=np.float64)
        gain_noise_scale = float(update_diag.get("noise_scale", 1.0))
        if self.residuals.enabled or self.robust is not None:
            std_res = standardized_residual(innov, H, R_filter, P_prior)
        else:
            std_res = None

        self.applied_counts[source] = self.applied_counts.get(source, 0) + 1
        if self.residuals.enabled:
            dx = estimator.x - x_prior
            self.residuals.record(ConstraintResidualSnapshot(
                timestamp=timestamp,
                source=source,
                v_prior=innov,
                H=np.asarray(H).copy(),
                R=np.asarray(R).copy(),
                P_prior=P_prior,
                x_prior=x_prior,
                v_posterior=innov - H @ dx,
                P_posterior=estimator.P.copy(),
                x_posterior=estimator.x.copy(),
                R_used=None if R_used is R else np.asarray(R_used).copy(),
                std_res=std_res,
                info={"n_obs": int(Z.size),
                      "gain_noise_scale": gain_noise_scale,
                      **(info or {})},
            ))
        return True

    def _zaru_window_mean(self):
        """返回静止窗口内的陀螺均值与样本数 (未启用或不足时退回单样本)。"""
        buffer = getattr(self, "_zaru_gyro_buffer", None)
        if buffer is None or len(buffer) < 2:
            return None, 1
        samples = np.asarray(buffer, dtype=np.float64)
        return samples.mean(axis=0), int(samples.shape[0])

    def _write_extrinsic_diagnostic(self, timestamp, parameter, report,
                                    gnss_health, estimate, variance):
        """把外参可观测性状态写入可选 JSONL 诊断文件。"""
        if self._ext_diag_file is None:
            return
        record = {
            "timestamp": float(timestamp),
            "parameter": str(parameter),
            "gnss_health": bool(gnss_health),
            "estimate": np.asarray(estimate, dtype=np.float64).tolist(),
            "variance_diagonal": np.asarray(
                variance, dtype=np.float64).tolist(),
            "rank": int(report["rank"]),
            "release_fraction": float(report.get("release_fraction", 0.0)),
            "released_rank": float(report.get("released_rank", 0.0)),
            "projector": np.asarray(
                report["projector"], dtype=np.float64).tolist(),
            "singular_values": list(report["singular_values"]),
            "sample_count": int(report["sample_count"]),
            "freeze_reason": str(report["reason"]),
        }
        self._ext_diag_file.write(json.dumps(record, allow_nan=False) + "\n")
