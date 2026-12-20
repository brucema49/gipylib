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
import logging
import math
import time

import numpy as np

from src.core.data_types import ImuMeasurement, OdometerMeasurement
from src.core.ins.constraints import Constraints
from src.core.ins.static_detect import StaticDetect
from src.core.motion.decimation_counter import DecimationCounter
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

        # 算法层（本模块只编排，不含公式）
        self.detector = StaticDetect(config)
        self.constraints = Constraints(config)

        # 残差输出（默认关闭）+ 抗差估计（默认关闭）
        self.residuals = ConstraintResidualLog(config)
        self.robust = build_robust_estimator(config)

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
        if self.road_generator is not None:
            self.road_generator.open()

    def close(self) -> None:
        if self._closed:
            return
        self._closed = True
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

    # ---- IMU 侧 ----

    def push_imu(self, imu: ImuMeasurement) -> None:
        """把 IMU 样本喂给零速检测滑动窗口。"""
        self.detector.push(imu)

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
                          *, meas_count: int = 0) -> bool:
        """对当前 IMU 历元应用约束，返回是否执行了更新。

        返回 True 时调用方负责 ``estimator.feedback()``（约束层不做反馈，
        与 skills/NHC_ZUPT.md §7.3 一致）。
        """
        self._maybe_prefetch_road_display(imu, estimator)
        if not self.enabled:
            return False

        state = estimator.state
        timestamp = float(getattr(imu, "timestamp", 0.0) or 0.0)

        # 静止判据 = IMU 窗口检验 AND 速度判据 (NHC_ZUPT.md §2.4)
        is_static = bool(self.detector.detect(state.pos_e, state.vel_e))
        self.detect_count += 1
        self.static_count += 1 if is_static else 0
        self._last_is_static = is_static

        # 里程计按时间戳消费: 静态历元的观测直接丢弃 (零速已由 ZUPT 覆盖),
        # 避免它们在队列里积压到下一个运动历元被"过期使用"。
        odometer = None
        if self.odometer_enable:
            odometer = self._pop_odometer(timestamp)
            if is_static:
                odometer = None

        applied = False
        if is_static:
            if self.zupt_enable and self._zupt_counter.should_trigger():
                applied |= self._inject(
                    "zupt", estimator, timestamp,
                    lambda est: self.constraints.build_zupt(est))
            if self.zaru_enable and self._zaru_counter.should_trigger():
                applied |= self._inject(
                    "zaru", estimator, timestamp,
                    lambda est: self.constraints.build_zaru(est, imu))
        else:
            if (odometer is not None
                    and meas_count >= self.odometer_warmup
                    and self._odometer_counter.should_trigger()):
                applied |= self._inject(
                    "odometer", estimator, timestamp,
                    lambda est: self.constraints.build_odometer(
                        est, imu, odometer))
            if (self.nhc_enable and self._nhc_counter.should_trigger()
                    and meas_count >= self.nhc_warmup):
                applied |= self._inject(
                    "nhc", estimator, timestamp,
                    lambda est: self.constraints.build_nhc(est, imu))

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
        Z, H, R = built
        Z = np.asarray(Z, dtype=np.float64)
        if Z.size == 0:
            return False

        x_prior = estimator.x.copy()
        P_prior = estimator.P.copy()
        innov = Z - H @ x_prior

        R_used = R
        std_res = None
        if self.robust is not None and self.robust.applies_to(source):
            R_used = self.robust.adjust_R(innov, H, R, P_prior, source)
            std_res = standardized_residual(innov, H, R, P_prior)
        elif self.residuals.enabled:
            std_res = standardized_residual(innov, H, R, P_prior)

        estimator.joseph_update(Z, H, R_used, update_kind=source,
                                update_timestamp=timestamp)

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
                info={"n_obs": int(Z.size), **(info or {})},
            ))
        return True
