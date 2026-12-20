"""紧组合导航流式运行器。

类似 LcStream，但使用 TcIntegration 替代 LcIntegration。
消费 IMU + 原始 GNSS 观测 (obsr, obsb, nav)，流式输出 .rslt。

流程:
1. 初始化前：小缓冲累积 IMU+GNSS 原始观测，每个新 GNSS 到来时尝试初始化
2. 初始化成功：回放缓冲数据，然后切换增量模式
3. 增量模式：feed_imu 委托 TcIntegration 做 time_update
   feed_gnss_raw 入 pending 队列（由后续 IMU 跨越 gnss.t 时 GVINS 风格触发）
4. 输出：每次真实机械编排提交写一行 (100Hz)，由 TcIntegration 的
   output_callback 在提交点触发；GNSS 边界拆分时 head/tail 各写一个真实端点
"""
import logging
import math
from typing import List, Optional

import numpy as np

from src.core.data_types import ImuMeasurement, OdometerMeasurement
from src.core.gnss.rtklib.rtkcmn import sat2prn, uGNSS
from src.core.tc.tc_integration import TcIntegration
from src.log.tc_init_propagation_trace import (
    TcInitPropagationTraceWriter,
    TcInitializationInputTraceWriter,
)
from src.log.tc_measurement_trace import TcMeasurementTraceWriter

logger = logging.getLogger(__name__)


def _gnss_updated_at(integration, state) -> bool:
    updated_at = getattr(integration, "last_gnss_update_time", None)
    timestamp = getattr(state, "timestamp", None)
    try:
        return (
            updated_at is not None and timestamp is not None
            and math.isclose(float(updated_at), float(timestamp),
                             rel_tol=0.0, abs_tol=1e-6)
        )
    except (TypeError, ValueError):
        return False


def _step_road_display(stream, integration, state, P, si) -> None:
    """Final-display matching is observational and never breaks TC output."""
    try:
        display = getattr(getattr(integration, "motion", None),
                          "road_display", None)
        step = getattr(display, "step", None)
        if not callable(step):
            return
        timestamp = getattr(state, "timestamp", None)
        try:
            timestamp = float(timestamp)
        except (TypeError, ValueError):
            timestamp = None
        generation = getattr(state, "generation", None)
        last_epoch = getattr(stream, "_last_road_display_epoch", None)
        if (timestamp is not None and last_epoch is not None
                and generation == last_epoch[0]
                and math.isclose(timestamp, last_epoch[1],
                                 rel_tol=0.0, abs_tol=1e-6)):
            return
        step(state, P, si,
             gnss_updated=_gnss_updated_at(integration, state))
        if timestamp is not None:
            stream._last_road_display_epoch = (generation, timestamp)
    except Exception:
        logger.debug("TC road display skipped", exc_info=True)


_SYSTEM_NAME_TO_UGNSS = {
    "GPS": uGNSS.GPS,
    "GLO": uGNSS.GLO,
    "GAL": uGNSS.GAL,
    "BDS": uGNSS.BDS,
    "QZS": uGNSS.QZS,
}


def resolve_gnss_systems(nav=None, config=None):
    """解析"配置要求参与解算"的星座集合 (uGNSS 枚举 set)。

    初始化阶段的纯 GNSS 解算 (SPP 粗定位 + relpos 相对定位) 必须与组合导航
    配置里声明的多系统双频方案保持同步, 而不是固定退化成 GPS-only。

    优先级:
      1. ``nav.gnss_t`` —— rtkinit 从配置注入, 且已被 ``resolve_stream_plan``
         按 rover/base 实际共同观测裁剪, 是运行期唯一权威来源;
      2. ``config["gnss"]["gnss_t"]`` —— 字符串名列表 (nav 未就绪时的回退);
      3. ``{uGNSS.GPS}`` —— 历史默认行为。

    解析为空集合时同样回退到 GPS, 保证 estpos 至少有可用量测。
    """
    systems = set()
    gnss_t = getattr(nav, "gnss_t", None)
    if gnss_t:
        for entry in gnss_t:
            try:
                systems.add(int(entry))
            except (TypeError, ValueError):
                continue
    if not systems and config:
        gnss_cfg = config.get("gnss", {}) if isinstance(config, dict) else {}
        for name in (gnss_cfg.get("gnss_t") or []):
            sys_id = _SYSTEM_NAME_TO_UGNSS.get(str(name).strip().upper())
            if sys_id is not None:
                systems.add(sys_id)
    if not systems:
        systems.add(uGNSS.GPS)
    return systems


def _filter_svh_by_systems(obsr, svh, systems):
    """把 systems 之外星座的 svh 标记为非零, 使 estpos/satposs 跳过它们。

    rtklib-py 的 ``pntpos`` 已按系统估计独立钟差 (GPS 基准 + GLO/GAL/BDS
    系统间偏差), 因此多系统 SPP 本身可解; 这里只负责把"配置未启用的星座"
    排除掉, 使初始化纯 GNSS 解算与配置声明的多系统双频方案一致。
    """
    filtered_svh = svh.copy()
    keep = set(systems)
    for i in range(len(obsr.sat)):
        sys, _ = sat2prn(obsr.sat[i])
        if sys not in keep:
            filtered_svh[i] = 99  # 非零 = 不健康, estpos 会跳过
    return filtered_svh


def _filter_gps_svh(obsr, svh):
    """将非 GPS 卫星的 svh 标记为非零, 使 estpos/satposs 跳过它们。

    保留为 GPS-only 语义的显式入口 (历史行为/单元测试使用); 运行期初始化
    一律走 :func:`resolve_gnss_systems` + :func:`_filter_svh_by_systems`,
    以跟随配置的多系统双频方案。
    """
    return _filter_svh_by_systems(obsr, svh, {uGNSS.GPS})


def estpos_for_init(obsr, nav, rs, dts, svh, systems):
    """初始化/纯 GNSS 输出的 SPP: 先用配置声明的星座, 无解时回退 GPS-only。

    多系统 SPP 依赖 rtklib-py ``pntpos`` 的 GPS 基准钟差 + GLO/GAL/BDS
    系统间偏差状态。个别数据集的非 GPS 星历/观测若未被正确处理,
    ``estpos`` 可能无解; 此时回退到历史 GPS-only 行为, 保证初始化阶段的
    纯 GNSS 解算不会比纯 GPS 基线更差。
    """
    from src.core.gnss.rtklib.pntpos import estpos

    sol, x = estpos(
        obsr, nav, rs, dts, _filter_svh_by_systems(obsr, svh, systems))
    if sol.stat or set(systems) <= {uGNSS.GPS}:
        return sol, x
    return estpos(obsr, nav, rs, dts, _filter_gps_svh(obsr, svh))


class TcStream:
    """流式紧组合导航：增量喂入 IMU+原始GNSS观测，per-IMU 流式输出 .rslt。

    与 LcStream 的区别：
    - 使用 TcIntegration (原始观测融合) 替代 LcIntegration (GnssSolution 融合)
    - feed_gnss 接收原始观测 (obsr, obsb, nav) 而非 GnssSolution
    - 初始化由 TcIntegration._try_init 内部完成 (SPP 粗定位)
    """

    def __init__(self, config: dict, writer, stat_writer=None):
        self.config = config
        self.writer = writer
        self.stat_writer = stat_writer
        self._tc_mode = config.get("gnss", {}).get("positioning_mode", "spp")
        # IMU 时标固定偏移 [s]: 部分数据集 IMR 时标相对 GNSS 存在系统滞后
        # (Data19 HG4930 实测 ≈ -0.75s: 真值起步/时移扫描/逐历元匹配三重验证),
        # 在喂入边界统一修正, 使 INS 状态内容与时间戳对齐。
        import dataclasses
        self._imu_dataclasses = dataclasses
        self._imu_time_offset = float(
            config.get("ins", {}).get("imu_time_offset_s", 0.0))
        self._measurement_trace_writer = TcMeasurementTraceWriter(config)
        self._init_propagation_trace_writer = TcInitPropagationTraceWriter(config)
        self._initialization_input_trace_writer = TcInitializationInputTraceWriter(config)
        self._integ = TcIntegration(
            config, mode=self._tc_mode,
            output_callback=self._write_integration_output,
            measurement_trace_sink=(self._measurement_trace_writer
                                     if self._measurement_trace_writer.enabled
                                     else None),
            init_propagation_trace_sink=(
                self._init_propagation_trace_writer
                if self._init_propagation_trace_writer.enabled else None),
            initialization_input_trace_sink=(
                self._initialization_input_trace_writer
                if self._initialization_input_trace_writer.enabled else None),
        )

        # 初始化前缓冲
        self._init_imu: List[ImuMeasurement] = []
        self._init_obs: list = []   # [(obsr, obsb, nav, t_gnss), ...]
        self._initialized = False
        self._last_gnss_update_time: float | None = None
        self._output_count = 0
        self._odometer_count = 0
        self._last_init_gnss_t: float = -1.0  # 避免重复触发 _try_init

    @property
    def initialized(self) -> bool:
        return self._initialized

    @property
    def last_gnss_update_time(self) -> float | None:
        """Time of the last successful TC initialization or GNSS update."""
        return self._last_gnss_update_time

    def open(self) -> None:
        self.writer.open()
        if self.stat_writer is not None:
            self.stat_writer.open()
        self._measurement_trace_writer.open()
        self._init_propagation_trace_writer.open()
        self._initialization_input_trace_writer.open()

    def close(self) -> None:
        try:
            self._integ.close()
        finally:
            try:
                if self.stat_writer is not None:
                    self.stat_writer.close()
            finally:
                try:
                    self.writer.close()
                finally:
                    self._measurement_trace_writer.close()
                    self._init_propagation_trace_writer.close()
                    self._initialization_input_trace_writer.close()

    def finalize(self) -> int:
        """流式结束，返回总输出数。"""
        if not self._initialized:
            logger.warning("TcStream: 未初始化，无 TC 输出")
            return 0
        if self._odometer_count:
            logger.info(f"TcStream 里程计观测: {self._odometer_count} 条")
        counts = {k: v for k, v in
                  getattr(self._integ.motion, "applied_counts", {}).items() if v}
        if counts:
            logger.info(f"TcStream 约束更新次数: {counts}")
        logger.info(f"TcStream 输出: {self._output_count} 历元")
        return self._output_count

    # ===== 增量喂入 =====

    def feed_imu(self, imu: ImuMeasurement) -> None:
        """喂入 IMU。初始化前缓冲，初始化后委托 TcIntegration。

        TC 的写出由 ``TcIntegration`` 在每个真实机械编排提交后通过
        ``output_callback`` 触发: 每个提交一行, GNSS 边界拆分时 head/tail
        各写一个真实端点, 不做 per-IMU 的无条件补写。
        """
        if self._imu_time_offset != 0.0:
            imu = self._imu_dataclasses.replace(
                imu, timestamp=imu.timestamp + self._imu_time_offset)
        if not self._initialized:
            self._init_imu.append(imu)
            # 修剪 _init_imu: 只保留最新 GNSS 历元前 10s 的数据
            # _try_init 只需 t_gnss ± 2s 窗口, 10s 足够覆盖
            # 防止 _init_imu 无限增长导致 O(n²) 性能问题
            if self._init_obs and len(self._init_imu) > 2000:
                cutoff = self._init_obs[-1][3] - 10.0
                self._init_imu = [m for m in self._init_imu
                                  if m.timestamp >= cutoff]
            # 当有 GNSS obs 且当前 IMU 时间戳 >= 最新 GNSS 时间戳时, 尝试初始化
            # 此时 IMU 数据已包夹 GNSS 时间戳 (before + after), 满足插值条件
            # 每个 GNSS 历元只尝试一次 (避免 100Hz IMU 重复触发昂贵的 relpos)
            if self._init_obs and imu.timestamp >= self._init_obs[-1][3]:
                if self._last_init_gnss_t != self._init_obs[-1][3]:
                    self._last_init_gnss_t = self._init_obs[-1][3]
                    self._try_init()
            return
        self._integ.add_imu(imu)
        latest = getattr(self._integ, "last_gnss_update_time", None)
        if latest is not None:
            self._last_gnss_update_time = float(latest)

    def feed_odometer(self, odometer: OdometerMeasurement) -> None:
        """喂入里程计观测。

        里程计不参与初始化，直接交给 ``TcIntegration.motion`` 的时间戳队列；
        初始化回放阶段喂入的历史 IMU 会顺带消费掉队列里已有的观测，
        因此不需要在 TcStream 里另做缓冲。
        """
        self._integ.add_odometer(odometer)
        self._odometer_count += 1

    def feed_gnss_raw(self, obsr, obsb, nav) -> None:
        """喂入原始 GNSS 观测。初始化前缓冲并输出纯GNSS解, 初始化后委托 TcIntegration。"""
        if not self._initialized:
            t_gnss = float(obsr.t.time + obsr.t.sec)
            self._init_obs.append((obsr, obsb, nav, t_gnss))
            # 未初始化时输出纯 GNSS 解 (Qins=0, 1Hz GNSS频率, 姿态=0)
            self._write_gnss_only(obsr, obsb, nav, t_gnss)
            # 不在此处调用 _try_init: feed_gnss_raw 在 after-GNSS IMU 之前被调用,
            # 此时 IMU 缓冲只有 before-GNSS 数据, 不满足包夹条件。
            # _try_init 由 feed_imu 在 after-GNSS IMU 到达时触发。
            return
        self._integ.add_gnss(obsr, obsb, nav)

    # ===== 初始化 =====

    def _try_init(self) -> None:
        """委托 TcIntegration._try_init 完成初始化。"""
        init_gnss_time = self._init_obs[-1][3] if self._init_obs else None
        # 只传递最新 GNSS 历元附近的 IMU 数据 (避免 O(n) 拷贝全部缓冲)
        # _try_init 内部用 t_gnss ± 2s 窗口过滤, 这里预剪枝到 ±5s 减少拷贝量
        if self._init_obs:
            t_gnss = self._init_obs[-1][3]
            imu_window = [imu for imu in self._init_imu
                          if t_gnss - 5.0 <= imu.timestamp <= t_gnss + 5.0]
        else:
            imu_window = list(self._init_imu)
        self._integ._init_imu = imu_window
        self._integ._init_obs = list(self._init_obs)
        self._integ._try_init()

        if self._integ.initialized:
            self._initialized = True
            latest = getattr(self._integ, "last_gnss_update_time", None)
            self._last_gnss_update_time = float(
                latest if latest is not None else init_gnss_time)
            logger.info(
                f"TcStream 初始化成功: mode={self._tc_mode}, "
                f"pos={self._integ.state.pos_e}")
            # 清空初始化缓冲 (TcIntegration._replay_buffer 已回放)
            self._init_imu.clear()
            self._init_obs.clear()

    # ===== 输出 =====

    def _write_integration_output(self, state, P, qins: int) -> None:
        """Write exactly one row per successful TC mechanization commit."""
        si = self._integ.si
        if state is None or P is None or si is None:
            return
        self._write_state_values(state, P, si, qins)

    def _write_state_values(self, state, P, si, qins: int) -> None:
        """Write one mechanization state row to the main writer and stat writer."""
        q = self._integ._last_q if hasattr(self._integ, '_last_q') else 5
        num_sv = self._integ._last_ns if hasattr(self._integ, '_last_ns') else 0
        self.writer.write(state, P, si, q, qins, num_sv)
        if self.stat_writer is not None:
            self.stat_writer.write(
                state, P, si, q, qins, num_sv,
                update_info=getattr(self._integ, "last_update_info", None),
            )
        _step_road_display(self, self._integ, state, P, si)
        self._output_count += 1

    def _write_gnss_only(self, obsr, obsb, nav, t_gnss: float) -> None:
        """未初始化时输出纯 GNSS 解 (Qins=0, 速度=0, 姿态=0)。

        ``positioning_mode`` 为 rtk/rtd 时使用 rover/base 相对解；SPP
        仅作为 relpos 的数值初值，不作为相对模式的输出回退。
        输出频率为 GNSS 频率 (1Hz)。
        """
        import numpy as np

        # 保存/恢复所有 relpos/SPP 可能修改的导航状态。
        saved_x = nav.x.copy()
        saved_P = nav.P.copy()
        saved_fix = nav.fix.copy() if hasattr(nav, "fix") else None
        saved_lock = nav.lock.copy() if hasattr(nav, "lock") else None
        try:
            from src.core.gnss.rtklib.ephemeris import satposs
            rs, var, dts, svh = satposs(obsr, nav)
            # 与配置同步的纯 GNSS 粗定位: 未初始化时同样使用配置声明的
            # 多系统 (gnss_t), 而不是固定 GPS-only。
            if np.any(nav.rb):
                nav.x[0:3] = nav.rb
            sol, x_spp = estpos_for_init(
                obsr, nav, rs[:, :3], dts, svh,
                resolve_gnss_systems(nav, self.config))
            if not sol.stat:
                return
        except Exception as e:
            logger.debug(f"GNSS-only SPP 异常: {e}")
            return
        finally:
            nav.x[:] = saved_x
            nav.P[:] = saved_P
            if saved_fix is not None:
                nav.fix[:] = saved_fix
            if saved_lock is not None:
                nav.lock[:] = saved_lock

        quality = 5       # SPP
        rr = x_spp[:3].copy()
        ns = int(sol.ns)
        pos_sd = np.array([10.0, 10.0, 10.0])

        if self._tc_mode in ("rtk", "rtd"):
            if obsb is None:
                return
            try:
                from src.core.gnss.rtklib.rtkpos import relpos
                from src.core.gnss.rtklib.rtkcmn import Sol, SOLQ_NONE

                nav.x[0:6] = sol.rr[0:6]
                nav.x[6:9] = 1e-6
                relative_sol = Sol()
                relative_sol.t = obsr.t
                relpos(nav, obsr, obsb, relative_sol)
                if relative_sol.stat == SOLQ_NONE:
                    return
                rr = relative_sol.rr[:3].copy()
                ns = relative_sol.ns if relative_sol.ns > 0 else ns
                if self._tc_mode == "rtd":
                    quality = 4
                    pos_sd = np.array([1.0, 1.0, 1.0])
                else:
                    quality = relative_sol.stat
                    pos_sd = {
                        1: np.array([0.1, 0.1, 0.1]),
                        2: np.array([0.3, 0.3, 0.3]),
                        4: np.array([1.0, 1.0, 1.0]),
                    }.get(quality, pos_sd)
            except Exception as e:
                logger.debug(f"GNSS-only relative positioning 异常: {e}")
                return
            finally:
                nav.x[:] = saved_x
                nav.P[:] = saved_P
                if saved_fix is not None:
                    nav.fix[:] = saved_fix
                if saved_lock is not None:
                    nav.lock[:] = saved_lock

        self.writer.write_gnss_only(t_gnss, rr, quality, ns, pos_sd)
        if self.stat_writer is not None:
            self.stat_writer.write_gnss_only(t_gnss, rr, quality, ns, pos_sd)
        self._output_count += 1
