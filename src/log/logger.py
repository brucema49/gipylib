"""日志记录器线程（统一流式事件循环）。

从 imu_queue、gnss_queue 消费数据，做 GNSS 触发匹配，
委托 AlignedWriter 输出 CSV。可选地同时输出纯 GNSS .pos 文件。
可选地增量运行松组合 EKF (LcStream) 流式输出 RTKLC.pos。

事件循环（每个 GNSS 历元）：
  1. 搬运 IMU → aligner 缓冲 + LC 缓冲
  2. 取 GNSS 历元 → 立即写 RTK.pos
  3. 等待 IMU 覆盖 harvest 窗口
  4. 从 LC 缓冲按时间交错喂入 LcStream（只喂 harvest 窗口内的 IMU）
     GNSS 前的 IMU → GNSS → GNSS 后的 IMU（窗口内），超出的留给下一历元
     GNSS 后的 IMU (t >= gnss.t) 触发 LcIntegration 的 GVINS 风格插值+融合
  5. harvest 对齐块 → 写 aligned.csv

GVINS 风格 IMU 消费 (lc_integration.add_imu)：
  IMU 按时间顺序喂入 LcStream。当某条 IMU.t >= gnss.t 时，
  LcIntegration 自动线性插值到 gnss.t 并触发 GNSS 量测更新。
  关键不变量：GNSS 必须在 t >= gnss.t 的 IMU 之前入队（由 _lc_imu_buffer 分前后段保证）。
"""
import logging
from collections import deque
from queue import Queue, Empty
from threading import Thread

from src.core.thread_control import ThreadControl
from src.core.data_types import GnssEpochEvent, SensorData, ImuMeasurement
from src.core.time_utils import unix_to_gpst
from src.log.aligned_writer import AlignedWriter
from src.log.aligner import Aligner

logger = logging.getLogger(__name__)

# Unix timestamps around the campus01 epoch are represented with a spacing of
# roughly 2.4e-7 s.  Treating an IMU sample that is within a few ulps of a
# GNSS epoch as "before" the epoch would make the published GNSS-time row
# contain the pre-update state.  This tolerance only orders equal-time
# events; it does not resample or alter either sensor timestamp.
_GNSS_IMU_TIME_TOLERANCE_S = 1.0e-6

# 里程计本地缓冲上限 [条]。里程计文件是静态数据源，读取速度远快于解算速度，
# 若每轮把队列全部抽干，观测会一次性涌进约束队列（并可能在实际使用前被
# 丢弃）。这里只前瞻有限条数，其余靠有界队列反压传感器线程。
_ODOMETER_LOOKAHEAD = 500


class _GnssMaskRun:
    """Track one logger's mask-window transitions and epoch count."""

    def __init__(self, name: str, policy):
        self.name = name
        self.policy = policy
        self.active = False
        self.active_window = None
        self.awaiting_recovery = False
        self.recovery_window_end = None
        self.masked_epochs = 0

    @staticmethod
    def _format_time(timestamp: float) -> str:
        week, sow = unix_to_gpst(timestamp)
        return f"{week}:{sow:.3f}"

    def observe(self, item) -> None:
        if self.policy is None or not isinstance(item, GnssEpochEvent):
            return
        if item.masked:
            self.masked_epochs += 1
            if not self.active:
                self.active = True
                self.active_window = self.policy.window_for(item.timestamp)
                self.awaiting_recovery = True
                self.recovery_window_end = (
                    self.active_window[1] if self.active_window is not None
                    else item.timestamp)
                window = self.active_window or (item.timestamp, item.timestamp)
                logger.info(
                    "%s GNSS mask start: %s..%s",
                    self.name, self._format_time(window[0]),
                    self._format_time(window[1]))
        elif self.active:
            end = (self.active_window[1]
                   if self.active_window is not None else item.timestamp)
            logger.info("%s GNSS mask end: %s", self.name,
                        self._format_time(end))
            self.active = False
            self.active_window = None

    def check_runtime(self, timestamp: float, last_update_time) -> None:
        if self.policy is not None and self.awaiting_recovery:
            self.policy.check_runtime(timestamp, last_update_time)

    def observe_success(self, last_update_time) -> None:
        if (self.awaiting_recovery and last_update_time is not None
                and self.recovery_window_end is not None
                and float(last_update_time) >= self.recovery_window_end):
            self.awaiting_recovery = False
            self.recovery_window_end = None

    def finish(self) -> None:
        if self.policy is None:
            return
        if self.active:
            end = (self.active_window[1]
                   if self.active_window is not None else 0.0)
            logger.info("%s GNSS mask end at EOF: %s", self.name,
                        self._format_time(end))
            self.active = False
        logger.info("%s GNSS mask summary: masked_epochs=%d",
                    self.name, self.masked_epochs)


class Logger(Thread):
    """松组合日志记录器线程（统一流式事件循环）。

    Args:
        imu_queue: IMU 数据队列
        gnss_queue: GNSS 数据队列
        writer: AlignedWriter，输出对齐块状 CSV
        aligner: Aligner，IMU 积攒 + GNSS 收割匹配器
        control: ThreadControl 线程控制
        gnss_writer: 可选的 SolutionWriter，同时输出纯 GNSS .pos
        lc_stream: 可选的 LcStream，增量运行松组合 EKF 流式输出 RTKLC.pos
        odometer_queue: 可选的里程计队列（不改变 IMU/GNSS 事件循环节奏）
    """

    def __init__(self, imu_queue: Queue, gnss_queue: Queue,
                 writer: AlignedWriter, aligner: Aligner,
                 control: ThreadControl, gnss_writer=None,
                 lc_stream=None, gnss_mask_policy=None,
                 odometer_queue: Queue | None = None):
        Thread.__init__(self, name="Logger", daemon=True)
        self.imu_queue = imu_queue
        self.gnss_queue = gnss_queue
        self.writer = writer
        self.aligner = aligner
        self.control = control
        self.gnss_writer = gnss_writer
        self.lc_stream = lc_stream
        self.odometer_queue = odometer_queue
        self.odometer_eof = False
        # 里程计本地前瞻缓冲（按时间戳升序），只喂到当前 IMU 已经覆盖的时刻
        self._odometer_buffer: deque = deque()
        self.gnss_mask_policy = (
            gnss_mask_policy
            if getattr(gnss_mask_policy, "enabled", False) else None)
        self._mask_run = _GnssMaskRun("LC", self.gnss_mask_policy)
        self.imu_eof = False
        # LC 专用 IMU 缓冲：暂存 IMU，按 GNSS 节奏喂入 LcStream
        # 离线模式下 IMU 传感器可能远超 GNSS 解算速度，必须节流到 harvest 窗口
        # 同时保证 GNSS 在 t>=gnss.t 的 IMU 之前入队（GVINS 插值触发前提）
        self._lc_imu_buffer: deque = deque()

    def run(self):
        self.writer.open()
        if self.gnss_writer is not None:
            self.gnss_writer.open()
        if self.lc_stream is not None:
            self.lc_stream.open()
        prefetched_gnss = None
        have_prefetched_gnss = False
        try:
            while self.control.is_running():
                # 1. 搬运可用 IMU 到 aligner + LC 缓冲
                new_imus = self._drain_imu_queue()
                if self.lc_stream is not None:
                    for imu in new_imus:
                        self._lc_imu_buffer.append(imu)

                # 2. 取一个 GNSS 历元（阻塞，超时 0.1s）
                if have_prefetched_gnss:
                    gnss = prefetched_gnss
                    prefetched_gnss = None
                    have_prefetched_gnss = False
                else:
                    try:
                        gnss = self.gnss_queue.get(timeout=0.1)
                    except Empty:
                        # 无 GNSS，IMU 已入缓冲，等 GNSS 到来后再按时间顺序喂入
                        continue

                # 3. EOF sentinel
                if gnss is None:
                    # 先排空里程计: 剩余 IMU 在最后阶段被喂入时还应能看到它们
                    self._drain_odometer_queue()
                    if self.gnss_mask_policy is not None:
                        if self.lc_stream is not None:
                            while self._lc_imu_buffer:
                                self._feed_lc_imu(self._lc_imu_buffer.popleft())
                        self._drain_imu_until_eof()
                    else:
                        remaining = self._drain_imu_queue()
                        if self.lc_stream is not None:
                            for imu in remaining:
                                self._lc_imu_buffer.append(imu)
                    if self.gnss_mask_policy is None and self.lc_stream is not None:
                        # 喂入所有剩余 IMU
                        while self._lc_imu_buffer:
                            self._feed_lc_imu(self._lc_imu_buffer.popleft())
                    self._mask_run.finish()
                    break

                # 4. Unwrap a legacy payload or a masking scheduler event.
                epoch_time = self._epoch_timestamp(gnss)
                mask_event = gnss if isinstance(gnss, GnssEpochEvent) else None
                self._mask_run.observe(mask_event)
                if mask_event is not None:
                    self._check_lc_runtime(mask_event.timestamp)
                if isinstance(gnss, GnssEpochEvent):
                    payload = gnss.payload
                    gnss = payload.gnss_solution if payload is not None else None
                elif isinstance(gnss, SensorData):
                    gnss = gnss.gnss_solution

                # 5. 立即写纯 GNSS .pos
                if self.gnss_writer is not None and gnss is not None:
                    self.gnss_writer.write(gnss)

                if self.gnss_mask_policy is not None:
                    try:
                        prefetched_gnss = self.gnss_queue.get_nowait()
                        have_prefetched_gnss = True
                    except Empty:
                        prefetched_gnss = None
                        have_prefetched_gnss = False

                # 6. 等待 IMU 覆盖 harvest 窗口
                feed_cutoff = epoch_time + self.aligner.harvest_window
                if self.gnss_mask_policy is not None:
                    # Keep an endpoint IMU for the next GNSS event, even when
                    # that event has not reached the bounded queue yet.
                    feed_cutoff -= _GNSS_IMU_TIME_TOLERANCE_S
                    if have_prefetched_gnss and prefetched_gnss is not None:
                        feed_cutoff = min(
                            feed_cutoff,
                            self._epoch_timestamp(prefetched_gnss)
                            - _GNSS_IMU_TIME_TOLERANCE_S,
                        )
                wait_imus = self._wait_for_imu(feed_cutoff)
                if self.lc_stream is not None:
                    for imu in wait_imus:
                        self._lc_imu_buffer.append(imu)

                # 7. 从 LC 缓冲按时间交错喂入 LcStream
                #    只喂 gnss.timestamp + harvest_window 以内的 IMU
                #    超出的留在缓冲给下一个 GNSS 历元
                #    同时间戳 GNSS 先于 IMU（与批处理排序一致）
                #    GNSS 后的 IMU (t >= gnss.t) 触发 GVINS 插值+融合
                if self.lc_stream is not None:
                    # 里程计只投放到"本轮 IMU 已覆盖的时刻", 保持与解算同步
                    self._drain_odometer_queue(feed_cutoff)
                    before = []
                    after = []
                    while self._lc_imu_buffer:
                        imu = self._lc_imu_buffer[0]
                        if imu.timestamp > feed_cutoff:
                            break
                        if imu.timestamp < epoch_time - (
                                _GNSS_IMU_TIME_TOLERANCE_S
                                if self.gnss_mask_policy is not None else 0.0):
                            before.append(self._lc_imu_buffer.popleft())
                        else:
                            after.append(self._lc_imu_buffer.popleft())
                    for imu in before:
                        self._feed_lc_imu(imu)
                    if gnss is not None:
                        self.lc_stream.feed_gnss(gnss)
                    for imu in after:
                        self._feed_lc_imu(imu)

                # 8. harvest 对齐块 → 写 CSV
                if gnss is not None:
                    aligned = self.aligner.harvest(gnss)
                    if aligned is not None:
                        self.writer.write(aligned)
                elif self.gnss_mask_policy is not None:
                    # Do not retain the outage's IMU samples until the next
                    # real solution; they cannot belong to a later aligned block.
                    while (self.aligner.imu_buffer and
                           self.aligner.imu_buffer[0].timestamp < epoch_time):
                        self.aligner.imu_buffer.popleft()
        finally:
            self.writer.close()
            if self.gnss_writer is not None:
                self.gnss_writer.close()
            if self.lc_stream is not None:
                self.lc_stream.finalize()
                self.lc_stream.close()

    def _wait_for_imu(self, gnss_timestamp: float):
        """阻塞直到 IMU 缓冲包含 >= gnss_timestamp 的数据，或 IMU EOF。

        返回等待期间新到达的 IMU 列表（同时推入 aligner 缓冲）。
        """
        new_imus = []
        while self.control.is_running() and not self.imu_eof:
            buf = self.aligner.imu_buffer
            if buf and buf[-1].timestamp >= gnss_timestamp:
                return new_imus
            try:
                imu = self.imu_queue.get(timeout=0.1)
            except Empty:
                continue
            if imu is None:
                self.imu_eof = True
                return new_imus
            if isinstance(imu, SensorData):
                imu = imu.imu
            self.aligner.push_imu(imu)
            new_imus.append(imu)
        return new_imus

    @staticmethod
    def _epoch_timestamp(item) -> float:
        if isinstance(item, GnssEpochEvent):
            return item.timestamp
        if isinstance(item, SensorData):
            item = item.gnss_solution
        return float(item.timestamp)

    def _remember_imu(self, item) -> ImuMeasurement | None:
        if item is None:
            self.imu_eof = True
            return None
        if isinstance(item, SensorData):
            item = item.imu
        return item

    def _drain_imu_until_eof(self) -> None:
        """For enabled masks, wait for the IMU producer's tail without blocking on failure."""
        while self.control.is_running() and not self.imu_eof:
            try:
                item = self.imu_queue.get(timeout=0.1)
            except Empty:
                continue
            imu = self._remember_imu(item)
            if imu is not None and self.lc_stream is not None:
                self._feed_lc_imu(imu)

    def _check_lc_runtime(self, timestamp: float) -> None:
        if self.gnss_mask_policy is None or self.lc_stream is None:
            return
        self._mask_run.check_runtime(
            timestamp,
            getattr(self.lc_stream, "last_gnss_update_time", None),
        )

    def _feed_lc_imu(self, imu: ImuMeasurement) -> None:
        self._check_lc_runtime(imu.timestamp)
        self.lc_stream.feed_imu(imu)
        self._mask_run.observe_success(
            getattr(self.lc_stream, "last_gnss_update_time", None))

    def _drain_odometer_queue(self, cutoff: float | None = None) -> None:
        """把里程计观测喂给 LcStream，仅限时间戳不晚于 ``cutoff`` 的部分。

        静态文件源的速度远快于解算速度：如果每轮把队列抽干，整份里程计会在
        解算刚开始时一次性涌进约束队列（LC 尚未初始化时还会被当成"过期"）。
        因此只前瞻 ``_ODOMETER_LOOKAHEAD`` 条到本地缓冲，并按 ``cutoff``
        （当前已经喂到解算里的 IMU 覆盖时刻）逐条投放；剩余数据留在有界队列
        里对传感器线程形成反压。``cutoff=None`` 表示全部投放（仅 EOF 使用）。
        """
        if self.odometer_queue is None or self.lc_stream is None:
            return
        while True:
            while len(self._odometer_buffer) < _ODOMETER_LOOKAHEAD:
                try:
                    item = self.odometer_queue.get_nowait()
                except Empty:
                    break
                if item is None:
                    self.odometer_eof = True
                    continue
                if isinstance(item, SensorData):
                    item = item.odometer
                if item is not None:
                    self._odometer_buffer.append(item)
            fed = False
            while self._odometer_buffer and (
                    cutoff is None
                    or self._odometer_buffer[0].timestamp <= cutoff):
                self.lc_stream.feed_odometer(self._odometer_buffer.popleft())
                fed = True
            # 有截止时刻时每轮只推进一步; cutoff=None (EOF) 时清空为止
            if cutoff is not None or not fed:
                break

    def _drain_imu_queue(self):
        """非阻塞搬运 imu_queue 到 aligner 缓冲。

        返回新搬运的 IMU 列表。遇到 None sentinel 标记 IMU EOF。
        """
        new_imus = []
        while True:
            try:
                imu = self.imu_queue.get_nowait()
            except Empty:
                break
            if imu is None:
                self.imu_eof = True
                continue
            if isinstance(imu, SensorData):
                imu = imu.imu
            self.aligner.push_imu(imu)
            new_imus.append(imu)
        return new_imus


class TcLogger(Thread):
    """紧组合日志记录器线程（GVINS 风格 IMU/GNSS 时序交错喂入 TcStream）。

    与 Logger (LC) 的区别：
      - gnss_queue 承载原始 GNSS 观测 (SensorData.gnss_raw=(obsr,obsb,nav))
        而非预解算 GnssSolution
      - 不需要 Aligner/AlignedWriter (TcStream per-IMU 直接写 .rslt)
      - 不需要 gnss_writer (TC 不输出纯 GNSS .pos)
      - 使用 tc_stream (TcStream) 替代 lc_stream (LcStream)

    事件循环（每个 GNSS 历元）：
      1. 搬运 IMU → tc_imu_buffer
      2. 取一个 GNSS 原始观测（阻塞，超时 0.1s）
      3. EOF sentinel：喂入所有剩余 IMU
      4. 等待 IMU 覆盖 harvest 窗口（默认 1.0s）
      5. 从 tc_imu_buffer 按时间交错喂入 TcStream
         GNSS 前的 IMU → GNSS 原始观测 → GNSS 后的 IMU（窗口内）
         超出的留给下一历元
         GNSS 后的 IMU (t >= gnss.t) 触发 TcIntegration 的 GVINS 风格插值+融合

    GVINS 风格 IMU 消费 (tc_integration.add_imu)：
      IMU 按时间顺序喂入。当某条 IMU.t >= gnss.t 时，
      TcIntegration 自动线性插值到 gnss.t 并触发 GNSS 量测更新。
      关键不变量：GNSS 必须在 t >= gnss.t 的 IMU 之前入队（由 _tc_imu_buffer 分前后段保证）。
    """

    def __init__(self, imu_queue: Queue, gnss_queue: Queue,
                 tc_stream, control: ThreadControl,
                 harvest_window: float = 1.0, gnss_mask_policy=None,
                 odometer_queue: Queue | None = None):
        Thread.__init__(self, name="TcLogger", daemon=True)
        self.imu_queue = imu_queue
        self.gnss_queue = gnss_queue
        self.tc_stream = tc_stream
        self.control = control
        self.odometer_queue = odometer_queue
        self.odometer_eof = False
        # 里程计本地前瞻缓冲（按时间戳升序）
        self._odometer_buffer: deque = deque()
        self.harvest_window = float(harvest_window)
        self.gnss_mask_policy = (
            gnss_mask_policy
            if getattr(gnss_mask_policy, "enabled", False) else None)
        self._masking_enabled = self.gnss_mask_policy is not None
        self._mask_run = _GnssMaskRun("TC", self.gnss_mask_policy)
        self.imu_eof = False
        # TC 专用 IMU 缓冲：暂存 IMU，按 GNSS 节奏喂入 TcStream
        # 离线模式下 IMU 传感器可能远超 GNSS 解算速度，必须节流到 harvest 窗口
        # 同时保证 GNSS 在 t>=gnss.t 的 IMU 之前入队（GVINS 插值触发前提）
        self._tc_imu_buffer: deque = deque()

    def _partition_imu_window(self, t_gnss: float, feed_cutoff: float | None = None):
        """Split buffered IMU samples around one GNSS epoch.

        Samples within the timestamp representation tolerance are placed in
        the ``after`` side so the GNSS event is queued before the endpoint
        IMU.  The remaining samples stay in the buffer for the next epoch.
        """
        if feed_cutoff is None:
            feed_cutoff = t_gnss + self.harvest_window
        before = []
        after = []
        while self._tc_imu_buffer:
            imu = self._tc_imu_buffer[0]
            if imu.timestamp > feed_cutoff:
                break
            if imu.timestamp < t_gnss - _GNSS_IMU_TIME_TOLERANCE_S:
                before.append(self._tc_imu_buffer.popleft())
            else:
                after.append(self._tc_imu_buffer.popleft())
        return before, after

    def run(self):
        self.tc_stream.open()
        prefetched_gnss = None
        have_prefetched_gnss = False
        try:
            while self.control.is_running():
                # 1. 搬运可用 IMU 到 TC 缓冲
                new_imus = self._drain_imu_queue()
                for imu in new_imus:
                    self._tc_imu_buffer.append(imu)

                # 2. 取一个 GNSS 原始观测历元（阻塞，超时 0.1s）
                if have_prefetched_gnss:
                    gnss = prefetched_gnss
                    prefetched_gnss = None
                    have_prefetched_gnss = False
                else:
                    try:
                        gnss = self.gnss_queue.get(timeout=0.1)
                    except Empty:
                        # 无 GNSS，IMU 已入缓冲，等 GNSS 到来后再按时间顺序喂入
                        continue

                # 3. EOF sentinel
                if gnss is None:
                    self._drain_odometer_queue()
                    if self._masking_enabled:
                        while self._tc_imu_buffer:
                            self._feed_tc_imu(self._tc_imu_buffer.popleft())
                        self._drain_imu_until_eof()
                    else:
                        remaining = self._drain_imu_queue()
                        for imu in remaining:
                            self._tc_imu_buffer.append(imu)
                    # Legacy mode retains the previous EOF drain behavior.
                    if not self._masking_enabled:
                        while self._tc_imu_buffer:
                            self._feed_tc_imu(self._tc_imu_buffer.popleft())
                    self._mask_run.finish()
                    break

                # 4. Unwrap a legacy raw payload or a time-only mask event.
                if isinstance(gnss, GnssEpochEvent):
                    self._masking_enabled = True
                    t_gnss = gnss.timestamp
                    self._mask_run.observe(gnss)
                    self._check_tc_runtime(t_gnss)
                    if gnss.payload is None:
                        obsr = obsb = nav = None
                    else:
                        obsr, obsb, nav = gnss.payload.gnss_raw
                else:
                    if isinstance(gnss, SensorData):
                        obsr, obsb, nav = gnss.gnss_raw
                    else:
                        obsr, obsb, nav = gnss
                    t_gnss = float(obsr.t.time + obsr.t.sec)

                # Keep one GNSS epoch in hand when the producer has already
                # queued it.  A full one-second harvest window otherwise lets
                # the current iteration consume the next epoch's endpoint
                # IMU before that GNSS update is visible to the stream.
                try:
                    prefetched_gnss = self.gnss_queue.get_nowait()
                    have_prefetched_gnss = True
                except Empty:
                    prefetched_gnss = None
                    have_prefetched_gnss = False
                if isinstance(prefetched_gnss, GnssEpochEvent):
                    self._masking_enabled = True

                feed_cutoff = t_gnss + self.harvest_window
                if self._masking_enabled:
                    feed_cutoff -= _GNSS_IMU_TIME_TOLERANCE_S
                if have_prefetched_gnss and prefetched_gnss is not None:
                    next_t = self._epoch_timestamp(prefetched_gnss)
                    if next_t > t_gnss:
                        feed_cutoff = min(
                            feed_cutoff,
                            next_t - _GNSS_IMU_TIME_TOLERANCE_S,
                        )

                # 5. 等待 IMU 覆盖 harvest 窗口
                wait_imus = self._wait_for_imu(feed_cutoff)
                for imu in wait_imus:
                    self._tc_imu_buffer.append(imu)

                # 6. 从 TC 缓冲按时间交错喂入 TcStream
                #    只喂 t_gnss + harvest_window 以内的 IMU
                #    超出的留在缓冲给下一个 GNSS 历元
                #    同时间戳 GNSS 先于 IMU（与批处理排序一致）
                #    GNSS 后的 IMU (t >= gnss.t) 触发 GVINS 插值+融合
                # 里程计只投放到本轮 IMU 已覆盖的时刻, 保持与解算同步
                self._drain_odometer_queue(feed_cutoff)
                before, after = self._partition_imu_window(
                    t_gnss, feed_cutoff=feed_cutoff)
                for imu in before:
                    self._feed_tc_imu(imu)
                if obsr is not None:
                    self.tc_stream.feed_gnss_raw(obsr, obsb, nav)
                for imu in after:
                    self._feed_tc_imu(imu)
        finally:
            self.tc_stream.finalize()
            self.tc_stream.close()

    def _wait_for_imu(self, gnss_timestamp: float):
        """阻塞直到 IMU 缓冲包含 >= gnss_timestamp 的数据，或 IMU EOF。

        返回等待期间新到达的 IMU 列表。
        """
        new_imus = []
        while self.control.is_running() and not self.imu_eof:
            if self._tc_imu_buffer and \
                    self._tc_imu_buffer[-1].timestamp >= gnss_timestamp:
                return new_imus
            if new_imus and new_imus[-1].timestamp >= gnss_timestamp:
                return new_imus
            try:
                imu = self.imu_queue.get(timeout=0.1)
            except Empty:
                continue
            if imu is None:
                self.imu_eof = True
                return new_imus
            if isinstance(imu, SensorData):
                imu = imu.imu
            new_imus.append(imu)
        return new_imus

    @staticmethod
    def _epoch_timestamp(item) -> float:
        if isinstance(item, GnssEpochEvent):
            return item.timestamp
        if isinstance(item, SensorData):
            obsr = item.gnss_raw[0]
        else:
            obsr = item[0]
        return float(obsr.t.time + obsr.t.sec)

    def _drain_imu_until_eof(self) -> None:
        """Drain the final IMU tail on normal end and stop promptly on failure."""
        while self.control.is_running() and not self.imu_eof:
            try:
                item = self.imu_queue.get(timeout=0.1)
            except Empty:
                continue
            if item is None:
                self.imu_eof = True
                break
            if isinstance(item, SensorData):
                item = item.imu
            self._feed_tc_imu(item)

    def _check_tc_runtime(self, timestamp: float) -> None:
        if self.gnss_mask_policy is None:
            return
        self._mask_run.check_runtime(
            timestamp,
            getattr(self.tc_stream, "last_gnss_update_time", None),
        )

    def _feed_tc_imu(self, imu: ImuMeasurement) -> None:
        if (self.gnss_mask_policy is not None
                and self._mask_run.awaiting_recovery):
            self._check_tc_runtime(imu.timestamp)
        self.tc_stream.feed_imu(imu)
        self._mask_run.observe_success(
            getattr(self.tc_stream, "last_gnss_update_time", None))

    def _drain_odometer_queue(self, cutoff: float | None = None) -> None:
        """把里程计观测喂给 TcStream，语义与 LC 版完全一致。"""
        if self.odometer_queue is None:
            return
        while True:
            while len(self._odometer_buffer) < _ODOMETER_LOOKAHEAD:
                try:
                    item = self.odometer_queue.get_nowait()
                except Empty:
                    break
                if item is None:
                    self.odometer_eof = True
                    continue
                if isinstance(item, SensorData):
                    item = item.odometer
                if item is not None:
                    self._odometer_buffer.append(item)
            fed = False
            while self._odometer_buffer and (
                    cutoff is None
                    or self._odometer_buffer[0].timestamp <= cutoff):
                self.tc_stream.feed_odometer(self._odometer_buffer.popleft())
                fed = True
            if cutoff is not None or not fed:
                break

    def _drain_imu_queue(self):
        """非阻塞搬运 imu_queue 到 TC 缓冲。

        返回新搬运的 IMU 列表。遇到 None sentinel 标记 IMU EOF。
        """
        new_imus = []
        while True:
            try:
                imu = self.imu_queue.get_nowait()
            except Empty:
                break
            if imu is None:
                self.imu_eof = True
                continue
            if isinstance(imu, SensorData):
                imu = imu.imu
            new_imus.append(imu)
        return new_imus
