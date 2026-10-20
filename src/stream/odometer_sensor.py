"""里程计（轮速/虚拟里程计）传感器线程。

里程计只提供车体 v 系前向速度，采样率与 IMU **解耦**：
  - 传感器层只负责"逐行解码 + 入队"，不做插值、不做重采样；
  - 与 IMU 的时间对齐由 ``MotionConstraintManager.push_odometer`` 的
    时间戳队列完成（每个 IMU 历元消费"不晚于该历元的最新一条"），
    因此 100 Hz（与 IMU 同频）、10 Hz、1 Hz 的输入走同一条代码路径。
"""
from queue import Queue

from src.core.thread_control import ThreadControl
from src.stream.base import StreamerBase
from src.stream.formators import OdometerFormator


class OdometerSensor(StreamerBase):
    """里程计文本读取（gpst / sow / unix 三种时间列布局）。

    Args:
        file_path: 里程计速度文件路径
        output_queue: 输出队列
        control: 线程控制
        week: ``odometer_format='sow'`` 时使用的 GPS 周号
        odometer_format: ``gpst`` / ``sow`` / ``unix``
        time_offset_s: 统一时间偏移 [s]
    """

    def __init__(self, file_path: str, output_queue: Queue,
                 control: ThreadControl,
                 week: int = 0,
                 odometer_format: str = "gpst",
                 time_offset_s: float = 0.0):
        formator = OdometerFormator(
            week=week,
            time_format=odometer_format,
            time_offset_s=time_offset_s,
        )
        super().__init__(
            file_path=file_path,
            formator=formator,
            output_queue=output_queue,
            control=control,
            tag="odometer",
        )
