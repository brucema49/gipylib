"""匹配轨迹重建与导出。

沿有向边序列按投影里程截取首尾折线，保留无匹配断点，输出匹配点和路径供离线对比。导航状态由滤波器独立维护。
"""

from pathlib import Path
from typing import Iterable

from .road_types import MatchedTrackPoint, MatchResult, RoadGraph


def reconstruct_path(
    matches: Iterable[MatchResult], graph: RoadGraph
) -> list[MatchedTrackPoint]:
    raise NotImplementedError("待实现匹配路径重建")


def write_matched_track(path: Path, points: Iterable[MatchedTrackPoint]) -> None:
    raise NotImplementedError("待实现匹配轨迹导出")
