"""增量和离线路网匹配。

结合候选投影、运动信息和路由距离进行 HMM 评分与 Viterbi 回溯。在线只使用已到达历元，离线可恢复完整路径。
"""

from typing import Iterable

from .road_config import RoadConfig
from .road_types import MatchResult, RoadMapSnapshot, RoadMatchInput


class RoadMatcher:
    def __init__(self, config: RoadConfig):
        self.config = config

    def step(self, obs: RoadMatchInput, snapshot: RoadMapSnapshot) -> MatchResult:
        raise NotImplementedError("待实现增量匹配与歧义判定")

    def match_trajectory(
        self, observations: Iterable[RoadMatchInput], snapshot: RoadMapSnapshot
    ) -> list[MatchResult]:
        raise NotImplementedError("待实现离线最优路径回溯")

    def reset(self) -> None:
        raise NotImplementedError("待实现匹配窗口重置")
