"""道路候选搜索。

在局部米制坐标中建立 STRtree，以位置协方差确定搜索半径，按精确投影和方向筛选 Top-K 有向候选。
"""

from .road_config import RoadConfig
from .road_geometry import RoadFrame
from .road_types import RoadCandidate, RoadGraph, RoadMatchInput


class CandidateSearch:
    def __init__(self, graph: RoadGraph, frame: RoadFrame, config: RoadConfig):
        self.graph = graph
        self.frame = frame
        self.config = config

    def query(self, obs: RoadMatchInput) -> list[RoadCandidate]:
        raise NotImplementedError("待实现候选道路检索与排序")
