"""候选间有向路由。

结合边内偏移和转向限制计算候选间可行路径。优先查 UBODT，未命中时回退至有界 Dijkstra，返回沿路距离和边序列。
"""
from __future__ import annotations

from .road_types import RoadCandidate, RoadGraph, RouteResult
from .ubodt import Ubodt


class RoadRouter:
    def __init__(self, graph: RoadGraph, ubodt: Ubodt | None = None):
        self.graph = graph
        self.ubodt = ubodt

    def transition(
        self, a: RoadCandidate, b: RoadCandidate, max_distance_m: float
    ) -> RouteResult | None:
        raise NotImplementedError("待实现有向候选间的路径距离")
