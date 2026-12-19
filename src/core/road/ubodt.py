"""有界起讫点路径表。

为同一快照预计算距离上限内的可行路径。以进入边和离开边区分转向状态，查表缺失交由路由器判断可达性。
"""

from __future__ import annotations

from .road_types import RoadGraph, RouteResult


class Ubodt:
    @classmethod
    def build(cls, graph: RoadGraph, bound_m: float) -> Ubodt:
        raise NotImplementedError("待实现 UBODT 预计算")

    def lookup(self, from_edge: str, to_edge: str) -> RouteResult | None:
        raise NotImplementedError("待实现 UBODT 查询和路径恢复")
