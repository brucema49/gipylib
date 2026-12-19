"""有向路网构建。

依据共享节点切分道路，保留双向边、平行边与折线形状，建立邻接和转向限制索引。桥隧交叉处按实际拓扑连接。
"""

from typing import Iterable

from .road_types import BoundingBox, RoadEdge, RoadGraph, RoadNode, TurnRestriction


def build_graph(
    snapshot_id: str,
    bbox: BoundingBox,
    nodes: Iterable[RoadNode],
    edges: Iterable[RoadEdge],
    restrictions: Iterable[TurnRestriction],
) -> RoadGraph:
    raise NotImplementedError("待实现有向多重图构建")
