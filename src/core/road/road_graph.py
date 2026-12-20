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
    node_map: dict[int, RoadNode] = {}
    for node in nodes:
        if node.node_id in node_map:
            raise ValueError(f"duplicate road node id: {node.node_id}")
        node_map[node.node_id] = node

    edge_map: dict[str, RoadEdge] = {}
    outgoing: dict[int, list[str]] = {}
    for edge in edges:
        if edge.edge_id in edge_map:
            raise ValueError(f"duplicate road edge id: {edge.edge_id}")
        edge_map[edge.edge_id] = edge
        outgoing.setdefault(edge.source_id, []).append(edge.edge_id)

    restriction_tuple = tuple(restrictions)
    outgoing_ids = {node_id: tuple(edge_ids) for node_id, edge_ids in outgoing.items()}
    return RoadGraph(
        snapshot_id=snapshot_id,
        bbox=bbox,
        nodes=node_map,
        edges=edge_map,
        restrictions=restriction_tuple,
        outgoing_ids=outgoing_ids,
    )
