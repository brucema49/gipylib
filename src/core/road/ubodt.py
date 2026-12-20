"""有界起讫点路径表。

为同一快照预计算距离上限内的可行路径。以进入边和离开边区分转向状态，查表缺失交由路由器判断可达性。
"""

from __future__ import annotations

import heapq
import math

from .road_types import RoadGraph, RouteResult


def _edge_length(edge) -> float:
    try:
        length = float(edge.length_m)
    except (TypeError, ValueError):
        return 0.0
    return length if math.isfinite(length) and length >= 0.0 else 0.0


def _outgoing(graph: RoadGraph, node_id: int):
    try:
        return graph.outgoing(node_id)
    except (AttributeError, NotImplementedError):
        return tuple(edge for edge in graph.edges.values() if edge.source_id == node_id)


class Ubodt:
    def __init__(
        self, graph: RoadGraph, bound_m: float,
        records: dict[tuple[str, str], RouteResult],
    ) -> None:
        self.graph = graph
        self.bound_m = float(bound_m)
        self._records = records

    @classmethod
    def build(cls, graph: RoadGraph, bound_m: float) -> Ubodt:
        try:
            bound = float(bound_m)
        except (TypeError, ValueError):
            raise ValueError("UBODT bound must be finite and nonnegative") from None
        if not math.isfinite(bound) or bound < 0.0:
            raise ValueError("UBODT bound must be finite and nonnegative")

        records: dict[tuple[str, str], RouteResult] = {}
        # One bounded search per directed edge.  No search can visit a route
        # whose middle-edge distance exceeds bound_m, so construction is finite
        # even for a large city snapshot.
        for source_id, source_edge in graph.edges.items():
            start_node = source_edge.target_id
            queue: list[tuple[float, int, str, tuple[str, ...]]] = [
                (0.0, start_node, source_id, ())
            ]
            best: dict[tuple[int, str], float] = {(start_node, source_id): 0.0}
            while queue:
                distance, node_id, incoming_id, path = heapq.heappop(queue)
                if distance > best.get((node_id, incoming_id), math.inf) + 1e-9:
                    continue
                if distance > bound + 1e-9:
                    continue
                for outgoing in _outgoing(graph, node_id):
                    if not graph.allows_turn(incoming_id, outgoing.edge_id):
                        continue
                    if outgoing.edge_id != source_id:
                        key = (source_id, outgoing.edge_id)
                        previous = records.get(key)
                        if previous is None or distance < previous.length_m - 1e-9:
                            records[key] = RouteResult(float(distance), path)
                    next_distance = distance + _edge_length(outgoing)
                    if next_distance > bound + 1e-9:
                        continue
                    state = (outgoing.target_id, outgoing.edge_id)
                    if next_distance >= best.get(state, math.inf) - 1e-9:
                        continue
                    best[state] = next_distance
                    heapq.heappush(
                        queue,
                        (next_distance, outgoing.target_id, outgoing.edge_id,
                         path + (outgoing.edge_id,)),
                    )
        return cls(graph, bound, records)

    def lookup(self, from_edge: str, to_edge: str) -> RouteResult | None:
        return self._records.get((from_edge, to_edge))
