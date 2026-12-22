"""候选间有向路由。

结合边内偏移和转向限制计算候选间可行路径。优先查 UBODT，未命中时回退至有界 Dijkstra，返回沿路距离和边序列。
"""
from __future__ import annotations

import heapq
import math

from .road_types import RoadCandidate, RoadGraph, RouteResult
from .ubodt import Ubodt


_REVERSE_TOLERANCE_M = 2.0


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
        return tuple(
            edge for edge in graph.edges.values() if edge.source_id == node_id
        )


def _join_path(*parts: tuple[str, ...]) -> tuple[str, ...]:
    result: list[str] = []
    for part in parts:
        for edge_id in part:
            if not result or result[-1] != edge_id:
                result.append(edge_id)
    return tuple(result)


class RoadRouter:
    def __init__(
        self,
        graph: RoadGraph,
        ubodt: Ubodt | None = None,
        *,
        reverse_tolerance_m: float = _REVERSE_TOLERANCE_M,
    ):
        self.graph = graph
        self.ubodt = ubodt
        try:
            reverse_tolerance = float(reverse_tolerance_m)
        except (TypeError, ValueError):
            raise ValueError("reverse_tolerance_m must be finite and nonnegative") from None
        if not math.isfinite(reverse_tolerance) or reverse_tolerance < 0.0:
            raise ValueError("reverse_tolerance_m must be finite and nonnegative")
        self.reverse_tolerance_m = reverse_tolerance

    def transition(
        self, a: RoadCandidate, b: RoadCandidate, max_distance_m: float,
        *, reverse_tolerance_m: float | None = None,
        history: tuple[str, ...] = (),
    ) -> RouteResult | None:
        if not math.isfinite(float(max_distance_m)) and not math.isinf(float(max_distance_m)):
            return None
        if float(max_distance_m) < 0.0:
            return None
        if reverse_tolerance_m is None:
            reverse_tolerance = self.reverse_tolerance_m
        else:
            try:
                reverse_tolerance = float(reverse_tolerance_m)
            except (TypeError, ValueError):
                return None
            if not math.isfinite(reverse_tolerance) or reverse_tolerance < 0.0:
                return None
        edge_a = self.graph.edges.get(a.edge_id)
        edge_b = self.graph.edges.get(b.edge_id)
        if edge_a is None or edge_b is None:
            return None
        length_a = _edge_length(edge_a)
        length_b = _edge_length(edge_b)
        offset_a = min(length_a, max(0.0, float(a.projection.offset_m)))
        offset_b = min(length_b, max(0.0, float(b.projection.offset_m)))
        remaining_a = max(0.0, length_a - offset_a)

        if a.edge_id == b.edge_id:
            delta = offset_b - offset_a
            if delta >= -reverse_tolerance:
                distance = max(0.0, delta)
                if distance <= max_distance_m + 1e-9:
                    return RouteResult(distance, (a.edge_id,))
            # A large reverse displacement on the same directed edge is not a
            # legal transition by itself.  A loop/U-turn must be represented by
            # explicit directed edges in the graph and is handled below only
            # when the target edge differs.
            return None

        history_size = self.graph.restriction_history_size
        history = _join_path(history, (a.edge_id,))[-history_size:]
        direct_middle = None
        if edge_a.target_id == edge_b.source_id and self.graph.allows_history_turn(
            history, b.edge_id
        ):
            direct_middle = RouteResult(0.0, ())

        if self.ubodt is not None and direct_middle is None and history_size == 1:
            cached = self.ubodt.lookup(a.edge_id, b.edge_id)
            if cached is not None:
                direct_middle = cached

        if direct_middle is None:
            middle_bound = float(max_distance_m) - remaining_a - offset_b
            if middle_bound < -1e-9:
                return None
            direct_middle = self._bounded_middle_route(
                a.edge_id, b.edge_id, max(0.0, middle_bound), history=history
            )
            if direct_middle is None:
                return None

        total = remaining_a + direct_middle.length_m + offset_b
        if total > max_distance_m + 1e-9:
            return None
        return RouteResult(
            float(total),
            _join_path((a.edge_id,), direct_middle.path_edge_ids, (b.edge_id,)),
        )

    def _bounded_middle_route(
        self, from_edge_id: str, to_edge_id: str, bound_m: float,
        *, history: tuple[str, ...] = (),
    ) -> RouteResult | None:
        from_edge = self.graph.edges.get(from_edge_id)
        to_edge = self.graph.edges.get(to_edge_id)
        if from_edge is None or to_edge is None or bound_m < 0.0:
            return None
        start_node = from_edge.target_id
        destination_node = to_edge.source_id
        history_size = self.graph.restriction_history_size
        history = _join_path(history, (from_edge_id,))[-history_size:]
        if start_node == destination_node and self.graph.allows_history_turn(
            history, to_edge_id
        ):
            return RouteResult(0.0, ())

        # State includes the incoming edge: the same node can have different
        # legal exits under a from/via/to restriction.
        queue = [
            (0.0, start_node, history, ())
        ]
        best = {(start_node, history): 0.0}
        while queue:
            distance, node_id, context, path = heapq.heappop(queue)
            if distance > best.get((node_id, context), math.inf) + 1e-9:
                continue
            if distance > bound_m + 1e-9:
                continue
            for outgoing in _outgoing(self.graph, node_id):
                if not self.graph.allows_history_turn(context, outgoing.edge_id):
                    continue
                if outgoing.edge_id == to_edge_id:
                    return RouteResult(float(distance), path)
                next_distance = distance + _edge_length(outgoing)
                if next_distance > bound_m + 1e-9:
                    continue
                next_context = _join_path(context, (outgoing.edge_id,))[-history_size:]
                state = (outgoing.target_id, next_context)
                if next_distance >= best.get(state, math.inf) - 1e-9:
                    continue
                best[state] = next_distance
                heapq.heappush(
                    queue,
                    (next_distance, outgoing.target_id, next_context,
                     path + (outgoing.edge_id,)),
                )
        return None
