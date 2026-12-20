from src.core.road.road_graph import build_graph
from src.core.road.road_types import BoundingBox, RoadEdge, RoadNode, TurnRestriction


def _node(node_id: int) -> RoadNode:
    return RoadNode(node_id, float(node_id), 0.0, {})


def _edge(edge_id: str, source: int, target: int) -> RoadEdge:
    return RoadEdge(
        edge_id,
        (100,),
        source,
        target,
        ((float(source), 0.0), (float(target), 0.0)),
        1.0,
        None,
        {"highway": "residential"},
    )


def test_build_graph_keeps_parallel_edges_and_indexes_outgoing_geometry():
    first = _edge("way:100:segment:0:fwd", 1, 2)
    parallel = RoadEdge(
        "way:101:segment:0:fwd",
        (101,),
        1,
        2,
        ((1.0, 0.0), (2.0, 0.001)),
        1.1,
        6.0,
        {"highway": "primary", "bridge": "yes"},
    )
    graph = build_graph(
        "snapshot-a",
        BoundingBox(0.0, -1.0, 3.0, 1.0),
        [_node(1), _node(2)],
        [first, parallel],
        [],
    )

    assert [edge.edge_id for edge in graph.outgoing(1)] == [first.edge_id, parallel.edge_id]
    assert set(graph.edges) == {first.edge_id, parallel.edge_id}
    assert graph.edge_projection_index[first.edge_id] == first.geometry_lonlat
    assert graph.nodes[1].node_id == 1


def test_allows_turn_checks_connectivity_no_and_only_restrictions():
    incoming = _edge("way:100:segment:0:fwd", 1, 2)
    straight = _edge("way:200:segment:0:fwd", 2, 3)
    side = _edge("way:201:segment:0:fwd", 2, 4)
    disconnected = _edge("way:202:segment:0:fwd", 9, 10)
    restrictions = [
        TurnRestriction(10, incoming.edge_id, 2, side.edge_id, "no_right_turn"),
        TurnRestriction(11, incoming.edge_id, 2, straight.edge_id, "only_straight_on"),
    ]
    graph = build_graph(
        "snapshot-a",
        BoundingBox(0.0, -1.0, 10.0, 1.0),
        [_node(i) for i in (1, 2, 3, 4, 9, 10)],
        [incoming, straight, side, disconnected],
        restrictions,
    )

    assert graph.allows_turn(incoming.edge_id, straight.edge_id)
    assert not graph.allows_turn(incoming.edge_id, side.edge_id)
    assert not graph.allows_turn(incoming.edge_id, disconnected.edge_id)
    assert not graph.allows_turn("missing", straight.edge_id)

