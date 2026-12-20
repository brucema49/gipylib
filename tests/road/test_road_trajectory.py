import math

from src.core.road.road_trajectory import reconstruct_path, write_matched_track
from src.core.road.road_types import (
    BoundingBox,
    MatchResult,
    Projection,
    RoadCandidate,
    RoadEdge,
    RoadGraph,
    RoadNode,
)


def _graph():
    edges = {
        "a": RoadEdge("a", (1,), 1, 2, ((0.0, 0.0), (0.001, 0.0)), 111.319, 8.0, {}),
        "b": RoadEdge("b", (2,), 2, 3, ((0.001, 0.0), (0.001, 0.001)), 110.574, 8.0, {}),
    }
    nodes = {1: RoadNode(1, 0.0, 0.0, {}), 2: RoadNode(2, 0.001, 0.0, {}), 3: RoadNode(3, 0.001, 0.001, {})}
    return RoadGraph("track", BoundingBox(-1, -1, 1, 1), nodes, edges, (), {1: ("a",), 2: ("b",)})


def _match(t, edge, offset, q, status="matched", path=()):
    projection = Projection(0, q, offset / 100.0, offset, 0.0, 0.0,
                            (1.0, 0.0), (0.0, 1.0))
    candidate = RoadCandidate(edge, projection, q, math.pi / 2, 8.0, None, None)
    return MatchResult(t, "track", status, candidate, 1, 0.0, math.inf, math.inf, 1, path, "")


def test_reconstruct_path_preserves_order_and_inserts_cross_edge_geometry():
    points = reconstruct_path([
        _match(0.0, "a", 20.0, (0.0002, 0.0)),
        _match(1.0, "b", 30.0, (0.001, 0.0003), path=("a", "b")),
    ], _graph())

    assert points[0].timestamp == 0.0
    assert points[0].edge_id == "a"
    assert points[-1].timestamp == 1.0
    assert points[-1].edge_id == "b"
    assert any(point.edge_id == "a" and point.lonlat == (0.001, 0.0) for point in points)
    assert any(point.edge_id == "b" for point in points)


def test_reconstruct_path_keeps_unmatched_gap_instead_of_connecting_segments():
    points = reconstruct_path([
        _match(0.0, "a", 20.0, (0.0002, 0.0)),
        MatchResult(1.0, "track", "outside", None, 0, None, None, None, 0, (), "no_candidate"),
        _match(2.0, "b", 30.0, (0.001, 0.0003)),
    ], _graph())

    assert [point.status for point in points].count("outside") == 1
    outside_index = next(i for i, point in enumerate(points) if point.status == "outside")
    assert points[outside_index].lonlat is None
    assert points[outside_index - 1].edge_id == "a"
    assert points[outside_index + 1].edge_id == "b"


def test_write_matched_track_writes_a_stable_csv(tmp_path):
    path = tmp_path / "matched.csv"
    points = reconstruct_path([
        _match(1.5, "a", 2.0, (0.00002, 0.0)),
        MatchResult(2.0, "track", "outside", None, 0, None, None, None, 0, (), "no_candidate"),
    ], _graph())
    write_matched_track(path, points)

    rows = path.read_text(encoding="utf-8").splitlines()
    assert rows[0] == "timestamp,status,edge_id,lon,lat,offset_m"
    assert rows[1].startswith("1.5,matched,a,")
    assert rows[2] == "2.0,outside,,,,"
