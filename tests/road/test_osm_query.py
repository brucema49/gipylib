"""阶段 1：OSM 查询、离线本地地图和持久化快照。"""

from __future__ import annotations

import math
from time import perf_counter
import threading
from urllib.parse import parse_qs

import pytest

from src.core.ins.earth_param import llh2ecef
from src.core.road.road_cache import RoadCache
from src.core.road.road_config import RoadConfig
from src.core.road.road_map_service import RoadMapService
from src.core.road.road_types import (
    BoundingBox,
    MapArtifact,
    RoadEdge,
    RoadGraph,
    RoadNode,
)


class _Response:
    def __init__(self, body: bytes, status: int = 200):
        self._body = body
        self.status = status

    def read(self) -> bytes:
        return self._body

    def __enter__(self):
        return self

    def __exit__(self, exc_type, exc, tb):
        return False


def _small_graph(snapshot_id: str = "small-v1") -> RoadGraph:
    return RoadGraph(
        snapshot_id=snapshot_id,
        bbox=BoundingBox(120.0, 30.0, 120.01, 30.01),
        nodes={
            1: RoadNode(1, 120.0, 30.0, {}),
            2: RoadNode(2, 120.01, 30.01, {}),
        },
        edges={
            "w1:0:f": RoadEdge(
                "w1:0:f", (1,), 1, 2,
                ((120.0, 30.0), (120.01, 30.01)), 1000.0, 7.0, {"highway": "residential"},
            ),
        },
        restrictions=(),
        outgoing_ids={1: ("w1:0:f",)},
        metadata={"source": "fixture", "quality_flags": "complete"},
    )


def test_overpass_fetch_uses_osm_bbox_order_and_persists_xml(monkeypatch, tmp_path):
    captured = []

    def urlopen(request, timeout):
        captured.append((request, timeout))
        return _Response(b'<osm version="0.6"><node id="1" lat="30" lon="120"/></osm>')

    monkeypatch.setattr("urllib.request.urlopen", urlopen)
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="online",
        cache_dir=str(tmp_path),
        query_timeout_s=7,
        query_max_retries=0,
    )

    from src.core.road.osm_query import OsmQuery

    artifact = OsmQuery(config).fetch(BoundingBox(120.0, 30.0, 120.01, 30.01))

    assert artifact.format == "osm"
    assert artifact.path.is_file()
    assert artifact.path.read_bytes().startswith(b"<osm")
    assert artifact.metadata["source"] == "overpass"
    request, timeout = captured[0]
    form = parse_qs(request.data.decode(), keep_blank_values=True)
    assert set(form) == {"data"}
    assert "(30.0,120.0,30.01,120.01)" in form["data"][0]
    assert timeout == 7


@pytest.mark.parametrize("body", [
    b"<html><body>upstream failure</body></html>",
    b"<remark>runtime error: timed out</remark>",
])
def test_overpass_rejects_xhtml_and_remark_error_pages(monkeypatch, tmp_path, body):
    def urlopen(request, timeout):
        return _Response(body)

    monkeypatch.setattr("urllib.request.urlopen", urlopen)
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="online",
        cache_dir=str(tmp_path),
        query_max_retries=0,
    )

    from src.core.road.osm_query import OsmQuery

    with pytest.raises(ValueError, match="XHTML|remark"):
        OsmQuery(config).fetch(BoundingBox(120.0, 30.0, 120.01, 30.01))


def test_overpass_retries_transient_http_status_with_backoff(monkeypatch, tmp_path):
    responses = [_Response(b"busy", 429), _Response(b"<osm version='0.6'/>")]
    sleeps = []

    def urlopen(request, timeout):
        response = responses.pop(0)
        if response.status == 429:
            from urllib.error import HTTPError

            raise HTTPError(request.full_url, 429, "too many requests", {}, None)
        return response

    monkeypatch.setattr("urllib.request.urlopen", urlopen)
    monkeypatch.setattr("time.sleep", sleeps.append)
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="online",
        cache_dir=str(tmp_path),
        query_max_retries=1,
    )

    from src.core.road.osm_query import OsmQuery

    artifact = OsmQuery(config).fetch(BoundingBox(120.0, 30.0, 120.01, 30.01))

    assert artifact.path.read_bytes() == b"<osm version='0.6'/>"
    assert len(sleeps) == 1
    assert sleeps[0] > 0


def test_cache_round_trip_preserves_small_graph(tmp_path):
    graph = _small_graph()
    cache = RoadCache(tmp_path)

    cache.save_graph(graph)
    artifact = cache.find(BoundingBox(120.002, 30.002, 120.008, 30.008))
    loaded = cache.load_graph(graph.snapshot_id)

    assert artifact is not None
    assert artifact.metadata["snapshot_id"] == graph.snapshot_id
    assert loaded == graph


def test_offline_local_xml_opens_synchronously_without_network(monkeypatch, tmp_path):
    local_path = tmp_path / "tiny.osm"
    local_path.write_text("<osm version='0.6'/>", encoding="utf-8")
    graph = _small_graph("local-v1")
    calls = []

    def load_network(artifact, config):
        calls.append((artifact, config))
        return graph

    monkeypatch.setattr("src.core.road.road_map_service.load_network", load_network)

    def no_network(*args, **kwargs):
        raise AssertionError("offline local map must not access the network")

    monkeypatch.setattr("urllib.request.urlopen", no_network)
    bbox = BoundingBox(120.0, 30.0, 120.01, 30.01)
    config = RoadConfig(
        enabled=True,
        source="local",
        map_mode="offline",
        local_path=str(local_path),
        bbox=bbox,
        cache_dir=str(tmp_path / "cache"),
    )

    service = RoadMapService(config)
    service.open()
    snapshot = service.snapshot()

    assert len(calls) == 1
    artifact, received_config = calls[0]
    assert artifact.path == local_path
    assert artifact.format == "osm"
    assert artifact.bbox == bbox
    assert received_config is config
    assert snapshot is not None
    assert snapshot.graph is graph
    assert snapshot.search.graph is graph
    assert snapshot.router.graph is graph


@pytest.mark.parametrize(("suffix", "format_name"), [
    ("roads.osm.pbf", "pbf"),
    ("roads.graphml", "graphml"),
    ("roads.gmns", "gmns"),
])
def test_local_optional_formats_load_synchronously(monkeypatch, tmp_path, suffix, format_name):
    local_path = tmp_path / suffix
    local_path.write_bytes(b"local map")
    graph = _small_graph(f"local-{format_name}")
    calls = []

    def load_network(artifact, config):
        calls.append((artifact, config))
        return graph

    monkeypatch.setattr("src.core.road.road_map_service.load_network", load_network)
    bbox = BoundingBox(120.0, 30.0, 120.01, 30.01)
    config = RoadConfig(
        enabled=True,
        source="local",
        map_mode="offline",
        local_path=str(local_path),
        bbox=bbox,
        cache_dir=str(tmp_path / "cache"),
    )

    service = RoadMapService(config)
    service.open()

    assert len(calls) == 1
    assert calls[0][0].format == format_name
    assert service.snapshot().graph is graph


def test_default_cache_dir_is_project_root_road_data():
    assert RoadConfig().cache_dir == "road_data"


def test_online_ensure_coverage_is_nonblocking_and_deduplicated(monkeypatch, tmp_path):
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="online",
        bbox=BoundingBox(120.0, 30.0, 120.01, 30.01),
        cache_dir=str(tmp_path),
        prefetch_radius_m=1000,
    )
    service = RoadMapService(config)
    started = threading.Event()
    release = threading.Event()
    calls = []

    def fetch(bbox):
        calls.append(bbox)
        started.set()
        release.wait(2.0)
        raise RuntimeError("prefetch unavailable")

    monkeypatch.setattr(service._query, "fetch", fetch)
    position_e = llh2ecef(30.005 * 3.141592653589793 / 180.0, 120.005 * 3.141592653589793 / 180.0, 0.0)

    started_at = perf_counter()
    service.ensure_coverage(position_e)
    service.ensure_coverage(position_e)
    elapsed = perf_counter() - started_at

    assert elapsed < 0.5
    assert started.wait(1.0)
    assert len(calls) == 1
    release.set()
    service.close()
    assert service.snapshot() is None


def test_snapshot_builds_ubodt_for_small_graph_with_router_options(monkeypatch, tmp_path):
    import src.core.road.road_map_service as road_map_service

    calls = {}

    class FakeUbodt:
        @classmethod
        def build(cls, graph, bound_m):
            calls["ubodt"] = (graph, bound_m)
            return "table"

    class FakeRouter:
        def __init__(self, graph, table, *, reverse_tolerance_m):
            calls["router"] = (graph, table, reverse_tolerance_m)
            self.graph = graph

    monkeypatch.setattr(road_map_service, "Ubodt", FakeUbodt)
    monkeypatch.setattr(road_map_service, "RoadRouter", FakeRouter)
    graph = _small_graph("router-v1")
    config = RoadConfig(
        enabled=True,
        source="local",
        map_mode="offline",
        bbox=graph.bbox,
        local_path=str(tmp_path / "roads.osm"),
        cache_dir=str(tmp_path / "cache"),
        routing_bound_m=321.0,
        reverse_tolerance_m=1.25,
        ubodt_enable=True,
    )
    config.local_path and (tmp_path / "roads.osm").write_text("<osm version='0.6'/>", encoding="utf-8")
    monkeypatch.setattr(road_map_service, "load_network", lambda artifact, config: graph)

    RoadMapService(config).open()

    assert calls["ubodt"] == (graph, 321.0)
    assert calls["router"] == (graph, "table", 1.25)


def _wait_until(predicate, timeout=1.0):
    deadline = perf_counter() + timeout
    while perf_counter() < deadline:
        if predicate():
            return True
        threading.Event().wait(0.01)
    return predicate()


def test_auto_without_bbox_prefetches_from_vehicle_position(monkeypatch, tmp_path):
    graph = _small_graph("auto-v1")
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="auto",
        bbox=None,
        cache_dir=str(tmp_path),
        prefetch_radius_m=1000,
    )
    service = RoadMapService(config)
    calls = []
    started = threading.Event()

    def fetch(bbox):
        calls.append(bbox)
        started.set()
        return MapArtifact(
            path=tmp_path / "auto.osm",
            format="osm",
            bbox=bbox,
            metadata={"snapshot_id": graph.snapshot_id},
        )

    monkeypatch.setattr(service._query, "fetch", fetch)
    monkeypatch.setattr(
        "src.core.road.road_map_service.load_network",
        lambda artifact, received_config: graph,
    )
    position_e = llh2ecef(
        math.radians(30.005), math.radians(120.005), 0.0
    )

    try:
        service.ensure_coverage(position_e)

        assert started.wait(1.0)
        assert _wait_until(lambda: service.snapshot() is not None)
        assert len(calls) == 1
    finally:
        service.close()


def test_online_reuses_active_map_while_vehicle_is_inside_boundary(
    monkeypatch, tmp_path
):
    graph = _small_graph("active-v1")
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="online",
        cache_dir=str(tmp_path),
        prefetch_radius_m=1000,
        prefetch_margin_m=100,
    )
    service = RoadMapService(config)
    calls = []

    def fetch(bbox):
        calls.append(bbox)
        return MapArtifact(
            path=tmp_path / "active.osm",
            format="osm",
            bbox=bbox,
            metadata={"snapshot_id": graph.snapshot_id},
        )

    monkeypatch.setattr(service._query, "fetch", fetch)
    monkeypatch.setattr(
        "src.core.road.road_map_service.load_network",
        lambda artifact, received_config: graph,
    )
    first_position = llh2ecef(
        math.radians(30.005), math.radians(120.005), 0.0
    )
    moved_position = llh2ecef(
        math.radians(30.00505), math.radians(120.00505), 0.0
    )

    try:
        service.ensure_coverage(first_position)
        assert _wait_until(lambda: service.snapshot() is not None)

        service.ensure_coverage(moved_position)
        threading.Event().wait(0.2)

        assert len(calls) == 1
    finally:
        service.close()


def test_prefetch_uses_cache_covering_vehicle_point_before_query(monkeypatch, tmp_path):
    graph = _small_graph("cached-v1")
    artifact = MapArtifact(
        path=tmp_path / "cached.osm",
        format="osm",
        bbox=graph.bbox,
        metadata={"snapshot_id": graph.snapshot_id},
    )
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="auto",
        bbox=None,
        cache_dir=str(tmp_path),
        prefetch_radius_m=1000,
    )
    service = RoadMapService(config)
    cache_queries = []
    query_calls = []

    def find_cached(bbox):
        cache_queries.append(bbox)
        if bbox.east - bbox.west < 1e-9 and bbox.north - bbox.south < 1e-9:
            return artifact
        return None

    def fetch(bbox):
        query_calls.append(bbox)
        raise AssertionError("a cache covering the current point must be reused")

    monkeypatch.setattr(service._cache, "find", find_cached)
    monkeypatch.setattr(service._query, "fetch", fetch)
    monkeypatch.setattr(
        "src.core.road.road_map_service.load_network",
        lambda received_artifact, received_config: graph,
    )
    position_e = llh2ecef(
        math.radians(30.005), math.radians(120.005), 0.0
    )

    try:
        service.ensure_coverage(position_e)

        assert _wait_until(lambda: service.snapshot() is not None)
        assert len(cache_queries) == 1
        assert not query_calls
    finally:
        service.close()


def test_online_does_not_queue_second_prefetch_while_first_is_in_flight(
    monkeypatch, tmp_path
):
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="online",
        cache_dir=str(tmp_path),
        prefetch_radius_m=1000,
        prefetch_margin_m=0,
    )
    service = RoadMapService(config)
    calls = []
    started = threading.Event()
    release = threading.Event()

    def fetch(bbox):
        calls.append(bbox)
        started.set()
        release.wait(2.0)
        raise RuntimeError("prefetch unavailable")

    monkeypatch.setattr(service._query, "fetch", fetch)
    first_position = llh2ecef(
        math.radians(30.0), math.radians(120.0), 0.0
    )
    second_position = llh2ecef(
        math.radians(30.05), math.radians(120.05), 0.0
    )

    try:
        service.ensure_coverage(first_position)
        assert started.wait(1.0)
        service.ensure_coverage(second_position)

        release.set()
        threading.Event().wait(0.2)

        assert len(calls) == 1
    finally:
        service.close()


def test_offline_ensure_coverage_never_queries(monkeypatch, tmp_path):
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="offline",
        bbox=None,
        cache_dir=str(tmp_path),
    )
    service = RoadMapService(config)
    calls = []

    def fetch(bbox):
        calls.append(bbox)
        raise AssertionError("offline map mode must not query OSM")

    monkeypatch.setattr(service._query, "fetch", fetch)
    position_e = llh2ecef(
        math.radians(30.005), math.radians(120.005), 0.0
    )

    try:
        service.open()
        service.ensure_coverage(position_e)
        threading.Event().wait(0.1)

        assert not calls
        assert service.snapshot() is None
    finally:
        service.close()


def test_prefetch_failure_keeps_the_active_snapshot(monkeypatch, tmp_path):
    graph = _small_graph("stable-v1")
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="online",
        cache_dir=str(tmp_path),
        prefetch_radius_m=1000,
    )
    service = RoadMapService(config)
    service._publish(graph)
    original_snapshot = service.snapshot()
    failed = threading.Event()

    def fetch(bbox):
        failed.set()
        raise RuntimeError("temporary OSM outage")

    monkeypatch.setattr(service._query, "fetch", fetch)
    outside_position = llh2ecef(
        math.radians(31.0), math.radians(121.0), 0.0
    )

    try:
        service.ensure_coverage(outside_position)

        assert failed.wait(1.0)
        assert _wait_until(lambda: service.snapshot() is original_snapshot)
        assert service.snapshot() is original_snapshot
    finally:
        service.close()


def test_close_prevents_a_late_prefetch_from_publishing(monkeypatch, tmp_path):
    graph = _small_graph("late-v1")
    config = RoadConfig(
        enabled=True,
        source="overpass",
        map_mode="auto",
        bbox=None,
        cache_dir=str(tmp_path),
        prefetch_radius_m=1000,
    )
    service = RoadMapService(config)
    started = threading.Event()
    release = threading.Event()
    finished = threading.Event()

    def fetch(bbox):
        started.set()
        release.wait(2.0)
        finished.set()
        return MapArtifact(
            path=tmp_path / "late.osm",
            format="osm",
            bbox=bbox,
            metadata={"snapshot_id": graph.snapshot_id},
        )

    monkeypatch.setattr(service._query, "fetch", fetch)
    monkeypatch.setattr(
        "src.core.road.road_map_service.load_network",
        lambda artifact, received_config: graph,
    )
    position_e = llh2ecef(
        math.radians(30.005), math.radians(120.005), 0.0
    )

    service.ensure_coverage(position_e)
    assert started.wait(1.0)
    service.close()
    release.set()

    assert finished.wait(1.0)
    threading.Event().wait(0.1)
    assert service.snapshot() is None
