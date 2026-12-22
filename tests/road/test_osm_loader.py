from pathlib import Path
import shutil
import sys
import tempfile
from types import SimpleNamespace

import pytest

from src.core.road.osm_loader import load_network
from src.core.road.road_config import RoadConfig
from src.core.road.road_types import BoundingBox, MapArtifact


OSM_FIXTURE = """<?xml version="1.0" encoding="UTF-8"?>
<osm version="0.6" generator="test">
  <node id="1" lat="0.0000" lon="0.0000" />
  <node id="2" lat="0.0000" lon="0.0010" />
  <node id="3" lat="0.0000" lon="0.0020" />
  <node id="4" lat="0.0010" lon="0.0010" />
  <node id="5" lat="-0.0010" lon="0.0010" />
  <node id="6" lat="0.0030" lon="0.0000" />
  <node id="7" lat="0.0040" lon="0.0000" />
  <node id="8" lat="0.0050" lon="0.0000" />
  <node id="9" lat="0.0060" lon="0.0000" />
  <way id="100">
    <nd ref="1"/><nd ref="2"/><nd ref="3"/>
    <tag k="highway" v="primary"/><tag k="oneway" v="yes"/><tag k="width" v="8 m"/>
    <tag k="name" v="Main"/>
  </way>
  <way id="101">
    <nd ref="4"/><nd ref="2"/><nd ref="5"/>
    <tag k="highway" v="secondary"/><tag k="lanes" v="2"/>
  </way>
  <way id="102">
    <nd ref="6"/><nd ref="7"/>
    <tag k="highway" v="residential"/><tag k="oneway" v="-1"/>
  </way>
  <way id="103">
    <nd ref="1"/><nd ref="2"/>
    <tag k="highway" v="primary"/><tag k="bridge" v="yes"/>
  </way>
  <way id="104">
    <nd ref="8"/><nd ref="999999"/><nd ref="9"/>
    <tag k="highway" v="residential"/>
  </way>
  <way id="105">
    <nd ref="1"/><nd ref="3"/>
    <tag k="highway" v="footway"/>
  </way>
  <relation id="900" type="restriction">
    <member type="way" ref="100" role="from"/>
    <member type="node" ref="2" role="via"/>
    <member type="way" ref="101" role="to"/>
    <tag k="type" v="restriction"/><tag k="restriction" v="no_right_turn"/>
  </relation>
</osm>
"""


def _config() -> RoadConfig:
    return RoadConfig.from_config({"road": {"enabled": True, "source": "local"}})


def _artifact(path: Path, **metadata: str) -> MapArtifact:
    return MapArtifact(path, "osm", BoundingBox(-1.0, -1.0, 1.0, 1.0), metadata)


@pytest.fixture
def road_fixture_dir():
    root = Path("road_data")
    root.mkdir(parents=True, exist_ok=True)
    path = Path(tempfile.mkdtemp(prefix=".pytest-osm-", dir=root))
    try:
        yield path
    finally:
        shutil.rmtree(path, ignore_errors=True)


def test_load_local_osm_builds_split_directed_multigraph_and_metadata(road_fixture_dir):
    path = road_fixture_dir / "roads.osm"
    path.write_text(OSM_FIXTURE, encoding="utf-8")

    graph = load_network(_artifact(path, source="fixture", snapshot_id="fixture-v1"), _config())

    main = [edge for edge in graph.edges.values() if edge.osm_way_ids == (100,)]
    cross = [edge for edge in graph.edges.values() if edge.osm_way_ids == (101,)]
    reverse_only = [edge for edge in graph.edges.values() if edge.osm_way_ids == (102,)]
    bridge = [edge for edge in graph.edges.values() if edge.osm_way_ids == (103,)]

    assert graph.snapshot_id == "fixture-v1"
    assert graph.metadata["source"] == "fixture"
    assert graph.metadata["format"] == "osm"
    assert len(main) == 2
    assert {(edge.source_id, edge.target_id) for edge in main} == {(1, 2), (2, 3)}
    assert all(edge.edge_id.startswith("way:100:segment:") for edge in main)
    assert all(edge.width_m == pytest.approx(8.0) for edge in main)
    assert len(cross) == 4
    assert {(edge.source_id, edge.target_id) for edge in cross} == {(4, 2), (2, 4), (2, 5), (5, 2)}
    assert all(edge.width_m == pytest.approx(7.0) for edge in cross)
    assert len(reverse_only) == 1
    assert (reverse_only[0].source_id, reverse_only[0].target_id) == (7, 6)
    assert reverse_only[0].geometry_lonlat[0] == (0.0, 0.004)
    assert len(bridge) == 2
    assert all(edge.tags["bridge"] == "yes" for edge in bridge)
    assert not any(edge.osm_way_ids == (105,) for edge in graph.edges.values())
    assert not any(edge.osm_way_ids == (104,) for edge in graph.edges.values())

    restriction = next(item for item in graph.restrictions if item.relation_id == 900)
    incoming = next(edge for edge in main if edge.target_id == 2)
    restricted = next(edge for edge in cross if edge.source_id == 2 and edge.target_id == 5)
    assert restriction.from_edge == incoming.edge_id
    assert restriction.to_edge == restricted.edge_id
    assert not graph.allows_turn(incoming.edge_id, restricted.edge_id)


def test_via_way_restriction_is_expanded_and_survives_cache(tmp_path):
    from src.core.road.road_cache import RoadCache
    path = tmp_path / "via.osm"
    path.write_text("""<osm version="0.6">
    <node id="1" lat="0" lon="0"/><node id="2" lat="0" lon=".001"/>
    <node id="3" lat="0" lon=".002"/><node id="4" lat="0" lon=".003"/>
    <node id="5" lat="0" lon=".004"/><node id="6" lat=".001" lon=".003"/>
    <way id="10"><nd ref="1"/><nd ref="2"/><tag k="highway" v="primary"/><tag k="oneway" v="yes"/></way>
    <way id="11"><nd ref="2"/><nd ref="3"/><nd ref="4"/><tag k="highway" v="primary"/><tag k="oneway" v="yes"/></way>
    <way id="12"><nd ref="4"/><nd ref="5"/><tag k="highway" v="primary"/><tag k="oneway" v="yes"/></way>
    <way id="13"><nd ref="4"/><nd ref="6"/><tag k="highway" v="primary"/><tag k="oneway" v="yes"/></way>
    <relation id="90"><member type="way" ref="10" role="from"/><member type="way" ref="11" role="via"/>
    <member type="way" ref="12" role="to"/><tag k="type" v="restriction"/>
    <tag k="restriction" v="no_straight_on"/></relation></osm>""", encoding="utf-8")
    graph = load_network(_artifact(path), _config())
    restriction, = graph.restrictions
    assert restriction.via_edges
    history = (restriction.from_edge, *restriction.via_edges)
    assert not graph.allows_history_turn(history, restriction.to_edge)
    cache = RoadCache(tmp_path / "cache")
    cache.save_graph(graph)
    loaded = cache.load_graph(graph.snapshot_id)
    assert loaded.restrictions == graph.restrictions
    assert not loaded.allows_history_turn(history, restriction.to_edge)


def test_snapshot_id_is_stable_without_explicit_metadata(road_fixture_dir):
    first_path = road_fixture_dir / "a.osm"
    second_path = road_fixture_dir / "b.osm"
    first_path.write_text(OSM_FIXTURE, encoding="utf-8")
    second_path.write_text(OSM_FIXTURE, encoding="utf-8")

    first = load_network(_artifact(first_path), _config())
    second = load_network(_artifact(second_path), _config())

    assert first.snapshot_id == second.snapshot_id
    assert first.snapshot_id
    assert first.metadata["raw_sha256"]


def test_optional_formats_have_explicit_dependency_or_format_errors(road_fixture_dir):
    path = road_fixture_dir / "roads.pbf"
    path.write_bytes(b"not a pbf")
    with pytest.raises(RuntimeError, match="PBF.*pyosmium|osmium"):
        load_network(MapArtifact(path, "pbf", BoundingBox(-1, -1, 1, 1), {}), _config())

    with pytest.raises(ValueError, match="unsupported map format"):
        load_network(MapArtifact(path, "unknown", BoundingBox(-1, -1, 1, 1), {}), _config())


def test_pbf_import_normalizes_short_relation_member_types(road_fixture_dir, monkeypatch):
    class Location:
        def __init__(self, lon, lat):
            self.lon = lon
            self.lat = lat

        def valid(self):
            return True

    class FakeHandler:
        def apply_file(self, _path, locations):
            assert locations is True
            self.node(SimpleNamespace(id=1, location=Location(0.0, 0.0), tags={}))
            self.node(SimpleNamespace(id=2, location=Location(0.001, 0.0), tags={}))
            self.node(SimpleNamespace(id=3, location=Location(0.002, 0.0), tags={}))
            self.way(SimpleNamespace(
                id=100,
                nodes=[SimpleNamespace(ref=1), SimpleNamespace(ref=2)],
                tags={"highway": "primary", "oneway": "yes"},
            ))
            self.way(SimpleNamespace(
                id=200,
                nodes=[SimpleNamespace(ref=2), SimpleNamespace(ref=3)],
                tags={"highway": "secondary", "oneway": "yes"},
            ))
            self.relation(SimpleNamespace(
                id=900,
                members=[
                    SimpleNamespace(type="w", ref=100, role="from"),
                    SimpleNamespace(type="n", ref=2, role="via"),
                    SimpleNamespace(type="w", ref=200, role="to"),
                ],
                tags={"type": "restriction", "restriction": "no_straight_on"},
            ))

    monkeypatch.setitem(sys.modules, "osmium", SimpleNamespace(SimpleHandler=FakeHandler))
    path = road_fixture_dir / "roads.pbf"
    path.write_bytes(b"fake pbf")

    graph = load_network(
        MapArtifact(path, "pbf", BoundingBox(-1, -1, 1, 1), {}), _config()
    )

    assert len(graph.restrictions) == 1
    restriction = graph.restrictions[0]
    assert restriction.via_node == 2
    assert restriction.restriction == "no_straight_on"

