"""本地路网导入与规范化。

OSM XML 使用标准库解析；GraphML、PBF 和 GMNS 的依赖只在对应格式被选中
时延迟导入。所有输入最终归一化为项目自己的有向多重图，不在 IMU 线程中
发起网络请求或调用外部地图服务。
"""

from __future__ import annotations

from collections import defaultdict
from dataclasses import dataclass, replace
import csv
import hashlib
import math
from pathlib import Path
import re
from typing import Any, Iterable, Mapping, Sequence
import xml.etree.ElementTree as ET

from .road_config import RoadConfig
from .road_graph import build_graph
from .road_types import (
    MapArtifact,
    RoadEdge,
    RoadGraph,
    RoadNode,
    TurnRestriction,
)


_PARSER_VERSION = "osm-loader-v1"
_MOTOR_HIGHWAYS = {
    "motorway",
    "motorway_link",
    "trunk",
    "trunk_link",
    "primary",
    "primary_link",
    "secondary",
    "secondary_link",
    "tertiary",
    "tertiary_link",
    "unclassified",
    "residential",
    "living_street",
    "service",
    "track",
    "road",
}
_DENY_ACCESS = {
    "no",
    "private",
    "restricted",
    "foot",
    "pedestrian",
    "bicycle",
    "bus",
    "psv",
}
_ALLOW_ACCESS = {
    "yes",
    "designated",
    "permissive",
    "destination",
    "customers",
    "delivery",
    "emergency",
    "official",
}
_NUMBER = re.compile(r"[-+]?(?:\d+(?:\.\d*)?|\.\d+)(?:[eE][-+]?\d+)?")


@dataclass(frozen=True)
class _WayRecord:
    way_id: int
    refs: tuple[int, ...]
    tags: Mapping[str, str]


@dataclass(frozen=True)
class _RelationMember:
    member_type: str
    ref: int
    role: str


@dataclass(frozen=True)
class _RelationRecord:
    relation_id: int
    tags: Mapping[str, str]
    members: tuple[_RelationMember, ...]


def load_network(artifact: MapArtifact, config: RoadConfig) -> RoadGraph:
    """Load and normalize a local road artifact.

    ``artifact.format`` may be ``osm``/``xml``, ``graphml``, ``pbf`` or
    ``gmns``. The explicit ``metadata['snapshot_id']`` wins; otherwise the
    snapshot is a stable digest of the artifact bytes and import parameters.
    """

    path = Path(artifact.path)
    if not path.exists():
        raise FileNotFoundError(f"map artifact does not exist: {path}")
    if not path.is_file() and not path.is_dir():
        raise ValueError(f"map artifact is not a file or directory: {path}")

    fmt = _normalise_format(artifact.format, path)
    raw_sha256 = _digest_path(path)
    metadata = {str(key): str(value) for key, value in artifact.metadata.items()}
    snapshot_id = metadata.get("snapshot_id", "").strip()
    if not snapshot_id:
        network_type = _config_value(config, "network_type", "drive")
        seed = "|".join(
            (
                _PARSER_VERSION,
                fmt,
                raw_sha256,
                _bbox_text(artifact.bbox),
                str(network_type),
            )
        )
        snapshot_id = f"{fmt}-{hashlib.sha256(seed.encode('utf-8')).hexdigest()[:16]}"

    if fmt == "osm":
        nodes, ways, relations = _read_osm_xml(path)
        graph_nodes, graph_edges, restrictions, quality = _build_osm_records(
            nodes,
            ways,
            relations,
            default_lane_width=_config_value(config, "default_lane_width_m", 3.5),
        )
    elif fmt == "pbf":
        nodes, ways, relations = _read_osm_pbf(path)
        graph_nodes, graph_edges, restrictions, quality = _build_osm_records(
            nodes,
            ways,
            relations,
            default_lane_width=_config_value(config, "default_lane_width_m", 3.5),
        )
    elif fmt == "graphml":
        graph_nodes, graph_edges, restrictions, quality = _read_graphml(path)
    elif fmt == "gmns":
        graph_nodes, graph_edges, restrictions, quality = _read_gmns(path)
    else:
        raise ValueError(f"unsupported map format: {fmt}")

    graph = build_graph(snapshot_id, artifact.bbox, graph_nodes, graph_edges, restrictions)
    metadata.setdefault("source", "local")
    metadata.update(
        {
            "snapshot_id": snapshot_id,
            "format": fmt,
            "raw_sha256": raw_sha256,
            "parser": _PARSER_VERSION,
            "crs": "EPSG:4326",
            "bbox": _bbox_text(artifact.bbox),
            "network_type": str(_config_value(config, "network_type", "drive")),
            "quality_flags": ",".join(sorted(quality)) if quality else "none",
        }
    )
    return replace(graph, metadata=metadata)


def convert_gmns(path: Path, output_dir: Path) -> None:
    """Convert GMNS data using the optional OSM2GMNS package."""

    try:
        import osm2gmns  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError(
            "GMNS conversion requires the optional dependency OSM2GMNS (osm2gmns)"
        ) from exc

    converter = getattr(osm2gmns, "convert", None)
    if callable(converter):
        converter(str(path), str(output_dir))
        return
    raise RuntimeError(
        "installed OSM2GMNS does not expose a supported convert(path, output_dir) API"
    )


def _normalise_format(requested: str, path: Path) -> str:
    value = (requested or "").strip().lower().replace("-", "_")
    suffix = path.suffix.lower()
    if value in {"", "auto", "osm"}:
        if path.is_dir() or suffix in {".csv", ".gmns"}:
            return "gmns"
        if suffix in {".pbf", ".osm.pbf"}:
            return "pbf"
        if suffix in {".graphml", ".xml.graphml"}:
            return "graphml"
        return "osm"
    if value in {"xml", "osm_xml", "osmxml"}:
        return "osm"
    if value in {"graphml", "graph_ml"}:
        return "graphml"
    if value in {"pbf", "osm_pbf", "osmpbf"}:
        return "pbf"
    if value in {"gmns", "osm2gmns"}:
        return "gmns"
    raise ValueError(f"unsupported map format: {requested!r}")


def _config_value(config: RoadConfig, name: str, default: Any) -> Any:
    if hasattr(config, name):
        return getattr(config, name)
    if isinstance(config, Mapping):
        section = config.get("road", config)
        if isinstance(section, Mapping):
            return section.get(name, default)
    return default


def _bbox_text(bbox: Any) -> str:
    return ",".join(
        str(getattr(bbox, name)) for name in ("west", "south", "east", "north")
    )


def _digest_path(path: Path) -> str:
    digest = hashlib.sha256()
    if path.is_file():
        with path.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
        return digest.hexdigest()

    for child in sorted(item for item in path.rglob("*") if item.is_file()):
        digest.update(child.relative_to(path).as_posix().encode("utf-8"))
        with child.open("rb") as stream:
            for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                digest.update(chunk)
    return digest.hexdigest()


def _local_name(tag: str) -> str:
    return tag.rsplit("}", 1)[-1]


def _read_osm_xml(
    path: Path,
) -> tuple[dict[int, RoadNode], tuple[_WayRecord, ...], tuple[_RelationRecord, ...]]:
    try:
        root = ET.parse(path).getroot()
    except ET.ParseError as exc:
        raise ValueError(f"invalid OSM XML: {path}") from exc

    nodes: dict[int, RoadNode] = {}
    ways: list[_WayRecord] = []
    relations: list[_RelationRecord] = []
    for element in root:
        name = _local_name(element.tag)
        if name == "node":
            try:
                node_id = int(element.attrib["id"])
                lon = float(element.attrib["lon"])
                lat = float(element.attrib["lat"])
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError("OSM node requires integer id and finite lat/lon") from exc
            nodes[node_id] = RoadNode(node_id, lon, lat, _xml_tags(element))
        elif name == "way":
            try:
                way_id = int(element.attrib["id"])
            except (KeyError, TypeError, ValueError) as exc:
                raise ValueError("OSM way requires an integer id") from exc
            refs: list[int] = []
            for child in element:
                if _local_name(child.tag) != "nd":
                    continue
                try:
                    refs.append(int(child.attrib["ref"]))
                except (KeyError, TypeError, ValueError):
                    continue
            ways.append(_WayRecord(way_id, tuple(refs), _xml_tags(element)))
        elif name == "relation":
            try:
                relation_id = int(element.attrib["id"])
            except (KeyError, TypeError, ValueError):
                continue
            members: list[_RelationMember] = []
            for child in element:
                if _local_name(child.tag) != "member":
                    continue
                try:
                    members.append(
                        _RelationMember(
                            child.attrib.get("type", "").lower(),
                            int(child.attrib["ref"]),
                            child.attrib.get("role", "").lower(),
                        )
                    )
                except (KeyError, TypeError, ValueError):
                    continue
            relations.append(_RelationRecord(relation_id, _xml_tags(element), tuple(members)))
    return nodes, tuple(ways), tuple(relations)


def _xml_tags(element: ET.Element) -> dict[str, str]:
    return {
        child.attrib["k"]: child.attrib.get("v", "")
        for child in element
        if _local_name(child.tag) == "tag" and "k" in child.attrib
    }


def _read_osm_pbf(
    path: Path,
) -> tuple[dict[int, RoadNode], tuple[_WayRecord, ...], tuple[_RelationRecord, ...]]:
    try:
        import osmium  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError(
            "PBF import requires the optional dependency pyosmium (osmium)"
        ) from exc

    nodes: dict[int, RoadNode] = {}
    ways: list[_WayRecord] = []
    relations: list[_RelationRecord] = []

    class Handler(osmium.SimpleHandler):  # type: ignore[misc]
        def node(self, item: Any) -> None:
            location = item.location
            if not location.valid():
                return
            nodes[int(item.id)] = RoadNode(
                int(item.id), float(location.lon), float(location.lat), _tag_mapping(item.tags)
            )

        def way(self, item: Any) -> None:
            refs = tuple(int(node.ref) for node in item.nodes)
            ways.append(_WayRecord(int(item.id), refs, _tag_mapping(item.tags)))

        def relation(self, item: Any) -> None:
            members = tuple(
                _RelationMember(
                    _normalise_pbf_member_type(member.type),
                    int(member.ref),
                    str(member.role).lower(),
                )
                for member in item.members
            )
            relations.append(_RelationRecord(int(item.id), _tag_mapping(item.tags), members))

    try:
        Handler().apply_file(str(path), locations=True)
    except Exception as exc:
        raise RuntimeError(f"failed to parse PBF map: {path}") from exc
    return nodes, tuple(ways), tuple(relations)


def _tag_mapping(tags: Any) -> dict[str, str]:
    try:
        items = tags.items()
    except AttributeError:
        items = ((item.k, item.v) for item in tags)
    return {str(key): str(value) for key, value in items}


def _normalise_pbf_member_type(value: Any) -> str:
    return {
        "n": "node",
        "node": "node",
        "w": "way",
        "way": "way",
        "r": "relation",
        "relation": "relation",
    }.get(str(value).strip().lower(), str(value).strip().lower())


def _build_osm_records(
    nodes: Mapping[int, RoadNode],
    ways: Sequence[_WayRecord],
    relations: Sequence[_RelationRecord],
    *,
    default_lane_width: float,
) -> tuple[list[RoadNode], list[RoadEdge], list[TurnRestriction], set[str]]:
    quality: set[str] = set()
    road_ways = [way for way in ways if _is_motor_way(way.tags)]
    memberships: dict[int, set[int]] = defaultdict(set)
    for way in road_ways:
        for node_id in set(way.refs):
            memberships[node_id].add(way.way_id)
    shared_nodes = {node_id for node_id, owners in memberships.items() if len(owners) > 1}
    via_nodes = {
        member.ref
        for relation in relations
        if _is_restriction_relation(relation)
        for member in relation.members
        if member.member_type == "node" and member.role == "via"
    }

    edge_map: dict[str, RoadEdge] = {}
    way_edge_ids: dict[int, list[str]] = defaultdict(list)
    used_node_ids: set[int] = set()
    for way in road_ways:
        if len(way.refs) < 2:
            continue
        runs, missing_ref = _valid_node_runs(way.refs, nodes)
        if missing_ref:
            quality.add("missing_node_ref")
        segment_index = 0
        for run in runs:
            if len(run) < 2:
                continue
            occurrence_count: dict[int, int] = defaultdict(int)
            for _, node_id in run:
                occurrence_count[node_id] += 1
            break_positions = {0, len(run) - 1}
            for position, (_, node_id) in enumerate(run):
                if (
                    node_id in shared_nodes
                    or node_id in via_nodes
                    or occurrence_count[node_id] > 1
                ):
                    break_positions.add(position)
            positions = sorted(break_positions)
            for left, right in zip(positions, positions[1:]):
                segment = run[left : right + 1]
                segment_index += 1
                if len(segment) < 2:
                    continue
                segment_node_ids = [node_id for _, node_id in segment]
                geometry = tuple(
                    (nodes[node_id].lon_deg, nodes[node_id].lat_deg)
                    for node_id in segment_node_ids
                )
                length_m = _polyline_length(geometry)
                if not math.isfinite(length_m) or length_m <= 1e-9:
                    quality.add("zero_length_geometry")
                    continue
                edge_tags = dict(way.tags)
                if missing_ref:
                    edge_tags["quality:missing_node_ref"] = "yes"
                for direction in _way_directions(way.tags):
                    if direction == "fwd":
                        source_id, target_id = segment_node_ids[0], segment_node_ids[-1]
                        edge_geometry = geometry
                    else:
                        source_id, target_id = segment_node_ids[-1], segment_node_ids[0]
                        edge_geometry = tuple(reversed(geometry))
                    edge_id = _edge_id(way.way_id, segment_index - 1, direction)
                    edge = RoadEdge(
                        edge_id=edge_id,
                        osm_way_ids=(way.way_id,),
                        source_id=source_id,
                        target_id=target_id,
                        geometry_lonlat=edge_geometry,
                        length_m=length_m,
                        width_m=_width_for_direction(
                            way.tags, direction, default_lane_width
                        ),
                        tags=edge_tags,
                    )
                    edge_map[edge_id] = edge
                    way_edge_ids[way.way_id].append(edge_id)
                    used_node_ids.update((source_id, target_id))

    restrictions: list[TurnRestriction] = []
    for relation in relations:
        if not _is_restriction_relation(relation):
            continue
        restriction = _restriction_value(relation.tags)
        if not restriction or not (
            restriction.startswith("no_") or restriction.startswith("only_")
        ):
            quality.add("unsupported_turn_restriction")
            continue
        if _restriction_excepted_for_motor_vehicle(relation.tags):
            continue
        from_ways = [
            member.ref
            for member in relation.members
            if member.member_type == "way" and member.role == "from"
        ]
        to_ways = [
            member.ref
            for member in relation.members
            if member.member_type == "way" and member.role == "to"
        ]
        via_nodes_for_relation = [
            member.ref
            for member in relation.members
            if member.member_type == "node" and member.role == "via"
        ]
        via_ways = [member.ref for member in relation.members
                    if member.member_type == "way" and member.role == "via"]
        if from_ways and to_ways and via_ways and not via_nodes_for_relation:
            # Enumerate connected directed edge sequences through the ordered
            # via ways. The OSM way may have been split into several edges.
            def traverse(node, remaining, path, visited):
                if not remaining:
                    for way_id in to_ways:
                        for key in way_edge_ids.get(way_id, ()):
                            if edge_map[key].source_id == node:
                                yield (*path, key)
                    return
                for key in way_edge_ids.get(remaining[0], ()):
                    edge = edge_map[key]
                    if edge.source_id != node or edge.target_id in visited:
                        continue
                    next_path = (*path, key)
                    next_visited = visited | {edge.target_id}
                    yield from traverse(edge.target_id, remaining[1:], next_path, next_visited)
                    yield from traverse(edge.target_id, remaining, next_path, next_visited)

            found = set()
            for way_id in from_ways:
                for first in way_edge_ids.get(way_id, ()):
                    edge = edge_map[first]
                    for path in traverse(edge.target_id, via_ways, (), {edge.source_id, edge.target_id}):
                        found.add((first, *path))
            if not found:
                quality.add("unmapped_via_way_restriction")
            for path in sorted(found):
                restrictions.append(TurnRestriction(
                    relation.relation_id, path[0], edge_map[path[0]].target_id,
                    path[-1], restriction, tuple(path[1:-1])))
            continue
        if not from_ways or not to_ways or not via_nodes_for_relation:
            if any(member.role == "via" and member.member_type == "way" for member in relation.members):
                quality.add("via_way_restriction_unsupported")
            else:
                quality.add("incomplete_turn_restriction")
            continue
        via_node = via_nodes_for_relation[0]
        from_candidates = [
            edge_id
            for way_id in from_ways
            for edge_id in way_edge_ids.get(way_id, ())
            if edge_map[edge_id].target_id == via_node
        ]
        to_candidates = [
            edge_id
            for way_id in to_ways
            for edge_id in way_edge_ids.get(way_id, ())
            if edge_map[edge_id].source_id == via_node
        ]
        if not from_candidates or not to_candidates:
            quality.add("unmapped_turn_restriction")
            continue
        # A way member has an intrinsic order. Prefer the directional edge that
        # follows it; reverse-only roads still map through their sole candidate.
        from_candidates = _prefer_forward_edges(from_candidates)
        to_candidates = _prefer_forward_edges(to_candidates)
        for from_edge in from_candidates:
            for to_edge in to_candidates:
                restrictions.append(
                    TurnRestriction(
                        relation.relation_id,
                        from_edge,
                        via_node,
                        to_edge,
                        restriction,
                    )
                )

    graph_nodes = [nodes[node_id] for node_id in sorted(used_node_ids)]
    return graph_nodes, list(edge_map.values()), restrictions, quality


def _valid_node_runs(
    refs: Sequence[int], nodes: Mapping[int, RoadNode]
) -> tuple[list[list[tuple[int, int]]], bool]:
    runs: list[list[tuple[int, int]]] = []
    current: list[tuple[int, int]] = []
    missing = False
    for position, node_id in enumerate(refs):
        if node_id not in nodes:
            missing = True
            if current:
                runs.append(current)
                current = []
            continue
        current.append((position, node_id))
    if current:
        runs.append(current)
    return runs, missing


def _is_motor_way(tags: Mapping[str, str]) -> bool:
    highway = tags.get("highway", "").strip().lower()
    if highway not in _MOTOR_HIGHWAYS:
        return False
    for key in ("motorcar", "motor_vehicle", "vehicle"):
        if key not in tags:
            continue
        value = tags[key].strip().lower()
        if value in _DENY_ACCESS:
            return False
        if value in _ALLOW_ACCESS:
            return True
    access = tags.get("access", "").strip().lower()
    return access not in _DENY_ACCESS


def _way_directions(tags: Mapping[str, str]) -> tuple[str, ...]:
    oneway = tags.get("oneway:vehicle", tags.get("oneway", "")).strip().lower()
    if not oneway and tags.get("junction", "").strip().lower() == "roundabout":
        oneway = "yes"
    if oneway in {"yes", "1", "true", "forward"}:
        return ("fwd",)
    if oneway in {"-1", "reverse", "backward"}:
        return ("rev",)
    if oneway in {"no", "0", "false"}:
        return ("fwd", "rev")
    if tags.get("junction", "").strip().lower() == "roundabout":
        return ("fwd",)
    return ("fwd", "rev")


def _edge_id(way_id: int, segment_index: int, direction: str) -> str:
    return f"way:{way_id}:segment:{segment_index}:{direction}"


def _width_for_direction(
    tags: Mapping[str, str], direction: str, default_lane_width: float
) -> float | None:
    direction_key = "forward" if direction == "fwd" else "backward"
    for key in (f"width:{direction_key}", "width"):
        value = _positive_number(tags.get(key))
        if value is not None:
            return value
    for key in (f"lanes:{direction_key}", "lanes"):
        lanes = _positive_number(tags.get(key))
        if lanes is not None and default_lane_width > 0:
            return lanes * default_lane_width
    return None


def _positive_number(value: Any) -> float | None:
    if value is None:
        return None
    match = _NUMBER.search(str(value).replace(",", "."))
    if match is None:
        return None
    number = float(match.group(0))
    return number if math.isfinite(number) and number > 0 else None


def _polyline_length(geometry: Sequence[tuple[float, float]]) -> float:
    radius_m = 6371008.8
    total = 0.0
    for first, second in zip(geometry, geometry[1:]):
        lon1, lat1 = map(math.radians, first)
        lon2, lat2 = map(math.radians, second)
        dlat = lat2 - lat1
        dlon = lon2 - lon1
        a = math.sin(dlat / 2) ** 2 + math.cos(lat1) * math.cos(lat2) * math.sin(dlon / 2) ** 2
        total += 2 * radius_m * math.asin(min(1.0, math.sqrt(a)))
    return total


def _is_restriction_relation(relation: _RelationRecord) -> bool:
    return relation.tags.get("type", "").strip().lower() == "restriction"


def _restriction_value(tags: Mapping[str, str]) -> str:
    for key in ("restriction:motor_vehicle", "restriction:motorcar", "restriction"):
        value = tags.get(key, "").strip().lower()
        if value:
            return value
    return ""


def _restriction_excepted_for_motor_vehicle(tags: Mapping[str, str]) -> bool:
    values = re.split(r"[;,]", tags.get("except", "").lower())
    return any(value.strip() in {"motorcar", "motor_vehicle", "vehicle"} for value in values)


def _prefer_forward_edges(edge_ids: Sequence[str]) -> list[str]:
    forward = [edge_id for edge_id in edge_ids if edge_id.endswith(":fwd")]
    return forward or list(edge_ids)


def _read_graphml(
    path: Path,
) -> tuple[list[RoadNode], list[RoadEdge], list[TurnRestriction], set[str]]:
    try:
        import networkx as nx  # type: ignore[import-not-found]
    except ImportError as exc:
        raise RuntimeError(
            "GraphML import requires the optional dependency networkx (or OSMnx)"
        ) from exc
    try:
        graph = nx.read_graphml(path)
    except Exception as exc:
        raise ValueError(f"invalid GraphML road map: {path}") from exc

    node_ids = _stable_graphml_node_ids(graph.nodes)
    nodes: list[RoadNode] = []
    for raw_id, attrs in graph.nodes(data=True):
        lon = _float_attr(attrs, "x", "lon", "longitude")
        lat = _float_attr(attrs, "y", "lat", "latitude")
        if lon is None or lat is None:
            raise ValueError(f"GraphML node {raw_id!r} lacks x/y or lon/lat coordinates")
        tags = {str(key): str(value) for key, value in attrs.items()}
        nodes.append(RoadNode(node_ids[raw_id], lon, lat, tags))

    edges: list[RoadEdge] = []
    if graph.is_multigraph():
        raw_edges = graph.edges(keys=True, data=True)
    else:
        raw_edges = (
            (source, target, None, attrs)
            for source, target, attrs in graph.edges(data=True)
        )
    for source, target, key, attrs in raw_edges:
        geometry = _geometry_from_value(attrs.get("geometry"))
        if not geometry:
            geometry = (
                (
                    float(graph.nodes[source].get("x", graph.nodes[source].get("lon"))),
                    float(graph.nodes[source].get("y", graph.nodes[source].get("lat"))),
                ),
                (
                    float(graph.nodes[target].get("x", graph.nodes[target].get("lon"))),
                    float(graph.nodes[target].get("y", graph.nodes[target].get("lat"))),
                ),
            )
        way_ids = _integer_values(attrs.get("osmid", attrs.get("way_id")))
        if not way_ids:
            way_ids = [_stable_int(f"graphml:{source}:{target}:{key}")]
        edge_name = attrs.get("edge_id") or (
            f"graphml:{way_ids[0]}:{key}:{node_ids[source]}->{node_ids[target]}"
        )
        length = _positive_number(attrs.get("length", attrs.get("length_m")))
        if length is None:
            length = _polyline_length(geometry)
        width = _positive_number(attrs.get("width", attrs.get("width_m")))
        tags = {str(name): str(value) for name, value in attrs.items()}
        edges.append(
            RoadEdge(
                str(edge_name),
                tuple(way_ids),
                node_ids[source],
                node_ids[target],
                tuple(geometry),
                length,
                width,
                tags,
            )
        )
        if not graph.is_directed():
            edges.append(
                RoadEdge(
                    f"{edge_name}:rev",
                    tuple(way_ids),
                    node_ids[target],
                    node_ids[source],
                    tuple(reversed(geometry)),
                    length,
                    width,
                    tags,
                )
            )
    return nodes, edges, [], set()


def _stable_graphml_node_ids(raw_nodes: Iterable[Any]) -> dict[Any, int]:
    result: dict[Any, int] = {}
    used: set[int] = set()
    for raw_id in sorted(raw_nodes, key=lambda value: str(value)):
        try:
            node_id = int(raw_id)
        except (TypeError, ValueError):
            node_id = _stable_int(f"graphml-node:{raw_id}")
        while node_id in used:
            node_id += 1
        used.add(node_id)
        result[raw_id] = node_id
    return result


def _stable_int(value: str) -> int:
    return int.from_bytes(hashlib.sha256(value.encode("utf-8")).digest()[:8], "big")


def _integer_values(value: Any) -> list[int]:
    if value is None:
        return []
    if isinstance(value, (list, tuple, set)):
        result: list[int] = []
        for item in value:
            result.extend(_integer_values(item))
        return result
    try:
        return [int(value)]
    except (TypeError, ValueError):
        return [int(item) for item in re.findall(r"[-+]?\d+", str(value))]


def _float_attr(attrs: Mapping[str, Any], *names: str) -> float | None:
    for name in names:
        if name in attrs:
            try:
                value = float(attrs[name])
            except (TypeError, ValueError):
                continue
            if math.isfinite(value):
                return value
    return None


def _geometry_from_value(value: Any) -> tuple[tuple[float, float], ...] | None:
    if value is None:
        return None
    if isinstance(value, str):
        text = value.strip()
        match = re.search(r"LINESTRING\s*\((.*?)\)", text, re.IGNORECASE)
        if match:
            points: list[tuple[float, float]] = []
            for item in match.group(1).split(","):
                numbers = _NUMBER.findall(item)
                if len(numbers) >= 2:
                    points.append((float(numbers[0]), float(numbers[1])))
            return tuple(points) or None
        return None
    try:
        points = []
        for item in value:
            if len(item) >= 2:
                points.append((float(item[0]), float(item[1])))
        return tuple(points) or None
    except (TypeError, ValueError):
        return None


def _read_gmns(
    path: Path,
) -> tuple[list[RoadNode], list[RoadEdge], list[TurnRestriction], set[str]]:
    try:
        import osm2gmns  # type: ignore[import-not-found]  # noqa: F401
    except ImportError as exc:
        raise RuntimeError(
            "GMNS import requires the optional dependency OSM2GMNS (osm2gmns)"
        ) from exc

    base = path if path.is_dir() else path.parent
    node_path = _first_existing(base, "nodes.csv", "node.csv", "node.geo.csv")
    link_path = _first_existing(base, "links.csv", "link.csv")
    if node_path is None or link_path is None:
        raise ValueError("GMNS input requires nodes.csv/node.csv and links.csv/link.csv")

    by_id: dict[int, RoadNode] = {}
    with node_path.open("r", encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            node_id = _row_int(row, "node_id", "node", "id")
            lon = _row_float(row, "x_coord", "x", "lon", "longitude")
            lat = _row_float(row, "y_coord", "y", "lat", "latitude")
            if node_id is None or lon is None or lat is None:
                continue
            by_id[node_id] = RoadNode(
                node_id,
                lon,
                lat,
                {str(key): str(value) for key, value in row.items() if value is not None},
            )

    edges: list[RoadEdge] = []
    with link_path.open("r", encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            edge_id = _row_int(row, "link_id", "id")
            source = _row_int(row, "from_node_id", "from_node", "from")
            target = _row_int(row, "to_node_id", "to_node", "to")
            if edge_id is None or source is None or target is None:
                continue
            if source not in by_id or target not in by_id:
                continue
            geometry = _geometry_from_value(row.get("geometry")) or (
                (by_id[source].lon_deg, by_id[source].lat_deg),
                (by_id[target].lon_deg, by_id[target].lat_deg),
            )
            way_id = _row_int(row, "osm_way_id", "way_id") or edge_id
            length = _row_float(row, "length", "length_m") or _polyline_length(geometry)
            width = _row_float(row, "width", "width_m")
            edges.append(
                RoadEdge(
                    f"gmns:{edge_id}",
                    (way_id,),
                    source,
                    target,
                    tuple(geometry),
                    length,
                    width,
                    {str(key): str(value) for key, value in row.items() if value is not None},
                )
            )
    return list(by_id.values()), edges, [], set()


def _first_existing(base: Path, *names: str) -> Path | None:
    for name in names:
        candidate = base / name
        if candidate.exists():
            return candidate
    return None


def _row_value(row: Mapping[str, Any], *names: str) -> Any:
    lowered = {str(key).lower(): value for key, value in row.items()}
    for name in names:
        if name.lower() in lowered:
            return lowered[name.lower()]
    return None


def _row_int(row: Mapping[str, Any], *names: str) -> int | None:
    value = _row_value(row, *names)
    try:
        return int(str(value).strip())
    except (TypeError, ValueError):
        return None


def _row_float(row: Mapping[str, Any], *names: str) -> float | None:
    value = _row_value(row, *names)
    try:
        number = float(str(value).strip())
    except (TypeError, ValueError):
        return None
    return number if math.isfinite(number) else None
