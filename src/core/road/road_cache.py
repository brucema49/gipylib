"""路网快照缓存。

按覆盖范围和快照版本查找地图，校验来源、过滤规则和完整性，负责 SQLite 图数据的原子保存与离线加载。
"""
from __future__ import annotations

from contextlib import closing
from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import sqlite3
import tempfile
import uuid

from .road_types import BoundingBox, MapArtifact, RoadGraph


_PROJECT_ROOT = Path(__file__).resolve().parents[3]


def _resolve_cache_dir(cache_dir: Path) -> Path:
    path = Path(cache_dir).expanduser()
    return path if path.is_absolute() else _PROJECT_ROOT / path


def _safe_snapshot_id(snapshot_id: str) -> str:
    if not snapshot_id or snapshot_id in {".", ".."}:
        raise ValueError("snapshot_id must be a non-empty directory name")
    if Path(snapshot_id).name != snapshot_id or any(char in snapshot_id for char in "\\/"):
        raise ValueError("snapshot_id must not contain path separators")
    return snapshot_id


def _bbox_dict(bbox: BoundingBox) -> dict[str, float]:
    return {
        "west": float(bbox.west),
        "south": float(bbox.south),
        "east": float(bbox.east),
        "north": float(bbox.north),
    }


def _parse_bbox(value) -> BoundingBox | None:
    if not isinstance(value, dict):
        return None
    try:
        bbox = BoundingBox(
            float(value["west"]), float(value["south"]),
            float(value["east"]), float(value["north"]),
        )
    except (KeyError, TypeError, ValueError):
        return None
    values = (bbox.west, bbox.south, bbox.east, bbox.north)
    if (not all(math.isfinite(number) for number in values)
            or not (-180 <= bbox.west < bbox.east <= 180)
            or not (-90 <= bbox.south < bbox.north <= 90)):
        return None
    return bbox


def _covers(container: BoundingBox, requested: BoundingBox) -> bool:
    return (
        container.west <= requested.west
        and container.south <= requested.south
        and container.east >= requested.east
        and container.north >= requested.north
    )


def _safe_relative_path(directory: Path, value: str | None) -> Path | None:
    if not value:
        return None
    candidate = Path(value)
    if candidate.is_absolute() or any(part == ".." for part in candidate.parts):
        return None
    resolved = (directory / candidate).resolve()
    try:
        resolved.relative_to(directory.resolve())
    except ValueError:
        return None
    return resolved


def _write_json_atomic(path: Path, value: dict) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as handle:
            json.dump(value, handle, ensure_ascii=False, indent=2, sort_keys=True)
            handle.write("\n")
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temp_name, path)
    except BaseException:
        try:
            os.unlink(temp_name)
        except FileNotFoundError:
            pass
        raise


class RoadCache:
    def __init__(self, cache_dir: Path):
        self.cache_dir = _resolve_cache_dir(cache_dir)

    def find(self, bbox: BoundingBox) -> MapArtifact | None:
        if not self.cache_dir.is_dir():
            return None
        candidates: list[tuple[float, str, MapArtifact]] = []
        for manifest_path in self.cache_dir.glob("*/manifest.json"):
            manifest = self._read_manifest(manifest_path)
            if manifest is None:
                continue
            cached_bbox = _parse_bbox(manifest.get("bbox"))
            if cached_bbox is None or not _covers(cached_bbox, bbox):
                continue
            snapshot_id = manifest.get("snapshot_id")
            if not isinstance(snapshot_id, str):
                continue
            try:
                snapshot_id = _safe_snapshot_id(snapshot_id)
            except ValueError:
                continue
            directory = manifest_path.parent
            network_path = _safe_relative_path(directory, manifest.get("network"))
            raw_path = _safe_relative_path(directory, manifest.get("raw"))
            if network_path is not None and network_path.is_file():
                artifact_path = network_path
                artifact_format = "sqlite"
            elif raw_path is not None and raw_path.is_file():
                artifact_path = raw_path
                artifact_format = str(manifest.get("format") or self._format_from_path(raw_path))
            else:
                continue
            raw_metadata = manifest.get("metadata", {})
            metadata = {
                str(key): str(value)
                for key, value in raw_metadata.items()
            } if isinstance(raw_metadata, dict) else {}
            metadata.setdefault("snapshot_id", snapshot_id)
            metadata.setdefault("cache_dir", str(self.cache_dir))
            area = max(0.0, (cached_bbox.east - cached_bbox.west)
                       * (cached_bbox.north - cached_bbox.south))
            candidates.append((area, snapshot_id, MapArtifact(
                path=artifact_path,
                format=artifact_format,
                bbox=cached_bbox,
                metadata=metadata,
            )))
        if not candidates:
            return None
        candidates.sort(key=lambda item: (item[0], item[1]))
        return candidates[0][2]

    def save_graph(self, graph: RoadGraph) -> None:
        snapshot_id = _safe_snapshot_id(graph.snapshot_id)
        snapshot_dir = self.cache_dir / snapshot_id
        snapshot_dir.mkdir(parents=True, exist_ok=True)
        temp_db = snapshot_dir / f".network.{uuid.uuid4().hex}.sqlite.tmp"
        connection = None
        try:
            connection = sqlite3.connect(temp_db)
            with connection:
                connection.execute("PRAGMA user_version = 1")
                connection.executescript(
                    """
                    CREATE TABLE metadata (
                        key TEXT PRIMARY KEY,
                        value TEXT NOT NULL
                    );
                    CREATE TABLE nodes (
                        node_id INTEGER PRIMARY KEY,
                        lon_deg REAL NOT NULL,
                        lat_deg REAL NOT NULL,
                        tags_json TEXT NOT NULL
                    );
                    CREATE TABLE edges (
                        edge_id TEXT PRIMARY KEY,
                        osm_way_ids_json TEXT NOT NULL,
                        source_id INTEGER NOT NULL,
                        target_id INTEGER NOT NULL,
                        geometry_json TEXT NOT NULL,
                        length_m REAL NOT NULL,
                        width_m REAL,
                        tags_json TEXT NOT NULL
                    );
                    CREATE TABLE turn_restrictions (
                        relation_id INTEGER NOT NULL,
                        from_edge TEXT NOT NULL,
                        via_node INTEGER NOT NULL,
                        to_edge TEXT NOT NULL,
                        restriction TEXT NOT NULL,
                        via_edges_json TEXT NOT NULL
                    );
                    CREATE TABLE outgoing (
                        node_id INTEGER NOT NULL,
                        ordinal INTEGER NOT NULL,
                        edge_id TEXT NOT NULL,
                        PRIMARY KEY (node_id, ordinal)
                    );
                    """
                )
                graph_metadata = {
                    str(key): str(value)
                    for key, value in dict(getattr(graph, "metadata", {})).items()
                }
                metadata = {
                    "schema_version": "1",
                    "snapshot_id": snapshot_id,
                    "created_at": datetime.now(timezone.utc).isoformat(),
                    "bbox": json.dumps(_bbox_dict(graph.bbox), sort_keys=True),
                    "graph_metadata": json.dumps(
                        graph_metadata, ensure_ascii=False, sort_keys=True
                    ),
                }
                metadata.update({
                    key: value for key, value in graph_metadata.items()
                    if key not in {
                        "schema_version", "snapshot_id", "created_at", "bbox",
                        "graph_metadata",
                    }
                })
                connection.executemany(
                    "INSERT INTO metadata(key, value) VALUES (?, ?)", metadata.items()
                )
                connection.executemany(
                    "INSERT INTO nodes(node_id, lon_deg, lat_deg, tags_json) VALUES (?, ?, ?, ?)",
                    (
                        (node.node_id, node.lon_deg, node.lat_deg,
                         json.dumps(dict(node.tags), ensure_ascii=False, sort_keys=True))
                        for node in graph.nodes.values()
                    ),
                )
                connection.executemany(
                    """
                    INSERT INTO edges(
                        edge_id, osm_way_ids_json, source_id, target_id,
                        geometry_json, length_m, width_m, tags_json
                    ) VALUES (?, ?, ?, ?, ?, ?, ?, ?)
                    """,
                    (
                        (
                            edge.edge_id,
                            json.dumps(list(edge.osm_way_ids)),
                            edge.source_id,
                            edge.target_id,
                            json.dumps(list(edge.geometry_lonlat)),
                            edge.length_m,
                            edge.width_m,
                            json.dumps(dict(edge.tags), ensure_ascii=False, sort_keys=True),
                        )
                        for edge in graph.edges.values()
                    ),
                )
                connection.executemany(
                    """
                    INSERT INTO turn_restrictions(
                        relation_id, from_edge, via_node, to_edge, restriction, via_edges_json
                    ) VALUES (?, ?, ?, ?, ?, ?)
                    """,
                    (
                        (
                            restriction.relation_id,
                            restriction.from_edge,
                            restriction.via_node,
                            restriction.to_edge,
                            restriction.restriction,
                            json.dumps(restriction.via_edges),
                        )
                        for restriction in graph.restrictions
                    ),
                )
                connection.executemany(
                    "INSERT INTO outgoing(node_id, ordinal, edge_id) VALUES (?, ?, ?)",
                    (
                        (node_id, ordinal, edge_id)
                        for node_id, edge_ids in graph.outgoing_ids.items()
                        for ordinal, edge_id in enumerate(edge_ids)
                    ),
                )
            connection.close()
            connection = None
            os.replace(temp_db, snapshot_dir / "network.sqlite")
        except BaseException:
            if connection is not None:
                connection.close()
            try:
                temp_db.unlink()
            except FileNotFoundError:
                pass
            raise

        manifest_path = snapshot_dir / "manifest.json"
        manifest = self._read_manifest(manifest_path) or {}
        manifest.update({
            "schema_version": 1,
            "snapshot_id": snapshot_id,
            "format": "sqlite",
            "network": "network.sqlite",
            "bbox": _bbox_dict(graph.bbox),
        })
        raw_metadata = manifest.get("metadata", {})
        metadata = dict(raw_metadata) if isinstance(raw_metadata, dict) else {}
        metadata.update({
            str(key): str(value)
            for key, value in dict(getattr(graph, "metadata", {})).items()
        })
        metadata.setdefault("source", "graph_cache")
        metadata["snapshot_id"] = snapshot_id
        metadata.setdefault("format", "sqlite")
        metadata.setdefault("created_at", datetime.now(timezone.utc).isoformat())
        manifest["metadata"] = metadata
        _write_json_atomic(manifest_path, manifest)

    def load_graph(self, snapshot_id: str) -> RoadGraph:
        snapshot_id = _safe_snapshot_id(snapshot_id)
        database = self.cache_dir / snapshot_id / "network.sqlite"
        if not database.is_file():
            raise FileNotFoundError(f"road graph cache not found: {database}")
        from .road_types import RoadEdge, RoadNode, TurnRestriction

        with closing(sqlite3.connect(database)) as connection:
            connection.row_factory = sqlite3.Row
            rows = connection.execute(
                "SELECT key, value FROM metadata"
            ).fetchall()
            metadata = {row["key"]: row["value"] for row in rows}
            if metadata.get("snapshot_id") != snapshot_id:
                raise ValueError("road graph cache snapshot_id mismatch")
            bbox_data = json.loads(metadata["bbox"])
            bbox = _parse_bbox(bbox_data)
            if bbox is None:
                raise ValueError("road graph cache has an invalid bbox")
            nodes = {}
            for row in connection.execute(
                "SELECT node_id, lon_deg, lat_deg, tags_json FROM nodes"
            ):
                nodes[int(row["node_id"])] = RoadNode(
                    node_id=int(row["node_id"]),
                    lon_deg=float(row["lon_deg"]),
                    lat_deg=float(row["lat_deg"]),
                    tags=dict(json.loads(row["tags_json"])),
                )
            edges = {}
            for row in connection.execute(
                """
                SELECT edge_id, osm_way_ids_json, source_id, target_id,
                       geometry_json, length_m, width_m, tags_json
                FROM edges
                """
            ):
                geometry = json.loads(row["geometry_json"])
                edges[str(row["edge_id"])] = RoadEdge(
                    edge_id=str(row["edge_id"]),
                    osm_way_ids=tuple(int(value) for value in json.loads(row["osm_way_ids_json"])),
                    source_id=int(row["source_id"]),
                    target_id=int(row["target_id"]),
                    geometry_lonlat=tuple((float(point[0]), float(point[1])) for point in geometry),
                    length_m=float(row["length_m"]),
                    width_m=None if row["width_m"] is None else float(row["width_m"]),
                    tags=dict(json.loads(row["tags_json"])),
                )
            restrictions = tuple(
                TurnRestriction(
                    relation_id=int(row["relation_id"]),
                    from_edge=str(row["from_edge"]),
                    via_node=int(row["via_node"]),
                    to_edge=str(row["to_edge"]),
                    restriction=str(row["restriction"]),
                    via_edges=tuple(json.loads(row["via_edges_json"])) if "via_edges_json" in row.keys() else (),
                )
                for row in connection.execute(
                    "SELECT * FROM turn_restrictions"
                )
            )
            outgoing_ids = {}
            try:
                outgoing_rows = connection.execute(
                    "SELECT node_id, ordinal, edge_id FROM outgoing "
                    "ORDER BY node_id, ordinal"
                )
            except sqlite3.OperationalError:
                outgoing_rows = ()
            for row in outgoing_rows:
                outgoing_ids.setdefault(int(row["node_id"]), []).append(str(row["edge_id"]))
            if not outgoing_ids:
                for edge in edges.values():
                    outgoing_ids.setdefault(edge.source_id, []).append(edge.edge_id)
            graph_metadata = {}
            raw_graph_metadata = metadata.get("graph_metadata")
            if raw_graph_metadata:
                try:
                    parsed = json.loads(raw_graph_metadata)
                except (TypeError, ValueError):
                    parsed = None
                if isinstance(parsed, dict):
                    graph_metadata = {
                        str(key): str(value) for key, value in parsed.items()
                    }
            if not graph_metadata:
                graph_metadata = {
                    key: value for key, value in metadata.items()
                    if key not in {
                        "schema_version", "snapshot_id", "created_at", "bbox",
                        "graph_metadata",
                    }
                }
            if "via_way_restriction_unsupported" in graph_metadata.get("quality_flags", "").split(","):
                raise ValueError("cached graph omitted via-way restrictions; reload the source OSM map")
        return RoadGraph(
            snapshot_id=snapshot_id,
            bbox=bbox,
            nodes=nodes,
            edges=edges,
            restrictions=restrictions,
            outgoing_ids={key: tuple(value) for key, value in outgoing_ids.items()},
            metadata=graph_metadata,
        )

    @staticmethod
    def _format_from_path(path: Path) -> str:
        suffix = path.suffix.lower()
        if path.name.lower().endswith(".osm.pbf"):
            return "pbf"
        if path.is_dir():
            return "gmns"
        return {".osm": "osm", ".xml": "osm", ".pbf": "pbf",
                ".graphml": "graphml", ".gmns": "gmns", ".csv": "gmns"}.get(
            suffix, suffix.lstrip(".") or "unknown"
        )

    @staticmethod
    def _read_manifest(path: Path) -> dict | None:
        try:
            with path.open("r", encoding="utf-8") as handle:
                value = json.load(handle)
        except (OSError, ValueError, TypeError):
            return None
        return value if isinstance(value, dict) else None
