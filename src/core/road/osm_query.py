"""OSM 区域查询。

按 WGS84 范围请求 Overpass 或 OSMnx，负责分块、坐标顺序转换、超时和退避。向加载器返回可追溯的原始地图文件。
"""

from __future__ import annotations

from datetime import datetime, timezone
import hashlib
import json
import math
import os
from pathlib import Path
import tempfile
import time
from urllib.error import HTTPError, URLError
from urllib.parse import urlencode
from urllib.request import Request
import urllib.request
import xml.etree.ElementTree as ET

from .road_config import RoadConfig
from .road_types import BoundingBox, MapArtifact


_PROJECT_ROOT = Path(__file__).resolve().parents[3]
_RETRIABLE_STATUS = {408, 425, 429}


def _resolve_project_path(value: str | Path) -> Path:
    path = Path(value).expanduser()
    return path if path.is_absolute() else _PROJECT_ROOT / path


def _validate_bbox(bbox: BoundingBox) -> None:
    values = (bbox.west, bbox.south, bbox.east, bbox.north)
    if not all(math.isfinite(value) for value in values):
        raise ValueError("OSM bbox must contain finite coordinates")
    if not (-180 <= bbox.west < bbox.east <= 180):
        raise ValueError("invalid OSM longitude bounds")
    if not (-90 <= bbox.south < bbox.north <= 90):
        raise ValueError("invalid OSM latitude bounds")


def _bbox_text(bbox: BoundingBox) -> str:
    return ",".join(str(value) for value in (
        bbox.west, bbox.south, bbox.east, bbox.north,
    ))


def _safe_snapshot_id(snapshot_id: str) -> str:
    if not snapshot_id or snapshot_id in {".", ".."}:
        raise ValueError("snapshot_id must be a non-empty directory name")
    if Path(snapshot_id).name != snapshot_id or any(char in snapshot_id for char in "\\/"):
        raise ValueError("snapshot_id must not contain path separators")
    return snapshot_id


def _write_atomic(path: Path, data: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    fd, temp_name = tempfile.mkstemp(prefix=f".{path.name}.", suffix=".tmp", dir=path.parent)
    try:
        with os.fdopen(fd, "wb") as handle:
            handle.write(data)
            handle.flush()
            os.fsync(handle.fileno())
        os.replace(temp_name, path)
    except BaseException:
        try:
            os.unlink(temp_name)
        except FileNotFoundError:
            pass
        raise


def _write_manifest(path: Path, manifest: dict) -> None:
    _write_atomic(
        path,
        json.dumps(manifest, ensure_ascii=False, indent=2, sort_keys=True).encode("utf-8"),
    )


def _validate_osm_xml(body: bytes) -> None:
    try:
        root = ET.fromstring(body)
    except (ET.ParseError, ValueError) as exc:
        raise ValueError("Overpass returned invalid XML") from exc

    root_name = root.tag.rsplit("}", 1)[-1].lower()
    if root_name in {"html", "xhtml"}:
        raise ValueError("Overpass returned an XHTML error page")
    if root_name == "remark":
        raise ValueError("Overpass returned a remark error page")
    if root_name != "osm":
        raise ValueError("Overpass returned non-OSM XML")
    if any(element.tag.rsplit("}", 1)[-1].lower() == "remark" for element in root.iter()):
        raise ValueError("Overpass returned a remark error page")


class OsmQuery:
    def __init__(self, config: RoadConfig):
        self.config = config

    def fetch(self, bbox: BoundingBox) -> MapArtifact:
        _validate_bbox(bbox)
        if self.config.source == "overpass":
            return self._fetch_overpass(bbox)
        if self.config.source == "osmnx":
            return self._fetch_osmnx(bbox)
        raise ValueError(f"OSM query does not support source={self.config.source!r}")

    def _fetch_overpass(self, bbox: BoundingBox) -> MapArtifact:
        # Overpass uses south, west, north, east even though the public
        # BoundingBox contract is west, south, east, north.
        query = (
            "[out:xml][timeout:{timeout}];\n"
            "way[\"highway\"]({south},{west},{north},{east})->.roads;\n"
            "rel(bw.roads)[\"type\"=\"restriction\"]->.turns;\n"
            "(.roads;.turns;);\n"
            "(._;>>;);\n"
            "out body;\n"
        ).format(
            timeout=int(self.config.query_timeout_s),
            south=bbox.south,
            west=bbox.west,
            north=bbox.north,
            east=bbox.east,
        )
        request = Request(
            self.config.overpass_url,
            data=urlencode({"data": query}).encode("utf-8"),
            headers={
                "Content-Type": "application/x-www-form-urlencoded; charset=UTF-8",
                "User-Agent": "GInsStream/road-map",
            },
            method="POST",
        )
        body = self._request_with_retries(request)
        _validate_osm_xml(body)
        return self._publish(
            body,
            bbox,
            format_name="osm",
            source="overpass",
            extra_metadata={"query": query},
        )

    def _request_with_retries(self, request: Request) -> bytes:
        retries = max(0, int(self.config.query_max_retries))
        last_error: BaseException | None = None
        for attempt in range(retries + 1):
            response = None
            try:
                response = urllib.request.urlopen(request, timeout=self.config.query_timeout_s)
                status = getattr(response, "status", None)
                if status is None and hasattr(response, "getcode"):
                    status = response.getcode()
                status = int(status or 200)
                if 200 <= status < 300:
                    body = response.read()
                    if isinstance(body, str):
                        body = body.encode("utf-8")
                    if not body:
                        raise ValueError("OSM query returned an empty response")
                    return body
                if status not in _RETRIABLE_STATUS and not 500 <= status < 600:
                    raise RuntimeError(f"OSM query failed with HTTP {status}")
                last_error = RuntimeError(f"OSM query failed with HTTP {status}")
            except HTTPError as exc:
                last_error = exc
                if exc.code not in _RETRIABLE_STATUS and not 500 <= exc.code < 600:
                    raise
            except (TimeoutError, URLError, OSError) as exc:
                last_error = exc
            finally:
                if response is not None and hasattr(response, "close"):
                    response.close()
            if attempt >= retries:
                assert last_error is not None
                raise last_error
            time.sleep(min(30.0, 0.5 * (2 ** attempt)))
        raise RuntimeError("OSM query failed without an error")

    def _fetch_osmnx(self, bbox: BoundingBox) -> MapArtifact:
        try:
            import osmnx as ox
        except ImportError as exc:
            raise RuntimeError(
                "source=osmnx requires the optional osmnx dependency"
            ) from exc

        settings = getattr(ox, "settings", None)
        if settings is not None and hasattr(settings, "useful_tags_way"):
            tags = (
                "highway", "oneway", "junction", "access", "vehicle", "motor_vehicle",
                "motorcar", "lanes", "lanes:forward", "lanes:backward", "width",
                "maxspeed", "bridge", "tunnel", "layer", "service", "surface", "name", "ref",
            )
            current_tags = list(settings.useful_tags_way)
            settings.useful_tags_way = list(dict.fromkeys((*current_tags, *tags)))
        bbox_arg = (bbox.west, bbox.south, bbox.east, bbox.north)
        try:
            graph = ox.graph_from_bbox(
                bbox=bbox_arg,
                network_type=self.config.network_type,
                simplify=False,
                retain_all=True,
                truncate_by_edge=True,
            )
        except TypeError as exc:
            # OSMnx 1.x and lightweight test doubles may not expose the 2.x
            # keyword set.  Keep the optional backend usable without making
            # an older OSMnx installation a hard dependency.
            if "unexpected keyword" not in str(exc) and "got an unexpected keyword" not in str(exc):
                raise
            graph = ox.graph_from_bbox(
                bbox=bbox_arg,
                network_type=self.config.network_type,
            )
        cache_dir = _resolve_project_path(self.config.cache_dir)
        cache_dir.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(prefix="osmnx-", dir=cache_dir) as temp_dir:
            temp_path = Path(temp_dir) / "raw.graphml"
            save_graphml = getattr(ox, "save_graphml", None)
            if save_graphml is not None:
                save_graphml(graph, filepath=str(temp_path))
            else:
                io = getattr(ox, "io", None)
                if io is None or not hasattr(io, "save_graphml"):
                    raise RuntimeError("installed osmnx has no GraphML writer")
                io.save_graphml(graph, filepath=str(temp_path))
            if not temp_path.is_file():
                raise RuntimeError("osmnx did not produce a GraphML file")
            body = temp_path.read_bytes()
        return self._publish(
            body,
            bbox,
            format_name="graphml",
            source="osmnx",
            extra_metadata={"network_type": self.config.network_type},
        )

    def _publish(
        self,
        body: bytes,
        bbox: BoundingBox,
        *,
        format_name: str,
        source: str,
        extra_metadata: dict[str, str],
    ) -> MapArtifact:
        digest = hashlib.sha256(body).hexdigest()
        configured_id = str(self.config.snapshot_id).strip()
        snapshot_material = body + b"\0" + _bbox_text(bbox).encode("ascii")
        snapshot_id = _safe_snapshot_id(
            configured_id or hashlib.sha256(snapshot_material).hexdigest()[:16]
        )
        cache_dir = _resolve_project_path(self.config.cache_dir)
        snapshot_dir = cache_dir / snapshot_id
        filename = "raw.osm" if format_name == "osm" else "raw.graphml"
        path = snapshot_dir / filename
        _write_atomic(path, body)
        metadata = {
            "snapshot_id": snapshot_id,
            "source": source,
            "format": format_name,
            "bbox": _bbox_text(bbox),
            "sha256": digest,
            "retrieved_at": datetime.now(timezone.utc).isoformat(),
            **{key: str(value) for key, value in extra_metadata.items()},
        }
        manifest = {
            "schema_version": 1,
            "snapshot_id": snapshot_id,
            "format": format_name,
            "raw": filename,
            "bbox": {
                "west": bbox.west,
                "south": bbox.south,
                "east": bbox.east,
                "north": bbox.north,
            },
            "metadata": metadata,
        }
        _write_manifest(snapshot_dir / "manifest.json", manifest)
        return MapArtifact(path=path, format=format_name, bbox=bbox, metadata=metadata)
