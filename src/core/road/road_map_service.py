"""地图服务与快照发布。

协调缓存、查询、导入和后台预取。在历元边界发布同一版本的路网、坐标基准、空间索引和路由器，避免 IMU 解算等待网络。
"""
from __future__ import annotations

from concurrent.futures import Future, ThreadPoolExecutor
from datetime import datetime, timezone
import logging
import math
from pathlib import Path
import threading

from src.core.ins.earth_param import ecef2llh
from .candidate_search import CandidateSearch
from .osm_query import OsmQuery
from .road_cache import RoadCache
from .road_config import RoadConfig
from .road_geometry import RoadFrame
from .road_routing import RoadRouter
from .road_types import BoundingBox, MapArtifact, RoadMapSnapshot
from .osm_loader import load_network
from .ubodt import Ubodt


_PROJECT_ROOT = Path(__file__).resolve().parents[3]
_LOGGER = logging.getLogger(__name__)
_UBODT_MAX_EDGES = 1000
_UBODT_MAX_NODES = 1000


def _resolve_project_path(value: str | Path) -> Path:
    path = Path(value).expanduser()
    return path if path.is_absolute() else _PROJECT_ROOT / path


def _format_from_local_path(path: Path) -> str:
    name = path.name.lower()
    if path.is_dir():
        return "gmns"
    if name.endswith(".osm.pbf") or path.suffix.lower() == ".pbf":
        return "pbf"
    return {
        ".osm": "osm",
        ".xml": "osm",
        ".graphml": "graphml",
        ".gmns": "gmns",
        ".csv": "gmns",
    }.get(path.suffix.lower(), path.suffix.lower().lstrip(".") or "unknown")


class RoadMapService:
    def __init__(self, config: RoadConfig):
        self.config = config
        self._cache = RoadCache(Path(config.cache_dir))
        self._query = OsmQuery(config)
        self._active: RoadMapSnapshot | None = None
        self._closed = False
        self._state_lock = threading.RLock()
        self._prefetch_executor: ThreadPoolExecutor | None = None
        self._prefetch_futures: dict[tuple[float, float, float, float], Future] = {}
        self._prefetch_generation = 0

    def open(self) -> None:
        self._cancel_prefetch()
        with self._state_lock:
            self._closed = False
            self._active = None
            self._prefetch_generation += 1
            generation = self._prefetch_generation
        if not self.config.enabled:
            return
        if self.config.source == "local":
            if (self.config.snapshot_id and self.config.map_mode == "offline"
                    and self._open_fixed_snapshot(generation)):
                return
            if self.config.local_path:
                self._open_local(generation)
            elif self.config.snapshot_id:
                self._open_fixed_snapshot(generation)
            return

        if self.config.snapshot_id and self._open_fixed_snapshot(generation):
            return

        bbox = self.config.bbox
        if bbox is None:
            return
        if self.config.map_mode == "offline":
            artifact = self._find_cached_artifact(bbox)
            if artifact is not None:
                self._open_artifact_for_generation(artifact, generation)
            return
        if self.config.map_mode in ("auto", "online"):
            self._schedule_prefetch(bbox, bbox)

    def request_coverage(self, bbox: BoundingBox) -> None:
        with self._state_lock:
            if self._closed or not self.config.enabled:
                return
            generation = self._prefetch_generation
        if self.config.snapshot_id and self._open_fixed_snapshot(generation):
            return
        if self.config.source == "local":
            with self._state_lock:
                active = self._active
            if active is None:
                if self.config.local_path:
                    self._open_local(generation)
            return
        if self.config.map_mode == "offline":
            return
        if self.config.map_mode in ("auto", "online"):
            artifact = self._find_cached_artifact(bbox)
            if artifact is not None:
                self._open_artifact_for_generation(artifact, generation)
                return
        artifact = self._query.fetch(bbox)
        self._open_artifact_for_generation(artifact, generation)

    def ensure_coverage(self, pos_e) -> None:
        """Schedule a deduplicated map prefetch without blocking the caller."""
        if (not self.config.enabled or self.config.map_mode not in ("auto", "online")
                or self.config.source == "local" or self.config.snapshot_id):
            return
        try:
            lon_deg, lat_deg, bbox = self._prefetch_location(pos_e)
        except (TypeError, ValueError, OverflowError):
            return

        with self._state_lock:
            if self._closed:
                return
            active = self._active
            if (active is not None
                    and self._inside_active_margin(active.graph.bbox, lon_deg, lat_deg)):
                return
        point_bbox = BoundingBox(lon_deg, lat_deg, lon_deg, lat_deg)
        self._schedule_prefetch(bbox, point_bbox)

    def snapshot(self) -> RoadMapSnapshot | None:
        with self._state_lock:
            return None if self._closed else self._active

    def close(self) -> None:
        self._cancel_prefetch(close=True)

    def _cancel_prefetch(self, *, close: bool = False) -> None:
        with self._state_lock:
            self._prefetch_generation += 1
            if close:
                self._closed = True
                self._active = None
            executor = self._prefetch_executor
            self._prefetch_executor = None
            self._prefetch_futures.clear()
        if executor is not None:
            try:
                executor.shutdown(wait=False, cancel_futures=True)
            except TypeError:
                executor.shutdown(wait=False)

    def _open_fixed_snapshot(self, generation: int | None = None) -> bool:
        snapshot_id = str(self.config.snapshot_id).strip()
        if not snapshot_id:
            return False
        try:
            graph = self._cache.load_graph(snapshot_id)
        except (FileNotFoundError, OSError, ValueError):
            return False
        self._publish(graph, generation=generation)
        return True

    def _open_local(self, generation: int | None = None) -> None:
        local_path = str(self.config.local_path).strip()
        if not local_path:
            raise ValueError("road.local_path is required when road.source=local")
        path = _resolve_project_path(local_path)
        if not path.is_file() and not path.is_dir():
            raise FileNotFoundError(f"local OSM map not found: {path}")
        if self.config.bbox is None:
            raise ValueError("road.bbox is required for a local map")
        artifact = MapArtifact(
            path=path,
            format=_format_from_local_path(path),
            bbox=self.config.bbox,
            metadata={
                "source": "local",
                "snapshot_id": self.config.snapshot_id,
            },
        )
        # Keep this call explicit: local/offline startup must not go through
        # the network query path or wait for a background prefetch.
        self._open_artifact_for_generation(artifact, generation)

    def _open_artifact(self, artifact: MapArtifact) -> None:
        self._open_artifact_for_generation(artifact, None)

    def _open_artifact_for_generation(
        self, artifact: MapArtifact, generation: int | None
    ) -> None:
        if not self._artifact_matches_snapshot(artifact):
            return
        if artifact.format == "sqlite" or artifact.path.suffix.lower() == ".sqlite":
            snapshot_id = artifact.metadata.get("snapshot_id") or self.config.snapshot_id
            if not snapshot_id:
                raise ValueError("cached graph artifact has no snapshot_id")
            graph = self._cache.load_graph(snapshot_id)
        else:
            graph = load_network(artifact, self.config)
        if artifact.format != "sqlite":
            self._cache.save_graph(graph)
        self._publish(graph, generation=generation)

    def _schedule_prefetch(
        self, bbox: BoundingBox, cache_bbox: BoundingBox
    ) -> None:
        key = tuple(round(value, 9) for value in (
            bbox.west, bbox.south, bbox.east, bbox.north,
        ))
        with self._state_lock:
            if self._closed or not self.config.enabled:
                return
            # A single worker is not enough to enforce this contract: a
            # ThreadPoolExecutor may queue arbitrarily many different bboxes.
            # Keep one Future as the admission token and let the next navigation
            # epoch retry after it has completed.
            if self._prefetch_futures:
                return
            if self._prefetch_executor is None:
                self._prefetch_executor = ThreadPoolExecutor(
                    max_workers=1, thread_name_prefix="road-prefetch"
                )
            executor = self._prefetch_executor
            generation = self._prefetch_generation
            try:
                future = executor.submit(
                    self._run_prefetch, bbox, cache_bbox, generation
                )
            except RuntimeError:
                return
            self._prefetch_futures[key] = future
            future.add_done_callback(
                lambda done: self._finish_prefetch(done, key, generation)
            )

    def _run_prefetch(
        self, bbox: BoundingBox, cache_bbox: BoundingBox, generation: int
    ) -> None:
        artifact = self._find_cached_artifact(cache_bbox)
        if artifact is None:
            artifact = self._query.fetch(bbox)
        with self._state_lock:
            if self._closed or generation != self._prefetch_generation:
                return
        self._open_artifact_for_generation(artifact, generation)

    def _finish_prefetch(
        self,
        future: Future,
        key: tuple[float, float, float, float],
        generation: int,
    ) -> None:
        try:
            future.result()
        except BaseException:
            _LOGGER.warning("road map prefetch failed", exc_info=True)
        finally:
            with self._state_lock:
                if generation == self._prefetch_generation:
                    self._prefetch_futures.pop(key, None)

    def _prefetch_location(self, pos_e) -> tuple[float, float, BoundingBox]:
        lat_rad, lon_rad, _ = ecef2llh(pos_e)
        if not all(math.isfinite(value) for value in (lat_rad, lon_rad)):
            raise ValueError("road prefetch position must be finite")
        radius_m = max(0.0, float(self.config.prefetch_radius_m))
        lat_deg = math.degrees(lat_rad)
        lon_deg = math.degrees(lon_rad)
        lat_delta = radius_m / 110574.0
        longitude_scale = max(1e-6, abs(math.cos(lat_rad)))
        lon_delta = radius_m / (111320.0 * longitude_scale)
        west = max(-180.0, lon_deg - lon_delta)
        east = min(180.0, lon_deg + lon_delta)
        south = max(-90.0, lat_deg - lat_delta)
        north = min(90.0, lat_deg + lat_delta)
        if not west < east or not south < north:
            raise ValueError("road prefetch position is outside a valid bbox")
        return lon_deg, lat_deg, BoundingBox(west, south, east, north)

    def _prefetch_bbox(self, pos_e) -> BoundingBox:
        return self._prefetch_location(pos_e)[2]

    def _inside_active_margin(
        self, active: BoundingBox, lon_deg: float, lat_deg: float
    ) -> bool:
        margin_m = max(0.0, float(self.config.prefetch_margin_m))
        lat_margin = margin_m / 110574.0
        center_lat = math.radians((active.south + active.north) / 2.0)
        lon_margin = margin_m / (111320.0 * max(1e-6, abs(math.cos(center_lat))))
        return (
            active.west + lon_margin <= lon_deg <= active.east - lon_margin
            and active.south + lat_margin <= lat_deg <= active.north - lat_margin
        )

    def _publish(self, graph, *, generation: int | None = None) -> None:
        bbox = graph.bbox
        if not all(math.isfinite(value) for value in (
            bbox.west, bbox.south, bbox.east, bbox.north,
        )):
            raise ValueError("road graph has an invalid bbox")
        expected_snapshot = str(self.config.snapshot_id).strip()
        if expected_snapshot and graph.snapshot_id != expected_snapshot:
            raise ValueError("road graph snapshot_id does not match configured snapshot_id")
        frame = RoadFrame.from_llh(
            math.radians((bbox.south + bbox.north) / 2.0),
            math.radians((bbox.west + bbox.east) / 2.0),
            0.0,
        )
        search = CandidateSearch(graph, frame, self.config)
        table = None
        if self._should_build_ubodt(graph):
            table = Ubodt.build(graph, self.config.routing_bound_m)
        router = RoadRouter(
            graph,
            table,
            reverse_tolerance_m=self.config.reverse_tolerance_m,
        )
        # Publish only after every read-only consumer has been constructed so
        # callers never observe a graph without its matching index/router pair.
        with self._state_lock:
            if (not self._closed
                    and (generation is None or generation == self._prefetch_generation)):
                self._active = RoadMapSnapshot(
                    graph=graph, frame=frame, search=search, router=router
                )

    def _should_build_ubodt(self, graph) -> bool:
        if not bool(getattr(self.config, "ubodt_enable", False)):
            return False
        if len(graph.edges) > _UBODT_MAX_EDGES or len(graph.nodes) > _UBODT_MAX_NODES:
            return False
        try:
            bound = float(self.config.routing_bound_m)
        except (TypeError, ValueError):
            return False
        return math.isfinite(bound) and bound >= 0.0

    def _artifact_matches_snapshot(self, artifact: MapArtifact) -> bool:
        expected = str(self.config.snapshot_id).strip()
        return not expected or artifact.metadata.get("snapshot_id") == expected

    def _find_cached_artifact(self, bbox: BoundingBox) -> MapArtifact | None:
        try:
            artifact = self._cache.find(bbox)
        except (OSError, ValueError, TypeError):
            return None
        if artifact is None or not self._artifact_matches_snapshot(artifact):
            return None
        return artifact if self._artifact_is_fresh(artifact) else None

    def _artifact_is_fresh(self, artifact: MapArtifact) -> bool:
        stamp = artifact.metadata.get("retrieved_at") or artifact.metadata.get("created_at")
        if not stamp:
            return True
        try:
            created = datetime.fromisoformat(stamp.replace("Z", "+00:00"))
        except (TypeError, ValueError):
            return False
        if created.tzinfo is None:
            created = created.replace(tzinfo=timezone.utc)
        age_s = (datetime.now(timezone.utc) - created).total_seconds()
        return age_s <= max(0, self.config.cache_max_age_days) * 86400
