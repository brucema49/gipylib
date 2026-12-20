"""路网匹配与滤波诊断。

关联地图版本、候选分数、拒绝原因、分行新息和耗时，分别统计匹配、各行接受和实际滤波注入次数。
"""
from __future__ import annotations

import csv
import json
import math
import os
from pathlib import Path

from .road_config import RoadConfig
from .road_types import RoadConstraintResult, RoadMeasurement, RoadRow


_JSONL_USERS: dict[str, int] = {}


def _diagnostics_enabled(config, path: str) -> bool:
    """Return the explicit diagnostic switch, with light-test compatibility."""

    value = getattr(config, "diagnostics_enable", None)
    return bool(path) and (bool(value) if value is not None else True)


def _canonical_output_path(value) -> str:
    try:
        return str(Path(str(value)).expanduser().resolve()).casefold()
    except (OSError, RuntimeError, ValueError):
        return os.path.normcase(os.path.abspath(os.path.normpath(str(value))))


def _same_output_path(left, right) -> bool:
    if not str(left or "").strip() or not str(right or "").strip():
        return False
    return _canonical_output_path(left) == _canonical_output_path(right)


def _validate_output_paths(config) -> None:
    """Reject a diagnostic JSONL and display CSV sharing one file."""

    diagnostics_path = str(getattr(config, "diagnostics_path", "") or "").strip()
    track_path = str(getattr(config, "matched_track_path", "") or "").strip()
    if (
        not bool(getattr(config, "enabled", True))
        or not bool(getattr(config, "display_match_enable", True))
        or not _diagnostics_enabled(config, diagnostics_path)
        or not track_path
        or not _same_output_path(diagnostics_path, track_path)
    ):
        return
    raise ValueError(
        "road.diagnostics_path and road.matched_track_path must refer to "
        "different files when both outputs are enabled"
    )


def _open_jsonl(path: Path):
    """Open JSONL once per run; same-path live owners append safely."""

    key = _canonical_output_path(path)
    mode = "a" if _JSONL_USERS.get(key, 0) else "w"
    stream = path.open(mode, encoding="utf-8")
    _JSONL_USERS[key] = _JSONL_USERS.get(key, 0) + 1
    return stream, key


def _close_jsonl(stream, key: str | None) -> None:
    try:
        stream.close()
    finally:
        if key is not None:
            users = _JSONL_USERS.get(key, 0)
            if users <= 1:
                _JSONL_USERS.pop(key, None)
            else:
                _JSONL_USERS[key] = users - 1


def _append_jsonl(stream, line: str) -> None:
    stream.seek(0, 2)
    stream.write(line)
    stream.flush()


class RoadDiagnostics:
    def __init__(self, config: RoadConfig):
        _validate_output_paths(config)
        self.config = config
        self._jsonl = None
        self._jsonl_key = None
        self._track = None
        diagnostics_path = str(getattr(config, "diagnostics_path", "") or "")
        track_path = str(getattr(config, "matched_track_path", "") or "")
        # New configurations reserve matched_track_path for RoadDisplayMatcher.
        # Keep the old lightweight test/config shape working when the new
        # display flag is absent, but never let a real RoadConfig constraint
        # instance own the display CSV.
        self._legacy_track = bool(
            track_path and not hasattr(config, "display_match_enable"))
        if _diagnostics_enabled(config, diagnostics_path):
            path = Path(diagnostics_path)
            path.parent.mkdir(parents=True, exist_ok=True)
            # A live same-path owner appends; after all owners close, the
            # next replay starts fresh in _open_jsonl.
            self._jsonl, self._jsonl_key = _open_jsonl(path)
        if self._legacy_track:
            path = Path(track_path)
            # Old SimpleNamespace-only callers used this path as a minimal
            # track sink. Never take ownership of an existing display file.
            if not path.exists():
                path.parent.mkdir(parents=True, exist_ok=True)
                self._track = path.open("w", newline="", encoding="utf-8")
                self._track_writer = csv.writer(self._track)
                self._track_writer.writerow([
                    "timestamp", "status", "edge_id", "lon_deg", "lat_deg",
                    "signed_lateral_m",
                ])
            else:
                self._track_writer = None
        else:
            self._track_writer = None

    def record(
        self,
        measurement: RoadMeasurement,
        result: RoadConstraintResult | None,
        accepted_rows: tuple[RoadRow, ...],
        elapsed_s: float,
        phase: str = "pre_gnss_constraint",
    ) -> None:
        match = measurement.match
        candidate = getattr(match, "candidate", None)
        projection = getattr(candidate, "projection", None)
        edge_id = getattr(candidate, "edge_id", None)
        reasons = _unique_strings(
            tuple(getattr(measurement, "reasons", ()))
            + tuple(getattr(result, "reasons", ()) if result is not None else ())
        )
        record = {
            "phase": str(phase),
            "timestamp": _finite(getattr(measurement, "timestamp", None)),
            "status": getattr(match, "status", None),
            "snapshot_id": getattr(match, "snapshot_id", None),
            "edge_id": edge_id,
            "eligible_rows": list(getattr(measurement, "eligible_rows", ())),
            "accepted_rows": list(accepted_rows),
            "reasons": list(reasons),
            "signed_lateral_m": _finite(
                getattr(projection, "signed_lateral_m", None)),
            "heading_rad": _finite(getattr(candidate, "heading_rad", None)),
            "NIS": _finite(getattr(result, "nis", None)
                           if result is not None else None),
            "elapsed_s": _finite(elapsed_s),
            "candidate_count": getattr(match, "candidate_count", None),
            "log_score": _finite(getattr(match, "log_score", None)),
            "score_gap": _finite(getattr(match, "score_gap", None)),
            "direction_gap": _finite(getattr(match, "direction_gap", None)),
            "streak": getattr(match, "streak", None),
            "path_edge_ids": list(getattr(match, "path_edge_ids", ())),
            "runner_up_edge_id": getattr(match, "runner_up_edge_id", None),
            "runner_up_offset_m": _finite(
                getattr(match, "runner_up_offset_m", None)),
            "runner_up_distance_m": _finite(
                getattr(match, "runner_up_distance_m", None)),
            "runner_up_reachable": getattr(match, "runner_up_reachable", None),
            "search_radius_m": _finite(getattr(match, "search_radius_m", None)),
            "restart_reason": str(
                getattr(match, "restart_reason", "") or ""),
        }
        for name in (
            "turn_angle_deg", "yaw_rate_deg_s", "heading_diff_deg",
            "heading_blocked", "straight_samples",
        ):
            value = _optional_attr(measurement, result, match, candidate, name=name)
            if name == "heading_blocked":
                record[name] = None if value is None else bool(value)
            elif name == "straight_samples":
                try:
                    record[name] = None if value is None else int(value)
                except (TypeError, ValueError):
                    record[name] = None
            else:
                record[name] = _finite(value)
        if self._jsonl is not None:
            _append_jsonl(self._jsonl, json.dumps(
                _json_safe(record), ensure_ascii=False, allow_nan=False) + "\n")

        if self._track_writer is not None:
            lon = lat = None
            q_lonlat = getattr(candidate, "q_lonlat", None)
            if q_lonlat is not None and len(q_lonlat) >= 2:
                lon, lat = (_finite(q_lonlat[0]), _finite(q_lonlat[1]))
            self._track_writer.writerow([
                record["timestamp"], record["status"], edge_id,
                lon, lat, record["signed_lateral_m"],
            ])
            self._track.flush()

    def close(self) -> None:
        if self._jsonl is not None:
            _close_jsonl(self._jsonl, self._jsonl_key)
            self._jsonl = None
            self._jsonl_key = None
        if self._track is not None:
            self._track.close()
            self._track = None


def _finite(value):
    if value is None:
        return None
    try:
        value = float(value)
    except (TypeError, ValueError):
        return None
    return value if math.isfinite(value) else None


def _unique_strings(values):
    result = []
    for value in values:
        value = str(value)
        if value not in result:
            result.append(value)
    return tuple(result)


def _optional_attr(*objects, name):
    for obj in objects:
        if obj is None:
            continue
        value = getattr(obj, name, None)
        if value is not None:
            return value
    return None


def _json_safe(value):
    if value is None or isinstance(value, (str, bool, int)):
        return value
    if isinstance(value, float):
        return value if math.isfinite(value) else None
    if isinstance(value, dict):
        return {str(key): _json_safe(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(item) for item in value]
    return _finite(value)
