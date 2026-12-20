"""道路配置与默认参数。

承接 YAML 的 road 段，统一地图来源、匹配窗口、观测时间与行程门限、噪声和诊断参数。默认关闭，时间单位为秒，距离单位为米。
"""

from __future__ import annotations

from dataclasses import dataclass, fields
import math

from .road_types import BoundingBox


@dataclass(frozen=True)
class RoadConfig:
    enabled: bool = False
    constraint_enable: bool = True
    display_match_enable: bool = True
    display_interval_s: float = 0.5
    gnss_noise_adapt_enable: bool = False
    source: str = "overpass"
    map_mode: str = "auto"
    local_path: str = ""
    bbox: BoundingBox | None = None
    place: str = ""
    cache_dir: str = "road_data"
    snapshot_id: str = ""
    cache_max_age_days: int = 30
    overpass_url: str = "https://overpass-api.de/api/interpreter"
    query_timeout_s: int = 60
    query_max_retries: int = 2
    auto_buffer_m: int = 1000
    prefetch_radius_m: int = 2000
    prefetch_margin_m: int = 300
    network_type: str = "drive"
    matcher: str = "hmm"
    match_interval_s: float = 0.5
    candidate_k: int = 8
    min_radius_m: float = 15.0
    max_radius_m: float = 100.0
    match_position_sigma_m: float = 10.0
    match_heading_sigma_deg: float = 20.0
    transition_model: str = "distance_diff"
    transition_beta_m: float = 20.0
    routing_bound_m: float = 1000.0
    max_speed_mps: float = 55.0
    reverse_tolerance_m: float = 2.0
    stop_reverse_tolerance_m: float = 5.0
    continuation_max_angle_deg: float = 15.0
    continuation_max_position_gap_m: float = 5.0
    opposite_switch_min_displacement_m: float = 2.0
    geometry_conflict_margin_m: float = 5.0
    window_size: int = 16
    ubodt_enable: bool = True
    min_match_streak: int = 3
    min_log_score_gap: float = 2.0
    max_gap_s: float = 5.0
    heading_enable: bool = True
    lateral_enable: bool = True
    lateral_mode: str = "boundary"
    heading_interval_s: float = 1.0
    lateral_interval_s: float = 2.0
    heading_min_distance_m: float = 5.0
    lateral_min_distance_m: float = 10.0
    warmup_lc: int = 1
    warmup_tc: int = 30
    min_speed_mps: float = 3.0
    min_straight_length_m: float = 15.0
    max_heading_diff_deg: float = 20.0
    turn_window_s: float = 2.0
    max_turn_angle_deg: float = 15.0
    resume_turn_angle_deg: float = 5.0
    resume_yaw_rate_deg_s: float = 3.0
    resume_straight_samples: int = 3
    max_yaw_rate_deg_s: float = 10.0
    junction_guard_m: float = 15.0
    map_position_std_m: float = 2.0
    width_std_m: float = 2.0
    default_lane_width_m: float = 3.5
    estimate_missing_width: bool = False
    heading_std_deg: float = 3.0
    weak_heading_std_deg: float = 10.0
    nis_gate_1d: float = 6.63
    nis_gate_2d: float = 9.21
    diagnostics_enable: bool = False
    matched_track_path: str = ""
    diagnostics_path: str = ""

    def __post_init__(self) -> None:
        if self.gnss_noise_adapt_enable:
            raise ValueError(
                "road.gnss_noise_adapt_enable is reserved and must be false"
            )

    @classmethod
    def from_config(cls, config: dict) -> RoadConfig:
        from src.utility.config_loader import _parse_bool

        section = config.get("road", {})
        if not isinstance(section, dict):
            raise ValueError("road must be a mapping")
        enabled = _parse_bool(section.get("enabled", False), "road.enabled")
        if "gnss_noise_adapt_enable" in section and _parse_bool(
            section["gnss_noise_adapt_enable"], "road.gnss_noise_adapt_enable"
        ):
            raise ValueError(
                "road.gnss_noise_adapt_enable is reserved and must be false"
            )
        if not enabled:
            return cls()

        values = dict(section)
        known = {field.name: field.default for field in fields(cls)}
        for key, value in values.items():
            if key not in known:
                raise ValueError(f"unknown road.{key}")
            default = known[key]
            if isinstance(default, bool):
                values[key] = _parse_bool(value, f"road.{key}")
            elif key == "bbox":
                if value is None:
                    continue
                if (not isinstance(value, (tuple, list)) or len(value) != 4
                        or not all(type(v) in (int, float) and math.isfinite(v) for v in value)):
                    raise ValueError("road.bbox requires [west, south, east, north]")
                west, south, east, north = value
                if not (-180 <= west < east <= 180 and -90 <= south < north <= 90):
                    raise ValueError("invalid road.bbox bounds")
                values[key] = BoundingBox(*value)
            elif isinstance(default, str):
                if not isinstance(value, str):
                    raise ValueError(f"road.{key} must be a string")
            elif isinstance(default, int) and type(value) is not int:
                raise ValueError(f"road.{key} must be an integer")
            elif type(value) not in (float, int) or not math.isfinite(value) or value < 0:
                raise ValueError(f"road.{key} must be finite and nonnegative")

        road = cls(**values)
        for key, choices in {
            "source": ("overpass", "osmnx", "local"),
            "map_mode": ("auto", "offline", "online"),
            "matcher": ("nearest", "hmm"),
            "transition_model": ("distance_diff", "fmm_ratio"),
            "lateral_mode": ("boundary", "centerline"),
        }.items():
            if getattr(road, key) not in choices:
                raise ValueError(f"road.{key} must be one of {choices}")
        if road.match_interval_s <= 0 or road.max_gap_s <= road.match_interval_s:
            raise ValueError("require 0 < road.match_interval_s < road.max_gap_s")
        if road.display_interval_s <= 0:
            raise ValueError("road.display_interval_s must be positive")
        for key in ("heading_interval_s", "lateral_interval_s"):
            if getattr(road, key) < road.match_interval_s:
                raise ValueError(f"road.{key} must be >= road.match_interval_s")
        if not 1 <= road.min_match_streak <= road.window_size:
            raise ValueError("require 1 <= road.min_match_streak <= road.window_size")
        for key in ("map_position_std_m", "heading_std_deg", "weak_heading_std_deg",
                    "candidate_k", "transition_beta_m", "match_position_sigma_m",
                    "match_heading_sigma_deg", "nis_gate_1d", "nis_gate_2d",
                    "default_lane_width_m", "turn_window_s", "max_turn_angle_deg",
                    "max_yaw_rate_deg_s", "continuation_max_angle_deg",
                    "continuation_max_position_gap_m",
                    "geometry_conflict_margin_m"):
            if getattr(road, key) <= 0:
                raise ValueError(f"road.{key} must be positive")
        if road.stop_reverse_tolerance_m < road.reverse_tolerance_m:
            raise ValueError(
                "road.stop_reverse_tolerance_m must be >= road.reverse_tolerance_m"
            )
        if road.opposite_switch_min_displacement_m < 0:
            raise ValueError(
                "road.opposite_switch_min_displacement_m must be nonnegative"
            )
        if not 0 <= road.resume_turn_angle_deg < road.max_turn_angle_deg:
            raise ValueError(
                "road.resume_turn_angle_deg must be >= 0 and < road.max_turn_angle_deg"
            )
        if not 0 <= road.resume_yaw_rate_deg_s < road.max_yaw_rate_deg_s:
            raise ValueError(
                "road.resume_yaw_rate_deg_s must be >= 0 and < road.max_yaw_rate_deg_s"
            )
        if road.resume_straight_samples < 1:
            raise ValueError("road.resume_straight_samples must be positive")
        return road
