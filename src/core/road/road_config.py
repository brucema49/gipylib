"""道路配置与默认参数。

承接 YAML 的 road 段，统一地图来源、匹配窗口、观测时间与行程门限、噪声和诊断参数。默认关闭，时间单位为秒，距离单位为米。
"""

from __future__ import annotations

from dataclasses import dataclass

from .road_types import BoundingBox


@dataclass(frozen=True)
class RoadConfig:
    enabled: bool = False
    source: str = "overpass"
    map_mode: str = "auto"
    local_path: str = ""
    bbox: BoundingBox | None = None
    place: str = ""
    cache_dir: str = "data/road_cache"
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
    max_yaw_rate_deg_s: float = 10.0
    junction_guard_m: float = 15.0
    map_position_std_m: float = 2.0
    width_std_m: float = 2.0
    default_lane_width_m: float = 3.5
    heading_std_deg: float = 3.0
    weak_heading_std_deg: float = 10.0
    nis_gate_1d: float = 6.63
    nis_gate_2d: float = 9.21
    diagnostics_enable: bool = False
    matched_track_path: str = ""
    diagnostics_path: str = ""

    @classmethod
    def from_config(cls, config: dict) -> RoadConfig:
        raise NotImplementedError("待实现 road 配置解析和字段校验")
