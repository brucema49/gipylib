"""道路局部几何。

复用 INS 地球参数完成 WGS84、ECEF 与局部 ENU 转换。计算折线投影、沿边里程、带符号横距、切线、曲率和有效宽度。
"""

from __future__ import annotations

from dataclasses import dataclass
from typing import Sequence

import numpy as np

from .road_types import EastNorth, Projection


@dataclass(frozen=True)
class RoadFrame:
    origin_e: np.ndarray
    ecef_to_enu: np.ndarray

    @classmethod
    def from_llh(cls, lat_rad: float, lon_rad: float, h_m: float) -> RoadFrame:
        raise NotImplementedError("待实现 ECEF 到局部 ENU 的基准构造")


def project_polyline(p_en: EastNorth, vertices_en: Sequence[EastNorth]) -> Projection:
    raise NotImplementedError("待实现点到道路折线投影")
