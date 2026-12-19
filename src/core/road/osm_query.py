"""OSM 区域查询。

按 WGS84 范围请求 Overpass 或 OSMnx，负责分块、坐标顺序转换、超时和退避。向加载器返回可追溯的原始地图文件。
"""

from .road_config import RoadConfig
from .road_types import BoundingBox, MapArtifact


class OsmQuery:
    def __init__(self, config: RoadConfig):
        self.config = config

    def fetch(self, bbox: BoundingBox) -> MapArtifact:
        raise NotImplementedError("待实现 OSM 区域下载")
