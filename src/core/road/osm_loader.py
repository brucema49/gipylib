"""地图导入与规范化。

读取 OSM XML、PBF、GraphML 和 GMNS，按机动车通行规则统一节点、单行方向、几何和转向关系，再交给建图模块。
"""

from pathlib import Path

from .road_config import RoadConfig
from .road_types import MapArtifact, RoadGraph


def load_network(artifact: MapArtifact, config: RoadConfig) -> RoadGraph:
    raise NotImplementedError("待实现地图解析和路网规范化")


def convert_gmns(path: Path, output_dir: Path) -> None:
    raise NotImplementedError("待实现 OSM2GMNS 文件转换")
