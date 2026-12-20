# OSM 地图辅助组合导航实施规划

**目标**　在 GInsStream 中增加 OSM 路网在线查询、离线路网缓存、基于 FMM/HMM 的路网匹配、匹配轨迹重建及道路横向位置/航向伪量测更新，支持 LC 与 TC（SPP/RTD/RTK-TC）。

**总体架构**　以 `src/core/road/` 为独立路网算法包。地图下载、解析、拓扑、候选投影、最短路径、HMM 匹配、观测构造和道路约束管理均在该包实现。GNSS 更新前，`src/stream` 依据运动约束处理后的 INS 状态生成道路伪观测。GNSS 更新完成后，输出端用本历元最终导航解单独执行路网匹配，生成地图显示轨迹。复用本项目的 ECEF 机械编排、误差状态滤波、运动约束调度和日志接口，`tools/fmm/` 作为算法及结果对照的参考源码。

**技术栈**　Python、NumPy、Shapely 2.x（空间索引）、SQLite、OSMnx 2.x（地图获取/图数据互操作）、OSM2GMNS（可选的 OSM/GMNS 转换）。以 Windows Python 环境为实施与验证目标，依赖版本须在实施时根据项目实际 Python 版本和 wheel 可用性锁定。

**规划依据**　[车载组合导航与 OSM 融合调研及公式推导（共享对话）](https://chatgpt.com/share/6b266bd0-f7c0-83ec-9139-c8d8e25ee51e)、本仓库 `src/core/ins/`、`src/core/tc/`、`src/core/motion/` 以及 `tools/fmm/`。原文中的 ENU/真值减估计/RFU 模型在此按项目现行 ECEF/ψ-error/FRD 约定修正。

> 本次修订规定后续实现的目标时序。现有 `SensorData.road` 中的 `match` 属于约束前的道路关联。最终显示匹配、累计转角门控和 GNSS 噪声调节须按下述方案另行实施和验收。

## 一、功能范围与总体数据流

- 在线查询指定经纬度范围、轨迹覆盖区域或当前位置附近的可通行道路，支持启动前下载和运行期间后台预取。
- 从本地 OSM XML、PBF、OSMnx GraphML、GMNS 节点/路段 CSV 导入道路；统一为项目自己的有向路网结构并缓存，支持断网解算。
- 点到道路折线的候选搜索、局部方向计算、HMM/Viterbi 路段推断、FMM 上界最短路径查表优化、历史路径回溯和匹配轨迹输出。
- 实时/顺序后处理导航使用当前及历史历元，允许无匹配状态。离线批量匹配可使用全轨迹回溯，输出独立的道路匹配结果供分析。
- 道路航向、横向位置（道路边界软约束优先）作为独立开关的伪观测送入已有 EKF；地图不确定性、车道偏移和匹配可信度参与质量管理。
- OSM 是普通矢量道路地图，约束具有道路级精度。直线上的沿路位置、高程和具体车道无法由这些观测直接确定。

### 1.1 同历元处理顺序

**机械编排与误差传播 → 里程计优化 → NHC → 零速更新 → 路网约束 → GNSS 更新 → 路网匹配与地图显示**。箭头表示执行优先级。每个环节由开关、运动状态、观测是否到期和质量判据决定，跳过的环节直接传递当前状态。同一历元只判定一次动静状态。

```mermaid
flowchart TD
    A[IMU 机械编排与协方差传播] --> B{运动状态}
    B -->|运动| C[有效里程计前向速度更新]
    C --> D[NHC 侧向及垂向速度约束]
    B -->|静止| E[按需执行 ZUPT 和 ZARU]
    B -->|未确定| F[汇总普通运动约束反馈]
    D --> F
    E --> F
    F --> G[按需关联局部道路并约束 INS]
    M[只读路网快照] -.-> G
    G --> H{本历元有可用 GNSS 观测}
    H -->|有| I[LC 或 TC 更新及反馈]
    H -->|无或被拒| J[保留当前导航解]
    I --> K[冻结最终导航状态及协方差]
    J --> K
    K --> L[输出原始导航解]
    K --> N[按需执行最终路网匹配]
    M -.-> N
    N --> O[车道或道路显示轨迹]
```

普通运动约束参考 `E:\program_project\python\gipylib-plus\src\core\motion\`。其中 `motion_manager.py` 的 `apply_constraints` 按动静分支选择观测，`_build_nhc_odometer` 分别检查前向速度和虚拟 NHC，`odometer_observation.py`、`vehicle_extrinsics.py` 提供观测与车辆参考点处理思路。参考项目的 `measurement_update_order.py` 管理 AI 速度与 GNSS 的先后，本项目的道路处理顺序由本节统一规定。

| 状态 | 本历元可执行的更新 | 跳过条件 |
|---|---|---|
| 运动 | 有效里程计先约束前向速度，随后 NHC 独立约束侧向和垂向。之后按行检查道路约束 | 里程计缺测或过期时 NHC 仍可执行。已由其他来源约束的同一速度分量去重。运动分支跳过 ZUPT/ZARU |
| 静止 | 按各自开关和抽取周期执行 ZUPT，满足零角速率条件时可叠加 ZARU | 跳过里程计速度更新、NHC 和道路伪观测。丢弃已过期轮速，起步后重建直行稳定计数 |
| 动静未确定 | 保留传播结果，等待有效的 GNSS 更新 | 暂停依赖动静判定的伪观测。NHC 未到期或被拒绝并不代表静止 |

### 1.2 两种路网用途与数据边界

| 环节 | 使用状态 | 产物和用途 |
|---|---|---|
| GNSS 前的路网约束 | 已融合本历元有效普通运动约束的 INS 位置、姿态、速度和协方差 | 局部候选关联确定当前可用的道路切线、法向和边界。通过门控的横向、航向行进入 EKF，反馈后得到 GNSS 更新的先验 |
| GNSS 后的路网匹配 | GNSS 更新、抗差重试和最终反馈全部结束后冻结的最优可用导航解 | 独立进行 HMM/FMM 路段与行驶方向判定，生成面向地图的显示坐标、路径、置信度和来源标记。显示结果只进入输出端 |

两端可共享同一版本的拓扑、几何索引和只读路由表。各自持有匹配窗口、前驱、采样时间和连续性记录。显示端禁用或失败时，约束端仍能独立关联道路。仅开启显示时，直接使用普通组合导航解。显示点、车道偏移、全轨迹回溯结果均禁止写回 INS、P、约束端历史或 GNSS 噪声估计。

核心约束：地图后端导入后统一接口，禁止运行时通过 `tools/fmm` 的 CLI、SWIG Python 绑定、外部匹配服务来代替项目内算法。算法模块可参考 FMM 代码的几何和动态规划思路，维护本项目自己的类型、时序、质量门控及测试。地图下载与预处理不进入 100 Hz IMU 传播线程。功能默认关闭，老配置可直接运行。

## 二、需要下载的数据及查询接口

### 2.1 数据来源、接口选择和优先级

| 优先级/用途 | 数据源及接口 | 输入 / 返回 | 计划实现 |
|---|---|---|---|
| P0，内置自动查询 | [Overpass API](https://wiki.openstreetmap.org/wiki/Overpass_API)，默认 `https://overpass-api.de/api/interpreter` | POST Overpass QL，返回 OSM XML（node、way、relation） | `osm_query.py` 实现 bbox 查询、缓存、错误处理、后台预取；`osm_loader.py` 解析完整道路与转向关系 |
| P0，Python 路网查询与交换 | [OSMnx](https://github.com/gboeing/osmnx)，`ox.graph.graph_from_bbox` / `graph_from_point` / `graph_from_polygon` | 位置或多边形 → `MultiDiGraph`，WGS84 节点、道路折线及属性 | `osm_query.py` 支持 `source: osmnx`，调用公开接口；经 `osm_loader.py` 统一成内部有向图；GraphML 保存/导入 |
| P0，已有 XML 地图和可重复实验；P1，PBF | 本地 `.osm` / `.xml`（含 nodes/ways/relations）；[Geofabrik](https://download.geofabrik.de/) 区域 `.osm.pbf` | 目标省市/地区的数据快照 | XML 使用标准库解析；PBF 在第二阶段用可选 pyosmium 提取同样的节点/道路/关系，或使用 OSM2GMNS 转换为 CSV |
| P1，交通路网交换与对照 | [OSM2GMNS](https://github.com/jiawlu/OSM2GMNS) | `.osm/.xml/.pbf` → `node.csv`、`link.csv`（必要时移动关系及额外属性） | `osm_loader.py` 内封装转换及导入；保存原 OSM ID 与 WGS84 坐标，校验方向、几何、字段和转向信息 |
| 可选，地名查询 | [Nominatim Search API](https://nominatim.org/release-docs/latest/api/Search/)（或 OSMnx `geocoder.geocode_to_gdf`） | 城市/区县名称 → bounding box / polygon | 仅在以地名准备地图时查询；遵守[公共服务使用政策](https://operations.osmfoundation.org/policies/nominatim/)并缓存 |
| P1，算法公开对照数据 | [Newson & Krumm 2009 测试数据](https://www.microsoft.com/en-us/research/publication/hidden-markov-map-matching-noise-sparseness/)；`tools/fmm/test/data/` | GPS 时间序列、参考网络、参考道路路径 | 下载公开样例至实验数据目录，验证匹配路径及偏移、与参考 FMM 的一致性 |

[OSMnx API 参考](https://osmnx.readthedocs.io/en/stable/user-reference.html) 中 2.x 的 bbox 顺序为 `(west, south, east, north)`，而 Overpass QL bbox 顺序为 `(south, west, north, east)`。内部固定 `BoundingBox(west, south, east, north)`，统一 WGS84 十进制度，经纬度转换仅在接口边界发生。OSMnx 采用 `network_type='drive', simplify=False, retain_all=True, truncate_by_edge=True`，按配置扩充 `settings.useful_tags_way`；`io.save_graphml/load_graphml` 用于图交换，独立导入原始 XML 时可参考 `graph_from_xml`。后续道路方向从局部折线切线计算。

默认使用 Overpass 原始数据查询，便于同一快照保留 node/way/restriction relation；OSMnx 是内置的第二种查询后端，通过统一模型复用后续算法。OSMnx/GMNS 图若缺少转向关系或几何属性，需在元数据中明确缺失覆盖情况，限制路口约束置信度。GMNS 版本 1.x 与 0.x 接口存在差异，实施时优先 1.x `getNetFromFile(path, mode_types='auto', osm_link_attributes=[...])`、`outputNetToCSV(net, output_folder=...)`，按[公开 API](https://osm2gmns.readthedocs.io/en/stable/public-api.html)确定实际字段，避免合并复杂路口后丢失真实连接关系。无需下载瓦片、卫星影像、高精地图或全球地形数据。

### 2.2 必需道路矢量要素与请求内容

| 对象 | 必需字段 | 用途 |
|---|---|---|
| OSM node | `id, lat, lon`，节点标签（如 `barrier`） | 几何顶点、连接、通行检查 |
| OSM way | `id, nodes[]`（有序），`highway, oneway, junction, access, vehicle, motor_vehicle, motorcar` | 机动车过滤、方向、拓扑；保留原始折线 |
| 道路扩展属性 | `lanes, lanes:forward, lanes:backward, width, maxspeed, bridge, tunnel, layer, service, surface, name, ref` | 道路有效宽度估计、速度合理性、立交区分、质量评估 |
| OSM relation | `id, type=restriction, restriction*, except, members(type,ref,role)` | `from/via/to` 的禁止转向、唯一允许转向和适用车型；保留条件限制原始标签 |
| 数据快照元数据 | 数据源、查询范围、下载时间、OSM 数据时间（若可取得）、原始文件哈希、车型、过滤规则、CRS | 缓存复用、版本追踪、复现实验 |

第一版 Overpass 查询模板（`S,W,N,E` 为替换值，查询前按米扩展范围；实际实现采用 POST `data` 表单并将查询范围限制在可控大小）。

```overpass
[out:xml][timeout:60];
way["highway"](S,W,N,E)->.roads;
rel(bw.roads)["type"="restriction"]->.turns;
(.roads;.turns;);
(._;>>;);
out body;
```

递归获得完整 way 节点和关系成员，解析后按主要机动车路类、通行规则过滤，保留 `motorway/trunk/primary/secondary/tertiary/unclassified/residential/service` 及对应 link，按通行属性处理 `living_street`、`track` 等；排除行人专用、施工、禁车道路。必须处理 `oneway=yes/1/true/-1/no`、环岛及隐含单行规则，机动车专用权限优先于泛化权限。仅使用实际共享 node ID 建立连通关系，桥梁与隧道的几何交叉不能自动生成连接。`road_graph.py` 将 way 在首尾、不同可通行 way 的共享交点、限制关系 via-node 及道路属性变化处切分为有向边，边内保留完整形状节点；对自交环路保留重复节点对应的有效边，反向边保持几何和节点顺序一致。断裂引用、零长度几何、未知或不支持的条件/多 via-way 限制在质量标志中记录，未知限制附近暂停强约束；一期需支持 via-node 的 `no_*`/`only_*`，二期实现 via-way 和可解析条件限制。

### 2.3 自动查询、缓存和离线工作方式

- **启动准备**　显式 bbox 优先；后处理可根据输入轨迹粗略包围盒生成分块区域（轨迹仅在本地计算，服务端收到区域查询）。没有先验轨迹时，INS 初始化成功后以当前位置生成 bbox。建议地图范围在轨迹外加 1 km 缓冲，优先复用覆盖查询区的完整快照。不要上传逐历元定位序列。
- **在线/流式**　地图缺失或车辆距离覆盖边界小于 300 m 时，后台触发下一片预取（例如 2 km 半径，可配置），合并相邻区域、去重请求并限并发为 1。网络请求设置超时、重试和退避（429/超时/5xx），缓存已验证的数据；IMU 线程通过只读快照使用成功加载结果。下载中、失败、路网外均返回未匹配，继续当前导航；旧结果禁止直接作为新历元伪观测。
- **离线**　`offline` 模式只查本地缓存或显式文件；`auto` 模式缓存优先、缺失时查询；`online` 允许主动刷新并预取。研究数据应固定缓存 `snapshot_id`；切换时重建空间索引和路由表，匹配器重置/重新获取稳定匹配。禁止在同一匹配窗口中混用不同版本图 ID。
- **缓存设计**　拟使用 `road_data/cache/<snapshot_id>/raw.osm`（或原始 GraphML/PBF）、`network.sqlite`、`manifest.json`、可选 `ubodt.sqlite`。`network.sqlite` 含 `nodes, edges, turn_restrictions`，折线保存为 WGS84 坐标序列（JSON），长度和累计距离在内存米制索引中生成。键由原始快照哈希、范围、过滤规则、解析版本、坐标原点/分块和路由算法参数确定；原始文件先临时写入并验证后原子发布。并发去重、失效重建、数据过期策略须支持可重复离线实验。数据归属按 [OpenStreetMap 版权和 ODbL 说明](https://www.openstreetmap.org/copyright) 记录。

### 2.4 依赖和数据下载清单

| 组件 | 实施时需获取 | 角色 |
|---|---|---|
| NumPy、标准库 `sqlite3, xml.etree, urllib/HTTP, heapq` | NumPy 已有；标准库随 Python | 坐标运算、地图查询、缓存、路由 |
| Shapely 2.x | 安装兼容版本 | STRtree 空间索引、几何辅助；候选投影与偏移算法由本项目实现 |
| OSMnx 2.x | 含 NetworkX、GeoPandas、PyProj 等依赖，核对实际环境兼容性 | 在线查询、GraphML 读写、路网对照；启用相应后端时延迟导入 |
| OSM2GMNS 1.x | 可选安装 | 导入/转换 OSM/PBF 与 GMNS；使用转换功能时加载 |
| pyosmium (`osmium`) | 可选安装 | 大区域 PBF 原始数据读取，保留转向关系；作为 PBF 导入阶段依赖 |
| FMM | 本仓库已有 `tools/fmm/` | 参考源码与数据，不需安装 FMM C++、SWIG、Boost 或启动外部服务 |
| 地图实测数据 | 实验所用 `data/` 中实际车载轨迹对应的 OSM 区域；先以一段有可靠参考轨迹的车载数据确定 bbox、下载小范围快照 | LC/RTD-TC 对比和断网测试；无需提前下载全中国/全球数据 |

## 三、`src/core/road/` 新增源代码规划

下面为计划文件与主要接口。算法包独立于 `tools/`，内部模块以统一 dataclass 传递数据，只有约束构造和管理模块接触现有导航状态及滤波索引。

| 文件（均位于 `src/core/road/`） | 职责 | 主要拟定接口 |
|---|---|---|
| `__init__.py` | 包入口、公开类型和服务 | `RoadConstraintManager`, `RoadMatcher`, `RoadMapService` |
| `road_config.py` | 读取 `road` YAML、默认值、字段校验 | `RoadConfig.from_config(config: dict) -> RoadConfig` |
| `road_types.py` | 数据结构与状态枚举，统一单位及 ID | `BoundingBox`, `RoadNode`, `RoadEdge`, `TurnRestriction`, `RoadGraph`, `RoadEpochContext`, `RoadMeasurement`, `MapArtifact`, `RoadMapSnapshot`, `Projection`, `RouteResult`, `RoadMatchInput`, `RoadCandidate`, `MatchResult`, `MatchedTrackPoint`, `RoadConstraintResult` |
| `osm_query.py` | 内置 Overpass/OSMnx 查询、超时和重试、区域分块 | `OsmQuery.fetch(bbox: BoundingBox) -> MapArtifact`；`MapArtifact` 包含格式、路径及元数据 |
| `osm_loader.py` | OSM XML/PBF、GraphML、GMNS 导入；车型过滤、单行、节点、转向关系规范化 | `load_network(artifact: MapArtifact, config: RoadConfig) -> RoadGraph`；`convert_gmns(path, output_dir)` |
| `road_graph.py` | 建有向多重图、邻接关系、长度/累计里程和可行转向索引 | `build_graph(...) -> RoadGraph`；`RoadGraph` 统一查询 `outgoing(node_id)`, `allows_turn(...)` |
| `road_cache.py` | 快照及 SQLite 读写、元数据校验、空间覆盖及版本 | `RoadCache.find(bbox) -> MapArtifact / None`；`save_graph(graph)`, `load_graph(snapshot_id)` |
| `road_map_service.py` | 缓存优先地图获取、后台预取、活跃图和索引切换 | `RoadMapService.open()`, `request_coverage(bbox)`, `snapshot() -> RoadMapSnapshot / None`, `close()`；`RoadMapSnapshot` 包含 graph、局部坐标基准、索引与路由器 |
| `road_geometry.py` | WGS84/ECEF/局部 ENU 转换、点到折线投影、局部切线/法线、曲率与道路宽度 | `RoadFrame.from_llh(lat_rad, lon_rad, h_m)`，`project_polyline(p_en, vertices_en) -> Projection`；`Projection` 含 q、offset、alpha、segment_index、t、normal、distance |
| `candidate_search.py` | 按路段建立 STRtree、半径与 Top-K 搜索、方向及属性预筛 | `CandidateSearch.query(obs: RoadMatchInput) -> list[RoadCandidate]` |
| `road_routing.py` | 受截断距离的有向最短路径、转向限制、同边/跨边沿路距离 | `RoadRouter.transition(a, b, max_distance_m, *, reverse_tolerance_m=None) -> RouteResult / None`；默认使用配置容差，匹配器低速时传入自适应容差；`RouteResult` 含 length_m、path_edge_ids |
| `ubodt.py` | FMM 上界 OD 表生成、缓存、查表与回退；支持转向状态 | `Ubodt.build(graph, bound_m)`, `lookup(...) -> RouteResult / None` |
| `road_matcher.py` | 约束关联和最终匹配各建独立实例。原生 HMM 发射/转移概率、Viterbi 增量与批量匹配、断点处理和质量 | `RoadMatcher.step(obs, snapshot) -> MatchResult`；`match_trajectory(observations, snapshot) -> list[MatchResult]`；`reset()` |
| `road_display.py`（拟新增） | 在 LC/TC 最终解出口接收只读快照，独立调用匹配器并选择车道或道路显示几何 | `RoadDisplayMatcher.step(final_state, snapshot) -> DisplayMatch`，由输出端单独调度 |
| `road_trajectory.py` | 路网路径回溯、按 offset 截取边折线、拼接与轨迹输出 | `reconstruct_path(matches, graph) -> list[MatchedTrackPoint]`；`write_matched_track(path, points)` |
| `road_constraint.py` | 道路横向位置和航向的 Z/H/R 构造、道路边界模型及 NIS 门控 | `RoadConstraint.build(estimator, measurement: RoadMeasurement) -> RoadConstraintResult`，仅线性化包中允许的行 |
| `road_manager.py` | 地图服务生命周期、匹配输入、HMM 和分行时距门控 | `RoadConstraintManager.open()`、`sample(context) -> RoadMeasurement / None`、`commit(measurement, accepted_rows)`、`reset(reason)`、`close()` |
| `road_diagnostics.py` | 匹配/跳过原因、候选分数、地图快照、路径、独立量测行和性能记录 | `RoadDiagnostics.record(...)`, `close()`；复用项目残差 schema |

`RoadConstraintResult` 包含 `measurement: tuple[np.ndarray, np.ndarray, np.ndarray] / None`、`row_labels`、NIS 和逐行接受/拒绝原因，管理器将 measurement 传给 `_inject`，并保存诊断信息。

`RoadMapService` 和 `RoadMatcher` 可脱离组合导航进程独立使用，输入为带时间戳和位置的轨迹观测；`road_constraint.py` 只构造量测，由已有 EKF 更新。未来新增的所有路网算法、数据查询和匹配代码均置于上述目录。已有模块仅做调用与配置适配。

### 3.1 内部数据契约

- `RoadNode`: `node_id`, `lon_deg`, `lat_deg`, `tags`。`RoadEdge`: `edge_id`, `osm_way_id(s)`, `source_id`, `target_id`, `geometry_lonlat`（按行驶方向排列的完整折线）、`length_m`, `tags`, `width_m`（未知可空）、方向及限制标志。同节点对允许多条边；同一双向 OSM way 建两个方向的边，反向边反转几何与 offset 起点；稳定 ID 包含 way、分段和方向，严禁按道路名做唯一键。
- `RoadGraph`: `snapshot_id`、node/edge 字典、邻接和转向限制、覆盖范围和来源质量。`RoadFrame`: ENU 原点（WGS84）、ECEF 原点和旋转矩阵。局部米制折线索引以区域分块构建，超出有效半径时换块并重建查询状态，WGS84 原始几何及稳定 ID 保留。
- `RoadMatchInput`: Unix 时间戳、ECEF 车辆约束点、水平 ENU 位置及协方差（m²，使用约束点位置雅可比 J 将当前 P 投影为 J P Jᵀ，包含有效杆臂/姿态交叉项）、车辆前向航向（rad）、速度/位移及航向有效性、GNSS 最近成功更新时刻（可选上下文）。输入缺少航向/协方差时使用明确配置的保守噪声，只在信息有效时加相应概率项。约束端使用普通运动约束反馈后的状态及历史位移，显示端使用最终导航解。两端分别构造输入，时间戳相同也须区分来源。
- `RoadCandidate`: `edge_id`, `segment_index`, `q_en`, `q_lonlat`, `offset_m`, `distance_m`, `signed_lateral_m`, `alpha_raw`, `tangent_en`, `heading_rad`, `width_m`, 局部曲率、交叉口距离、投影是否在线段内部、道路质量标签。`offset_m` 从有向边起点累计。同几何不同方向分别保留。
- `MatchResult`: `timestamp`, `snapshot_id`, `status`（matched/unmatched/ambiguous/outside/no_map）、选中候选（可空）、累计 log-score、次优分差、稳定计数、候选数量、方向置信度和路段置信度、`path_edge_ids`、原因；诊断字段 `runner_up_edge_id/offset_m/distance_m/reachable`、`search_radius_m`、`restart_reason`（initial/snapshot_changed/gap/no_candidate/no_transition/non_monotonic_time/geometry_degraded）。地图约束只使用对应当前历元和快照的匹配结果。`MatchedTrackPoint` 记录输入时刻、匹配经纬度、道路 ID、offset、状态；插入的道路形状顶点单独记录几何，避免伪造定位时刻。

## 四、路网匹配算法（本项目原生 FMM/HMM）

### 4.1 几何、候选道路和局部方向

将 WGS84 道路顶点转换为区域局部 ENU（米），以 STRtree 查询与预测点搜索范围相交的折线，再对每条候选有向边的每个有效线段计算精确投影。

设道路线段端点 $\boldsymbol a=(E_1,N_1)^T,\boldsymbol b=(E_2,N_2)^T$，车辆水平位置 $\boldsymbol p=(E,N)^T$，则

$$
\begin{aligned}
\boldsymbol d &= \boldsymbol b-\boldsymbol a,\quad L=\|\boldsymbol d\|,\quad \boldsymbol t=\boldsymbol d/L,\\
\boldsymbol n &= (-t_N,t_E)^T,\quad \alpha=\frac{(\boldsymbol p-\boldsymbol a)^T\boldsymbol d}{L^2},\\
\boldsymbol q &= \boldsymbol a+\operatorname{clip}(\alpha,0,1)\boldsymbol d,\\
d_\perp &= \boldsymbol n^T(\boldsymbol p-\boldsymbol a),\quad d_{\rm search}=\|\boldsymbol p-\boldsymbol q\|,\\
s &= L_{\rm prefix}+L\operatorname{clip}(\alpha,0,1),\quad \psi_{\rm map}=\operatorname{atan2}(t_E,t_N).
\end{aligned}
$$

匹配搜索允许端点候选（保证路口连续）；横向位置及航向更新要求有可靠的局部线段，端点外延、交叉口尖点、退化线段不提供有效约束。弯道取投影所在的局部切线，必要时在投影前后有限弧长内拟合方向并计算曲率，保留同一边上不同有意义的候选投影，禁止直接用整条边首尾的方位角。双向路段的反向候选航向相差 $\pi$，由有向图、历史路径和运动方向共同判定。角度统一采用 $\operatorname{wrap}(\theta)=\operatorname{atan2}(\sin\theta,\cos\theta)$。

候选半径由水平位置协方差确定 `clip(3*sqrt(lambda_max(P_EN))+map_position_std_m, min_radius_m, max_radius_m)`，保留距离/方向最优的 K 个，保留方向不同的竞争道路；航向不可信时扩大方向门限或不使用方向概率。路网匹配允许较宽搜索范围，滤波约束使用更严格几何门控。

### 4.2 FMM 发射与转移概率

参考 `tools/fmm/src/mm/transition_graph.cpp`、`fmm_algorithm.cpp`，采用对数域评分，项目内扩展可选的航向似然及基于 INS/里程计的位移信息。

$$
\log e_k(c)=-\frac{d_{\rm search}^2}{2\sigma_d^2}-\frac{\operatorname{wrap}(\psi_{\rm obs}-\psi_c)^2}{2\sigma_{\psi,m}^2}.
$$

第二项仅当方向可靠、车速足够时生效；匹配评分噪声 $\sigma_d,\sigma_{\psi,m}$ 与 EKF 道路伪观测噪声分开配置。$\sigma_d^2$ 纳入预测水平位置不确定性及地图/道路宽度误差，避免漂移时过度确信单一道路；这里使用相对分数，行驶方向不明时不能把高分视为校准的真实概率。

给定候选 $c_i,c_j$ 的有向边长度 $L_i,L_j$ 和 offset $s_i,s_j$，若同边且 $s_j\ge s_i$，则 $D_{ij}=s_j-s_i$；微小噪声反向可在配置容差内置零。其他情况通过合法的转向路径求

$$D_{ij}=(L_i-s_i)+D_{\rm route}(end_i,start_j)+s_j.$$

中间路程须考虑进入/离开边的转向限制。同边大幅逆向、非法转向、断网、超物理速度的候选转移记为不可达；以回路或合法掉头连接时按实际路径长度计算。距离上限由时间差与最大合理车速确定，跨时段长断点重置匹配。经典 FMM 参考转移项为 `min(1,d_obs/D_ij)`（可达且两者为零时取 1，零位移时使用小正数保护）；工程版采用 `-abs(D_ij-d_obs)/beta_m` 的对数评分（Newson–Krumm 风格），增加不可达/速度门控，`transition_model` 可切换用于算法对比。`d_obs` 取相邻观测间可靠的 INS/里程计行驶距离，缺失则用水平位移；转弯时不能将弦长误当成精确路程。

$$V_k(j)=\log e_k(j)+\max_i[V_{k-1}(i)+\log t_{ij}],$$

记录前驱并逐层归一化。第一层由发射分数初始化；所有转移不可达时输出未匹配并从下一有效候选重新初始化。在线维护有界窗口（默认最近 16 个 2 Hz 样本，约 8 s），对同一边同一局部投影的重复候选去重，并对近似共线候选计算方向组分差，只输出当前层最佳估计，稳定前驱、分差和连续性供约束门控；离线整段回溯生成最终道路序列。第一版采用分差、连续计数及几何质量组合评分，区分方向可信与具体道路线型可信（平行道路或双向方向不明）。任何历史重匹配仅用于轨迹输出，在线 EKF 不重写过去状态、也不重复消费已用数据。

**道路连续性与停车处理**　共享节点、合法转向、切线夹角不超过 `continuation_max_angle_deg` 且至少一个投影位于共享节点 `continuation_max_position_gap_m` 内的同向相邻边归入同一方向组（短路段或端点截断时允许另一投影沿连续道路延伸）；方向组分差只比较不同组，组内按未截断沿程位置选边。保留跨路口真分叉（夹角超限）、对向车道（航向差超限）和立交歧义。低速（低于 `min_speed_mps`）且与历史方向一致时，按位置协方差沿边投影的标准差自适应放宽同边反向容差至 `stop_reverse_tolerance_m`（不低于 `reverse_tolerance_m`），避免停车沿路抖动断链；高速不放宽。对向切换同时要求合法路径、可靠航向且观测位移达到 `opposite_switch_min_displacement_m`。唯一有限分数候选相对其他合理方向组候选的几何距离劣势超过 `geometry_conflict_margin_m` 时返回 `unmatched/geometry_degraded` 并清空窗口重新捕获，且航向可靠时对向候选不作几何备选。

### 4.3 有界最短路径和 UBODT

在 `road_routing.py` 先实现基于 `heapq` 的有向 Dijkstra，状态携带进入边（处理 `from/via/to`）。缓存键包括快照 ID、进入边、目标边及搜索上限。`ubodt.py` 后续实现上界 OD 表（建议区域内 1000 m），对可达的转向状态记录 `cost, next_edge, predecessor/route`，使候选间重复路径计算变成查询；无记录、请求超出预计算界限时执行有界 Dijkstra，将不可达与未缓存明确区分。按块/按热点生成及控制表规模，快照或拓扑/参数变化时失效。UBODT 开关两种模式在同一上界下必须得到等价距离和合法路径。

### 4.4 匹配轨迹及平滑

`road_trajectory.py` 按每个匹配点的 offset 精确截取首尾有向边，中间根据最短路恢复完整折线；输出输入时刻对应的匹配点及完整路径（CSV/GeoJSON），允许导出原始位置和道路投影距离供绘图。离线 Viterbi 全轨迹回溯可消除局部误匹配抖动，几何轨迹沿道路插值可用于对照。道路投影结果属于匹配轨迹；组合导航轨迹由 EKF 自身输出，禁止借投影或插值直接改写 INS 位置。分段断点单独输出，防止跨越无路区或 GNSS 长中断进行虚假连线。

**车道显示规则**　显示端先确定有向路段。有可信车道中心线和可靠车道归属时，才将最终导航点投影到该车道，输出 `lane_id`。仅有普通 OSM 中心线、车道数或估计宽度时，按行驶方向显示道路级投影，`lane_id` 留空。多层道路、平行路或路口无法消歧时保留原始导航坐标并标记未确定。不得把估宽假设当作车道识别结果。

`DisplayMatch` 保留时间、快照 ID、原始导航经纬度、显示经纬度、路段 ID、可空车道 ID、`display_level=lane/road/raw`、匹配置信度、GNSS 更新状态和降级原因，并透传 `runner_up_edge_id/offset_m/distance_m/reachable`、`search_radius_m`、`restart_reason` 诊断字段到 `display.jsonl` 与 `road.jsonl`。在线只消费已定稿的导航状态。离线回溯可优化显示轨迹，独立保存输出。

### 4.5 FMM 参考源码与项目内对应关系

| 已有参考路径 | 重点参考 | 拟实现位置 |
|---|---|---|
| `tools/fmm/src/network/network.cpp`、`rtree.cpp` | `search_tr_cs_knn`、空间索引和 offset | `candidate_search.py` |
| `tools/fmm/src/algorithm/geom_algorithm.cpp` | `linear_referencing`、点到折线投影、沿路截取 | `road_geometry.py`, `road_trajectory.py` |
| `tools/fmm/src/network/network_graph.cpp` | 有界 Dijkstra 和路网连接 | `road_graph.py`, `road_routing.py` |
| `tools/fmm/src/mm/fmm/ubodt_gen_algorithm.cpp`、`ubodt.cpp` | UBODT 生成、查询、路径恢复 | `ubodt.py` |
| `tools/fmm/src/mm/fmm/fmm_algorithm.cpp` | 路径距离、候选转移、同边和跨边处理 | `road_routing.py`, `road_matcher.py` |
| `tools/fmm/src/mm/transition_graph.cpp` | 发射概率、转移评分、Viterbi 回溯 | `road_matcher.py` |
| `tools/fmm/test/` | 几何、网络及匹配基准 | `tests/road/` 新增测试，使用可解释的合成网络和独立对照数据 |

FMM 采用 Apache-2.0 许可；实施时优先按论文和参考源码理解后用项目类型重新实现，若采用具体源码须保留许可与来源信息。LeuvenMapMatching 可参考增量窗口设计，不作为运行时匹配引擎。

## 五、适配本项目的道路约束观测方程

### 5.1 坐标系、误差状态和反馈约定

核对现有代码：`InsState.pos_e/vel_e/C_b_e` 为 WGS84 ECEF，`earth_param.cal_Ce2n` 输出 NED（北、东、地）；`constraints.Nhc` 定义 b、v 均为 FRD（前轴 X）。`StateIndex` 基础顺序为 `[pos, vel, att, gyro_bias, accel_bias]`，支持 IMU 比例因子、安装角、杆臂、时间同步等可选状态，`TcStateIndex` 再增加钟差/模糊度等 GNSS 块。H 每次由 `si.dim` 分配，索引使用 `si.pos/att/...`。

`LcEstimator.feedback()`（TC 复用）采用 ECEF 的 ψ-error：

$$\boldsymbol p_{new}^e=\hat{\boldsymbol p}^e-\delta\boldsymbol p^e,\quad C_{b,new}^e=\exp(-[\delta\boldsymbol\psi^e]_\times)\hat C_b^e.$$

安装角反馈加，IMU 到车辆杆臂反馈减；GNSS 天线杆臂是独立参数。`joseph_update(Z,H,R)` 的实际新息为 $v=Z-Hx$，其量测构造要求 $r(new)\simeq Z-H\delta x$，其中 $Z=h(\hat x)-z$，预测与观测的顺序与共享对话的通用真值减估计形式相反。道路伪量测直接复用该接口与反馈，不新增滤波器。

定义局部 ENU 旋转矩阵和水平提取矩阵（`n` 仍指项目 NED；`u` 表示此处 ENU）。

$$
B=C_e^u=\begin{bmatrix}0&1&0\\1&0&0\\0&0&-1\end{bmatrix}C_e^n,\qquad A=\begin{bmatrix}1&0&0\\0&1&0\end{bmatrix},\qquad T=AB.
$$

匹配索引在分块 ENU 中计算，观测构造时在匹配点的 WGS84 经纬度建立冻结的局部 ENU 原点 $p_0^e$，将选定线段的两个 WGS84 顶点通过 `llh2ecef` 转入该系，再确定切向、法向和真北起算的航向（避免地图投影格网北的偏差）。OSM 顶点无可靠高程时取椭球高 0 建立局部水平参考，U 分量不作为道路观测。一次滤波线性化冻结参考原点、道路、投影线段和道路切向，避免对离散匹配结果求导。

### 5.2 横向位置约束（含车辆约束点杆臂）

设 $l^b=state.imu\_leverarm$ 表示 IMU 到车辆约束点的 FRD 杆臂，与 NHC 使用同一符号、状态和单位；默认由现有安装配置提供，不能混用 `state.leverarm`（GNSS 天线杆臂）。

$$
\ell^e=C_b^el^b,\qquad p_c^e=p^e+\ell^e,\qquad p_c^{EN}=T(p_c^e-p_0^e),\qquad d_\perp=n^T(p_c^{EN}-a).
$$

中心线软约束 $z=0, h=d_\perp$；按本项目约定 $Z_p=d_\perp$。对于误差反馈后 $\ell^e_{new}\simeq\ell^e+[\ell^e]_\times\delta\psi^e-C_b^e\delta l^b$，因此

$$
\boxed{H_{p,pos}=n^TT,\quad H_{p,att}=-n^TT[\ell^e]_\times,\quad H_{p,imu\_leverarm}=n^TTC_b^e.}
$$

最后一块只在 `si.has_imu_leverarm()` 时写入，纯位置误差单位为 m、姿态误差为 rad，其余列初始为零。杆臂为零时姿态块为零。此行仅约束道路局部法向，切向和 U 方向在位置块上零响应。

对于普通 OSM 路网，默认采用道路边界死区软约束。若道路有效半宽 $w$ 已知或通过车道/道路类别估计：

$$Z_p=\begin{cases}d_\perp-w & d_\perp>w\\ d_\perp+w & d_\perp<-w\\0 & |d_\perp|\le w.\end{cases}$$

当 $|d_\perp|\le w$ 时删除该量测行（防止零残差仍压缩协方差），超界时仍使用上式 H；若中心线模式用于消融，则保留 $Z_p=d_\perp$。有效半宽优先使用可信的 `width`，其次根据 `lanes`、`lanes:forward/backward` 与车道宽度估计，识别分离道路与双向共线几何；缺失宽度采用保守路类默认宽度并降低约束置信度，可直接禁止位置行。宽度不是地图定位精度，OSM 普通中心线无法定位具体车道。

### 5.3 航向约束（FRD + ECEF 小旋转雅可比）

复用 `src/core/ins/constraints.py` 中 `_build_R_b_v(pitch,yaw)` 的安装角逻辑 $R_b^v=R_z(yaw)R_y(pitch)$。实施时将共享旋转函数迁至合适的现有姿态工具公开接口，保持 NHC 调用一致。FRD 车体系前向为 $e_x=(1,0,0)^T$，定义

$$
f^e=C_b^e(R_b^v)^Te_x,\quad f^u=Bf^e=(f_E,f_N,f_U)^T,\quad \psi_{INS}=\operatorname{atan2}(f_E,f_N),\quad Z_\psi=\operatorname{wrap}(\psi_{INS}-\psi_{map}).
$$

$q_f=f_E^2+f_N^2$ 过小时（例如 $<10^{-6}$）不构造航向观测。令

$$g=\frac{[f_N,-f_E,0]}{q_f}.$$

反馈旋转给出 $f_{new}^u\simeq f^u+B[f^e]_\times\delta\psi^e$，由 $r(new)\simeq Z-H\delta x$ 得

$$
\boxed{H_{\psi,att}=-gB[f^e]_\times=-g[f^u]_\times B.}
$$

等价 ENU 展开为

$$H_{\psi,att}=\begin{bmatrix}f_Ef_U/q_f& f_Nf_U/q_f&-1\end{bmatrix}B.$$

在近水平行驶时约为负的 ENU Up 轴旋转分量（ECEF 中仍需乘 B）。禁止把 H 固定成欧拉 yaw 列的 `+1`。若配置估计安装角，则令 $D=[R_b^v e_y, e_z]$（FRD 基轴，参数顺序 pitch/yaw），安装角反馈为加号，$\delta f^e=C_b^e(R_b^v)^T[e_x]_\times D\delta\theta_m$，因此

$$\boxed{H_{\psi,imu\_angle}=-gBC_b^e(R_b^v)^T[e_x]_\times D.}$$

其他状态列直接为零；可通过滤波交叉协方差间接改善陀螺零偏和其他参数。低速、倒车、车辆安装角未稳定时，航迹方向不等同于车体前向，禁止航向量测（匹配本身仍可继续）。

### 5.4 组合观测、噪声及门控

启用两项且均有效时构造

$$Z=\begin{bmatrix}Z_p\\Z_\psi\end{bmatrix},\quad H=\begin{bmatrix}H_p\\H_\psi\end{bmatrix}\in\mathbb R^{2\times si.dim},\quad R=\begin{bmatrix}\sigma_\perp^2&0\\0&\sigma_\psi^2\end{bmatrix}.$$

每行独立有效时可返回 1 行，均无效时 `None`。初始采用对角 R；同一道路的平面位置与方向误差可能相关，后续可根据独立实测估计非对角协方差。中心线模型采用 $\sigma_\perp^2=\sigma_{map}^2+w^2/3$，例如地图标准差 2 m、全宽 10 m 时，方差约 12.33 m²。边界模式考虑地图及边界宽度不确定性 $\sigma_{map}^2+\sigma_w^2$。航向初始试验取稳定直行 3°、次高可信方向 10°，内部转换 rad；曲率、位置/方向不确定性和弱匹配加大 R。所有数值都是待数据验证的初始化参数。R 不因滤波 P 缩小而自动缩小，防止重复使用同一道路形成虚假置信度。

对当前滤波状态计算 $v=Z-Hx$，$S=HPH^T+R$，逐行检查标准化新息并计算联合 NIS $v^TS^{-1}v$，采用可配置卡方门限（99% 时 1 维 6.63、2 维 9.21）。先剔除单行异常，再对剩余行检查联合 NIS，通过后方可进入 `joseph_update`。R 必须有限且正定，H 维度匹配当前 `si.dim`。复用 `src/core/robust` 的可选抗差调权，观测来源标识 `osm`，与现有 `gnss/nhc/zupt/zaru/odometer` 的选择逻辑相容。

道路约束触发条件：初始化及 GNSS 预热完成（LC/TC 可独立设置计数）；时间戳严格递增且图版本一致；搜索半径内存在可靠路段；对应行至少连续 3 个有效样本，路段或方向组的分差超过阈值，航向行还要求方向已判定；速度、局部切线、道路宽度/位置可信度及交叉口距离满足对应行判据。低速/停车、错层立交、多条平行道路竞争、路口、急转弯、找不到路、掉头、地图更新/过期、GNSS 质量突变时按行降权或跳过。平行候选方向一致时可保留高可信航向行，但横向位置行须具体道路可信；桥隧存在高度歧义时不能用地图高程强行区分。优先在开阔段航向收敛后使用地图，GNSS 遮挡期间可延续匹配，但长时间失锁或误差过大时需重新捕获。

同一道路的地图误差具有时间相关性。道路匹配用到了导航预测，匹配分数仅用于门控或保守降权。投影点是路径关联结果，禁止再以独立二维位置注入。第六节规定每行的更新上限和最小行程，实车回放还需检查协方差一致性及错误锁路恢复。

### 5.5 大转弯期间停用航向约束

在每个成功传播的 IMU 段计算车辆转向，覆盖道路观测采样之间的急转弯。使用补偿零偏、比例因子和安装角后的车辆航向变化。以同一传播段起点和终点的车体前向计算纯机械编排航向增量，剔除滤波反馈跳变。时间窗按导航时间维护，跨 ±π 时先归一化。

$$
\Delta\psi_i=\operatorname{wrap}(\psi_{i,\mathrm{prop}}-\psi_{i,\mathrm{start}}),\qquad
A_W(t)=\sum_{t-W<t_i\le t}|\Delta\psi_i|.
$$

这里的转角指车身航向的累计变化，单位为度或弧度，参数读入时统一转换成弧度。累计绝对值可捕获先左后右的 S 弯。若只有陀螺速率，则用补偿后的车辆偏航角速度按实际段长积分，分割 IMU 段只累计一次。

| 判据 | 建议初值 | 拒绝原因 |
|---|---|---|
| 最近 2 s 累计转角达到 15° | `turn_window_s=2.0`，`max_turn_angle_deg=15.0` | `heading:turn_angle`，可识别瞬时角速度较小的持续转弯 |
| 瞬时偏航角速度绝对值达到 10°/s | `max_yaw_rate_deg_s=10.0` | `heading:yaw_rate`，快速响应转弯开始 |
| 车体前向与候选道路局部切线夹角绝对值达到 20° | `max_heading_diff_deg=20.0` | `heading:direction_mismatch`，拒绝方向不一致的候选 |

前两项任一超限立即锁定航向禁用状态并清空航向稳定计数。移除航向观测行及相应方差，避免以零残差继续压缩协方差。累计转角回落到 5° 以下、角速度低于 3°/s 后，连续 3 个到期关联样本都满足直行、方向一致且稳定，才重新启用航向。启动、断档或重初始化后须重新积满时间窗。第三项独立检查，方向不符时跳过本次航向行并重新判稳。

横向行独立检查路段唯一性、曲率、内部投影、道路宽度和边界死区。急弯导致法向不稳、接近交叉口、掉头或换路歧义时同时暂停横向行。禁用航向行期间仍可执行 GNSS 更新和最终显示匹配。上述数值为待标定初值。

### 5.6 道路信息辅助 GNSS 测量噪声优化（后续研究）

默认关闭。先在 GNSS 更新前记录道路关联质量、地图不确定度和约束前的独立 GNSS 一致性诊断。经独立回放验证后，才允许在 GNSS 量测构造处对可疑观测做有上限的方差膨胀。LC 可评估水平位置在道路法向的偏差，TC 结合逐星伪距、载波或多普勒新息、卫星几何和信号质量判定。道路横距本身无法定位异常卫星。

使用道路更新前留存的预测状态计算一致性，避免将已被道路约束拉近的残差再次当成独立证据。GNSS 的实际更新仍使用道路反馈后的先验。无图、转弯、关联不可靠或缺少独立证据时沿用原 GNSS 噪声模型。记录原始及实际 R、权重和原因，避免与已有抗差流程重复降权。该扩展独立消融，禁止引用本历元最终显示匹配结果。

## 六、道路观测生成与 LC/TC 接入

### 6.1 从 src/stream 生成同历元道路观测

现有 `src/stream/base.py::StreamerBase.run` 在线程中读取文件、解码并向队列发送数据及 EOF。道路观测依赖当前已传播的车辆位置、姿态和地图版本，文件读取时无法确定这些量。采用**同步派生观测**，由解算线程调用 `src/stream` 的生成器，沿用 `SensorData` 单载荷约定。地图下载、建图和预取可异步进行，匹配只读当前已发布的快照。

| 计划文件 | 接口和职责 |
|---|---|
| 新增 `src/stream/road_sensor.py` | 薄适配器 `RoadObservationGenerator.generate(context: RoadEpochContext) -> SensorData / None` 调用 `RoadConstraintManager.sample`，将匹配结果和候选观测行封装为 `SensorData(tag="road", road=measurement)`。转发 open、reset、commit、close。全部路网算法保留在 `src/core/road/` |
| `src/stream/factory.py` | 增加独立的 `SensorFactory.create_road_generator(config)`。启用时延迟导入并按解算实例创建，关闭时返回 None。生成器由集成层持有，排除在 `create_sensors()` 的可启动线程列表之外 |
| `src/core/data_types.py` | 在 `SensorData` 末尾追加 `road: Optional["RoadMeasurement"] = None`，用 TYPE_CHECKING 引入类型。生成器保证其他载荷均为空，消费端校验 tag 和载荷。旧构造调用保持兼容 |
| `src/core/road/road_types.py` | 定义只读输入上下文、匹配输入、道路观测包及线性化结果，数组复制或只读引用，避免保留可变估计器状态。包入口延迟导入以避免循环依赖 |

**同历元数据流**

1. `Logger/TcLogger → LcStream/TcStream.feed_imu → LcIntegration/TcIntegration` 推进到真实 IMU 段末。检查 `last_update_accepted`、状态时间及运行代次，更新转角窗口，按 §1.1 执行普通运动约束。里程计与 NHC 可顺序更新，统一反馈一次。静止分支执行到期的 ZUPT/ZARU。
2. **普通运动约束反馈完成后、GNSS 更新前**，从最新名义状态和 P 构造 `RoadEpochContext`。包括运行代次、Unix 秒、车辆参考点、姿态和杆臂相关协方差块、补偿角速度、动静判据、预热计数和最近成功 GNSS 时间。约束端到期才查询当前快照，执行因果道路关联。约束关闭时跳过此环节。
3. `RoadObservationGenerator` 仅封装约束端 `SensorData.road`。未到期返回 None，缺图或无可用行时保留空行包及原因。`RoadMeasurement` 保存代次、时间、快照、关联证据、冻结几何、行标签、目标和方差。按 §5.5 筛行后在消费时用当前 `si.dim`、x、P 构造 Z/H/R，检查单行和联合 NIS。有效行以 lateral、heading 顺序合并为一次 `_inject("osm", ...)`。
4. 成功注入道路观测后独立反馈一次并仅确认已接受的行。无行时跳过道路反馈。普通运动与道路两阶段分别管理已更新标志，禁止外层再次反馈同一增量。任何道路操作均不增加 GNSS 成功计数或刷新 GNSS 时间。
5. **GNSS 更新**使用上述最新状态。LC 处理有效位置与速度，TC 处理原始 GNSS 观测并完成抗差重试、降级或固定解选择。仅在 GNSS 成功更新时执行对应反馈。无观测、掩码或拒绝时沿用当时最优可用状态并标明来源。
6. **最终路网匹配**由 LC/TC 最终解出口在本历元所有更新结束后独立触发。冻结导航状态、P 和质量标记，按显示周期调用 `RoadDisplayMatcher`。匹配轨迹与原始导航结果分别写出。显示端只读，既不执行 `commit`，也不产生伪观测或反馈。

同一个 GNSS 边界必须先完成该时刻的更新决策，再输出该时刻的显示匹配。插值 head 与 tail 按各自真实时刻处理，禁止挪用下一段的状态。以运行代次和时间戳对两端分别去重，排除预测副本、同历元 GNSS 重试和重复输出回调。两端独立重置历史，过期快照和跨代次结果丢弃。

### 6.2 匹配采样和伪观测更新频率

以下为车载回放的建议初值。**约束关联、各行注入和最终显示分别计时。** 每次只消费当前新包，低质量路段允许零更新。

| 环节 | 默认时间间隔 | 最小有效行程 | 设计依据 |
|---|---:|---:|---|
| GNSS 前道路关联与约束包生成 | 0.5 s（2 Hz） | 无 | 以 15 m/s 行驶时每约 7.5 m 重新关联道路，连续 3 个样本跨约 1 s，便于识别路口和换路 |
| 航向行 | 1 s（最高 1 Hz） | 5 m | 仅稳定直行且方向可信时提供航向，抑制同一切线重复使用 |
| 横向位置行 | 2 s（最高 0.5 Hz） | 10 m | 中心线偏差、宽度和车道偏移持续相关，边界模式在道路内始终跳过 |
| GNSS 后显示匹配 | 0.5 s（2 Hz，可独立配置） | 无 | 仅在导航解定稿后采样，转弯时可继续显示，与道路行是否接受无关 |
| 下载与预取 | 覆盖范围触发 | 按地图边缘距离 | 缓存命中直接复用，禁止按观测频率发起网络请求 |

- 唯一调度依据为已接受的状态时间和行程。首个合法传播可采样，之后按 `t - last_sample >= match_interval_s` 判断，允许微秒级时间容差。到期即记录实际采样时间，跳过缺失周期，禁止补发。使用真实时间差处理非整频 IMU 和插值分段，避免按 IMU 计数、GNSS 到达或墙钟触发。
- 航向和横向各维护 `last_used_t, last_used_distance`。首次通过预热、连续稳定与质量检查的行可立即使用，此后必须同时满足该行时间和行程门限。行程按有效传播段水平速率积分，静止、拒绝传播和断档不累计，避免定位跳变或滤波校正被算成里程。任一行被拒绝时只在下一个新包重新判断。
- 同时刻重复调用和迟到包直接丢弃。跨越 `max_gap_s`、切图或匹配中断后重建连续性，保留本次运行已接受行的节流记录。重初始化或明确回放重启时增加代次并清空时间和行程基准。倒车、静止和低速阶段停用两行，恢复后重新满足连续条件。
- 例如从 t=0 开始、速度 15 m/s、已预热且始终满足两行质量条件并在边界外，t=0、0.5 s 仅积累匹配，1 s 接受两行，1.5 s 只匹配，2 s 仅航向，3 s 再接受两行。若 1 s 时车辆处于道路内，则该时刻只接受航向，后续横向独立判断。2 Hz 匹配最多产生每秒两个道路包，实际注入次数取决于两行的到期交集和门控结果。

### 6.3 现有模块接入与生命周期

| 现有文件 | 计划改动 |
|---|---|
| `src/main.py`、`src/utility/config_loader.py` | 仅对现有 LC（internal、awesome_external）及 TC（internal）启用。external 仅做对齐、internal + off 仅输出 GNSS，显式启用道路融合时报告配置冲突。关闭时不导入地图依赖。参数写入 `man/manual.md` |
| `src/core/ins/lc_integration.py`、`src/core/tc/tc_integration.py` | 构造时通过工厂取得独立生成器并注入 motion，传入成功传播标志、最近 GNSS 时间和预热计数。覆盖 rate、increment、插值和拆段路径，按 §6.1 管理分段反馈和最终解定稿事件 |
| `src/core/motion/motion_manager.py` | 负责动静互斥、运动约束反馈后的道路关联和约束注入。仅显示模式跳过道路观测生成，显示匹配交由最终解出口负责 |
| `src/core/motion/motion_residuals.py` | `CONSTRAINT_SOURCES` 增加 osm，残差 info 记录行名、快照与关联 ID。空包和拒绝原因写道路诊断 |
| `src/core/ins/constraints.py`、`src/core/ins/attitude.py` | 共享安装角旋转函数。LC/TC 估计器沿用现有 Joseph 更新和反馈 |
| `src/core/ins/lc_stream.py`、`src/core/ins/lc_runner.py` | LcIntegration 增加 close，在流结束、异常、替换实例和批处理 finally 中释放资源 |
| `src/core/tc/tc_degrade.py`、`src/core/tc/tc_integration.py` | 模式切换重取状态索引并清除匹配历史，reboot 重新初始化代次。复用 motion.close 关闭后台服务 |

显示输出由 `src/core/ins/lc_stream.py`、`src/core/ins/lc_runner.py` 和 `src/core/tc/tc_stream.py` 对接最终解事件。普通运动、道路约束、显示匹配分别开关，显示端独立管理输出文件与窗口生命周期。

### 6.4 配置规划（拟定初值）

```yaml
road:
  enabled: false                 # 缺省关闭，LC/TC 共用
  constraint_enable: true         # GNSS 前局部关联及 INS 道路约束
  display_match_enable: true      # 最终解定稿后独立匹配
  display_interval_s: 0.5         # 显示采样，不控制约束
  gnss_noise_adapt_enable: false  # 后续实验，默认沿用现有 GNSS 噪声
  source: overpass               # overpass | osmnx | local
  map_mode: auto                 # auto | offline | online
  local_path: ""                 # .osm/.xml/.pbf/.graphml 或 GMNS 目录
  bbox: null                     # [west,south,east,north] WGS84 deg
  place: ""                      # 可选地名，启动时解析范围
  cache_dir: road_data/cache
  snapshot_id: ""                # 指定后复用固定地图快照
  cache_max_age_days: 30          # 自动在线刷新参考，离线可固定使用
  overpass_url: https://overpass-api.de/api/interpreter
  query_timeout_s: 60
  query_max_retries: 2
  auto_buffer_m: 1000
  prefetch_radius_m: 2000
  prefetch_margin_m: 300
  network_type: drive
  matcher: hmm                    # nearest 基线 | hmm
  match_interval_s: 0.5          # GNSS 前约束关联周期，2 Hz
  candidate_k: 8
  min_radius_m: 15.0
  max_radius_m: 100.0
  match_position_sigma_m: 10.0
  match_heading_sigma_deg: 20.0
  transition_model: distance_diff # distance_diff | fmm_ratio
  transition_beta_m: 20.0
  routing_bound_m: 1000.0
  max_speed_mps: 55.0
  reverse_tolerance_m: 2.0
  stop_reverse_tolerance_m: 5.0   # 低速停车时自适应上界
  continuation_max_angle_deg: 15.0  # 同向接续边最大切线夹角
  continuation_max_position_gap_m: 5.0  # 接续段共享节点位置连续门限
  opposite_switch_min_displacement_m: 2.0  # 对向切换最小观测位移
  geometry_conflict_margin_m: 5.0  # 唯一可达候选几何恶化回退门限
  window_size: 16
  ubodt_enable: true
  min_match_streak: 3
  min_log_score_gap: 2.0
  max_gap_s: 5.0
  heading_enable: true
  lateral_enable: true
  lateral_mode: boundary          # boundary | centerline
  heading_interval_s: 1.0         # 最高 1 Hz
  lateral_interval_s: 2.0         # 最高 0.5 Hz
  heading_min_distance_m: 5.0
  lateral_min_distance_m: 10.0
  warmup_lc: 1
  warmup_tc: 30
  min_speed_mps: 3.0
  min_straight_length_m: 15.0
  max_heading_diff_deg: 20.0
  turn_window_s: 2.0
  max_turn_angle_deg: 15.0
  resume_turn_angle_deg: 5.0
  resume_yaw_rate_deg_s: 3.0
  resume_straight_samples: 3
  max_yaw_rate_deg_s: 10.0
  junction_guard_m: 15.0
  map_position_std_m: 2.0
  width_std_m: 2.0
  default_lane_width_m: 3.5
  estimate_missing_width: false  # 仅明确双向 unclassified/residential 缺宽时估计两车道总宽度
  heading_std_deg: 3.0
  weak_heading_std_deg: 10.0
  nis_gate_1d: 6.63
  nis_gate_2d: 9.21
  diagnostics_enable: false
  matched_track_path: ""
  diagnostics_path: ""
```

时间与行程参数统一在 `RoadConfig.from_config` 校验。时间间隔须有限且为正，两个观测间隔均须大于等于匹配间隔，行程门限有限且非负，`max_gap_s > match_interval_s`，`window_size >= min_match_streak >= 1`；连续性参数须为正，`stop_reverse_tolerance_m >= reverse_tolerance_m`，`opposite_switch_min_displacement_m` 非负。频率由秒数换算，非整数倍间隔在首个满足条件的新包上生效。旧规划的统一更新间隔及距离字段若出现，提示迁移至两组分行参数，避免静默忽略。

`matcher: nearest` 为点到线段的基线评估，正式闭环采用 HMM。`road.enabled` 为总开关。`constraint_enable` 控制 GNSS 前的约束，`heading_enable/lateral_enable` 分别控制两行。两行均关闭时跳过约束端。`display_match_enable` 单独控制最终显示，`matched_track_path` 只写最终匹配。`display_interval_s` 和 `turn_window_s` 须为正，恢复角度和角速度阈值应小于各自禁用阈值，恢复样本数为正整数。`estimate_missing_width` 默认 `false`；仅当宽度缺失、`highway` 明确为 `unclassified` 或 `residential` 且 `oneway=no`（明确双向）时，按 `2 * default_lane_width_m` 估计两车道总宽度，其他道路、单向道路或未明确双向的道路仍跳过横向行。在当前 `lateral_mode: boundary` 配置下，估计宽度在基础横向方差 `map_position_std_m² + width_std_m²` 上增加 `default_lane_width_m²` 额外方差，并记录 `lateral:estimated_width`；航向行不因该字段启用宽度估计。`source: local` 要求实际路径或快照；`min_straight_length_m` 按相邻近共线段累积有效长度判定，`max_yaw_rate_deg_s` 使用安装角/零偏修正后的车体系转向角速度；`snapshot_id` 固定时禁止切换图。校验 bbox、速率、单位、枚举、噪声及正数阈值，配置冲突应报告具体字段。OSMnx 或 OSM2GMNS 缺失仅影响选中的功能。参数初值参考共享对话和论文，按实车精度/性能调参，尤其 TC 的预热数和失锁重捕获门限。

### 6.5 诊断输出

记录 `phase=pre_gnss_constraint` 和 `phase=final_display`，分别保留关联边与最终显示边、各自输入时刻和快照、GNSS 接受状态。航向行记录窗口累计转角、角速度、航向差、禁用状态和恢复计数。原始导航解用于精度评估，显示轨迹用于道路和车道归属评估。

逐窗口统计有效传播时长、匹配尝试数、有效匹配数、各行提议与接受数、Joseph 注入次数及相邻接受间隔。实测频率用计数除以有效时长，零时长标记不可用，联合更新按两行、一次注入计。区分时间未到、行程不足、无图、歧义、死区、NIS 拒绝和重复历元。

导航结果继续沿用现有 `.rslt`、CSV 和统计格式。道路诊断单独写 CSV/JSONL，包括时间、地图快照、候选数、最佳及次佳分数、边 ID/原始 way ID、位置与投影、offset、航向差、横向距离及道路宽度、曲率、运动判据、速度、位置/航向行是否更新、跳过原因、Z/H/R、NIS、标准化及后验残差、更新前后 P 的关键分量、匹配与路由耗时、缓存命中率。更新计数区分匹配成功和滤波接受，便于评价错误约束对精度的影响。输出 OSM 数据署名和快照元数据，避免仅有匹配轨迹导致实验无法重现。

## 七、分阶段实施任务及验证计划

任务间以第三节的接口为准。每阶段先写针对具体行为的测试，确认失败，再实现并运行相关测试；不依赖公共在线服务的单元测试使用本地小型 XML/GraphML fixture 及模拟 HTTP 响应。测试文件计划新增至 `tests/road/`，由实施时确认仓库测试组织与依赖后执行。

| 阶段 | 实施任务与文件 | 预期可验证成果 |
|---|---|---|
| 1 | [ ] `road_config.py`, `road_types.py`, `osm_query.py`, `osm_loader.py`, `road_graph.py`, `road_cache.py`, `road_map_service.py`（XML/Overpass、OSMnx、离线缓存优先） | `test_osm_query.py`：bbox 顺序、XML 查询、429 退避、离线零请求、缓存命中；`test_road_graph.py`：双向/反向单行、环岛、桥隧、平行多重边、断裂引用、via-node 限制、快照切换。可通过项目内 API 查询一片地图并复用缓存 |
| 2 | [ ] `road_geometry.py`, `candidate_search.py`，完善 PBF 和 GMNS 导入 | `test_road_geometry.py`：E/N 投影、45°、端点外 alpha、曲线局部切向、逆向 offset、零长度、WGS84/ENU 转换；`test_candidate_search.py`：Top-K、双向、长路段交查询区、分块边界；`test_osm_loader.py`：多种输入归一化和属性缺失处理 |
| 3 | [ ] `road_routing.py`, `ubodt.py`, `road_matcher.py`, `road_trajectory.py` | `test_road_routing.py`：同边 offset 差、合法跨边、单行反向不可达、禁止/唯一允许转向、UBODT 与 Dijkstra 距离等价；`test_road_matcher.py`：平行路、交叉口、匝道、桥上/桥下、无候选、时间跳变、在线无未来数据；`test_road_trajectory.py`：路径顺序、首尾截取、断段、输出 |
| 4 | [ ] `road_constraint.py` 优先航向，随后横向边界/中心线及联合模型 | `test_road_constraint.py`：按实际 feedback 有限差分校验每个 H 块、角度环绕、杆臂正负、安装角、NIS、位置死区无量测、方向不可信只更新相应行；15 维/可选参数/TC 动态维数全覆盖 |
| 5a | [ ] `src/stream/road_sensor.py`、`src/stream/factory.py`、`src/core/data_types.py` 和 `road_manager.py` | `test_road_stream.py` 经工厂生成单载荷 road 包，验证禁用、缺图、纯匹配、过期快照、GNSS 掩码、重复时间、无附加线程和 EOF 等待；`test_road_schedule.py` 验证 §6.2 示例、低速行程限制、单行拒绝独立计时、断档无补发和配置非法值 |
| 5b | [ ] `road_manager.py`, `road_diagnostics.py` 与第六节调度/生命周期/配置接入 | `test_road_integration.py`：关闭默认与原导航对照、仅道路开关生效、LC/TC `Z-Hx`、普通运动、道路及 GNSS 各自仅对成功更新反馈一次，定稿后只显示一次、GNSS/IMU 插值重复时刻只更新一次、失败继续传播、异步地图覆盖切换、重初始化与资源关闭。LC/TC 更新次数以现有诊断标识核验 |
| 6 | [ ] 真实车载实验、性能测试和消融；实现 via-way 限制等补充 | `test_road_regression.py` 及固定地图快照回放：断网结果可复现、轨迹准确率、定位/航向变化、错误道路锁定率、重捕获耗时、候选/路由延迟与内存表现；必要时针对性优化 UBODT |

**调度与转向专项验收**

- 用事件序列验证运动时 Odo → NHC → 道路约束 → GNSS → 最终显示，静止时 ZUPT/ZARU 与 NHC 互斥。覆盖只有里程计、只有 NHC、无普通约束、GNSS 拒绝或掩码、同历元重试与插值分段。
- 构造 GNSS 前后最优路段不同的平行路场景。约束使用先验关联，最终匹配随 GNSS 后验切换。切换显示开关时，导航状态、P、道路注入次数和 GNSS 权重应一致。缺少车道几何时核对道路级降级与空车道编号。
- 以 8°/s 连续转向 2 s 验证累计 16° 触发禁用。另测瞬时急转、S 弯、359°→1°、恰好达到阈值、转弯结束后的连续恢复、静止及断档。禁用期间航向行接受数为零，横向行按自身质量判断，显示仍可工作。

频率验收使用固定地图和确定性合成观测，在 [0, 60 s) 的 100 Hz 成功传播序列上从 t=0 首采样。以已积满直行时间窗且普通约束预热完成为前提，按 §6.2 的理想条件，两行首个可用时刻为 1 s，应得到 120 个道路包、59 次航向接受、30 次横向接受、59 次道路 Joseph 注入。显示周期也设为 0.5 s 且各采样时刻均有定稿解时，另得到 120 次显示尝试。冷启动须单测转角窗口预热。分别插入重复时间、GNSS 分段、拒绝传播及非均匀 IMU 间隔，检查每个包只消费一次、每行间隔满足下限。用真实 LC/TC 入口核对 `SensorData.road → update_kind="osm" → feedback` 的时间戳、行标签和次数。纯匹配模式与关闭道路模式在同一输入下的导航状态和 P 应一致。

验证命令（实施时文件创建后运行）：`python -m pytest tests/road -q`，之后 `python -m pytest tests -q`；导航入口使用现有 `python src/main.py <配置文件>`，针对 LC 与 TC 选择项目已有车载数据及配置进行回放。功能关闭需通过已有回归测试；地图下载验证作为独立集成测试，普通测试无需网络。

**公式验收重点**

令每个误差状态单位扰动 $\epsilon$，采用现有反馈约定分别施加正负扰动，固定道路、局部坐标和匹配候选后计算

$$H_{:,i}^{FD}=-\frac{r(x\oplus\epsilon e_i)-r(x\oplus(-\epsilon e_i))}{2\epsilon}.$$

位置/姿态/安装角/车辆杆臂行与解析 H 对比（例如位置扰动 1e-3 m、角度扰动 1e-6 rad，绝对容差按浮点误差设置约 1e-5）；航向差跨 ±π 时使用角度归一化。测试四个基准方向及不同经纬度、非零 roll/pitch、非零安装角和杆臂；沿道路切向与 U 的位置列投影为零，位置/方向更新后对应局部残差应减小，死区内 P 不因不存在的地图量测而收缩。TC 模糊度/钟差列直接为零，保留由 P 的交叉耦合产生的间接修正能力。

**实车消融**（地图、IMU、GNSS 输入和时间区间固定，使用独立参考轨迹，以实际启用的既有功能为基线）

| 实验 | 配置与目的 |
|---|---|
| LC / SPP-TC / RTD-TC 基线 | `road.enabled=false`，原有算法 |
| 只匹配 | 开启总开关和显示，关闭 `constraint_enable`，比较 nearest 与 HMM 的最终显示路径 |
| OSM-Yaw | 仅航向更新，验证航向漂移、零偏估计和横向误差 |
| OSM-Pos | 仅横向更新，对照 boundary/centerline，检验非中心车道偏差 |
| OSM-Yaw-Pos | 双约束与独立行门控，评估联合效果 |
| 仅约束 | 开启约束、关闭显示，与同配置开启显示的结果对照，验证显示不回灌 |
| GNSS 噪声优化（后续） | 保持道路约束一致，仅切换自适应调权，比较 GNSS 新息、误拒率及导航误差 |
| OSM + 既有 NHC/Odo/Robust | 评估完整组合；若已有独立 AI 虚拟速度实验，按同样配置作为扩展对照 |

评估指标：道路正确匹配率（有标注时）、路径 edge 序列/路径长度、投影距离、GNSS 遮挡段的横向与沿路误差、水平 RMS/95% 分位、航向 RMS、可用率/错误锁路率、协方差一致性/NIS、重新捕获时间。使用人工合成道路加速度/路线测试，随后选真实车辆路段和有参考的 GNSS 中断、平行道路、路口、弯道、立交场景。记录地图读取/匹配延迟、CPU、内存和 UBODT 大小；以 100 Hz IMU 传播不中断、2 Hz 匹配满足时序预算为初始性能目标。

## 八、参考文章、项目与进一步阅读

- Wang et al. (2023), *An In-Vehicle Smartphone RTK/DR Positioning Method Combined with OSM Road Network*, Remote Sensing 15(2), 398. 重点看 §2.3 道路方向匹配和航向校正；直线长度 15 m、航向差 20°是论文筛选条件，可用作初始实验。该文使用 OSM2GMNS 处理原始数据。[文章](https://www.mdpi.com/2072-4292/15/2/398)
- Li, Tan, Hedrick (2009), *Map-aided GPS/INS Localization Using a Low-order Constrained Unscented Kalman Filter*. 道路横向及航向约束方法参考，结合本项目 EKF 重新推导。[DOI](https://doi.org/10.1109/CDC.2009.5400446)
- Atia & Waslander (2019), *Map-aided Adaptive GNSS/IMU Sensor Fusion Scheme for Robust Urban Navigation*, Measurement 131, 615–627. 参考 HMM/地图辅助与 GNSS 多路径调权，原文采用 Ontario 道路数据。[文章](https://www.sciencedirect.com/science/article/pii/S0263224118307899)
- Fouque & Bonnifait (2009), *On the Use of 2D Navigable Maps for Enhancing Ground Vehicle Localization*. 道路地图方向信息与车辆定位融合参考。[DOI](https://doi.org/10.1109/IROS.2009.5354456)
- Newson & Krumm (2009), *Hidden Markov Map Matching Through Noise and Sparseness*. HMM 发射/转移概率、Viterbi 和配套参考数据。[论文及数据](https://www.microsoft.com/en-us/research/publication/hidden-markov-map-matching-noise-sparseness/)
- Yang & Gidófalvi (2018), *Fast Map Matching, an Algorithm Integrating Hidden Markov Model with Precomputation*. UBODT、候选路段与高效路径计算。[DOI](https://doi.org/10.1080/13658816.2017.1400548) · [FMM GitHub](https://github.com/cyang-kth/fmm) · [FMM 文档](https://fmm-wiki.github.io/)
- [FMM 候选搜索源码](https://cyang-kth.github.io/fmm/network_8cpp_source.html)、[几何算法](https://cyang-kth.github.io/fmm/namespace_f_m_m_1_1_a_l_g_o_r_i_t_h_m.html)、[FMM 主算法](https://cyang-kth.github.io/fmm/fmm__algorithm_8cpp_source.html)，仓库对应参考位于 `tools/fmm/`。
- [OSMnx GitHub](https://github.com/gboeing/osmnx)、[OSMnx API](https://osmnx.readthedocs.io/en/stable/user-reference.html)、[OSM2GMNS GitHub](https://github.com/jiawlu/OSM2GMNS)、[OSM2GMNS API](https://osm2gmns.readthedocs.io/en/stable/public-api.html)、[LeuvenMapMatching](https://github.com/wannesm/LeuvenMapMatching) 增量匹配参考。

实施优先级为地图内置查询及有向路网 → 候选投影与 HMM/FMM 原生匹配 → 道路航向观测 → 横向道路边界及联合观测 → LC/TC 真实数据验证。各阶段可独立调用和回归，最终统一从 `src/core/road/` 提供完整路网能力。
