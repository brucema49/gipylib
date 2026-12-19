---
name: static_phone_rtk_baseline_comparison
overview: 用本机 gfzrnx 把基站/星历裁剪到手机观测时段并统一预处理输入，在两侧参数严格对齐的前提下，分别用本项目 `src/main.py` 与 `tools/rtklib/build/rnx2rtkp.exe` 完成单频 GPS+GAL 与 GPS+GLO+GAL+BDS 两套星座的 float / continuous-fix / fix-and-hold 共 12 组 kinematic RTK 解算，结果写入 `data/static_phone/output`，绘制以静态真值为基准的 ENU 误差、固定率与相对 RTKLIB 差异对比图，并给出差异清单、根因诊断与改进建议。本轮为阶段一：只新增实验脚本/配置/报告产物，不修改 `src/` 中的 RTK/AR 算法源码；阶段二的代码改进需用户确认差异优先级后另行实施。
todos:
  - id: prepare-inputs
    content: 用 gfzrnx 裁剪归一化共同输入至 output/inputs，并提取 Q=1 真值均值
    status: completed
  - id: build-configs
    content: 用 [subagent:code-explorer] 核对参数语义，生成 12 组 conf/yaml 及对齐表
    status: completed
    dependencies:
      - prepare-inputs
  - id: run-matrix
    content: 执行 12 组 rnx2rtkp.exe 与 src/main.py 解算，记录命令日志并校验输出
    status: completed
    dependencies:
      - build-configs
  - id: evaluate-plot
    content: 解析 pos 计算固定率/RMSE/相对差，绘制误差对比图并输出统计表
    status: completed
    dependencies:
      - run-matrix
  - id: diagnose-report
    content: 用 [subagent:code-explorer] 与 [skill:systematic-debugging] 编写差异诊断报告与改进优先级
    status: completed
    dependencies:
      - evaluate-plot
  - id: verify-baseline
    content: 用 [skill:verification-before-completion] 复核产物完整性与可复现性，确认未改 src
    status: completed
    dependencies:
      - evaluate-plot
      - diagnose-report
---

# 静态手机数据 RTK 与 RTKLIB 基线对比实验（阶段一）

## User Requirements

- 使用 `data/static_phone/2025_0906_190703_mate40` 的静态手机观测与基站观测；**时间窗裁剪只作用于基站观测值文件**；星历（混合导航 MN.rnx）不做时段裁剪、只做 RINEX 3.02 格式转换。
- **执行中变更（用户确认）**：手机 `gnss_log.obs` **完全不改写，保持原始 RINEX 3.01**，作为两套程序完全相同的共同输入；
- 不再要求手机 obs 统一为 3.02；3.02 只作用于基站 obs 与星历。
- 起因：gfzrnx 对原始手机 obs 因 `>` 行尾 Android 时钟字段判定 `corrupt epoch record - clock offset` 而跳过全部 4020 个历元；清洗后虽可转换，但会改写 `SYS / # / OBS TYPES`（GLONASS `L1C` 列丢失、头声明与数据列错位），不宜作为共同输入。
- C 版 `tools/rtklib/src/rinex.c:747-763` 对 ver.3 只读 `>` 行前 35 列，行尾多余字段无害；本项目 `src/core/gnss/rtklib/rinex.py:399-413` 同样只读前 35 列。
- **为本项目添加 RINEX 3.01 读取支持**（用户确认的最小改动档）：解除 `src/utility/input_validation.py:60` 的版本下界限制；核对 3.01 头标签与观测码（含 BDS `C2I`、GLONASS 列）在 `rinex.py` / `rinex_improve.py` / `gnutlib/rinexo3.py` 中的处理；新增 3.01 解析回归测试。属于 IO/解码层改动，**不改动 RTK/AR 算法源码**。
- 从真值文件取静态固定解均值作为手机静止真值（用户已确认与手机观测为同一物理点位，虽时段早约 1.5 小时）；同时输出相对参考程序的逐历元差与去均值/去常数偏置统计。
- 本项目与参考程序分别完成**单频多系统 RTK 浮点解 + 固定解**，结果统一输出到 `data/static_phone/output`，并绘制定位误差对比图。
- 解算矩阵：2 个程序 × 2 套星座（GPS+GAL 干净基线、GPS+GLO+GAL+BDS 四系统）× 3 种解（浮点、连续固定、保持固定）= 12 组；两套程序参数严格对齐；均采用动态逐历元模式、正向滤波。
- 本轮为**阶段一**：建立可复现基线、误差对比图/统计表与差异清单、根因判断、按优先级排序的改进建议；阶段二的代码改进须待用户确认差异优先级后另行实施。
- 所有配置、输入、命令、输出与评估报告集中留痕，遵循项目「同窗口、同真值、同评估规则」的实验规则。

## Product Overview

一个可复现的静态实测对比实验产物集：原始 3.01 手机 obs + 裁剪/转换后的 3.02 基站 obs 与星历、双程序同窗口解算、统一真值与评估口径、误差对比图与统计表、可追溯的差异诊断报告，以及待确认的改进优先级清单；附带本项目 RINEX 3.01 读取能力与回归测试。

## Core Features

- **数据准备与真值**：仅基站 obs 做时段裁剪并转 3.02；星历只转 3.02；手机 obs 保持原始 3.01 只读；逐项校验转换产物头/历元/观测类型/星历完整性；从真值 `.pos` 取 Q=1 固定解均值。
- **3.01 读取支持**：放宽 RINEX 版本校验下界；验证 3.01 头与观测码在本项目解码链路中的等价性；回归测试覆盖版本校验、头解析、历元解析与 `>` 行尾多余字段容错。
- **对齐解算与留痕**：由单一参数真源生成 12 组配置，执行两套程序、记录命令与日志、校验每份结果的时间范围/历元数/解状态。
- **统一评估**：固定率、ENU 与水平/三维误差、收敛时间、去均值统计、两套程序同配置的逐历元相对差，以及两侧输出历元对齐率。
- **可视化**：ENU 误差时序、浮点/固定对比、两星座对比、误差分布与固定率/卫星数时序、相对差异图；按程序与解类型分色分型。
- **差异诊断**：按 RINEX 版本/观测码与频点映射、历元时间同步、卫星筛选、随机模型、大气改正、AR 判决与保持策略等维度给出可复现差异、证据位置、根因与优先级建议，并标注 ratio 字段缺失与真值时段偏置等评估限制。

## Tech Stack Selection

- **本项目解算**：`src/main.py` + 完整 YAML（`ins.enabled: "off"`、`gnss.positioning_mode: rtk`），Python 3.12.4。
- **参考程序解算**：`tools/rtklib/build/rnx2rtkp.exe`（宏 `ENAGLO/ENAGAL/ENACMP` 已启用 GPS+GLO+GAL+BDS）+ 由 `tools/rtklib/data/Dataset_1_23/rtd.conf` 派生的 `.conf`。
- **裁剪/转换**：`C:\Users\mxl\exe\gfzrnx.exe`（gfzrnx 2.2.0，`-epo_beg` + `-d` 实现时段裁剪，`-vnum 3.02` 改头版本；**无 `-epo_end` 选项**）。
- **评估与绘图**：`numpy 1.26.4`、`matplotlib 3.8.4`、`PyYAML 6.0.1` + 标准库；PowerShell 命令留痕。
- **测试**：`pytest`（仓库既有）。
- **格式契约**：两侧 `.pos` 均为 `week sow lat lon h Q ns ... age ratio`，Q：1=FIX、2=FLOAT、4=DGPS、5=SINGLE（`src/log/solution_writer.py:71-83,131-138`）。
- **版本依据**：`src/utility/input_validation.py:50-71` 原只接受 `3.02 <= version < 4.0`；`src/core/gnss/rtklib/rinex.py:56,175,337` 的 `self.ver` 仅赋值、不参与解析；`src/utility/gnutlib/rinexo3.py:46-64` 的 `fix_band()` 对 `version <= 3.03` 统一按 BDS `C1x→C2x`/`C3x→C6x` 归一化；`tools/rtklib/src/rinex.c:436-438` 在 3.02 下把 BDS obs 码第二字符 '1'→'2'。3.01 与 3.02 的 OBS 头/记录布局一致，故只需解除校验下界并补充兼容核对。

## Implementation Approach

流水线：**共同输入（原始 3.01 + 3.02 裁剪/转换）→ 单一参数真源 → 双程序解算 → 统一解析评估 → 诊断报告**。

1. **输入分工（最终口径）**：

- **手机 obs**：`data/static_phone/2025_0906_190703_mate40/gnss_log.obs`，原始 RINEX 3.01，4020 个小数秒历元（含近似重复历元）、`>` 行尾带 Android 时钟字段、`APPROX POSITION XYZ` 全 0、无 `INTERVAL` 头；**不裁剪、不清洗、不转换、不改时标**，两侧 `rover` 输入均指向该文件。
- **基站 obs**：`Test2490_R_20252490000_01D_01S_MO.rnx`（3.04，1 s 整秒、00:00–13:28）用 gfzrnx `-epo_beg 2025-09-06_11:05:00 -d 4260` 裁到 11:05–12:16 GPST + `-vnum 3.02`。
- **星历**：`Test2490_R_20252490000_01D_MN.rnx`（3.04 混合导航，全日）只用 gfzrnx `-vnum 3.02` 转换，保留全部星历记录。
转换产物写入 `output/inputs/`；gfzrnx 的 `-vnum` 会警告 "only header VERSION number is changed to 3.02"，需读回头版本并记录，不得仅凭命令行假设。

2. **3.01 支持（最小改动）**：

- `src/utility/input_validation.py`：版本下界由 `3.02` 放宽到 `3.00`（覆盖 3.00/3.01），同步更新错误信息；保留 `first[20:21] == kind` 与 `END OF HEADER` 校验。
- 只读核对 `src/core/gnss/rtklib/rinex.py`（`decode_obsh`/`decode_obs` 的固定列解析）、`src/utility/rinex_improve.py`（`parse_obs_header`、`fix_band` 版本分支）、`src/utility/rinex_simplifier.py` 对 3.01 头标签（`SYS / PHASE SHIFT` 单数、BDS `C2I`、GLONASS 4 列声明但仅 3 个数值）的处理；只在发现真实不兼容时做最小修补，并全部记录。
- 新增 `tests/test_rinex_301.py`：自包含小型 3.01 obs 样本（不依赖被 gitignore 的 `data/`）覆盖版本校验、头解析、观测码映射、历元解析、`>` 行尾字段容错；另加一个「真实手机 obs 存在时才运行」的集成检查。运行 `pytest tests/test_rinex_301.py -q`。
- 不动 `src/core/gnss/rtklib/{rtkpos,mlambda,postpos}.py` 等算法源码。

3. **历元时标差异保留为诊断维度**：手机小数秒 vs 基站整秒由两侧各自处理（RTKlib `misc-timeinterp`/`pos2-maxage`，项目 `interp_base`/`maxage` + `rinex.py:692-723` 最近历元匹配）；评估层按 `week/sow` 就近归并并统计对齐率，避免把时间同步误判为算法差异。
4. **单一参数真源 + 参数对齐表**：`nf/pmode/armode/thresar/elmin/cnr/prnbias/maxinno/maxcode/eratio/rb/gnss_t` 集中定义后翻译成项目 YAML 与 RTKlib `.conf`。语义不一一对应项（`cnr_min` vs `pos1-snrmask_*`、硬编码广播电离层/Saastamoinen vs `pos1-ionoopt/tropopt`、`eratio` vs `stats-eratio1/2`、`maxinno` vs `pos2-rejionno`）标注「近似/不可对齐」，不伪造等价。
5. **基站坐标统一**：`APPROX POSITION XYZ = -2267041.5940 5006693.2490 3225621.8709` 两侧同值；`rtd.conf` 的 DOY244 精坐标仅作核对。绝对误差中的常数偏置由「去均值统计 + 相对差」规避。
6. **解算口径**：kinematic + forward；float = `armode 0` / `pos2-armode=off`；continuous = `armode 1` / `continuous`；hold = `armode 3` / `fix-and-hold`；`thresar=3.0`；`nf=1` / `pos1-frequency=l1`；星座位掩码 GPS+GAL=9、GREC=45。项目已验证基线 `prnbias=0.03`、`maxinno=5.0`、`maxcode=30.0` 写入两侧。
7. **ratio 限制**：项目 `.pos` 的 `age/ratio` 恒 0.0（`solution_writer.py:59,137`），本轮以 Q 固定率、卫星数与 stat/trace 替代，并在报告中记为诊断限制；不为诊断改 `src/`。
8. **性能与可靠性**：12 组 × 约 4020 历元的纯 Python 逐历元 RTK 是瓶颈；顺序执行 + 幂等断点续跑 + 每组独立日志；评估层 numpy 一次读入、按 `week/sow` 归并对齐。
9. **避免技术债**：沿用 `tools/*.py` 即席脚本约定；复用 `man/manual.md` 第 2 章参数表、`rtd.conf` 模板与 `.pos` 契约；不新增第三方依赖、不重构算法、不覆盖任何原始数据文件。

## Implementation Notes

- `tools/` 与 `data/` 被 `.gitignore` 忽略，`search_content/search_file` 会跳过；脚本内一律使用绝对路径，中文文件名用 UTF-8 / PowerShell `-LiteralPath`。
- **gfzrnx 两条命令**：
- `gfzrnx -finp <base_MO.rnx> -fout <inputs/base_302.rnx> -f -epo_beg 2025-09-06_11:05:00 -d 4260 -vnum 3.02`
- `gfzrnx -finp <nav_MN.rnx> -fout <inputs/nav_302.rnx> -f -vnum 3.02`
`-epo_end` 不是合法选项；`-vnum` 只改头版本号，正文按 gfzrnx 最高支持的 RINEX 3 布局输出，3.02/3.04 的 OBS/NAV 记录布局一致，需读回校验。
- **不再生成/使用** `rover_clean_301.obs`、`rover_302.obs` 与试转换探针文件；已生成的临时文件需清理。
- **3.01 兼容核对点**：头 `SYS / PHASE SHIFT`（3.01 单数标签，两侧程序均忽略）、BDS `C2I`（`sig_tbl["2I"]→rSIG.L7X`）、GLONASS 头声明 4 列但每行仅 3 个数值（SNR 落在第 3 列）、`>` 行尾 14 位 Android 时钟字段、`APPROX POSITION XYZ` 全 0（项目用配置 `rb`/`rr_f`，不依赖该头）。
- **项目 YAML 必须写完整 `gnss` 段**：`rtklib_config_adapter.py:41-180` 对约 40 个键硬索引；`freq_*` 可省略由 `auto_freq_plan` 派生；`rover_path` 指向原始 3.01 文件，`base_path`/`eph_path` 指向 `output/inputs/` 的 3.02 文件。
- **RTKlib `.conf`**：从 `rtd.conf` 复制覆盖；`out-solformat=llh`、`out-timesys=gpst`、`out-timeform=tow`、`out-outhead=on`；`ant2-postype=xyz` 写统一基站坐标。
- **失败即留痕**：每组记录命令、退出码、stdout/stderr 到 `results/logs/`；校验输出行数、SOW 范围、Q 合法性；失败不掩盖。
- **图表字体**：Windows 下统一英文轴标签或显式 `Microsoft YaHei/SimHei`，150 dpi PNG。
- **范围控制**：新增文件仅在 `tools/static_phone_rtk/`、`tests/`、`data/static_phone/output/`；唯一 `src/` 改动是 `src/utility/input_validation.py` 的版本校验（IO 层）。若发现必须改动算法源码才能完成基线，先停止并向用户说明。

## Architecture Design

```mermaid
flowchart LR
  A[原始 3.01 手机 obs 只读] --> D[共同输入\nrover=3.01 原始\nbase/nav=3.02 转换]
  B[基站 obs] --> C[gfzrnx 时段裁剪 + 3.02]
  N[星历] --> C2[gfzrnx 仅转 3.02]
  C --> D
  C2 --> D
  S[src/utility/input_validation.py\n放宽 3.01 + 回归测试] --> G2
  D --> E[参数真源 settings.py]
  E --> F[12 组 conf/yaml 与对齐表]
  F --> G1[rnx2rtkp.exe]
  F --> G2[src/main.py 支持 3.01]
  G1 --> H[12 份 pos 与日志]
  G2 --> H
  H --> I[统一解析 时间对齐 统计]
  I --> J[误差对比图 与 metrics.csv]
  J --> K[差异诊断报告 与 改进优先级]
```

`settings.py` 是唯一配置真源；`prepare_inputs.py` 只产出基站/星历转换产物与真值；`make_configs.py` 生成配置与对齐表；`run_matrix.py` 编排执行与留痕；`evaluate.py` 负责 `.pos` 解析、LLH→ECEF→ENU、按 week/sow 对齐与指标；`plot_compare.py` 出图。诊断报告由执行者依据指标、图表与源码对照撰写，不由脚本臆造结论。

## Directory Structure

```
e:/program_project/python/GInsStream/
├── src/utility/input_validation.py        # [MODIFY] 版本下界 3.02 -> 3.00，错误信息同步
├── tests/test_rinex_301.py                # [NEW] 3.01 读取回归测试（自包含样本 + 可选真实数据集成检查）
├── tools/static_phone_rtk/                # [NEW] 实验工具包
│   ├── settings.py                        # 唯一参数真源；rover 路径指向原始 3.01
│   ├── prepare_inputs.py                  # 只跑两条 gfzrnx 命令；校验；truth.json
│   ├── make_configs.py                    # 12 组 .conf/.yaml + parameter_alignment.md
│   ├── run_matrix.py                      # CLI 编排、命令留痕、断点续跑、结果校验
│   ├── evaluate.py                        # .pos 解析/坐标转换/对齐/指标 -> metrics.csv, summary.json
│   └── plot_compare.py                    # 误差对比图 -> figures/
└── data/static_phone/output/              # [MODIFY] 全部产物
    ├── inputs/                            # base_302.rnx（唯一被裁剪）、nav_302.rnx（仅转换）、
    │                                      # gfzrnx_*.log、inputs_validation.md、inputs_summary.json、commands_prepare.txt
    ├── configs/                           # 12 组 .conf/.yaml、parameter_alignment.md
    ├── results/  └── logs/                # 12 份 .pos、逐组 stdout/stderr、运行校验摘要
    ├── figures/                           # 6 类误差对比 PNG
    ├── truth.json, metrics.csv, summary.json, commands.txt, run_all.ps1
    └── REPORT.md                          # 差异诊断报告与改进优先级、阶段二待确认项、评估限制
```

只读引用：`man/manual.md`、`skills/项目当前状态.md`、`src/main.py`、`src/core/gnss/rtklib/*`、`src/stream/internal_gnss_sensor.py`、`src/log/solution_writer.py`、`src/utility/{rinex_improve,rnx_simplifier}.py`、`tools/rtklib/**`、`data/static_phone/2025_0906_190703_mate40/` 全部原始文件。

## Todo 映射

现有 6 项 todo 保持不变；第 1 项 `prepare-inputs` 除裁剪/转换与真值提取外，还包含「新增 RINEX 3.01 读取支持与回归测试」及「清理不再使用的手机 obs 转换中间产物」。

## Agent Extensions

### SubAgent

- **code-explorer**：核对项目 YAML 与 RTKlib `.conf` 键语义映射（`cnr_min`/`snrmask`、`eratio`/`stats-eratio*`、`maxinno`/`pos2-rejionno`、大气、`misc-timeinterp` vs `interp_base`/`maxage`）、3.01/3.02 观测码处理差异（`sig_tbl` 的 `"2I"→L7X` 与 C 版 `rinex.c:436-438,669-683`），以及诊断阶段逐环节对照 Python 与 C 的观测选择、双差构建、LAMBDA/MLAMBDA、ratio 检验与 fix-and-hold。输出带精确行号的「参数对齐表」与「算法差异证据链」。

### Skill

- **systematic-debugging**：当结果出现固定率骤降、误差量级异常、两星座行为反转、3.01 解析异常时，先形成假设并用可复现只读检查验证，再写入改进建议。
- **verification-before-completion**：声明完成前复核 3.01 回归测试结果、输入版本与裁剪范围、12 份 `.pos` 历元数/SOW/Q、图表与统计表齐全、`commands.txt` 可复现，并确认除 `input_validation.py` 外未改动 `src/`。