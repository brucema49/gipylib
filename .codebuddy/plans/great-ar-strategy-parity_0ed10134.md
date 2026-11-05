---
name: great-ar-strategy-parity
overview: 按因果顺序整体实现 GREAT-MSF 的 RTK-TC 模糊度固定策略（码噪声隔离、后验状态输入、协方差与偏差状态、TCAR 判决、错固定防护），每阶段用 tests/tc 与统一 1 Hz 端到端 A/B 验证，目标全段 3D RMSE 达到 GREAT 的 0.4539 m 且不产生伪固定。
todos:
  - id: baseline-gates
    content: 固化基线与阶段门控测试，确认 21 passed 与 0.8903 m
    status: completed
  - id: stage-a-code-noise-ar-timing
    content: 阶段 A：码噪声隔离与 AR 时序，A/B 验证
    status: completed
    dependencies:
      - baseline-gates
  - id: stage-b-covariance-bias-states
    content: 阶段 B：完整协方差与 ISB/IFB 状态，A/B 验证
    status: completed
    dependencies:
      - stage-a-code-noise-ar-timing
  - id: stage-c-tcar-guard
    content: 阶段 C：EWL/WL/NL TCAR 与单星卡方防护
    status: completed
    dependencies:
      - stage-b-covariance-bias-states
  - id: stage-d-fix-back-substitution
    content: 阶段 D：虚拟整数约束回代与配置对齐
    status: completed
    dependencies:
      - stage-c-tcar-guard
  - id: stage-e-acceptance
    content: 阶段 E：端到端验收、重绘图与结论记录
    status: completed
    dependencies:
      - stage-d-fix-back-substitution
  - id: regression-cleanup
    content: 全套回归、清理产物并归档诊断数据
    status: completed
    dependencies:
      - stage-e-acceptance
---

# GREAT AR 策略对齐 — 第二轮（解决高程伪固定）

## 背景与已完成

- 数据集 campus-01 / MSF_20201027，统一 1 Hz 口径（561 历元）。
- 基线 `arfinal`：3D 0.8903 m；GREAT：0.4539 m。
- **阶段 A 已完成**（保留，配置开关默认关闭）：码噪声隔离 + 后验 AR，3D 0.7115 m（−20%），AR 固定 0，无伪固定。
- **阶段 B 已实测为负收益并回退**：协方差/过程噪声修复使 σ 0.458→0.084 周、固定率 74.8%，但固定历元 U 偏 +1.525 m（3D 1.482）。结论：σ 已足够，瓶颈是**高程整数分支正确性**。

## 第二轮目标

在阶段 A 基础上，重开协方差前置（默认关闭），实现 WR/NL 分级与固定正确性防护，消除高程伪固定，使全段 3D ≤ 0.4539 m、clean ≤ 0.25 m、单次解算 ≤ 5 分钟。

## 阶段划分（第二轮）

- **C1 协方差前置**：重开阶段 B 的两处修复（`udbias` 不重复注入 `prnbias`、`sync` 不覆盖 TC 后验对角），由 `tc.great_ambiguity_policy` 控制。门控：σ p50 ≤ 0.10 周，固定率 > 50%。
- **C2 宽巷/窄巷分级**：在 `TcAmbiguity` 增加 WL/NL 两级固定。用 L1/L2 模糊度构造宽巷 `N_wl=N1−N2`、`Q_wl=Q11+Q22−2Q12`，先固定 WL，再用 WL 约束固定 N1（NL）；两级一致才写回。门控：固定历元 U RMS ≤ 0.5 m。
- **C3 固定正确性防护**：固定后校验 WL/NL 一致性（`N1_fixed−N2_fixed` 与 `N_wl_fixed` 的差 ≤ 阈值），不一致则回退浮点；保留 `pos_jump_reject`。门控：无 >1 m 伪固定尖峰。
- **D 回代与配置**：固定后删除已固定卫星模糊度并重建 DD（`_N_stored`/`nav.x` 清理），可选虚拟整数约束；对齐 `minlock`/`part_fix_num` 仅做 A/B，不默认启用。
- **E2 验收**：全套 tests、1 Hz A/B、重绘图、结论与遗留。

## 约束

- 所有新策略配置开关控制、默认关闭；`rtktc-final.yaml` 默认行为不变。
- 每阶段先写失败测试，再做实现；每阶段 A/B 门控未通过即回退并记录。
- 不使用 NHC/ZUPT 补偿；不引入外部 UPD 产品。
- 输出到 `data/sample_data/output/great-ar-stage-c*/`，保留 arfinal 与 stage-a 作为对照。

## 验收

- 阶段 C1：σ p50 ≤ 0.10 周、固定率 > 50%。
- 阶段 C2/C3：固定历元 U RMS ≤ 0.5 m，无 >1 m 伪固定尖峰。
- 最终：全段 3D ≤ 0.4539 m，clean ≤ 0.25 m，运行 ≤ 5 分钟，`tests/tc` 全绿。

## 关键文件

- `src/core/gnss/rtklib/rtkpos.py`（udbias 过程噪声开关）
- `src/core/tc/tc_measurement.py`（TC 后验协方差保留）
- `src/core/tc/tc_ambiguity.py`（WL/NL 分级与一致性校验）
- `src/core/tc/tc_integration.py`（AR 调用、写回、防护、诊断）
- `tests/tc/`（阶段门控、WL/NL 单元、防护回归）
- `data/sample_data/rtktc-great-ar-stage-c*.yaml`（阶段配置）