# 五张正文表与统计口径

复用保存 CSV，保留精确值；正文显示值只作注明的小数位舍入。五张表分别对应第2.1、4.2、4.3、4.4、4.5节。

## 表1 工业路径数据集统计

| 机器人 | 程序目标点 | 常规工艺路径 | 工艺目标点 | 离散采样点 |
| --- | --- | --- | --- | --- |
| R11 | 452 | 57 | 184 | 1954 |
| R12 | 191 | 24 | 84 | 1001 |
| R21 | 437 | 57 | 184 | 1884 |
| R22 | 192 | 24 | 83 | 957 |
| 合计 | 1272 | 162 | 535 | 5796 |

[CSV 精确值](Table01_dataset.csv) · [独立 Markdown 表](Table01_dataset.md)

来源：[data/processed/manifest.json](../../data/processed/manifest.json)。

## 表2 全量运动学规划性能（V3 同批，152 条共同成功任务）

| 方法 | 1 s | 2.5 s | 5 s | 10 s | 50 s | 共同成功 TTV 中位数/s |
| --- | --- | --- | --- | --- | --- | --- |
| 数值连续 IK | 0/162 | 15/162 | 91/162 | 124/162 | 159/162 | 4.422 |
| 生成式规划 | 123/162 | 141/162 | 141/162 | 145/162 | 152/162 | 0.743 |

[CSV 精确值](Table02_planning_performance.csv) · [独立 Markdown 表](Table02_planning_performance.md)

来源：[results/aggregate/v3/task_metrics.csv](../aggregate/v3/task_metrics.csv)；[results/aggregate/v4/v3_paired_first_solution.csv](../aggregate/v4/v3_paired_first_solution.csv)。

## 表3 优化路径质量（三方法共同成功的 44 次运行，任务级中位数）

| 指标 | 基础法兰 LM | 常规 TCP LM | 有界 TCP LM |
| --- | --- | --- | --- |
| 最大 TCP 位置误差/mm | 0.01532 | 0.00736 | 0.00519 |
| 最大 TCP 姿态误差/° | 0.00070 | 0.00209 | 0.00605 |
| 最大相邻转轴变化/° | 0.3478 | 0.3708 | 0.2815 |
| 最大相邻外轴变化/mm | 4.4163 | 4.6431 | 2.5518 |
| 首次有效解时间/s | 0.2842 | 0.3695 | 0.6730 |

[CSV 精确值](Table03_optimization_quality.csv) · [独立 Markdown 表](Table03_optimization_quality.md)

来源：[results/paper_final_v3/E3_common44_quality.csv](../paper_final_v3/E3_common44_quality.csv)；[results/aggregate/v4/kinematic_tasks.csv](../aggregate/v4/kinematic_tasks.csv)。

## 表4 原网格配置性能（seed 1，计时不含新增间距修正及独立审计）

| 原网格方法 | 通过数/33 | 共同成功 TTV 中位数/s |
| --- | --- | --- |
| 生成式规划＋事后检查 | 26/33 | — |
| 生成式规划＋网格反馈 | 31/33 | 1.696 |
| 数值候选＋网格反馈 | 31/33 | 2.402 |

[CSV 精确值](Table04_original_mesh_performance.csv) · [独立 Markdown 表](Table04_original_mesh_performance.md)

来源：[results/paper_final_v3/E4_pass_rates.csv](../paper_final_v3/E4_pass_rates.csv)；[results/paper_final_v3/E4_paired_runtime.csv](../paper_final_v3/E4_paired_runtime.csv)；[results/aggregate/v4/collision_tasks.csv](../aggregate/v4/collision_tasks.csv)。

## 表5 四条 V4.2 修正路径的 Isaac Sim 仿真验证

| 工艺路径 | 加密命令状态数 | 最大位置误差/mm | 最大姿态误差/° | 加密路径源区间下界/mm |
| --- | --- | --- | --- | --- |
| R12_W002 | 12 | 0.002665 | 0.00005644 | 268.068 |
| R12_W018 | 56 | 0.002837 | 0.00012196 | 104.585 |
| R12_W019 | 26 | 0.002641 | 0.00011119 | 153.201 |
| R22_W024 | 144 | 0.003726 | 0.00013209 | 110.374 |
| 合计 | 238 | — | — | — |

[CSV 精确值](Table05_v42_simulation.csv) · [独立 Markdown 表](Table05_v42_simulation.md)

来源：[results/aggregate/v42/simulation_results.csv](../aggregate/v42/simulation_results.csv)；[results/paper_final_v3/E5_simulation_checks.csv](../paper_final_v3/E5_simulation_checks.csv)。

表2保留全部162条分母，共同成功时间限152条；表3为44次共同成功运行；表4的时间属于原网格配置，不含V4.2缓存重选和离线复核；表5为四条修正路径的238个加密命令状态。R12_W018的加密路径下界为104.585 mm，图6原节点路径下界为99.562 mm。
