# 8 张正文图：图号、中文图注与数据来源

状态：FROZEN，2026-12-04。五章结构，8 张正文图、5 张正文表。图表身份以 FREEZE_MANIFEST.json 为准；后续进入论文文字撰写，不自动更换数据或路径版本。

[当前8图合订本（私有）](../paper_submission_8fig_private/PAPER_SUBMISSION_8_FIGURES_clearance_rev.pdf)

| 图号 | 图名 | 所属节 | 原图 | 处理 | 格式 |
|---|---|---|---|---|---|
| 图1 | 工业场景与七自由度机器人模型 | 2.1–2.2 | M1(a,b) + M2(a) | 复用素材合并/精简 | [PDF](../paper_submission_8fig_private/Fig01_industrial_scene_robot.pdf) · [SVG](../paper_submission_8fig_private/Fig01_industrial_scene_robot.svg) · [PNG](../paper_submission_8fig_private/Fig01_industrial_scene_robot.png) |
| 图2 | 融合工业约束的生成式路径规划框架 | 3.1 | M3 | 复用素材合并/精简 | [PDF](Fig02_planning_framework.pdf) · [SVG](Fig02_planning_framework.svg) · [PNG](Fig02_planning_framework.png) |
| 图3 | 计算预算与累计规划成功率 | 4.2 | E2-1 | 原曲线与版式，移动标注 | [PDF](Fig03_budget_success.pdf) · [SVG](Fig03_budget_success.svg) · [PNG](Fig03_budget_success.png) |
| 图4 | TCP 有界尺度优化消融 | 4.3 | E3-1 | 原样复用 | [PDF](Fig04_optimization_ablation.pdf) · [SVG](Fig04_optimization_ablation.svg) · [PNG](Fig04_optimization_ablation.png) |
| 图5 | 困难工艺路径的优化过程 | 4.3 | E3-2 | 复用素材合并/精简 | [PDF](Fig05_difficult_path_optimization.pdf) · [SVG](Fig05_difficult_path_optimization.svg) · [PNG](Fig05_difficult_path_optimization.png) |
| 图6 | 几何间距敏感性及必要修正 | 4.4 | E4-3 | 仅修正标注 | [PDF](Fig06_clearance_sensitivity_repair.pdf) · [SVG](Fig06_clearance_sensitivity_repair.svg) · [PNG](Fig06_clearance_sensitivity_repair.png) |
| 图7 | 几何间距约束下的机器人构型优化对比 | 4.4 | E4-4 | 复用素材合并/精简 | [PDF](../paper_submission_8fig_private/Fig07_mesh_clearance_configuration.pdf) · [SVG](../paper_submission_8fig_private/Fig07_mesh_clearance_configuration.svg) · [PNG](../paper_submission_8fig_private/Fig07_mesh_clearance_configuration.png) |
| 图8 | Isaac Sim 工业机器人运动序列 | 4.5 | E5-1 | 原样复用 | [PDF](../paper_submission_8fig_private/Fig08_isaac_motion.pdf) · [SVG](../paper_submission_8fig_private/Fig08_isaac_motion.svg) · [PNG](../paper_submission_8fig_private/Fig08_isaac_motion.png) |

图1、图7、图8含私有工业派生图；仅留在授权本机与服务器。所有 PNG 为 600 dpi 成品画布，CAD 原帧分辨率保持原样。

## 图1：工业场景与七自由度机器人模型

**中文图注：** 工业场景与七自由度机器人模型。（a）共同车身坐标系下的 162 条已分配参考 TCP 路径；R11、R12、R21、R22 分别为 57、24、57、24 条，不同工艺窗口不连接。（b）同一车身与参考路径的俯视分布。（c）保存构型上的 ABB 六转轴运动链、名义直线外轴 J0、法兰 F 与 TCP。J0 和工具偏移线为运动学注释，不代表已建模的实体导轨或完整喷枪。路径是输入参考，本文逐任务规划单台机器人。

**数据及素材来源：**
- [results/paper_final_v2_private/scene_b/render_manifest.json](../paper_final_v2_private/scene_b/render_manifest.json)
- [results/paper_final_v3_private/reused_frames/original/render_manifest.json](../paper_final_v3_private/reused_frames/original/render_manifest.json)
- [data/processed/manifest.json](../../data/processed/manifest.json)
- [scripts/paper_final_v2_data.py](../../scripts/paper_final_v2_data.py)
- [scripts/final_paper_diagrams.py](../../scripts/final_paper_diagrams.py)

## 图2：融合工业约束的生成式路径规划框架

**中文图注：** 融合工业约束的生成式路径规划框架。公共模块复用 IKFlow 固定路径潜变量候选与动态规划技术；蓝色分支采用 TCP 有界尺度优化，绿色分支采用网格反馈、名义间距筛选及区间验证，两种配置分别评价。绿色分支复用已有路径和细化候选池：满足节点间距的原路径跳过重选，其他路径执行必要候选重选与 DP，随后均须通过线性关节插值区间接受及独立 FCL/包含复核。四条实际修正均在 DP 后通过，常规 TCP LM 仅保留为必要时接口；左侧有界 LM 未并入已评价的网格分支。未通过或未决路径不放行，Isaac Sim 仅验证代表性已接受网格路径。

**数据及素材来源：**
- [src/industrial_cppflow/tcp_optimization.py](../../src/industrial_cppflow/tcp_optimization.py)
- [src/industrial_cppflow/stable_lm.py](../../src/industrial_cppflow/stable_lm.py)
- [src/industrial_cppflow/clearance_scene.py](../../src/industrial_cppflow/clearance_scene.py)
- [scripts/v4_collision_plan.py](../../scripts/v4_collision_plan.py)
- [scripts/v42_replan.py](../../scripts/v42_replan.py)
- [docs/V42_collision_report.md](../../docs/V42_collision_report.md)

## 图3：计算预算与累计规划成功率

**中文图注：** V3 同批 162 条工业路径的计算预算与累计成功率（seed 1，无碰撞约束）。（a）0–5 s；（b）0–50 s。阶梯曲线由实际首次有效解时间生成，失败计入全部任务分母。2.5 s 时生成式规划与数值连续 IK 分别成功 141/162（87.04%）和 15/162（9.26%）；50 s 时分别为 152/162 和 159/162。该结果不表示 V4.2 完整碰撞规划时间。

**数据及素材来源：**
- [results/aggregate/v3/task_metrics.csv](../aggregate/v3/task_metrics.csv)
- [results/paper_final_v3/E2_01_budget_success.pdf](../paper_final_v3/E2_01_budget_success.pdf)

## 图4：TCP 有界尺度优化消融

**中文图注：** TCP 有界尺度优化消融。R12 全部 24 条路径与 seed 1、3 构成每方法 48 次运行。三组为基础法兰 LM、常规 TCP LM 和有界 TCP LM，柱内为成功次数/48。2.5 s 时分别成功 37、36、46 次，50 s 时分别为 46、44、48 次。实验评价完整组合优化机制，不能解释为 48 条独立工业路径或各子模块的独立收益。

**数据及素材来源：**
- [results/aggregate/v4/optimization_comparison.csv](../aggregate/v4/optimization_comparison.csv)
- [results/aggregate/v4/kinematic_tasks.csv](../aggregate/v4/kinematic_tasks.csv)
- [results/paper_final_v3/E3_01_optimization_ablation.pdf](../paper_final_v3/E3_01_optimization_ablation.pdf)

## 图5：困难工艺路径的优化过程

**中文图注：** R12_W004（seed 1）在 0–2.5 s 计算预算内的真实优化观测。（a）最大 TCP 位置误差，阈值 0.1 mm；（b）最大 TCP 姿态误差，阈值 0.1°；（c）归一化最大相邻关节变化 max(MJAC-R/7°, MJAC-P/20 mm)，阈值 1。各纵轴为对数坐标，保留实际波动；有界 TCP LM 在 1.276 s 首次成功并停止绘制，未平滑或续造后续曲线。两种基础方法在完整 50 s 预算内未成功，完整记录见补充图。横轴为规划计算时间，不是机器人执行时间。

**数据及素材来源：**
- [results/aggregate/v4/W004_optimization_trace.csv](../aggregate/v4/W004_optimization_trace.csv)
- [results/paper_final_v3/E3_02_W004_optimization_trace.pdf](../paper_final_v3/E3_02_W004_optimization_trace.pdf)

## 图6：几何间距敏感性及必要修正

**中文图注：** 几何间距敏感性与必要修正。（a）对原保存输出施加 0、5、10、20 mm 名义环境间距并进行相应区间及包含复核，生成式方法通过数为 31、31、31、27/33，数值方法均为 31/33。独立绿色星号表示复用候选池修正四条生成式路径后在 20 mm 条件下恢复 31/33。（b）四条路径修正前后的最小采样源表面距离，灰色虚线为 20 mm，蓝柱内白色短线为修正路径保守区间距离下界。采样最小值不等同于区间下界；四条旧路径属于间距不足，而非已确认相交。20 mm 为名义算法参数，不是现场安全标准。

**数据及素材来源：**
- [results/aggregate/v42/clearance_sensitivity.csv](../aggregate/v42/clearance_sensitivity.csv)
- [results/aggregate/v42/necessary_repairs.csv](../aggregate/v42/necessary_repairs.csv)
- [results/aggregate/v42/final_selection.csv](../aggregate/v42/final_selection.csv)

## 图7：几何间距约束下的机器人构型优化对比

**中文图注：** 几何间距约束下的机器人构型优化对比。左列为原保存构型，右列为 V4.2 在 20 mm 名义几何间距约束下复用候选池重选后的构型。（a、b）R12_W002 的第 1/12 个参考节点，源表面距离由 15.33 mm 提高至 279.63 mm；（c、d）R22_W024 的第 1/131 个参考节点，由 10.10 mm 提高至 130.06 mm。每行保持相同参考路径、TCP 目标、节点、车身模型及相机，构型来自实际保存关节路径。四个构型均未检出源表面相交，旧构型属于间距不足。标注为展示节点的源网格距离；R22 修正后全路径最小采样距离 120.818 mm 与该节点距离不同。灰色 TCP 偏移线为注释，不代表实体喷枪。

**数据及素材来源：**
- [results/paper_final_v3_private/reused_frames/v42_comparison/render_manifest.json](../paper_final_v3_private/reused_frames/v42_comparison/render_manifest.json)
- [results/v42/render_compare/render_manifest.json](../v42/render_compare/render_manifest.json)
- [results/v42/audit_flow/flow_R12_W002/queries.npz](../v42/audit_flow/flow_R12_W002/queries.npz)
- [results/v42/audit_flow/flow_R22_W024/queries.npz](../v42/audit_flow/flow_R22_W024/queries.npz)
- [results/v42/audit_repairs/flow_R12_W002/queries.npz](../v42/audit_repairs/flow_R12_W002/queries.npz)
- [results/v42/audit_repairs/flow_R22_W024/queries.npz](../v42/audit_repairs/flow_R22_W024/queries.npz)

## 图8：Isaac Sim 工业机器人运动序列

**中文图注：** Isaac Sim 中的代表性运动学构型序列。上行保留 R11_W002 历史有效路径的 418 个加密命令状态，展示第 1、210、418 个状态；下行使用 R22_W024 的 V4.2 修正路径，共 144 个状态，展示第 1、73、144 个状态。每行固定相机，节点索引不表示生产时间。R22 三个展示节点的源表面距离分别为 130.06、121.30、128.73 mm；车身截图为显示 LOD，间距证据来自独立源网格。R11 属于历史回放，不混算为四条 V4.2 新路径的统一验证批次。

**数据及素材来源：**
- [results/paper_final_v3_private/E5_01_isaac_motion.pdf](../paper_final_v3_private/E5_01_isaac_motion.pdf)
- [results/paper_final_v3_private/render_a/render_manifest.json](../paper_final_v3_private/render_a/render_manifest.json)
- [results/paper_final_v3_private/reused_frames/opposite/render_manifest.json](../paper_final_v3_private/reused_frames/opposite/render_manifest.json)
- [results/aggregate/v42/simulation_results.csv](../aggregate/v42/simulation_results.csv)
- [results/aggregate/v4/simulation_results.csv](../aggregate/v4/simulation_results.csv)
