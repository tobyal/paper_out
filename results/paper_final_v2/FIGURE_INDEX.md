# 论文完整图表与图注：最终版（第二次图表整理）

整理日期：2026-12-03。本次仅完成用户要求的三处小范围完善：M1 展示四组既有任务的全部 162 条参考路径，M3 补充参考路径离散化及代表性保存路径的 Isaac Sim 验证环节，新增七自由度关节路径备选图。原实验冻结提交为 `7b75048591ce1a9e2272ce4968f68d210a1e1d8a`；前版完整图表提交为 `2c90656`。原图表目录和交付包保留；本版本位于 `paper_final_v2` / `paper_final_v2_private`。

**研究范围：单台带直线滑轨的 6R 机器人（1P+6R，共七自由度）独立关节路径规划。原始任务归属已给定，本文不优化任务分配，也不研究多机器人协同。** M1 四色表示原程序的任务归属，所有路径沿用既有名义变换放入同一汽车车身坐标系。快速运动学模式与网格约束模式仍是分别评价的配置。全部研究结论属于 Industrial Nominal Simulation；Verified Industrial 的标定与完整现场验收缺项保持原样。

本次没有训练、重新规划、新算法实验或新的物理回放。M1 的两个车身视角是几何插图渲染，未推进仿真时间线。网格检查仍限定已建模主链及三类车身网格的离散表面相交，不涵盖完整工具、滑轨及辅助机构；保存 q 为命令值，图中路径索引不等于生产时间。

## 1. 完整交付清单

11 组正文图＋2 组备选图，每图 PDF、SVG、600 dpi PNG，共 39 个图形文件；13 份原实验 CSV 保持逐字节相同。公开目录含 7 组；私有目录含 6 组，不进入公开仓库。中文图注和配套表均在本索引中。

| 图号 | 内容 | 文件 | 画布/mm | 范围 |
|---|---|---|---|---|
| M1 | 四组已分配参考路径、统一车身与单机器人 | [PDF](../paper_final_v2_private/M1_station_single_robot_path.pdf) / [SVG](../paper_final_v2_private/M1_station_single_robot_path.svg) / [PNG](../paper_final_v2_private/M1_station_single_robot_path.png) | 175 × 165 | 私有 |
| M2 | 七自由度结构、外轴及 TCP 坐标 | [PDF](../paper_final_v2_private/M2_seven_dof_frames.pdf) / [SVG](../paper_final_v2_private/M2_seven_dof_frames.svg) / [PNG](../paper_final_v2_private/M2_seven_dof_frames.png) | 175 × 124 | 私有 |
| M3 | 两种规划模式与两项方法贡献 | [PDF](M3_planning_framework.pdf) / [SVG](M3_planning_framework.svg) / [PNG](M3_planning_framework.png) | 175 × 208 | 公开 |
| E2-1 | 预算—累计成功率 | [PDF](E2_01_budget_success.pdf) / [SVG](E2_01_budget_success.svg) / [PNG](E2_01_budget_success.png) | 175 × 72 | 公开 |
| E2-2 | 共同成功任务配对耗时 | [PDF](E2_02_paired_runtime.pdf) / [SVG](E2_02_paired_runtime.svg) / [PNG](E2_02_paired_runtime.png) | 85 × 105 | 公开 |
| E3-1 | TCP 优化模块对比 | [PDF](E3_01_optimization_ablation.pdf) / [SVG](E3_01_optimization_ablation.svg) / [PNG](E3_01_optimization_ablation.png) | 175 × 75 | 公开 |
| E3-2 | 困难任务的真实优化过程 | [PDF](E3_02_W004_optimization_trace.pdf) / [SVG](E3_02_W004_optimization_trace.svg) / [PNG](E3_02_W004_optimization_trace.png) | 175 × 150 | 公开 |
| E4-1 | 网格通过率与配对耗时 | [PDF](E4_01_mesh_performance.pdf) / [SVG](E4_01_mesh_performance.svg) / [PNG](E4_01_mesh_performance.png) | 175 × 83 | 公开 |
| E4-2 | 同节点网格反馈构型对照 | [PDF](../paper_final_v2_private/E4_02_mesh_configuration_cases.pdf) / [SVG](../paper_final_v2_private/E4_02_mesh_configuration_cases.svg) / [PNG](../paper_final_v2_private/E4_02_mesh_configuration_cases.png) | 175 × 120 | 私有 |
| E5-1 | 保存命令路径的构型序列 | [PDF](../paper_final_v2_private/E5_01_isaac_motion.pdf) / [SVG](../paper_final_v2_private/E5_01_isaac_motion.svg) / [PNG](../paper_final_v2_private/E5_01_isaac_motion.png) | 175 × 97 | 私有 |
| E5-2 | 四条仿真路径 TCP 误差 | [PDF](E5_02_isaac_errors.pdf) / [SVG](E5_02_isaac_errors.svg) / [PNG](E5_02_isaac_errors.png) | 175 × 84 | 公开 |
| 备选 | 参考与测量 TCP 轨迹叠加 | [PDF](../paper_final_v2_private/E5_03_tcp_paths_optional.pdf) / [SVG](../paper_final_v2_private/E5_03_tcp_paths_optional.svg) / [PNG](../paper_final_v2_private/E5_03_tcp_paths_optional.png) | 175 × 91 | 私有 |
| 备选 | 直线滑轨与六个转轴的保存关节路径 | [PDF](../paper_final_v2_private/E5_04_joint_path_optional.pdf) / [SVG](../paper_final_v2_private/E5_04_joint_path_optional.svg) / [PNG](../paper_final_v2_private/E5_04_joint_path_optional.png) | 175 × 137 | 私有 |

PDF 嵌入 TrueType 字体；SVG 保留可编辑文字。统计图、框架及两张备选路径图为矢量；M1/M2/E4-2/E5-1 中真实 CAD 渲染和车身场景为嵌入位图，标题、引线、投影路径和版式为矢量。600 dpi 是成品画布输出分辨率，Isaac 单帧原图为 1800 × 1200，不将其称为原生 600 dpi 渲染。

13 份配套 CSV：`E1_fresh_IK`、`E2_budget_counts`、`E2_paired_quality`、`E3_common44_quality`、`E3_common44_sample_ids`、`E3_trace_audit`、`E4_pass_rates`、`E4_paired_runtime`、`E5_simulation_checks`，以及四份 `E5_*_scalar_errors`。后四份仅含误差标量与归一化索引，不含笛卡尔或关节路径。

其余 10 组图共 30 个格式文件与前版逐字节相同，包括 M2、全部 8 组既有实验主图及 TCP 叠加备选图；13 份既有实验 CSV 同样逐字节不变。新增私有 `E5_04_joint_path_values.csv` 对应关节备选图，列为零基索引、归一化索引、滑轨 mm 和六个转轴 deg，仅做单位转换，无平滑或重采样。

## 2. 统一名称与视觉规范

| 图内简称 | 论文用语与含义 |
|---|---|
| Gen. kinematic (V3) | 生成式快速运动学规划，E2 冻结 V3 配置 |
| Numeric IK (V3) | 数值连续逆运动学基线，E2 同批 V3 配置 |
| Flange LM | 法兰位姿残差 LM |
| TCP LM | TCP 位姿残差 LM |
| Bounded TCP LM | TCP 有界尺度优化；含 SO(3) 残差、关节尺度、受限步长与回溯 |
| Gen. post-check | 生成式运动学路径的事后网格检查（mesh-off） |
| Gen. mesh-on | 生成式网格约束规划（mesh-on） |
| Numeric mesh-on | 数值候选初始化的网格约束基线 |
| MJAC | 相邻路径节点间的最大关节变化；转轴与外轴分别验收 |

CSV 保留原方法键名以维持数据身份；`TCP + bounded SO3 LM` 对应图中的 `Bounded TCP LM`。图中技术用语统一英文，正文图注中文。字体 DejaVu Sans；正文常规 8–9 pt，局部图例 7–8 pt。主色为蓝 `#426C96`、橙 `#B67A49`、绿 `#668C7D`、灰 `#70757A`；E3 有界 TCP LM 使用蓝色。既有单路径图沿用青绿 `#178C92`。M1 按任务归属固定为 R11 蓝 `#426C96`、R12 橙 `#B67A49`、R21 绿 `#248A79`、R22 紫 `#8F63A5`，后两组辅以虚线；M1 单任务子图同步使用 R11 蓝色。红色仅用于几何诊断中的相交连杆；坐标轴小三向标保留 RGB 语义。纹理、点形与虚线辅助区分方法，配对散点保持等范围对数坐标。

设计参考 CppFlow 原论文的任务/构型分面和候选—DP—优化层次，以及 IEEE T-RO 论文的分组框架表达；未复制原图，也未引入其额外算法：

- [CppFlow 原论文](https://arxiv.org/html/2309.09102v2)，Fig. 2–4。
- [Topology-Driven Parallel Trajectory Optimization in Dynamic Environments，IEEE T-RO](https://repository.tudelft.nl/file/File_16d27b91-7ae1-437d-aae2-27ee871401b3)，DOI 10.1109/TRO.2024.3475047，框架分组及多子图表达。

## 3. 每图中文图注与证据口径

### M1：已分配的工业参考路径与单机器人研究对象（本轮更新，私有）

**图注：** 既有工业任务分配、统一汽车车身场景及单机器人研究对象。（a）由原始 RAPID 程序读取并经既有名义坐标变换映射到共同 CAD 坐标系 C 的 162 条工艺参考 TCP 路径，蓝、橙、绿、紫分别对应 R11、R12、R21、R22，数量为 57、24、57、24；每条工艺路径单独绘制，不连接不同任务之间的转移运动。（b）同一车身、坐标和任务分组的俯视图。（c）从 R11 已分配任务中选取的 R11_W002，显示保存加密路径第 210/418 个命令节点及其参考 TCP 路径。参考曲线按记录的相机投影叠加，并保留被车身遮挡的部分；重叠路径未平移或重新分配。原始任务归属已经确定，本文逐任务独立规划单台带直线滑轨的六转轴机器人关节路径，不涉及任务分配优化或多机器人协同。

**来源及变换：** 使用 `data/processed/manifest.json` 的既有规则工艺窗口清单，每条路径回查原 `.mod` 文件的 DispL ON/OFF 窗口、目标坐标及源代码行号。分组依据原程序文件与既有任务清单中的 robot_id，不从可能不一致的过程名推断或重建任务归属。四组使用同一 `configs/assumption/station_nominal_v2.json` 中的 `T_C_O`，按 `p_C = R_C_O p_O + t_C_O` 放入车身 CAD C；不把各自 B0 坐标直接混画，也不重复加基座偏移。该 T_C_O 为已使用的名义变换，并非控制器 WObj 的实测标定。

**范围与核对：** 57/24/57/24 是既有研究纳入的 162 个规则工艺窗口，沿用对 R11_W056、R21_W028 两个混合运动窗口的排除，不将“162”写为原程序全部运动语句数量。所有离散位置与原始点及保存映射一致，满足既有 5 mm/2° 规则；仅绘制已有参考位置，不生成关节解。新车身图读取原 USD 的三类车身网格，在会话层恢复共同 C 坐标并隐藏机器人，源网格顶点/拓扑保持不变。M1(c) 原帧逐字节复用；其参考 TCP 转回 C 后与 M1(a/b) 对应路径逐点一致。

### M2：七自由度运动学结构与坐标关系（既有，私有）

**图注：** ABB 单机器人七自由度名义运动学模型及坐标变换关系。（a）在保存的 R11_W002 构型上标示由同一 URDF 提取的 J1–J6 转轴及 J0 直线外轴方向；J0 为沿 B0 的 +X 方向的运动学示意，并非真实导轨几何。（b）从外轴零位坐标系 B0、移动基座 B、法兰 F 到名义 TCP 的变换链。末端关系为 `^B0 T_TCP(q)=T_x(d) ^B T_F(q1:6) ^F T_TCP`。来自工艺坐标 O 的目标通过 `(^C T_B0)^-1 ^C T_O` 转入 B0，C 为 CAD 坐标系。F 与 TCP 的 RGB 三向标分别表示局部 x/y/z，虚线示意当前案例沿法兰局部 +Z 的 0.59 m 名义工具偏置。机器人主链为重建模型，外轴及工具参数沿用既有实验假设，不代表已完成现场标定。

**参数来源分层：** 工站图、ABB/车身几何及 RAPID 工艺数据为提供资料；URDF 关节轴与主链来自项目重建；外轴名义定义、站位/工艺变换及本例 `T_F_TCP` 为实验使用的假设参数。真实 tooldata/WObj、轨道零位和完整辅助机构仍以 `docs/blockers.md` 为准。图仅标注已有模型，未反向凑标定。J5/J6 的引线连接各自短轴线，避免重合关节中心造成读图混淆。

### M3：生成式工业路径规划总体框架（本轮更新，公开）

**图注：** 单台带直线滑轨机器人（1P+6R）的生成式笛卡尔路径规划与代表性仿真验证框架。输入是已分配的一条 RAPID TCP 工艺路径、名义坐标、机器人模型及关节限位。参考路径采用位置线性插值及四元数 SLERP 离散化，相邻参考位置和姿态变化分别不超过 5 mm 和 2°，随后通过既有名义工具与基座变换得到法兰采样目标。IKFlow 为每条候选路径共享潜变量，生成 K 条近似关节路径。A 为快速运动学模式：物理关节差 DP 后执行交替位姿/路径差分 LM；贡献一为 TCP 有界尺度优化，包括 SO(3) 姿态残差、关节尺度、受限步长和回溯。按 TCP 精度、关节限位及 MJAC 验收，预算内失败则补充候选。B 为网格约束模式：候选 TCP 位姿细化和精度/限位筛选后，由工业源网格检查形成硬掩码，禁止相交节点进入 DP；必要时继续 TCP/连续性 LM，并对结果进行位姿、限位、MJAC 及离散网格验收。贡献二为工业网格对候选选择和最终验收的反馈。对已保存的代表性 mesh-on 路径，沿用既有的关节路径加密、独立 FCL 检查及 Isaac Sim 回放证据，核对参考路径的 TCP 位姿误差。

**实现核对：** 离散化对应 `preprocessing.py` 和 `geometry.discretize`，原始工艺点保留，位置插值与四元数 SLERP 在 TCP 参考空间先完成，之后再执行 `nominal.py` 中的名义变换。两分支继续对照 `upstream_adapter.py`、`stable_lm.py`、`tcp_optimization.py`、`plan_cppflow.py` 和 `v4_collision_plan.py`，保留官方 IKFlow 候选、DP 和交替 LM 主体，不把有界更新画入已评价的网格配置，也不添加碰撞梯度。

**验证范围：** 底部环节仅连接代表性已保存 mesh-on 路径，不表示全部 162 条或快速模式的所有输出均经过 Isaac 验证。已保存加密规则见 `prepare_dense_replay.py`：滑轨步长不超过 2 mm、转轴步长不超过 0.5°；Isaac 对应 `isaac_validate_robot.py`，数值证据仍是 E5-2 的四例 891 个状态。本次补画流程，不重新运行离散化输出、FCL 或 Isaac 物理回放。该环节不改变既有 Industrial Nominal Simulation 范围。

### E2-1：计算预算与累计成功率

**图注草案：** 生成式工业适配方法与数值连续逆运动学基线在 V3 同批 162 条工业路径上的计算预算—累计成功率曲线（seed 1，无碰撞约束）。（a）0–5 s；（b）0–50 s。曲线由首次有效解时刻构成经验阶梯函数，各预算均以全部 162 条任务为分母，失败任务保留。2.5 s 时分别成功 141/162（87.04%）和 15/162（9.26%）；50 s 时分别为 152/162 和 159/162。结果说明生成式方法具有短预算优势，较长预算下数值基线最终成功数更高。

**来源/筛选：** `results/aggregate/v3/task_metrics.csv`，严格限定 `fast_all162_cpp_seed1`、`fast_all162_numeric_seed1`。不使用早期被排除的同名近似 cohort。V4.1 `confirmation_all162` 的 153/162 独立复验仅写入 `E2_budget_counts.csv`；不画为与 V3 数值基线同批重跑。

### E2-2：共同成功任务的逐任务求解时间

**图注草案：** V3 两种方法共同成功的 152 条任务的首次有效解耗时。每点对应同一工业任务，点形区分站位，两轴采用相同范围的对数坐标，虚线为 y=x。生成式方法在 144/152 条任务上更快，逐任务“数值耗时/生成式耗时”的比值中位数为 6.86。此图仅刻画共同成功样本的耗时，整体成功率见 E2-1。

**来源/筛选：** `results/aggregate/v4/v3_paired_first_solution.csv`，逐行回查 V3 两个 cohort 的耗时与任务身份。路径质量亦仅用这 152 条共同成功任务，所有统计为任务指标的中位数。

| 方法 | 最大位置误差/mm | 最大姿态误差/° | 转轴 MJAC/° | 外轴 MJAC/mm | 累计旋转/rad | 累计外轴运动/mm |
|---|---:|---:|---:|---:|---:|---:|
| 生成式 V3 | 0.008596 | 0.019628 | 0.296005 | 2.434313 | 0.219277 | 29.463977 |
| 数值连续 IK V3 | 0.019276 | 0.006498 | 0.263119 | 2.112508 | 0.210348 | 26.797742 |

生成式方法位置误差更小，但其余表列指标不全部占优。累计关节运动量不等于生产节拍或时间最优性。

### E3-1：TCP 有界尺度优化模块对比

**图注草案：** V4.1 三种 LM 细化配置在 R12 全部 24 条路径、seed 1/3 共 48 次运行上的预算成功率。颜色与纹理对应方法，柱内分数为成功运行数/48。2.5 s 时基础法兰 LM、TCP LM、TCP 有界尺度 LM 分别成功 37、36、46 次；50 s 时分别为 46、44、48 次。48 次包含相同任务的两个种子，不表示 48 条独立工业路径。

**来源/筛选：** `optimization_comparison.csv` 的 `pooled_runs`，并用 `kinematic_tasks.csv` 的 `optimization_flange/tcp/improved` 重新按真实时刻计数核对。质量表限定三组共同成功的 44 个 `(task_id, seed)`，核对同任务目标哈希一致。

| 方法 | 最大 TCP 位置误差/mm | 最大姿态误差/° | 转轴 MJAC/° | 外轴 MJAC/mm | 首次有效解耗时/s |
|---|---:|---:|---:|---:|---:|
| Flange LM | 0.015323 | 0.000695 | 0.347836 | 4.416287 | 0.284228 |
| TCP LM | 0.007360 | 0.002091 | 0.370775 | 4.643083 | 0.369517 |
| Bounded TCP LM | 0.005188 | 0.006049 | 0.281483 | 2.551794 | 0.673031 |

以上为同 44 次运行上的中位数。改进方法提高短预算覆盖率并降低位置误差、相邻关节变化，但姿态误差和共同成功样本的耗时中位数增加。不能写为“所有指标改善”或“每条路径加速”。这张表可作为正文配套表，不必再重复绘制柱状图。

### E3-2：困难任务的优化过程

**图注草案：** R12_W004（V4.1，seed 1）的真实优化观测序列。三行分别为最大 TCP 位置误差、最大姿态误差和归一化相邻关节变化 `max(MJAC-R/7°, MJAC-P/20 mm)`；两列分别展示 0–2.5 s 与完整记录。点线保留多轮候选与 LM 细化中的实际波动，未做平滑或单调包络。验收阈值依次为 0.1 mm、0.1°、1。TCP 有界尺度方法在 1.276 s 首次得到有效解，并在此处结束；另外两种方法至 50 s 预算结束仍未成功。

**来源/显示规则：** `W004_optimization_trace.csv` 共 4606 条记录。Flange LM 2784 条、TCP LM 1805 条全部显示；改进方法 17 条中显示截至首次成功的前 16 条，余下一条仅为同次成功的 LM-return 记录，未修改源数据。两个超时方法最终回调时刻为约 50.0101 和 50.0054 s，完整图上界设为 50.05 s 以保留末条真实观测，不据此宣称预算内成功。误差和归一化变化均用对数轴，当前观测全部为正。圆圈标出首次成功节点。

### E4-1：网格反馈通过率与效率

**图注草案：** seed 1 下 33 条网格规划任务的效果与效率。（a）生成式方法事后检查、生成式网格反馈、数值网格规划的完整路径通过数分别为 26/33、31/33、31/33。（b）两个 mesh-on 方法共同成功的 31 条任务的首次碰撞有效解耗时；生成式方法在 30/31 条任务上更快，耗时中位数分别为 1.696 s 与 2.402 s。生成式方法配置为 K=64、40 次细化，数值方法为 K=175、80 次细化，因此不是相同候选预算下的算法对照。

**来源/范围：** `collision_tasks.csv` 与 `collision_comparison.csv`，只取 seed 1。R12 的 24 条为全部任务，其中 Flow 复用 V3、Numeric 为 V4.1；R11/R21/R22 各 3 条为 V4.1 长度代表任务。不得将后三站位的 3 条样本推广为该站全部路径的通过率。右图不使用 mesh-off 的运动学首次成功时间。

| 子集 | Flow 事后检查 | Flow 网格反馈 | Numerical mesh-on |
|---|---:|---:|---:|
| R12 全部 24 条 | 18/24 | 22/24 | 22/24 |
| 其余三站位代表 9 条 | 8/9 | 9/9 | 9/9 |
| 合计 | 26/33 | 31/33 | 31/33 |

### E4-2：网格反馈改变机器人构型的机制案例（私有）

**图注草案：** R12_W005（V3 seed 1）与 R22_W024（V4.1 seed 1）的网格反馈前后构型对照。每行采用同一 TCP 目标路径、名义工具偏置、车身几何、相机及路径节点，分别从已保存的 mesh-off/on 关节路径取 `floor(N/2)` 节点。两例整条路径的环境相交状态数由 174/174、131/131 降为 0/174、0/131。红色仅标识独立 FCL 在该节点报告与车身相交的 `link_4`，不是接触点或穿透深度估计。青色曲线为同一相机下参考 TCP 路径的二维投影标注，以白色描边保留被车身遮挡的路径部分；该标注不表示路径位于车身表面。灰色细线为名义 TCP 偏置示意，不是实体喷枪模型。

**来源/身份：** R12 用 `results/v3/fast_r12_mesh_seed1/R12_W005/{mesh_off,mesh_on}/path.npz` 及 `results/v3/mesh_seed1_fcl_full/`；R22 用 `results/v4/cross_station_flow/R22_W024/{mesh_off,mesh_on}/path.npz` 及 `results/v4/independent_fcl/R22/`。节点采用零基 87/65，图上以一基 88/174、66/131 标示。逐一用路径哈希匹配 FCL 审计文件，并核对两配置 target、T_C_B0、T_C_O、T_F_TCP 完全相同。R12 的场景几何借用已保存验证 USD，但构型明确来自 seed 1 路径；不能称该 mesh-off 构型已通过原 seed 0 回放验证。

### E5-1：同源路径的 Isaac 构型序列（私有）

**图注草案：** R11_W002、R22_W024（V4.1 seed 1）的已验证命令路径在 Isaac Sim 中的开始、中间及末端节点重渲染。两行分别取加密命令索引 0/209/417 和 0/76/152，图中使用一基索引 1/210/418 与 1/77/153。每行保持相同镜头、模型与参考 TCP 曲线，三幅构型分别读取相应保存 q，未使用末态截图代替序列。青色表示参考 TCP 路径的同相机投影标注，含被车身遮挡的部分；灰色细线只表示名义偏置。节点索引不代表生产时间。

**来源/范围：** `results/v4/validation/{R11_W002,R22_W024}/dense/reference.npz`、`isaac/measurements.npz`、`isaac/scene.usda`。渲染器读取原 USD 模型，停止时间线，仅在会话层设置保存 q 对应的 URDF 连杆变换，并核对 USD 法兰与独立 FK。原网格顶点/拓扑哈希及源 USD 文件哈希保持不变。此过程属于已验证命令路径的可视化重渲染，没有新增物理仿真实验；误差证据来自原始回放，见 E5-2。

构型序列的组织参考 [CppFlow 原论文](https://arxiv.org/abs/2309.09102) Fig.3–4 的任务/构型展示方式，图像由本项目实际资产和保存路径生成，没有复制原论文图片。

**可选配图 E5_03_tcp_paths_optional：** 两条 V4.1 路径的参考 TCP 与原 Isaac 测得法兰换算得到的 TCP 轨迹叠加。坐标沿名义 B0 方向，以每条参考路径起点平移为原点，单位 mm；每个子图三轴采用相同空间尺度。圆形、三角形、方形分别标记与运动序列相同的开始、中间、末端参考节点。误差很小，两曲线近乎重合属于真实结果。此图用于看清被车身遮挡的短 TCP 曲线，不放大机器人运动，也不替代 E5-2 的误差定量证据。该图含私有路径形状，仅本地/服务器保存；PDF/SVG 为矢量。

### E5-2：四条仿真路径精度

**图注草案：** 四条同源 mesh-on 路径的 Isaac Sim TCP 误差曲线，横轴为 `i/(N−1)` 的归一化加密样本索引。最大位置误差为 0.025699 mm，最大姿态误差为 0.008504°，全部小于 0.1 mm/0.1° 阈值。四例合计 891 个离散状态，独立 FCL 在已建模几何内报告的自相交和环境相交状态均为 0。V3 两例使用 seed 0，V4.1 两例使用 seed 1，未合并为同版本重复实验。

**来源/核验：** `simulation_results.csv` 仅用于汇总对照，实际曲线重新读取四案例的 `dense/reference.npz` 和 `isaac/measurements.npz`，使用项目 `tool_poses` 将独立测得的 USD 法兰位姿换算为名义 TCP，使用 `angular_distance` 计算旋转角。核对输入 q 逐元素相等、参考法兰位姿相等、参考/测量文件哈希一致、加密样本数与 FCL 审计一致，并以绝对容差 1e-6 核对最大误差。对数显示规则为 `max(error, 1e-8)`；本批没有零值，故无数据被替换或截断。

| 案例 | 批次/种子 | 加密状态 | 最大位置误差/mm | 最大姿态误差/° |
|---|---|---:|---:|---:|
| R12_W005 | V3 / 0 | 189 | 0.003201887 | 0.000168054 |
| R12_W014 | V3 / 0 | 131 | 0.008233544 | 0.008503707 |
| R11_W002 | V4.1 / 1 | 418 | 0.025698511 | 0.002025908 |
| R22_W024 | V4.1 / 1 | 153 | 0.004672682 | 0.000201480 |

### E5-4：代表性七自由度机器人关节路径（本轮新增备选，私有）

**图注：** R11_W002（V4.1，seed 1）保存加密命令路径的七自由度关节坐标。（a）直线滑轨 J0 的位移 d，单位 mm；（b）–（g）六个转动关节 J1–J6 的角度，单位 °。横轴均为归一化保存样本索引 `i/(N−1)`，共 418 个节点；灰色点线标出与 M1(c) 和 E5-1 中间构型相同的第 210/418 个节点。各子图使用独立纵轴范围以展示真实变化。曲线直接读取已保存 q，仅进行 m→mm、rad→deg 单位转换，没有平滑、重采样、关节角周期折返或重新求解。

**来源与范围：** `results/v4/validation/R11_W002/dense/reference.npz` 的 q 与同任务原 `isaac/measurements.npz` 逐元素相等。显示绝对关节坐标，因此第六轴可出现超过 ±180° 的角度；不为美观改成另一圈的等价姿态。本图表示关节路径，不包含速度、加速度或时间参数化，也不把保存命令称为传感器测量。图及对应数值 CSV 均为私有派生资料。

## 4. E1 正文小表

**表注草案：** V3 的 1000 个独立 FK 目标，最终选用的 V2 20k 模型与均匀随机初值均采用相同 15 步 LM，比较至少一个有效 IK 解的目标覆盖率。不代表整条工业路径成功率或碰撞通过率。

| K | 均匀随机初值＋LM | IKFlow 初值＋LM |
|---:|---:|---:|
| 1 | 453/1000（45.3%） | 705/1000（70.5%） |
| 10 | 959/1000（95.9%） | 997/1000（99.7%） |
| 175 | 1000/1000（100%） | 1000/1000（100%） |

来源：`results/aggregate/v3/fresh_models.csv`，只取 `model=v2_20k`，`method=uniform_pose_LM / IKFlow_pose_LM`。没有混入后续候选权重。V3 seed 2 的单轮模块消融可另查历史报告，本次不重复绘制或与 V4.1 双种子实验混用。

## 5. 可复用代码与复现方式

新版本输出在 `results/paper_final_v2` 和 `results/paper_final_v2_private`，前版目录、代码、归档及原始实验结果保留。所有脚本在现有服务器项目环境运行，需要已有私有 RAPID/CAD/路径及前版图表；公开包不包含私有输入或训练权重。

| 本轮脚本 | 功能 |
|---|---|
| `paper_final_v2_data.py` | 原始 RAPID 重新读取与既有 162 条任务核对，读取名义变换 |
| `render_paper_final_v2_scene.py` | 原车身在共同 C 下的两个插图视角，仅会话层相机/显示修改 |
| `paper_final_v2.py` | 更新 M1/M3、绘制关节备选图，其他图表逐字节复制 |
| `verify_paper_final_v2.py` | 162 条归属/变换、保存 q、其余图/表不变、来源及格式核验 |
| `package_paper_final_v2.py --tag <唯一标签>` | 生成公开包和私有完整版，逐文件哈希检查且拒绝覆盖旧归档 |

前版 `final_paper_experiments.py`、`render_final_paper.py`、`final_paper_diagrams.py` 和 `paper_figures.py` 保留全部既有图表的绘制逻辑；`verify_final_paper.py` / `package_final_paper.py` 保留前版交付流程。

```bash
# 新目录，不覆盖原场景、路径或旧渲染。
OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 \
/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh \
  scripts/render_paper_final_v2_scene.py \
  --output results/paper_final_v2_private/scene_NEW --gpu 0
OPENBLAS_NUM_THREADS=1 envs/planning/bin/python scripts/paper_final_v2.py \
  --scene-dir results/paper_final_v2_private/scene_NEW
envs/planning/bin/python scripts/verify_paper_final_v2.py \
  --scene-dir results/paper_final_v2_private/scene_NEW
# 图注/说明准备齐全后归档；tag 必须未使用。
envs/planning/bin/python scripts/package_paper_final_v2.py --tag NEW_UNIQUE_TAG
```

正式车身视图使用 `scene_b`；`scene_a` 为俯视方向调整前预览，保留但不进入交付。既有 11 张机器人节点帧原样复用于 `reused_nodes`，未重新渲染。私有 `revision_geometry_verification.json` 记录原始程序/路径哈希、162 条路径归属与行号、共同坐标变换、关节 q 身份；`scene_b/render_manifest.json` 记录车身相机和网格不变证明。公开 `figure_revision_verification.json` 与 `delivery_verification.json` 给出本轮核验；`baseline_*_verification.json` 为前版证据，不将历史数量当成本轮数量。

## 6. 正文安排

建议按 M1 场景与已有任务归属、M2 运动学与坐标、M3 方法及验证，再接 E1 表和 E2–E5 实验图表。E5-3 TCP 叠加及 E5-4 关节路径均为备选，可放补充材料。保留各图的版本、种子、样本口径和真实指标权衡；正式图号在论文排版时确定。
