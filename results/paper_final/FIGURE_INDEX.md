# 论文完整图表与图注：最终整理版

整理日期：2026-12-03。依据用户本轮最终制图要求，在既有 V3/V4.1 实验图基础上新增工站与研究对象、七自由度运动学及方法框架三图。原实验冻结提交为 `7b75048591ce1a9e2272ce4968f68d210a1e1d8a`，前一版图表提交为 `12b8a774dff643f49cf3916c231cd6589e9b1068`。本次仅整理图表、复核已有数字、从已保存 q 重渲染插图；未训练、重新规划或增加算法实验。历史图表目录完整保留。

**研究范围：单台 1P+6R 七自由度机器人独立路径规划，Industrial Nominal Simulation。** 工站原图中的多台机器人仅说明工业场景与编号，不代表多机器人协同。快速运动学模式与网格约束模式是分别评价的配置，不能据框架图宣称两项贡献已经联合运行验证。Verified Industrial 的现场标定与完整设备验收缺项保持原样。

网格证据限定已建模主链及三类车身网格的离散表面相交检查，不包含完整工具、导轨和辅助机构的碰撞模型；未验证连续碰撞或生产节拍。保存的 q 是命令值，不是关节传感器读数。新截图不是新增动力学实验。

## 1. 完整交付清单

11 组正文图＋1 组备选图，每图 PDF、SVG、600 dpi PNG，共 36 个图形文件；13 份原实验 CSV 保持逐字节相同。公开目录含 7 组；私有目录含 5 组，不进入公开仓库。中文图注和配套表均在本索引中。

| 图号 | 内容 | 文件 | 画布/mm | 范围 |
|---|---|---|---|---|
| M1 | 涂装工站、单机器人及工艺路径 | [PDF](../paper_final_private/M1_station_single_robot_path.pdf) / [SVG](../paper_final_private/M1_station_single_robot_path.svg) / [PNG](../paper_final_private/M1_station_single_robot_path.png) | 175 × 135 | 私有 |
| M2 | 七自由度结构、外轴及 TCP 坐标 | [PDF](../paper_final_private/M2_seven_dof_frames.pdf) / [SVG](../paper_final_private/M2_seven_dof_frames.svg) / [PNG](../paper_final_private/M2_seven_dof_frames.png) | 175 × 124 | 私有 |
| M3 | 两种规划模式与两项方法贡献 | [PDF](M3_planning_framework.pdf) / [SVG](M3_planning_framework.svg) / [PNG](M3_planning_framework.png) | 175 × 166 | 公开 |
| E2-1 | 预算—累计成功率 | [PDF](E2_01_budget_success.pdf) / [SVG](E2_01_budget_success.svg) / [PNG](E2_01_budget_success.png) | 175 × 72 | 公开 |
| E2-2 | 共同成功任务配对耗时 | [PDF](E2_02_paired_runtime.pdf) / [SVG](E2_02_paired_runtime.svg) / [PNG](E2_02_paired_runtime.png) | 85 × 105 | 公开 |
| E3-1 | TCP 优化模块对比 | [PDF](E3_01_optimization_ablation.pdf) / [SVG](E3_01_optimization_ablation.svg) / [PNG](E3_01_optimization_ablation.png) | 175 × 75 | 公开 |
| E3-2 | 困难任务的真实优化过程 | [PDF](E3_02_W004_optimization_trace.pdf) / [SVG](E3_02_W004_optimization_trace.svg) / [PNG](E3_02_W004_optimization_trace.png) | 175 × 150 | 公开 |
| E4-1 | 网格通过率与配对耗时 | [PDF](E4_01_mesh_performance.pdf) / [SVG](E4_01_mesh_performance.svg) / [PNG](E4_01_mesh_performance.png) | 175 × 83 | 公开 |
| E4-2 | 同节点网格反馈构型对照 | [PDF](../paper_final_private/E4_02_mesh_configuration_cases.pdf) / [SVG](../paper_final_private/E4_02_mesh_configuration_cases.svg) / [PNG](../paper_final_private/E4_02_mesh_configuration_cases.png) | 175 × 120 | 私有 |
| E5-1 | 保存命令路径的构型序列 | [PDF](../paper_final_private/E5_01_isaac_motion.pdf) / [SVG](../paper_final_private/E5_01_isaac_motion.svg) / [PNG](../paper_final_private/E5_01_isaac_motion.png) | 175 × 97 | 私有 |
| E5-2 | 四条仿真路径 TCP 误差 | [PDF](E5_02_isaac_errors.pdf) / [SVG](E5_02_isaac_errors.svg) / [PNG](E5_02_isaac_errors.png) | 175 × 84 | 公开 |
| 备选 | 参考与测量 TCP 轨迹叠加 | [PDF](../paper_final_private/E5_03_tcp_paths_optional.pdf) / [SVG](../paper_final_private/E5_03_tcp_paths_optional.svg) / [PNG](../paper_final_private/E5_03_tcp_paths_optional.png) | 175 × 91 | 私有 |

PDF 嵌入 TrueType 字体；SVG 保留可编辑文字。统计图、框架及备选路径图为矢量；M1/M2/E4-2/E5-1 中真实 CAD 渲染和原始工站图为嵌入位图，标题、引线、投影路径和版式为矢量。600 dpi 是成品画布输出分辨率，Isaac 单帧原图为 1800 × 1200，不将其称为原生 600 dpi 渲染。

13 份配套 CSV：`E1_fresh_IK`、`E2_budget_counts`、`E2_paired_quality`、`E3_common44_quality`、`E3_common44_sample_ids`、`E3_trace_audit`、`E4_pass_rates`、`E4_paired_runtime`、`E5_simulation_checks`，以及四份 `E5_*_scalar_errors`。后四份仅含误差标量与归一化索引，不含笛卡尔或关节路径。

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

CSV 保留原方法键名以维持数据身份；`TCP + bounded SO3 LM` 对应图中的 `Bounded TCP LM`。图中技术用语统一英文，正文图注中文。字体 DejaVu Sans；正文常规 8–9 pt，局部图例 7–8 pt。主色为蓝 `#426C96`、橙 `#B67A49`、绿 `#668C7D`、灰 `#70757A`；E3 有界 TCP LM 使用蓝色。工艺路径统一青绿 `#178C92`。红色仅用于几何诊断中的相交连杆；坐标轴小三向标保留 RGB 语义。纹理、点形与虚线辅助区分方法，配对散点保持等范围对数坐标。

设计参考 CppFlow 原论文的任务/构型分面和候选—DP—优化层次，以及 IEEE T-RO 论文的分组框架表达；未复制原图，也未引入其额外算法：

- [CppFlow 原论文](https://arxiv.org/html/2309.09102v2)，Fig. 2–4。
- [Topology-Driven Parallel Trajectory Optimization in Dynamic Environments，IEEE T-RO](https://repository.tudelft.nl/file/File_16d27b91-7ae1-437d-aae2-27ee871401b3)，DOI 10.1109/TRO.2024.3475047，框架分组及多子图表达。

## 3. 每图中文图注与证据口径

### M1：工业涂装工站与单机器人研究对象（新增，私有）

**图注：** 工业机器人涂装工站、本文研究对象及代表性工艺路径。（a）原始工业资料中的工站编号图，蓝框标出用于说明的 R11 机器人；其余机器人仅提供场景位置背景。（b）基于原始机器人和车身几何、保存的 R11_W002 加密路径第 210/418 个命令节点重渲染的单机器人场景。（c）同一路径的参考 TCP 曲线，坐标轴方向沿 B0，以参考起点平移为原点，三轴采用相同空间尺度；圆、三角、方形依次为起点、中点、终点。青绿曲线在场景图中采用同相机的参考 TCP 投影标注，以清楚显示被车身遮挡的部分。本文每个任务独立求解一台含 1 个直线外轴及 6 个转动关节的机器人路径，不涉及机器人间协同或避碰。

**证据：** 原始 `data/raw/涂装工站/机器人编号位置示意图.png` 保持不变，仅添加蓝色选框；R11_W002 使用原 `dense/reference.npz` 第 209 个零基节点，与原 `isaac/measurements.npz` 的 q 和参考位姿逐元素一致。图中无新增物理导轨或实体喷枪模型。

### M2：七自由度运动学结构与坐标关系（新增，私有）

**图注：** ABB 单机器人七自由度名义运动学模型及坐标变换关系。（a）在保存的 R11_W002 构型上标示由同一 URDF 提取的 J1–J6 转轴及 J0 直线外轴方向；J0 为沿 B0 的 +X 方向的运动学示意，并非真实导轨几何。（b）从外轴零位坐标系 B0、移动基座 B、法兰 F 到名义 TCP 的变换链。末端关系为 `^B0 T_TCP(q)=T_x(d) ^B T_F(q1:6) ^F T_TCP`。来自工艺坐标 O 的目标通过 `(^C T_B0)^-1 ^C T_O` 转入 B0，C 为 CAD 坐标系。F 与 TCP 的 RGB 三向标分别表示局部 x/y/z，虚线示意当前案例沿法兰局部 +Z 的 0.59 m 名义工具偏置。机器人主链为重建模型，外轴及工具参数沿用既有实验假设，不代表已完成现场标定。

**参数来源分层：** 工站图、ABB/车身几何及 RAPID 工艺数据为提供资料；URDF 关节轴与主链来自项目重建；外轴名义定义、站位/工艺变换及本例 `T_F_TCP` 为实验使用的假设参数。真实 tooldata/WObj、轨道零位和完整辅助机构仍以 `docs/blockers.md` 为准。图仅标注已有模型，未反向凑标定。J5/J6 的引线连接各自短轴线，避免重合关节中心造成读图混淆。

### M3：生成式工业路径规划总体框架（新增，公开）

**图注：** 单台 1P+6R 机器人生成式笛卡尔路径规划框架。输入为 RAPID TCP 目标、名义坐标变换、ABB 模型与关节限位；先将参考 TCP 转为法兰采样目标，IKFlow 为各候选路径共享潜变量，生成 K 条近似关节路径。A 为快速运动学模式：动态规划基于物理关节差选择路径，随后交替优化位姿与路径差分。贡献一在位姿更新中引入 TCP 残差、SO(3) 姿态误差、关节尺度、受限步长及回溯，并按 TCP 精度、关节限位及相邻关节变化验收；预算内失败时补充候选。B 为网格约束模式：候选首先进行 TCP 位姿细化及精度/限位筛选，再由工业源网格检查自相交和车身相交，以硬掩码禁止相交节点进入 DP；必要时执行 TCP/连续性 LM，并用同一场景再次检查优化后的离散路径。贡献二是工业网格对候选选择与最终验收的反馈。两种模式为分别评价的配置，每个任务输出一条七自由度路径或记录失败。

**实现核对：** 对照 `upstream_adapter.py`、`tcp_optimization.py`、`stable_lm.py`、`plan_cppflow.py`、`v4_collision_plan.py`。保留官方 CppFlow 的 IKFlow 候选、DP 及交替 LM 主体；网格模式中未声称使用碰撞梯度，也未声称将贡献一的有界更新同时并入已报告的网格结果。数值候选基线不属于图中的生成式主干，其实验配置另见 E4-1。硬掩码与最终离散网格复核不等于连续无碰撞证明。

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

## 4. E1 正文小表

**表注草案：** V3 的 1000 个独立 FK 目标，最终选用的 V2 20k 模型与均匀随机初值均采用相同 15 步 LM，比较至少一个有效 IK 解的目标覆盖率。不代表整条工业路径成功率或碰撞通过率。

| K | 均匀随机初值＋LM | IKFlow 初值＋LM |
|---:|---:|---:|
| 1 | 453/1000（45.3%） | 705/1000（70.5%） |
| 10 | 959/1000（95.9%） | 997/1000（99.7%） |
| 175 | 1000/1000（100%） | 1000/1000（100%） |

来源：`results/aggregate/v3/fresh_models.csv`，只取 `model=v2_20k`，`method=uniform_pose_LM / IKFlow_pose_LM`。没有混入后续候选权重。V3 seed 2 的单轮模块消融可另查历史报告，本次不重复绘制或与 V4.1 双种子实验混用。

## 5. 可复用代码与复现方式

代码入口均在 `scripts/`，在已有服务器环境运行；需要现有私有源资产和冻结实验结果。公开包不是包含 CAD/路径/权重的独立运行环境。

| 脚本 | 功能 |
|---|---|
| `final_paper_experiments.py` | 6 组实验统计图、13 份原表及数值来源校验 |
| `render_final_paper.py` | 从已保存 q 输出 11 张真实节点插图；仅改变会话层相机/材质/可视化标注 |
| `final_paper_diagrams.py` | 3 张新增图与 2 组既有私有图的版式、精确投影标注 |
| `verify_final_paper.py` | 格式、源哈希、与前版 CSV/节点身份、同相机和几何不变校验 |
| `paper_figures.py` | 保留的前版完整绘图入口，含本轮原样复用的备选 TCP 图生成代码 |
| `package_final_paper.py --tag <唯一标签>` | 生成公开包和私有完整版，逐文件哈希核对，拒绝覆盖已有包 |

```bash
envs/planning/bin/python scripts/final_paper_experiments.py
/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh \
  scripts/render_final_paper.py --output results/paper_final_private/render_NEW --gpu 0
envs/planning/bin/python scripts/final_paper_diagrams.py \
  --render-dir results/paper_final_private/render_NEW
# 原样复用前版备选矢量图；不重复规划或计算新路径。
cp results/paper_figures_private/E5_03_tcp_paths_optional.{pdf,svg,png} results/paper_final_private/
envs/planning/bin/python scripts/verify_final_paper.py \
  --render-dir results/paper_final_private/render_NEW
```

正式插图采用 `render_b`。`render_a` 为取景与标注检查预览，保留但不混入交付；b 增加真实 GPU 渲染帧等待并先采集未高亮构型，避免切换时颜色残留。渲染输出目录必须是新目录，存在则拒绝覆盖。渲染停止时间线，不推进物理世界，使用独占 Isaac 锁；不修改原始 USD、网格顶点/拓扑、保存 q 或参考路径。配对图和同任务序列保持相同相机。

公开核验：`figure_verification.json`（29 份数值来源）、`diagram_verification.json`（实现来源与图示范围）、`delivery_verification.json`（36 格式文件、13 表身份及几何/节点核验）。私有核验：`DELIVERY.json`、`diagram_geometry_verification.json` 和 `render_b/render_manifest.json`，记录源路径与文件哈希、真实节点索引、相机、FCL 诊断及图像哈希。原始数值、算法文件和历史交付不回写。

## 6. 正文安排

建议按 M1 工业场景与问题、M2 模型与坐标、M3 方法，再接 E1 表及 E2–E5 实验图表。M1 原始工站背景不宜单独作为“研究对象图”使用，应保留单机器人子图和范围说明。版面紧张可将备选 TCP 图放补充材料。所有质量权衡和版本/种子差异保留，正式图号由论文排版确定。
