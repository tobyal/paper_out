# 当前进度

2026-12-11　[V6.1 冷启动验证](V61_clean_validation.md)完成。27 项回归测试全部通过，单次隔离运行完成 162 条几何验收及实际回放。严格姿态 154 条，含核心流程 147 条及解析补解 7 条。其余 8 条由预设工艺窗口恢复。批次墙钟 58 分 54 秒。[逐路径结果](../results/aggregate/v61_clean/task_results.csv) · [阶段计时](../results/aggregate/v61_clean/stage_times.csv)

2026-12-11　[V6.1 全量自动求解](V61_research_report.md)完成。统一流程从原始任务重新生成全部 162 条最终关节命令。严格姿态 154 条，其中核心流程 146 条、解析补解 8 条。另 8 条使用预设工艺调节。全量通过整枪及主链几何审核、区间验证和实际回放，合计 11,354 个状态。[逐路径结果](../results/aggregate/v61/task_results.csv) · [阶段耗时](../results/aggregate/v61/stage_times.csv) · [复现](V61_experiment_notes.md)

2026-12-10　[V6 核心算法整合](V6_research_report.md)完成 162 条全量对照。2.5 s 内生成式首解通过 124 条，数值连续 IK 通过 0 条。50 s 内法兰、常规 TCP、有界尺度 TCP LM 分别通过 110、112、138 条。G0、G1、G2 节点通过 119、142、147 条，G3 区间通过 147 条。核心流程经加密及实际回放通过 147 条，另有本轮解析补解 5 条和历史严格路径 2 条，共 154 条严格姿态。其余 8 条采用历史工艺调整，最终 162 条通过几何和实际回放，共 11,365 个状态。[实验汇总](../results/aggregate/v6/summary.json) · [复现](V6_experiment_notes.md) · [论文图表数据](../results/aggregate/v6/PAPER_DATA_INDEX.md)

2026-12-10　[V5.5 连续工艺冗余](V55_research_report.md)完成。固定 180 mm、10° 工艺窗内用刚体上界排除两个困难窗口的尾节点。20° 独立探索组新增完整通过 2 条、零退化，共 162/162 和 12,221 个命令状态。两条补解的整枪源网格下界为 20.331 mm 与 20.053 mm。原 160 条实际重放，原姿态严格组保留 154/162 的历史结果。两条补解仍观测到提前射线命中。[全量汇总](../results/aggregate/v55/summary.json) · [射线候选](../results/aggregate/v55/ray_candidate_tradeoff.csv)

2026-12-10　[V5.4 整枪避碰与工艺冗余](V54_research_report.md)完成。80 mm 工艺冗余组 147/162，180 mm 独立探索组严格跟踪为 154/162，允许姿态调整后为 160/162。后者 162 条主链与回放通过、161 条整枪无相交、25 条新增完整通过、零退化。R12_W008 无相交但间距不足，R22_W019 仍与车门相交。实际回放共 406 个不同队列项，视口视频、完整枪体 USD 和命令保存在私有实验目录。[汇总](../results/aggregate/v54/summary.json) · [失败诊断](../results/aggregate/v54/failure_diagnosis.csv)

2026-12-10　[V5.3 工具模型专项](V53_research_report.md)完成全量名义回归。共用 80 mm 工作距离下，144 条经生成式候选、TCP 细化、DP 及投影求解，18 条靠缓存外轴解析分支补解。162 条均通过主链几何和 Isaac Sim 回放，共 12,572 个状态。整枪与车身间距区间下界超过 20 mm 的有 135 条，其中 10 条来自原失败组。22 条间距不足，5 条有源网格相交。控制器 tooldata、枪体配准和工作距离仍待核实。[分层统计](../results/aggregate/v53/gun_intervals.csv) · [复现](V53_experiment_notes.md)

2026-12-10　[V5.2 困难路径定向救援](V52_research_report.md)完成。原模型累计 142/162，新增完整路径 0 条。三个原空节点与邻节点接通，三段均保留初次超差和收紧内部目标后的实际回放。五种工具配置共完成 810 项腕部核查。[区段测量](../results/aggregate/v52/local_segment_validation.csv) · [20 条困难路径清单](../results/aggregate/v52/difficult_tasks.csv)

2026-12-09 [V5.1 失败路径补充研究](V51_failure_report.md)：21 条中，R11_W030 使用混合缓存候选新增通过 885 状态 Isaac 回放；13 条在名义模型下存在确定的腕部间距冲突，另 7 条的被试瓶颈仍未补解。V5 独立结果为 141/162，计入新增救援为 142/162。

最终交付：服务器/本机归档 6,791 文件逐项 SHA256 一致，本机工作目录镜像 5,676 文件；两份不同本机文件已先备份。不可变实验归档对应 `f28c3a8`，后续提交仅补交付工具修复和回执。[交付核验](../results/aggregate/v5/delivery_verification.json)。

2026-12-09：全部 162 条独立 RAPID 窗口进入实验，最终 141/162（87.04%）通过，Flow 137 条、数值救援 4 条；21 条失败保留。R11/R12/R21/R22 为 48/57、22/24、49/57、22/24。最终 10,622 个加密命令通过同源独立几何、区间、包含及实际 Isaac TCP 检查，最大实测误差 0.092303488 mm / 0.020133271°。源网格环境距离采样最小值 20.021488 mm，区间保守下界最低 20.000014 mm。结果仅适用于已有名义模型和已建模几何，不是现场或动力学验收。见 [V5 研究报告](V5_research_report.md)及[实验记录](V5_experiment_notes.md)。

初始综合成功 136/162；0/5/10/20 mm 初始接受数 136/135/134/125。主配置最终几何通过 133 条，补充 Flow 4 条及数值救援 4 条。四条加密 TCP 超限路径及一条 float32 指令步长超限路径均保留旧结果，修正后重新完整验收。共记录 146 次规划版本回放（12,287 状态），另有四次代表视频复演；Isaac 全部 150 个队列项自然完成，退出码 0。三幅公开统计图和 141 份私有误差曲线已生成，四台机器人代表视频完成编码和抽帧目视核对。无新网络训练，历史结果与冻结图表未改。

远程执行目录不变；`results/v5/manifest.json` 固定 162 条目标、33 条来源和 282 份受保护历史输入/图表；`code_initial` 冻结原 V4 初始规划源码。进度可运行 `PYTHONPATH=src envs/planning/bin/python scripts/v5_status.py`；各阶段日志、PID/命令、来源哈希和完成账本都在 `results/v5`。只复用身份匹配产物，部分运行故障保留原目录再修复。批量 Isaac 复用同一导入模型，但每任务单独提交命令、测量 TCP、保存场景及误差。旧“禁止新实验”属于下面的图表整理历史，由本次 V5 明确授权替代。

## 前版：Ori2 正文 11 图精排

2026-12-08：以 Ori2 最新的 11 图稿整理 `main_9fig.md`。新版图2为 175 × 122 mm，明确共享潜变量、并行规划模式和 TCP 交替更新。原图3、图4对应机制接入图2及式（8）—（18）。原图5精简为 175 × 104 mm 的新图3，保留真实资格矩阵、两条DP行选择以及薄障碍物查询值。图1复用双图版，实验图顺延为图4—9。正文公式、表格及9组图的27份格式文件已核对。复现入口 `scripts/paper_ori2_compact_methods.py`，服务器生成目录 `results/paper_ori2_11fig_private/compact_methods`。

2026-12-08：按用户指定更新本机 `paper/ori2/main.md` 所引用的图1。用已有车身斜视、162 条 RAPID 参考路径和机器人保存构型生成 175 × 86 mm 左右双图，标出 590 mm 名义偏移。原文件名及 PNG/PDF/SVG 引用沿用。复现入口 `scripts/paper_ori2_fig1_two_panel.py`，服务器私有成品在 `results/paper_ori2_11fig_private/fig01_two_panel`。

2026-12-08：按逐图意见完成 Ori2 精排。Fig.1–5、9–11 高度分别为 144、132、124、111、156、122、135、154 mm。Fig.3 使用保存细化候选的真实 STL 连杆网格及统一视图，候选行与瓶颈 DP 示意颜色对应。Fig.5 回查原筛选 659/768、20 mm 源/LOD 联合筛选 602/768，两个保存 DP 输出逐节点回配候选池第 18 行和第 55 行。Fig.6 标明 50 s 终点和等耗时线，Fig.7 三格式原字节复用，Fig.8 补全阈值单位。

Fig.10 在同相机构型嵌入原始源网格最近点细节，Fig.11 仅对三组保存关节状态调整相机，复用四条修正路径全部 238 个实测状态。私有成品位于 `results/paper_ori2_11fig_private/figures_refined`，本机对应 `paper/ori2/figures_11_refined`。正文副本为 `main_三项创新_11图精排版.md`。

## 前版：Ori2 三项创新正文 11 图

2026-12-08：按 Ori2 本轮逐图要求整理 Fig.1–11。原始 RAPID 局部目标、插值参考、TCP 姿态及 J0、590 mm 标注用于工艺场景图。新增生成式候选、TCP 有界尺度和间距重选/区间验证三张机制图。性能图核对 152 对共同成功任务，其中生成式 144 次更快、逐任务耗时比中位数 6.86；优化对照保留 48 次/配置，在 2.5 s 标记 +18.75 个百分点；R12_W004 原优化观测保留并标记 1.276 s 首个有效解。

20 mm 名义间距图展示 27 条原路径复用、4 条保存候选重选及新增计时。构型图复用 R12_W002、R22_W024 同相机帧，在四个原 q 上查询最小距离对的源网格最近点，并与冻结距离核对。Isaac 图复用 R22_W024 的 144 命令序列和四条重选路径的 238 个测量状态。沿用 V3、V4.1、V4.2 已保存结果，未增加训练、规划或物理回放。

私有成品在 `results/paper_ori2_11fig_private`，本机 `paper/ori2/figures_11` 提供 33 个图格式文件、11 页 PDF 合订本、图表索引及输入哈希。正文副本 `main_三项创新_11图版.md` 同步图号、图注与引用，五张表及原工作稿保留。复现入口 `scripts/paper_ori2_nearest.py`、`scripts/paper_ori2_figures.py`。

## 前版：8 张投稿正文图与 5 张表已冻结

2026-12-04 图7定向修订完成：正文统一采用“几何间距约束下的机器人构型优化对比”，2×2布局分别为R12_W002第1/12节点（15.33→279.63 mm）及R22_W024第1/131节点（10.10→130.06 mm）。仅复用E4-4/V4.2保存帧；每行参考路径、目标、车身和相机一致，四个展示节点均为表面分离构型。源距离已逐项核对保存的FCL查询。其他七张图的21个格式文件和五张表保持不变；无新实验、规划或渲染。框架、正文、图注与索引同步聚焦几何间距、候选重选和区间验证，表4只作历史基线背景。原图7与完整合订本已保存在私有 `history/fig07_intersection_20261204`，intersection实验继续留存。

## 前版：首次8图5表冻结

2026-12-04：按用户新采用的《CppFlow_论文写作框架_V3_投稿精简版》和《Codex_8张正文图最终修改Prompt》完成五章图表收敛，当前进入论文文字撰写。图1合并M1(a,b)/M2(a)，图2压缩双模式框架，图3仅调整原阶梯曲线注释，图4原样保留，图5保留0–2.5 s真实观测，图6消除间距标注重叠，图7合并R12_W005相交/分离与R12_W002低间距/修正，图8原样保留418/144节点运动序列。

恰好8张正文图、PDF/SVG/600 dpi PNG共24个文件；5张表由保存CSV和预处理清单整理，所有统计口径已核对。8页PDF逐页检查完成，261份输入及48份V3原图格式文件不变。没有新训练、规划、实验或CAD重渲染。原16组图、完整50 s轨迹图及私有多视角证据保留为补充材料。新产物、图注、来源和SHA256见 [投稿图表索引](../results/paper_submission_8fig/FIGURE_INDEX.md)、[五表索引](../results/paper_submission_8fig/TABLE_INDEX.md)及 [冻结清单](../results/paper_submission_8fig/FREEZE_MANIFEST.json)。

本机 `paper/ori/main.md` 已按五章嵌入8图5表，并保存原16图稿备份；它是正式写作工作稿，文献核对、英文摘要和期刊模板仍属于后续文字撰写。旧 `main_GPT.pdf` / `main.pdf` 继续作为历史材料，不当作新版正文。研究结论与V4.2边界不变。

## 前版：V4.2 对应16组最终论文图表

2026-12-04：按用户逐图要求完成 `paper_final_v3` / `paper_final_v3_private`，保留前版风格和历史产物。共 13 组正文图＋3 组备选图，PDF/SVG/600 dpi PNG 共 48 个格式文件，另有 16 页私有合订本。M2、E2、E3、E4-1、R11 关节图共 21 个格式文件与 V2 原样相同，M1 三格式复用专项改进视角；更新 M3 网格分支、E4 构型/间距图和新路径仿真图。E4-1 保持原计时，E4-2 的真实相交对照保留，E4-4 区分低间距与相交以及节点距离与全路径最小值。

E5-1 使用 R11 原 418 节点和 R22 V4.2 的 144 节点；E5-2 直接读取四条新路径的真实测量（238 状态）；新增 R22 同 131 原参考节点的关节对照备选。仅重新渲染 R22 的 0/72/143 三个保存命令，源 USD 和 17 个网格数组不变，无新物理回放、规划、训练或算法实验。8 份旧标量表原样保留，新增/更新 8 份 V4.2 表；图形已从 PDF 逐页渲染检查，格式、来源和同源 q 核验见 [图表索引](../results/paper_final_v3/FIGURE_INDEX.md)及其机器可读回执。私有图和 TCP/关节 CSV 不进入公开 Git。

图表代码和成品固定在提交 `a9d344f801dd77c0ec205eafa80ecdfc8bff36d4`。公开/私有图表 ZIP 分别为 4,582,044 / 87,396,024 字节，53 / 139 个成员已在服务器及本机逐一核对并同步。私有完整包为 `deliveries/CppFlow_paper_final_v3_private_20261204.zip`；哈希和验证口径见 [图表归档回执](../results/paper_final_v3/archive_verification.json)。后续提交仅补回执和索引入口，不改图片或实验数据。

## V4.2 小范围碰撞研究（已完成）

2026-12-04：V4.2 小范围碰撞研究完成，采用其名义环境间距、关节插值区间和独立包含复核作为当前碰撞路径接受流程；V4.1 保留。33 条任务 × Flow/数值两方法共 66 份保存路径、3,090 节点及 4,875 个含细分构型完成复查。原成功 mesh-on 未检出相交漏检；W023/W024 等原失败不回填。原 Flow 按 20 mm 环境间距可接受 27/33，数值 31/33；仅重规划 R12_W002/W018/W019、R22_W024 四条后，Flow 恢复至 31/33，数值原路径复用。两处开放网格射线歧义通过全部分量顶点的分离平面证据排除，没有补洞、移动或隐藏几何。

四条修正路径共 238 个加密命令状态完成实际 Isaac 回放及独立源/LOD/包含复核；最大 TCP 位置误差 0.003726 mm、姿态误差 0.0001321°。已保存四个视频、八个同相机对照帧和 PDF/SVG/600 dpi PNG 私有对照图，图形已查看。25 项测试通过；21 个原始输入、三个上游树、历史权重及 84 份几何/旧路径/模型文件哈希不变。没有训练或重跑 162 条实验。详见 [V4.2 报告](V42_collision_report.md)和 [执行记录](V42_experiment_notes.md)。

新证据在 `results/v42`，公开表/图在 `results/aggregate/v42`；最终路径使用 `final_selection.csv` 中的路径和 SHA256，勿覆盖旧 q。恢复时直接复用完成的 `audit_flow`、`audit_numeric`、`containment_flow`、`containment_numeric_b`、`containment_resolutions.json`、`replan20_fast`、`replan20_remaining`、`audit_repairs`、`containment_repairs` 和 `validation`。首次精确距离超时、包含脚本拼写错误及代码副本已保留。`analyze_v42.py` 可重建标量汇总；Isaac 队列已实际验证跳过已完成项，账本哈希不变。

交付已校验：实验提交 `886ab1af65c591beeda5c69400b54aa3dd4f33c3` 的私有增量包 `deliveries/industrial_cppflow_v4_2_20261204.tgz` 为 121,251,135 字节，877 个文件在服务器及本机逐一通过 SHA256 核对，494 份本轮源码/报告/私有产物已核对并镜像到本地工作目录。独立解压快照为 `deliveries/v42_snapshot_20261204`；依赖原始资产、V2 权重、上游环境、V3/V4.1 候选及前次专项拓扑缓存。详见 [交付回执](../results/aggregate/v42/delivery_verification.json)。归档后的提交只补回执和状态说明，历史归档不变。

## 前版：M1、E4-2、E5-1 碰撞专项核查

2026-12-04：完成用户指定的原图构型专项复查，没有训练、重新规划或改变模型位置。6 份原保存文件共 1,181 节点（原始/加密版本并非独立任务），每节点 7 个机器人网格 × 3 个车身部分，FCL/Klampt 共用源几何各查询 24,801 对；相交计数完全一致，距离最大差 1.78e-12 mm。mesh-on 的 876 节点未见源表面相交；mesh-off 的 305 节点全部与 link_4/frame 相交，保留为明确失败对照。R11 加密路径最小距离 166.29 mm，M1(c) 中间节点 241.17 mm；R22 最小距离 10.10 mm。

核查发现并明确限制：机器人 Isaac/URDF 源三角形一致、坐标和尺度无异常；车身显示是 82.83 万面 LOD，碰撞为 2,315 万面源网格。两者本次相交结果一致，但不能声称几何完全一致。车身 527 个开放/非流形分量和 link_4 的边界缺陷限制实体语义；嵌套盒控制证实纯表面查询会漏掉完全包含。对 10 个图示构型进行双向分量包含诊断，75 个候选对无阳性/射线歧义，但不构成完整实体、缺失喷枪/轨道/周边几何或连续运动认证。详见 [专项报告](../results/paper_collision_audit/COLLISION_AUDIT_REPORT.md)。

输出在 `results/paper_collision_audit` 和 `results/paper_collision_audit_private`：3 组同 q 三视角对照（30 面板）、3 组修订 M1/E4-2/E5-1、1 组保存节点间距曲线，均为 PDF/SVG/600 dpi PNG，另附逐连杆/逐图示节点表、图注、网格/包含证据和可复用 `paper_collision_*` 代码。20 个新相机帧只改 session-layer 视角，不运行物理。原版图和全部失败/预览日志保留；最终证据使用 `klampt_c`、`containment_b`。其余论文图不变。仅代码、报告、标量结果公开，工业派生图片/坐标证据留在本地和服务器。

## 前版：论文图表最终版（第二次图表整理）

2026-12-03：完成用户最后一轮小范围完善。M1 从原始 RAPID 及既有名义 T_C_O 核对并展示 R11/R12/R21/R22 的 57/24/57/24 条已分配参考路径，统一到汽车 CAD C；增加同一场景的俯视图，保留单台带直线滑轨 6R 机器人的 R11_W002 保存构型。M3 补充既有 5 mm/2° 参考离散化和代表性保存 mesh-on 路径的加密/FCL/Isaac 验证环节，实际两种规划模式的逻辑不变。新增 E5-4 关节路径备选图：418 个已保存节点，滑轨 mm、六转轴 deg，索引轴而非时间轴。

完整版本在 `results/paper_final_v2` 和 `results/paper_final_v2_private`：11 组正文图＋2 组备选图，共 39 个 PDF/SVG/600 dpi PNG。M1/M3 之外的 10 组图（30 个格式文件）及 13 份既有实验表逐字节不变。原图表目录/脚本/交付均保留。中文图注、任务归属口径、参数来源、代码与复现见 [最终索引](../results/paper_final_v2/FIGURE_INDEX.md)。

[本轮核验](../results/paper_final_v2/delivery_verification.json)通过：168 份原始程序/参考路径/名义参数来源、29 份实验输入、10 份既有实现文件不变；162 条路径均回查原 RAPID 行号和原始点；共同 C 下的 R11 参考与保存路径一致（最大差约 6.35e-16 m）。17 个源网格顶点/拓扑和原 USD 不变。仅新渲染 2 个车身插图视角，11 个机器人节点原帧原样复用。正式新视图为 `scene_b`；`scene_a` 保留为俯视方向调整前预览。

没有新增训练、规划、算法实验或物理回放。任务分配是已给定输入，研究范围仍为单机器人独立 1P+6R 关节路径规划及 Industrial Nominal Simulation。仅公开 7 组标量/框架图及代码报告；6 组含工业几何、TCP/关节路径的图和关节 CSV 留在本地/服务器。以下为前版整理和研究历史。

## 前版：论文完整图表整理

2026-12-03：按用户“停止新算法实验、直接完成最后图表整理”的要求，在既有证据上新增 M1 工站/单机器人/工艺路径、M2 七自由度运动学与坐标关系、M3 两模式方法框架，统一既有图的名称、配色及版式，并从相同保存 q 改善私有截图的取景、遮挡和标注。共 11 组正文图＋1 组备选图，36 个 PDF/SVG/600 dpi PNG，13 份既有 CSV 原样保留。完整中文图注、参数来源分层、样本口径、方法名称映射及复现命令见 [最终图表索引](../results/paper_final/FIGURE_INDEX.md)。

本次未训练、未重新规划、未增加算法实验。明确单台 1P+6R 机器人独立规划；工站原图中的其余机器人仅为编号背景。框架图将快速运动学与网格约束模式作为分别评价的配置：TCP 有界尺度优化不被错误合并到已报告的网格流程；网格反馈不被画为碰撞梯度。重建运动学和名义工具/外轴参数不称为现场标定。Industrial Nominal Simulation / Verified Industrial 边界不变。

[最终核验](../results/paper_final/delivery_verification.json)通过：29 份数值输入及 5 份算法源码身份、13 份 CSV 与前版字节一致、11 张保存命令节点身份、同任务/配对相机一致、17 个源网格顶点/拓扑与原 USD 不变。公开 7 组位于 `results/paper_final`，私有 5 组位于 `results/paper_final_private`；私有资料不进入 Git。正式渲染为 `render_b`，`render_a` 为保留的视觉调试预览。旧 `paper_figures`、旧交付及研究实验全部保留。

复现代码：`final_paper_experiments.py`、`render_final_paper.py`、`final_paper_diagrams.py`、`verify_final_paper.py`；备选 TCP 图原样复用上一版。文件哈希与各格式可编辑性/尺寸校验已保存。以下为前版图表及研究历史。

## 前版：V3/V4.1 论文实验图

2026-12-03：按用户明确采用的《CppFlow_论文实验图绘制任务》完成 8 组正文图、1 组私有 TCP 叠加备选图及 E1/配对质量等统计表；写作提纲只作参考。本次复用提交 `7b75048591ce1a9e2272ce4968f68d210a1e1d8a` 的既有证据，没有训练、规划重跑或修改实验结果。六组公开标量图在 `results/paper_figures`，两组正文私有仿真图及备选图在 `results/paper_figures_private`；均提供 PDF/SVG/600 dpi PNG。中文图注、筛选规则、真实权衡及来源见 [FIGURE_INDEX](../results/paper_figures/FIGURE_INDEX.md)。

统计脚本核对失败分母、V3 同批 152 个共同成功任务、V4.1 三方法 44 个共同成功 task+seed、seed 1 网格 33/31 样本与四条仿真 891 个状态。10 个构型截图来自保存 q 的实际节点，独立 FCL 标注相交连杆；相同对照使用相同镜头。原 USD 文件及包含实例化机器人在内的 17 个网格顶点/拓扑保持不变。渲染 a 的截图超时日志和 b/c 调试预览保留，正式成品采用 d；不将重渲染描述为新增动力学验证。机器可读核验见 [数值与源身份](../results/paper_figures/figure_verification.json)和[交付格式核验](../results/paper_figures/delivery_verification.json)。

复现入口：`scripts/paper_figures.py`（公开标量图/表）、`scripts/paper_render_saved_paths.py --output <新私有目录>`（Isaac 节点重渲染）、`scripts/paper_figures.py --compose <私有渲染目录>`（私有图排版）、`scripts/verify_paper_figure_delivery.py --render-dir <私有渲染目录>`（源哈希、相机、几何及格式核验）。CAD 派生截图与路径图不进入 Git。以下研究实验历史和 Verified Industrial 缺项保持原有边界。

## V4.1 已交付实验记录

2026-11-29：V4.1 论文补充实验已完成。新增 R12 三种优化配置×两种子共 144 次（法兰/TCP/有界 LM：46/48、44/48、48/48）、统一修复后全 162 条复验（153/162）、51 份碰撞输出及两条 Isaac 回放。数值网格 R12 22/24；跨站位 Flow 网格和数值网格均 9/9，Flow 事后检查 8/9。R22_W024 网格反馈由 131/131 节点相交变为 0。全部 51 个输出的独立 FCL 计数一致；新增 R11_W002 418 点、R22_W024 153 点加密 FCL/Isaac 验证通过。没有新增训练。详见 [V4 论文报告](V4_paper_experiment_report.md)及 [执行记录](V4_experiment_notes.md)。新产物在 `results/v4`，汇总在 `results/aggregate/v4`。

两个旧短路径异常在全量复验中均成功，但 R22_W006 从 V3 的 49.79 s 成功变为本轮 50 s 内失败，因此不能报告 154/162，也不回填旧主表。仅 TCP 残差并无单项优势，数值碰撞基准与生成式模式的最终覆盖率相同；这些边界已写入论文报告。23 项项目测试、21 个原始文件和三个上游树复核通过。

恢复入口：`scripts/v4_kinematics.py --suite optimization`、`--suite confirmation`、`scripts/v4_collision_queue.py`；分别使用冻结的 `code_20261129` 与 `code_collision_20261129`，完成项核对身份后跳过，不应重复训练/计算。表图由 `analyze_v4.py`、`verify_v4_outputs.py`、`v4_case_figures.py` 生成。新增视频及原始截图在 `results/v4/validation/*/isaac`，论文相机视图在 `paper_views_framed`，私有关节/TCP 图在 `results/v4/figures`。V3 以下记录保持历史原状。

交付已校验：`deliveries/industrial_cppflow_v4_1_20261129.tgz` 基于实验提交 `7795959645a5f08a0f11e0eba6bad26f228fb28d`，85,449,087 字节，8,643 个文件在服务器及本机逐一通过 SHA256 核对；[公开校验回执](../results/aggregate/v4/delivery_verification.json)不含私有数据。本地独立解压快照为 `E:\codex_projects\paper_out\industrial_cppflow\deliveries\v4_snapshot_20261129`。这是依赖已有原始资产、V2 权重、上游/运行环境和 V3 证据的 V4 增量包；历史归档均保留。归档后的提交只补交付回执和状态说明。

## V3 已交付记录

2026-11-28：当前以 V3 为准。四组新增训练、五组确认评价及 R12 模型/模块/阻尼实验已完成。冻结 CppFlow 全 162 条为 152/162（含两个短路径实现异常）；这两个异常已修复并单独复验成功，不回填冻结主表。R12 模块消融为 Flow 0/24、Flow+DP 0/24、Flow+LM 22/24、完整单轮 23/24。碰撞筛选 seed 0 为 21→22/24，seed 1 为 18→22/24。W005/W014 同一加密输入 q 的 FCL/Isaac 验证完成。23 项项目测试及实际短路径 LM 检查通过。

本轮研究队列全部结束：B4 全 162 条为 159/162；seed 1 全部 48 个碰撞输出的 FCL/SerialRobot 计数与 Klampt 完全一致。四组新增训练已结束，最佳权重与最新训练状态均保留，不要重复训练或改变已评价权重。三个共同失败任务另做 1024 初值/400 步的首目标诊断，仍未找到原约束下有效解，不宣称数学不可达。详见 [V3 报告](V3_research_report.md)和 [协议](V3_experiment_protocol.md)。私有证据位于 `results/v3/`、`checkpoints/abb_v3_*`。

交付已校验：`deliveries/industrial_cppflow_v3_20261128.tgz` 基于实验提交 `944bab134d68a267b4fd30bc14b291c841a133a6`，1,253,548,458 字节，26,582 个文件在服务器及本机逐一通过 SHA256 核对；[公开校验回执](../results/aggregate/v3/delivery_verification.json)不含私有数据。本地独立解压快照为 `E:\codex_projects\paper_out\industrial_cppflow\deliveries\v3_snapshot_20261128`。这是依赖已有 V2 原始资产、上游和运行环境的 V3 增量证据包；原 V2 归档保留。归档后的提交只补交付回执和历史状态说明。

V3 主比较恢复使用 `results/v3/code_fast` 和各自原参数运行 `scripts/v3_batch.py --resume`，逐任务核对输入、模型、源码及产物哈希。消融为 `code_fast_ablation` / `fast_r12_ablation_corrected_seed2`；短路径复验为 `code_short`，三个版本不可混表。`scripts/v3_model_followup.py` 会跳过身份匹配的已完成评价和模型规划，再恢复修正消融与碰撞队列。训练快照在各模型目录的 implementation.py；改变训练条件必须新建目录。汇总入口为 `scripts/aggregate_v3.py` 和 `scripts/analyze_v3_results.py`，保留不完整、排除及失败记录。

## V2 历史记录

更新时间：2026-11-28。用户已明确采用 V2，当前尚未完成项目全部验收。最新结果见 `v2_experiment_report.md`。

| Phase | 当前状态 | 已保存的真实工作 |
|---|---|---|
| 0 环境/上游 | 已有证据复用 | 固定官方提交、150 次上游运行及原测试失败保留 |
| 1 数据 | 已执行 | 162 个原始窗口；三种统一工具偏移场景；每场景 162×3 点真实可达性筛查 |
| 2 名义模型 | 先导可用 | 工站理论零位、显式变换、各机器人外轴域；跨库及 Isaac FK 检查 |
| 3 数值基线 | 已执行先导 | 原始路径固定/自由轴数值 IK；保留失败，不冒充 CppFlow |
| 4 IKFlow | 已训练，未验收 | 100k 数据、12 块模型 20,000 步；约定诊断及 heldout K=1/10/175 评估 |
| 5 CppFlow | 名义先导闭环 | 官方流采样→DP→交替 LM；三任务/三种子模块、外轴和阻尼对照 |
| 6 Isaac | 位姿通过，碰撞未验收 | R12_W001 法兰代理 98 点；R12_W009 全局 0.59 m 名义偏移 151 点；源网格/PhysX 分开记录 |
| 7 统计/报告 | 先导统计 | 所有运行、失败、协议、CSV/JSON、真实图表与报告 |

必须保留的限制：原始网络姿态误差仍大；零工具偏移 R12_W001 与源车体网格相交；没有整站无碰撞或现场标定结论。最终数字以 V2 报告和 `results/aggregate/industrial_nominal_v2/research_summary.json` 为准。

恢复命令：

```bash
envs/planning/bin/python scripts/run_pipeline.py --scope industrial_nominal --stage 2 5 6 7 --window R12_W001 --lm-damping 0.001 --gpu 1 --output-root results/industrial_nominal/pipeline_batch --resume
envs/planning/bin/python scripts/benchmark_nominal.py --checkpoint-root checkpoints/abb_v2_capacity12_100k_seed0 --output-root results/industrial_nominal/ablation_capacity12 --methods A_flow B_flow_DP C_flow_LM CppFlow --resume
envs/planning/bin/python scripts/aggregate_nominal.py
envs/planning/bin/python scripts/write_v2_report.py
```

Isaac 使用 GPU0，项目回放通过文件锁串行，避免共用安装缓存的并发问题。保留原生退出超时日志，并明确记录 batch-exit 绕过 Kit 清理的方式，位姿通过不能掩盖进程失败。原始资产、私有站位配置、权重和完整数据只存本机/服务器；Git 发布代码及汇总报告。

## V1 历史记录（以下不是当前名义实验状态）

更新时间：2026-11-27T23:55:47+08:00。本地镜像与远程执行路径见 README。

| Phase | 正式状态 | 已执行的真实工作 |
|---|---|---|
| 0 环境/上游 | PARTIAL | 150 次当前版运行；3 个论文版本原案例；保留原测试失败 |
| 1 数据预处理 | PASSED | 21 资产 hash；162 窗口、535 原目标、5796 采样点；2 窗口明确排除 |
| 2 机器人 | BLOCKED | 名义 URDF/CAD；100 组跨库 FK；Jacobian 修复及测试；现场标定缺失 |
| 3 固定轴基线 | BLOCKED | 合成固定/自由数值基线已运行；真实任务缺 TCP/WObj/外轴标定 |
| 4 IKFlow | BLOCKED | 两轮真实调试训练和 heldout 评估；未碰撞过滤/收敛验收 |
| 5 工业 CppFlow | BLOCKED | 真实三模块调试、基线/消融；正式任务级坐标/搜索域/碰撞尚未完成 |
| 6 Isaac Sim | BLOCKED | 七轴实测 FK、79 点加密回放、实际 collider 查询；碰撞验收不通过 |
| 7 统计/论文 | PARTIAL | 全部任务账本、真实 CSV/图表/报告；正式工业实验运行数 0 |

当前项目测试 17 passed；上游失败未隐藏。正式项目完成标志为 false。

恢复入口：`envs/planning/bin/python -m industrial_cppflow.cli run_pipeline --from-stage 1 --profile full --resume --gpu 2`。已完成训练请求使用原步数+`--resume`会跳过，不重复计算。各独立实际入口见 README。

详见 experiment_report.md、blockers.md、limitations.md。所有研究数据/原始工站资产均仅保存在用户本机和指定服务器，未公开上传。
