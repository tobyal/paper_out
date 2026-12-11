# Industrial CppFlow

2026-12-11 [V6.1 独立冷启动验证](docs/V61_clean_validation.md)完成。统一入口单次运行，重新求解并通过全部 162 条路径的完整几何验收和 Isaac Sim 回放。核心流程 147 条，严格原始姿态累计 154 条，另 8 条采用预设工艺调整，共 11,372 个加密关节状态。批次墙钟 58 分 54 秒。[逐路径结果](results/aggregate/v61_clean/task_results.csv) · [阶段计时](results/aggregate/v61_clean/stage_times.csv)

2026-12-11 [V6.1 统一规划器](docs/V61_research_report.md)完成 162 条工艺路径的重新求解和实际 Isaac Sim 回放。146 条由核心流程求解，8 条经解析分支补解，共 154 条通过严格原始姿态验收。另 8 条使用预设工艺调节。最终 162 条通过整枪 20 mm 几何审核及回放，共 11,354 个加密状态。[入口](scripts/v61_run.sh) · [逐路径结果](results/aggregate/v61/task_results.csv) · [耗时与复现](docs/V61_experiment_notes.md)

2026-12-10 [V6 核心算法整合与全量消融](docs/V6_research_report.md)已完成。固定 180 mm、原始姿态条件下，核心流程通过 147/162 条，本轮解析分支补解 5 条，复用历史严格命令 2 条，严格组共 154/162 条。另 8 条使用既有工艺调整。162 条均通过主链、整枪 20 mm 几何和实际 Isaac Sim 回放，共 11,365 个加密命令状态。[实验数据](results/aggregate/v6/summary.json) · [逐路径验收](results/aggregate/v6/e5_task_results.csv) · [复现](docs/V6_experiment_notes.md)

2026-12-10 [V5.5 连续工艺冗余与全量救援](docs/V55_research_report.md)在 40–180 mm、合成倾斜不超过 20° 的独立探索范围内恢复 R12_W008 和 R22_W019。162 条路径均通过整枪 20 mm 几何和实际 Isaac Sim 运动学验收。两条补解仍有提前射线命中，工序状态和工艺窗口待现场确认。[逐路径结果](results/aggregate/v55/task_results.csv) · [复现](docs/V55_experiment_notes.md)

2026-12-10 [V5.4 整枪避碰与工艺冗余](docs/V54_research_report.md)完成 162 条路径全量 Isaac Sim 回放。80 mm 名义距离下增加 Spin 后，147 条通过整枪 20 mm 和全部仿真验收。180 mm 独立探索组严格跟踪原姿态通过 154 条，允许工艺冗余时通过 160 条。后者仅余一条整枪相交，另有一条间距不足。枪体 CAD 已完整装配至 Isaac Sim 法兰，工作距离和工艺窗口待现场确认。[逐条结果](results/aggregate/v54/task_results.csv) · [复现](docs/V54_experiment_notes.md)

2026-12-10 [V5.3 三喷嘴模型研究](docs/V53_research_report.md)从 STEP 提取三组喷嘴方向。以共用 80 mm 名义工作距离重算全部 162 条，主链几何和 Isaac Sim TCP 回放通过 162 条。追加整枪对车身 20 mm 区间要求后，135 条满足、22 条间距不足、5 条相交。工作距离及安装配准待标定。[逐条清单](results/aggregate/v53/task_results.csv) · [整枪接触定位](results/aggregate/v53/gun_contacts.csv) · [复现](docs/V53_experiment_notes.md)

[V5.2 困难路径救援报告](docs/V52_research_report.md)记录了 20 条剩余工艺窗口的结果。原 590 mm 模型累计通过 142/162 条完整路径，三个局部区段新增通过 20 mm 几何检查和实际 Isaac 回放。五种工具配置各完成 162 条腕部筛查。[结果清单](results/aggregate/v52/whole_path_status.csv) · [实验复现](docs/V52_experiment_notes.md)

2026-12-09 [V5.1 失败路径补充研究](docs/V51_failure_report.md)：21 条中，R11_W030 使用混合缓存候选新增通过 885 状态 Isaac 回放；13 条在名义模型下存在确定的腕部间距冲突，另 7 条的被试瓶颈仍未补解。V5 独立结果为 141/162，计入新增救援为 142/162。

Git 仓库的提交范围及子模块获取方式见 [repository_contents.md](docs/repository_contents.md)。

2026-12-09 **V5 全部 162 条工业几何规划与运动学仿真验证已完成**。复用 V4.2 的 33 条，新增 129 条；最终 **141/162（87.04%）**通过，其中 Flow 137 条、数值救援 4 条，21 条失败完整保留。R11/R12/R21/R22 分别通过 48/57、22/24、49/57、22/24，共 **10,622 个最终加密命令状态**。同一命令通过源/显示网格、20 mm 环境间距、指定自碰撞、插值区间、包含诊断及实际 Isaac TCP 验收；最大实测误差为 0.092303488 mm / 0.020133271°。这仅是已建模范围的名义运动学验证。

[V5 研究报告](docs/V5_research_report.md)、[实验记录与恢复](docs/V5_experiment_notes.md)、[162 条结果清单](results/aggregate/v5/task_results.csv)、[图表索引](results/aggregate/v5/FIGURE_INDEX.md)提供完整口径和失败分析。权重、590 mm TCP、原工艺目标及 0.1 mm/0.1° 阈值保持不变，没有新网络训练。私有路径、CAD、USD 和四台机器人的代表视频保存在授权服务器/本机 `results/v5`；公开仓库只包含代码、报告、标量和无 CAD 的统计图。以下投稿图表为前版冻结历史。

私有交付归档 `deliveries/industrial_cppflow_v5_20261209.tgz` 已在服务器和本机逐文件核验（6,791 文件，归档约 2.14 GB）；本机工作目录同步 5,676 个 V5 产物/源码文件，其他复用证据存于已核验快照。见[交付回执](results/aggregate/v5/delivery_verification.json)。归档固定于实验提交 `f28c3a8`；当前仓库另外提供修正中文文件名兼容性的 `scripts/verify_v5_delivery.py`，由 `scripts/verify_v5_local.ps1` 调用。

最新投稿图表已冻结为 **8 张正文图＋5 张表**：[图号与中文图注](results/paper_submission_8fig/FIGURE_INDEX.md)、[正文表及数据来源](results/paper_submission_8fig/TABLE_INDEX.md)、[冻结记录](docs/PAPER_SUBMISSION_FREEZE.md)。按新版五章结构进入论文撰写，突出 TCP 有界尺度优化和网格间距/区间验证。PDF/SVG/600 dpi PNG 共24个格式文件，5组公开图、3组私有工业图；没有新增训练、规划、实验或CAD渲染。授权本机写作入口为 `../paper/ori/main.md`。

原 [paper_final_v3 的16组完整图](results/paper_final_v3/FIGURE_INDEX.md)继续作为历史及补充证据保留，[补充资料索引](results/paper_submission_8fig/SUPPLEMENTARY_INDEX.md)提供原文件入口。

图7已按最新要求修订为“几何间距约束下的机器人构型优化对比”，采用R12_W002/R22_W024的同节点候选重选前后构型。正文集中于几何间距、构型重选和区间验证；基本网格反馈仅作基线背景，原intersection案例继续保存在历史资料中。其余七张图不变。

研究方向是 ICRA 2024 CppFlow + 官方 IKFlow/JRL，在 ABB IRB4400/L10-253 + 外轴、原始涂装工站轨迹上研究规划与 Isaac Sim 验证。当前以 V6 的核心算法和全量消融实验为准，主线为 Industrial Nominal Simulation。早期版本提供方法及历史实验依据。

2026-12-04 已按用户追加要求完成 [V4.2 碰撞研究](docs/V42_collision_report.md)：复查 33 条任务的 Flow/数值保存路径，新增源/显示间距、关节插值区间和包含复核；只重规划四条间距不足的 Flow 路径，四条均完成同源 Isaac 验证。20 mm 名义环境间距下，两方法最终均 31/33。采用 V4.2 碰撞接受流程，原 V4.1 研究结果保持历史原状；没有新训练或全 162 条重跑。公开结果在 `results/aggregate/v42`，私有 q/几何证据/截图和视频在 `results/v42`。

V4.1 补充实验已完成：R12 两种子对比中法兰/TCP/有界 SO(3) LM 分别为 46/48、44/48、48/48；统一实现全 162 条复验为 153/162，单列于 V3 冻结结果。数值碰撞基准 R12 为 22/24；跨站位 9 条 Flow 网格反馈及数值网格均为 9/9。R22_W024 新增反馈案例由 131 个相交节点变为 0；全部 51 个新增碰撞输出经独立 FCL 复核一致。新增 R11_W002/R22_W024 同源 Isaac 回放，与 V3 两例共四例。**这不是整站无碰撞或现场验收。** 最新结果见 [V4 论文实验报告](docs/V4_paper_experiment_report.md)、[V4 执行记录](docs/V4_experiment_notes.md)、[当前进度](docs/PROGRESS.md)。[V3 报告](docs/V3_research_report.md)、[V2 报告](docs/v2_experiment_report.md)及 `docs/experiment_report.md` 保留历史结果。

## 执行位置

本地镜像：`E:\codex_projects\paper_out\industrial_cppflow`。远程执行目录：`ubuntuA6000:/mnt/sda/ubuntu/lkx/papers/paper_out/industrial_cppflow`。原始数据只读副本位于远程 `data/raw/涂装工站`，21 个文件 SHA256 已核对。

以下命令在远程项目根目录执行。规划/训练用 `envs/planning/bin/python`（Python 3.10/PyTorch 2.7.0+cu126），论文提交版本用 `envs/paper/bin/python`（Python 3.8.19/PyTorch 2.3.0），CAD 用 `envs/geometry/bin/python`。Isaac Sim 入口是 `/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh`，实际版本 6.0.1-rc.7。

V5 本轮使用 GPU0；恢复前先检查共享 GPU 状态，再设置 `export CUDA_VISIBLE_DEVICES=0 OMP_NUM_THREADS=4 MKL_NUM_THREADS=4`。不要终止其他用户作业。下载走现有 SSH 反向代理：`export http_proxy=http://127.0.0.1:17891 https_proxy=http://127.0.0.1:17891`。后续连接使用 `ssh -o ClearAllForwardings=yes ubuntuA6000`，避免重复占用转发端口。

V4 的批次恢复、冻结代码和模型身份见 [当前进度](docs/PROGRESS.md)。下面保留早期流水线和合成调试入口，历史训练规模与状态不代表最新结果；已经完成的 V3/V4 实验不应重新执行。

## 数据与阶段恢复

```bash
envs/planning/bin/python -m industrial_cppflow.cli --help
envs/planning/bin/python -m industrial_cppflow.cli inspect_data --data-root data/raw/涂装工站 --analysis-root data/analysis --output-root data
envs/planning/bin/python -m industrial_cppflow.cli prepare_paths --data-root data/raw/涂装工站 --analysis-root data/analysis --output-root data/processed --resume
envs/planning/bin/python -m industrial_cppflow.cli run_pipeline --scope industrial_nominal --stage 2 5 6 7 --window R12_W001 --lm-damping 0.001 --output-root results/industrial_nominal/pipeline_batch --resume --gpu 1
envs/planning/bin/python scripts/register_industrial_tasks.py --resume
```

名义流水线已实际接入任务变换、固定/自由外轴、IKFlow/DP/LM、轨迹加密、Isaac 和统计；`--scope verified_industrial` 单独保留现场标定门禁。私有站位配置 `configs/assumption/station_nominal_v2.json` 已在本地/服务器保存，公共仓库只提供 `.example.json` 字段模板。公共仓库不包含原始轨迹、CAD、权重或私有站位数值，克隆后需从授权本地资产恢复。V3 已完成名义模型训练评价及已建模网格范围内的避碰研究，仍无整站安全或现场验收结论。

全部正式任务状态在 `results/industrial/task_status.csv`。25,920 个预定方法/场景/种子组合在 `planned_runs.csv`，不是已执行次数。

## 上游复现

```bash
envs/planning/bin/python -m industrial_cppflow.cli upstream_benchmark --problem panda__1cube --seed 0 --budget 60 --output-root results/E0/new_trial --resume
envs/planning/bin/python scripts/benchmark_upstream_suite.py --seeds 10 --budget 60 --resume
envs/planning/bin/python scripts/benchmark_upstream_suite.py --seeds 10 --budget 60 --resume --problems fetch__rot_yz2 fetch_arm__rot_yz2 --output-root results/E0/official/standard_rot_yz2
cd external/cppflow_paper
../../envs/paper/bin/python scripts/evaluate.py --planner_name CppFlowPlanner --problem panda__1cube
```

第一套 130 次包含旧 rot_yz 变体；另 20 次覆盖当前官方清单中的 rot_yz2。汇总区分标准集合与旧变体。上游两个版本的原测试存在失败，日志保留，没有修改上游源文件隐藏失败。

## 名义模型与实际训练

```bash
envs/planning/bin/python -m industrial_cppflow.cli build_robot --config configs/assumption/abb_reconstructed.json --output-root assets/assumption_robot --assumption-debug
envs/planning/bin/python -m industrial_cppflow.cli validate_kinematics --config configs/assumption/abb_reconstructed.json --output-root assets/assumption_robot --jrl
envs/planning/bin/python -m industrial_cppflow.cli generate_ikflow_dataset --urdf assets/assumption_robot/robot.urdf --output-root checkpoints/abb_debug_100k_seed0 --samples 100000 --resume
envs/planning/bin/python -m industrial_cppflow.cli train_ikflow --urdf assets/assumption_robot/robot.urdf --output-root checkpoints/abb_debug_100k_seed0 --samples 100000 --steps 10000 --resume
envs/planning/bin/python -m industrial_cppflow.cli evaluate_ikflow --urdf assets/assumption_robot/robot.urdf --checkpoint-root checkpoints/abb_debug_100k_seed0 --output-root results/E1/abb_debug_100k/run001 --refinement-batch-size 8192 --resume
```

上述早期调试训练复用官方条件归一化流和 SoftFlow 损失：10k 样本/2k 步、100k 样本/10k 步，各有独立 1k 验证和 1k 测试。**这些历史调试模型未自碰撞过滤、未收敛验收。** V3 的四组新增训练及五组权重评价另见最新报告。`latest.pt` 保存模型、优化器、调度器和随机状态；最佳权重、逐步损失、数据 hash 均保留。继续训练前应保存原最佳权重快照，改变数据/模型身份必须用新目录。

## 规划、基线、消融

```bash
envs/planning/bin/python scripts/make_debug_paths.py --urdf assets/assumption_robot/robot.urdf --output-root data/debug_paths
envs/planning/bin/python -m industrial_cppflow.cli plan_cppflow --urdf assets/assumption_robot/robot.urdf --robot-config configs/assumption/abb_reconstructed.json --checkpoint-root checkpoints/abb_debug_100k_seed0 --target-npz data/debug_paths/fk_fixture_1.npz --output-root results/E_debug/new_cppflow --scene kinematics_debug --assumption-debug --seed 0 --budget 60
envs/planning/bin/python -m industrial_cppflow.cli run_fixed_ik --urdf assets/assumption_robot/robot.urdf --robot-config configs/assumption/abb_reconstructed.json --checkpoint-root checkpoints/abb_debug_100k_seed0 --target-npz data/debug_paths/fk_fixture_1.npz --output-root results/E_debug/new_fixed --scene kinematics_debug --assumption-debug
envs/planning/bin/python -m industrial_cppflow.cli benchmark --checkpoint-root checkpoints/abb_debug_100k_seed0 --output-root results/E_debug/ablation_100k --seeds 3 --resume
```

完整链路复用官方潜变量采样、IKFlow、DP 递推和交替 LM。单独的 adapter 修正真实关节差分、末端固定法兰 Jacobian、独立有效解追踪；DP 保留上游 100/1000 惩罚与 5 rad/m 平移缩放。另一个无量纲 DP 是单独测试实现。

B1=上一解初值加四个固定随机重启；B2=数值候选+DP；B3=数值候选+DP+同一 LM。A/B/C/D 为 flow、flow+DP、flow+LM、完整链路，受控消融单轮 K=175；CppFlow 独立入口支持预算内增广。B0 固定轴与自由七轴搜索空间不同，分开报告。合成实验不能支持工业优劣结论。

## Isaac Sim 与汇总

```bash
envs/planning/bin/python -m industrial_cppflow.cli convert_station_geometry --data-root data/raw/涂装工站 --output-root assets/station_debug --resume
envs/planning/bin/python scripts/prepare_dense_replay.py --urdf assets/assumption_robot/robot.urdf --path results/E_debug/ablation_10k/fk_fixture_1/CppFlow/2/run001/path.npz --output-root results/isaac_replay/new_replay
CUDA_VISIBLE_DEVICES=0 envs/planning/bin/python -m industrial_cppflow.cli replay_and_validate --urdf assets/assumption_robot/robot.urdf --reference results/isaac_replay/new_replay/reference.npz --output-root results/isaac_replay/new_replay/run001
CUDA_VISIBLE_DEVICES=3 RUN_UPSTREAM_TESTS=1 envs/planning/bin/python -m pytest tests -q
envs/planning/bin/python -m industrial_cppflow.cli aggregate_results
```

`build_isaac_scene` 和 `replay_and_validate` 复用真实导入/回放脚本，先构建再读取 articulation 实测位姿。PhysX overlap_mesh 是凸近似，已观察到大量近似重叠，不能作为详细碰撞/最小间隙验收。工站 USD 是视觉资产，未把未经验证的 LOD 当成可靠 collider。

已有成功/失败运行不覆盖，不同配置用新 output-root。Suite 的 resume 跳过已有终态，不把旧失败偷偷替换成新成功。恢复前先读 PROGRESS 和 suite_progress；上游、工业账本、合成调试结果始终独立。
