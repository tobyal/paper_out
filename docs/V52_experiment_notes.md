# V5.2 实验记录与复现

2026-12-10，Industrial Nominal Simulation。运行目录为 `ubuntuA6000:/mnt/sda/ubuntu/lkx/papers/paper_out/industrial_cppflow`。父版本为 `9f427860e13995a3bbec173a8a02e2cb70f85682`。下列命令从该目录执行。私有输入、模型、候选、实际关节命令、USD 和测量文件保存在授权服务器及本机。

## 输入和数值约定

- `results/v5/manifest.json` 给出 162 个原始工艺参考及 SHA256。三个池分别来自 V5 的 K64 Flow、K175 Flow 与 K175 数值救援。入口 `v51_cached_graph.inputs` 检查池、目标与掩码的身份。节点从 0 编号。已训练 IKFlow 只通过缓存候选参与本轮。
- 计算长度用 m，转角用 rad，文中距离用 mm、姿态角用 °。工艺参考 TCP 由保存的名义法兰目标和原 590 mm 工具变换相乘得到。变更工具假设时固定这个 TCP，再反算法兰目标。四台机器人分别使用 RAPID 实际观测的外轴搜索域。
- 节点要求平移误差 ≤0.1 mm、旋转误差 ≤0.1°、所有关节在限位内、指定自碰撞对分离、源 CAD 和显示 LOD 的环境间距均超过 20 mm。稀疏路径连续性上限为外轴 20 mm、旋转轴 7°。实际回放命令使用 2 mm、0.5° 上限。
- 运动学采用名义 ABB 主链与直线外轴。碰撞表示覆盖主链及车架、底盘、车门；工具实体、导轨本体和辅助机构尚未纳入完整站级验证。实体包含沿用 V4.2/V5 的可判定分量与开放曲面诊断范围。

## 从历史结果复现

服务器已有依赖和缓存。几何环境使用 FCL/OpenCASCADE，规划环境使用固定版本的 CppFlow、IKFlow、JRL、Klampt 和 SciPy。规划进程显式绑定可用 GPU 0。首次局部优化进程自动选择 GPU 时因缺少 pynvml 退出，日志保存在 `results/v52/local.log`。绑定 GPU 后的完整日志为 `local_device0.log`。

```sh
export PYTHONPATH=src:scripts CUDA_VISIBLE_DEVICES=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=2
G=envs/geometry/bin/python
P=envs/planning/bin/python
$G scripts/v52_tool_audit.py
$G scripts/v52_tool_faces.py
$G scripts/v52_wrist.py
$P scripts/v52_rescue.py
$P scripts/v52_local.py
$P scripts/v52_adapt.py
$P scripts/v52_variant_paths.py
$G scripts/v52_crosscheck.py
$P scripts/v52_controls.py
$G scripts/v52_frozen.py
RUN_UPSTREAM_TESTS=1 $P -m pytest -q tests >results/v52/tests_upstream.log
```

`v52_rescue.py` 在每个困难节点保留上一轮最佳构型，从缓存抽取分支种子，在连续外轴和两个位姿误差球内搜索。固定外轴解析逆解沿物理分支展开。在接近腕部奇异时枚举允许的第 4/6 轴滚转分配，所有结果重新做 FK。构型评分的正间距封顶为 27 mm，只影响已超过 20 mm 的排序。在有相交的状态以命中对数量帮助搜索；可公布的相交表面距离记为 0。候选搜索、解析投影和局部优化均为补充求解，公开记录保留其来源。

`v52_local.py` 在当前分支上用 SLSQP 最大化近邻几何对的最小间距，约束位置和姿态容差球。随后将合格构型向相邻节点双向投影，加入三池，再做区段与整条路径的关节增量极小化 DP。任何空层都截断完整链。记录中的局部区间仅对应已连通部分。`v52_adapt.py` 在原困难见证点重新展开缓存外轴及相邻中点，对拆出的分支细化；对已有腕部不可行证据的任务直接检查缓存。`v52_variant_paths.py` 对替代配置重新计算候选与几何状态，在首个仍为空的必经层停止。

腕部筛查覆盖每个配置的全部任务。每条任务发现一个有效反证即可停止。未触及 20 mm 的历史姿态扰动由刚体表面运动上界快速筛除，其他情况对源网格及 LOD 执行精确 FCL 查询。对 link 6，在目标位姿的表面距离上加 TCP 平移和旋转容差位移上界。对 link 5，最多用 128 个滚转角覆盖完整圆周，并加入角间隔的表面位移上界。只有上界严格低于 20 mm 才报告腕部冲突。筛查日志的运行时间区分 CAD 加载、缓存读取和节点计算。

## 局部回放及数据核对

```sh
I=/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh
$G scripts/v52_segments.py prepare
$G scripts/v52_segments.py geometry
$I scripts/v5_isaac_batch.py --queue results/v52/segments/queue.json --session results/v52/segment_isaac_session
$P scripts/v52_trim_segments.py prepare
$G scripts/v52_trim_segments.py geometry
$I scripts/v5_isaac_batch.py --queue results/v52/segments_trim/queue.json --session results/v52/trim_isaac_session
$P scripts/v52_results.py
```

每段保存两个端点和 7 个中间命令，参考位置线性插值、参考四元数用 SLERP。首轮运行原局部 DP 边。复测保留原工艺参考与外轴，在原运动学分支上将内部规划目标收紧至 0.080 mm、0.097°。两轮分别保留原命令、参考 TCP、每个状态的 Isaac USD 法兰及 TCP 测量、误差、USD 场景和几何证据。FCL 对同一份命令独立计算源网格、LOD、自碰撞及关节线性区间下界，再进行包含诊断。

## 断点、核验和公开数据

- `results/v52/continuous/<task>/<node>.{json,npz}` 保存逐节点搜索。各任务的 `local`、`adapt`、`variant_paths` 子目录保留最佳构型、合格候选、DP 结果、耗时和停止节点。缺失的任务检查点可在相同输入和版本下重跑。修改求解器或输入时应使用新的实验目录。
- `results/v52/wrist/<config>/<task>.json` 保存 810 份逐任务筛查。复用记录核查脚本身份。原始输入及工艺目标记录在 `tool_evidence.json`，裁剪曲面分析在 `tool_step/trimmed_distal.json`。
- `results/v52/segments*` 分开保存两轮局部回放。Isaac 检查参考 SHA256 后复用已完成任务。FCL 复用检查点时核查来源身份。汇总脚本独立核对关节命令逐元素相等、参考和实测文件哈希，并从测量数组重算位姿误差。
- `crosscheck.json` 保存独立 FCL 与 URDF FK 结果。`controls.json` 包含奇异和非奇异正负对照。`frozen.json` 核对历史私有产物与原交付清单。全套项目回归启用上游集成测试。
- [20 条困难任务](../results/aggregate/v52/difficult_tasks.csv)、[逐节点结果](../results/aggregate/v52/continuous_nodes.csv)、[810 项腕部核查](../results/aggregate/v52/wrist_screen.csv)、[备选配置求解记录](../results/aggregate/v52/variant_trials.csv)、[区段回放与几何](../results/aggregate/v52/local_segment_validation.csv)和[全量路径状态](../results/aggregate/v52/whole_path_status.csv)可独立复核论文表格。公开目录仅包含标量、统计图及来源哈希。

私有交付归档为 v52_failure_rescue_20261210.tgz。服务器与本机使用相邻的 .manifest.json 校验归档和解包后的 1136 个文件。
