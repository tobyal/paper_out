# V5.4 实验记录与复现

V5.3 证据起点为 Git 提交 `3f13693`，研究范围为 ABB IRB4400/L10 七轴模型的单机器人独立工艺窗口。全部 162 条进入各配置的评价队列。保留工站、RAPID、URDF、工具 STEP 与 OBJ、车身源网格和显示 LOD 的原文件。实验命令、USD、Ray 交点、FCL 中间查询以及视频保存在授权工作区的 `results/v54/`。

## 工艺依据

- Mark 等使用涂胶过程仿真和自动路径规划，并研究喷涂距离对胶条几何的影响。Svensson 等将喷嘴姿态和工艺窗口引入碰撞规避，比较不同喷嘴高度的胶条几何。两项工作支持将姿态与工作距离纳入敏感性试验。两篇论文的胶料、基材及工具和本工站之间缺少对应标定。[Mark 等，2014](https://research.chalmers.se/en/publication/207094) · [Svensson 等，2016](https://publications.lib.chalmers.se/records/fulltext/237209/local_237209.pdf)
- Weingartshofer 等将必要工艺自由度、冗余自由度及允许偏差嵌入联合路径优化。Gu 等进一步研究曲面喷涂、轨迹与法向平滑，以及轨道式七自由度机器人运动的冗余优化。Gu 等条目的 DOI 含 2026，出版页面标卷期为 2027 年 2 月。[Weingartshofer 等，2023](https://doi.org/10.1016/j.rcim.2022.102516) · [Gu 等，103386](https://doi.org/10.1016/j.rcim.2026.103386)
- 80 mm 是 V5.3 仿真假设。40、50、60、70、80 mm 是参照该基线的名义敏感性点，90、100、110、120、140、160、180 mm 是扩大距离探索。制程所需的喷嘴至材料距离、胶料和胶条性能资料待实测。本文中的 d 为从工作喷嘴几何顶点沿其正轴到 RAPID 参考点的距离。原参考点处的实际车身表面可处于轴上不同位置。

## 固定装配与规划

- 读取 V5.3 CAD 至法兰刚体矩阵。整枪包含 104,377 个三角面，每个方案共用同一 CAD、法兰安装和三喷嘴相对位姿。工作距离只改变求解时由法兰至工艺参考点的平移，保持用户提供的胶路位置。Spin 绕该参考点的喷嘴轴旋转。Tilt 绕胶路切向投影轴旋转，Drag 绕与切向垂直的喷嘴法面轴旋转。倾斜以合成转角 10° 为试验上界。本文值来自研究设计。
- 源车身射线沿工作喷嘴正轴，使用有界线段 [−240, +160] mm 去重查找三角面交点。对给定 d 取从 −d 开始的首个交点。若最靠近参考点的交点前有其他部件命中，记录跨部件遮挡。CAD 缺少胶线对应三角面标识，因此这是几何遮挡诊断。没有根据射线重新定位 RAPID 路径。
- 喷嘴共用距离与分喷嘴固定距离均先对 5,796 个参考节点逐一筛查。排序依次保留历史通过的窗口数、超过 21 mm 的候选窗口数、超过 20 mm 的窗口数、最小间距的第 10 百分位数与全局最小值。21 mm 用于候选排序，最终独立区间验收为严格大于 20 mm。
- 固定工艺位姿和恒定冗余参数优先调用现有 CppFlow 适配流程，IKFlow K64、seed 1、40 步 TCP 细化、物理 DP 和固定外轴解析投影。使用缓存外轴解析分支作补解。对节点几何筛选后仍有解而固定姿态不足的窗口，将离散工艺姿态与解析构型放入同一分层 DP。边要求关节步长满足既有上限，工艺参数相邻变化最多 8°，费用考虑关节连续性、姿态幅度及候选间距。用已有外轴分支、原程序外轴和既有搜索域生成候选。必要时加密至原 2 mm、0.5° 上限，并对每个插入目标重新做固定外轴解析投影。
- 最终分别评价 80 mm 严格组、80 mm Spin 组、扩大距离严格组、扩大距离工艺冗余组。每组每个喷嘴的距离固定。严格组面对原始 0.1 mm 和 0.1° 目标，工艺冗余组面对原胶路的 0.1 mm 和明确计划姿态的 0.1°，实测相对原姿态偏差另列。Spin 组还检查喷射轴，倾斜组记录包含喷射轴变化的度数。工艺目标参考点相同。决策先取完整通过，再偏好在原严格姿态就可完整通过的命令。

## 验收

- 新命令进行源网格和显示 LOD 的独立 FCL 查询、主链指定自碰撞对、源几何包含诊断、原节点与加密点之间的线性关节区间。复用命令逐项核对原 FCL 查询、包含记录、输入及命令哈希。
- 整枪使用原 OBJ 查环境距离、非安装连杆表面距离和插值区间。车身门槛为 20 mm，非安装连杆门槛为正距离。枪体和安装连杆 link_6 相对固定。用 STEP 的 32 mm 半径、10 mm 高安装圆柱和 0.05 mm 数值容差识别枪体安装区。只剔除三顶点全部落在安装区的三角面，余下 102,537 面与完整 link_6 独立查得正间距 9.760 mm。相邻固定安装界面观测 2,356 个接触记录。FCL 返回的 12 个接触位置超出柱半径核对域，接触三角面三顶点及独立的安装区外网格复查均在允许的几何范围内。
- Isaac Sim 使用原工站视觉 LOD 加完整原枪体，枪体作为法兰子 Xform，使用与独立 FCL 相同的注册矩阵。场景用实际关节命令，逐步读取 USD 世界变换并同时保存法兰和枪体矩阵。TCP、枪体姿态和与原姿态的偏差由汇总代码重新计算。主链通过、枪体环境无相交、枪体超过 20 mm、枪臂自碰撞和完整通过均有逐任务列。

## 执行方式

在服务器的 `industrial_cppflow` 工作目录运行，保留原始私有数据以及 V5.3 产物。已有通过身份检查的检查点用于续跑。现有 Isaac 仿真队列共用进程锁。中途日志保存在 `results/v54/`。

```bash
export PYTHONPATH=src:scripts OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 CUDA_VISIBLE_DEVICES=0
G=envs/geometry/bin/python
P=envs/planning/bin/python
I=/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh
V=results/v54
mkdir -p "$V"
$G scripts/v54_screen.py
$G scripts/v54_rays.py
$G scripts/v54_policy.py
$G scripts/v54_audit.py
$G scripts/v54_mount.py
$G scripts/v54_replay_assets.py
$I scripts/v54_isaac.py --queue "$V/baseline_queue.json" --session "$V/isaac/base_session"
$G scripts/v54_options.py
$G scripts/v54_door_probe.py
$G scripts/v54_nominal_options.py
for shard in 0 1 2 3 4 5
do
    $P scripts/v54_plan.py "$shard" 6
done
for shard in 0 1 2
do
    $P scripts/v54_plan.py "$shard" 3 --nominal
done
$P scripts/v54_door_repair.py
$G scripts/v54_verify.py
$G scripts/v54_verify.py --nominal --shards 3 --workers 7
$G scripts/v54_dispatch.py
$I scripts/v54_isaac.py --queue "$V/replay_queue.json" --session "$V/isaac/new_session"
$G scripts/v54_rays.py --adjusted
$G scripts/v54_results.py
$G scripts/v54_diagnostics.py
$P scripts/v54_figures.py
$G scripts/v54_videos.py
RUN_UPSTREAM_TESTS=1 $P -m pytest tests -q
```

首次规划批次在记录候选命令时因实参与形参次序错误退出。首轮规划结果、候选池和日志完整保留，修正后继续复用检查点。80 mm 的第 0 分片在耗时较长的联合搜索中停止，保留已有候选与快照。恢复时先检查所有节点是否存在预筛选候选，对无法在窗口内达到目标间距的试验提前退出，给进入搜索的图设定 90 s 上限。当前脚本从空目录运行时使用恢复后的检查策略，间距不足窗口的候选集合可能变化。复核本次具体命令和结论应从冻结检查点重建清单。最终验收使用具备完整源身份和实测依据的命令。

清单汇总验证 V5.3 的 8,187 个私有历史文件哈希。V5.4 的公开表只发布实验状态、测量误差、候选参数、间距和摘要哈希。环境几何、测量数组、USD、关节路径和视口视频保存在授权的本机与服务器。用 `scripts/v54_private_archive.py baseline` 与 `scripts/v54_private_archive.py experiments` 生成分卷，同步分卷和清单后加 `--restore` 校验并还原。
