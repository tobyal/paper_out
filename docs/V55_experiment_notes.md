# V5.5 实验记录与复现

2026-12-10。V5.4 提交 `939adc8` 为证据起点。沿用单机器人独立工艺窗口、既有 URDF、CAD 至法兰配准、车身源网格与显示 LOD、外轴观测限位以及 IKFlow 权重。连续试验仅作用于 R12_W008、R22_W019。两条各含 3 个程序目标及 16 个参考节点。完整历史结果与原始工站资产保存在授权工作区。

## 搜索与上界

固定 180 mm、合成倾斜上限 10° 为首批。第二批使距离在 40–180 mm 连续变化，沿用 10° 倾斜上限。第三、四批为 15°、20° 探索。各批 Spin 覆盖一整圈，Tilt 与 Drag 位于合成角度圆盘内。两旋转轴为参考切向在喷射轴法平面的投影，及其垂直方向。工作距离从喷嘴几何顶点沿喷射轴计至 RAPID 参考位置。扩大倾斜用于名义敏感性研究，试验幅度参考了其它涂胶研究中对该自由度的扰动。原工站的工艺窗口仍待标定。[连续工艺窗口](https://repositum.tuwien.at/handle/20.500.12708/153895) · [涂胶姿态敏感性表](https://www.fcc.chalmers.se/mediadir/2025/10/thesismarcusberg.pdf#page=43)

对每个参考节点调用 SciPy DIRECT，并从分散的高分候选出发用 COBYLA 局部细化。搜索包围盒覆盖完整工具可能扫过的体积，再外扩 45 mm。通过源网格和 LOD 三角面的 AABB 相交选择候选三角面，45 mm 内的间距和任意相交均保留。在裁剪查询中远于 45 mm 的距离封顶，最终结果使用完整几何重新计算。[DIRECT](https://doi.org/10.1007/BF00941892)

相交时提取 FCL 接触三角形。车门三角形平面法向朝枪体接触三角形更近的局部分离半空间，取枪体三角形各顶点的最小有向投影作为优化代理。平面候选随接触刷新。该量描述局部跨平面程度，几何验收以独立 FCL 网格查询作为依据。[Hauser](https://doi.org/10.1177/0278364920983353) · [TrajOpt](https://doi.org/10.1177/0278364914528132)

参数子箱中心的枪体表面点到相配车门三角面点的距离，加上该枪体点在子箱内的最大位移，是子箱内网格间距的上界。位移界由距离平移量、绕喷嘴轴旋转的弦长和倾斜旋转的弦长相加。点到两三角形的最近点投影保证选取的点属于实际三角面。在未取到更紧点对时使用整枪圆柱包络半径。所有与倾斜圆盘有交集的子箱均被覆盖。低于 20 mm 的子箱可排除。固定距离和可变距离的区间结论各用自己的预算，保留未决盒，不把有限采样失败当成全局不可行。

COBYLA 的内部试点评分暴露出首轮有个别距离值超出边界。保留原始试点评分，修正目标函数的边界检查，在候选增广及汇总前按距离和合成倾斜重新过滤全部样本。首轮增广的 NumPy 整数在摘要序列化时出错，保留日志后修复复跑。进入联合规划的输入由有约束的增广阶段统一生成。

## 联合规划及验收

- 在相邻节点间前向与反向传播候选，从有希望的分支初始化局部约束优化。路径图以节点为层，限制相邻距离变化 10 mm、Spin 变化 8°、Tilt 与 Drag 各变化 3.5°，沿用机器人原节点 20 mm、7° 的上限。射线第一交点的提前量、绝对偏差及与最近参考部件是否相同均计入排序。保持枪体固定装配，以喷嘴轴与原参考位置确认候选的物理意义。[STAMPEDE](https://graphics.cs.wisc.edu/Papers/2019/RMG19/19_ICRA_Stampede.pdf)
- 对工艺参数路径先调用现有 CppFlow 适配流程的 K64 IKFlow 候选、40 次 TCP 细化和物理 DP。用等价的固定 180 mm TCP 表示各节点所需法兰位姿，保留 Flow 可行解及外轴量化种子。可用工艺候选的关节连接失败时，后备图联合搜索实际姿态、外轴候选和固定外轴解析分支，前后向尝试。使用历史外轴、记录外轴、上一层种子和当前 Flow 候选补充覆盖。实际六条补解均由首选规划随后重投影得到。加密后以实际 d 重建 TCP，原胶路位置仍取原工艺插值。
- 关节加密上限为外轴 2 mm、旋转关节 0.5°。每份新命令进行源网格与 LOD 的 FCL 主链几何和包含检查，枪体对车身与非安装连杆的线性关节区间验证。原 160 条通过窗口逐项匹配 V5.4 保存命令和 FCL 查询、包含、安装面证据，另在 V5.5 重新实际回放。V5.4 的两个原失败命令也实际重放，作为对照。
- Isaac 场景的 104,377 面枪体通过 V5.4 相同的变换装配至法兰。逐命令读取 USD 世界法兰与枪体，按当前节点距离重新计算虚拟工艺点，再独立重算位置和姿态误差。主链和枪体环境均以区间下界超过 20 mm 验收。原 RAPID 位置与声明姿态须在 0.1 mm、0.1° 测量精度范围内。相对 RAPID 原姿态的真实偏差单列。车身三角面射线的首个命中是工序诊断，实际基材赋值需控制器或工艺文档。
- 其余 160 条沿用已完整通过的命令与同一装配。两个困难路径的探索配置、模型范围及选中参数逐项留存。原控制器时序、车门开闭角及 RAPID 目标对应板件资料仍缺失。全量结果覆盖已建模环境和运动学回放。

## 复现命令

在授权服务器的 `industrial_cppflow` 目录，保留 V5.4 文件及归档清单。可在每个完整阶段后续跑。

```bash
export PYTHONPATH=src:scripts OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 CUDA_VISIBLE_DEVICES=0
G=envs/geometry/bin/python
P=envs/planning/bin/python
I=/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh
V=results/v55
mkdir -p "$V"
$G scripts/v55_station.py
$G scripts/v55_contacts.py
$G scripts/v55_retain.py
$G scripts/v55_search.py
$G scripts/v55_proof.py
$G scripts/v55_proof.py --with-tolerance
$G scripts/v55_enrich.py
$P scripts/v55_plan.py R12_W008
$P scripts/v55_plan.py R22_W019
$G scripts/v55_verify.py
$G scripts/v55_replay.py --prepare
$G scripts/v55_replay.py
$I scripts/v55_isaac.py --queue "$V/replay_queue.json" --session "$V/isaac/session"
$G scripts/v55_results.py
$P scripts/v55_figures.py
$G scripts/v55_videos.py
RUN_UPSTREAM_TESTS=1 $P -m pytest tests -q
```

Isaac 队列也可提前启动，动态追加已完成独立审核的候选。实际仿真、命令、原始位姿、逐节点连续参数、射线命中及车门接触三角形保存在私有目录。25 项测试通过。用 `scripts/v55_private_archive.py baseline` 与 `scripts/v55_private_archive.py experiments` 生成分卷，同步分卷和清单后加 `--restore` 校验并还原。
