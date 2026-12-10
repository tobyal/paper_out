# V5.3 实验记录与复现

2026-12-10，工业名义仿真，起点为 V5.2 提交 `f8bc920`。本轮只处理单机器人独立工艺窗口。原始资产、逐点坐标、网格、权重、候选池、关节命令、USD 和测量数组保存在授权服务器与本机。公开的统计、代码和图表见 [V5.3 研究报告](V53_research_report.md)。

## 原始证据与模型

- Windows 上的同名外层目录含已展开的工站和内部 ZIP。脚本对 21 个路径逐一比较展开文件、ZIP 解压字节和 V5.2 清单的 SHA256，再在服务器核对原件。另两个 PSZX 中，脚本读取内部 Library.zip 和 22、19 个 XML，检查 UTF-8 与 UTF-16LE 标志。检出的 KR360 标志和缺少对应 ECCO、IRB4400 记录的结果保存在 `results/v53/input_audit.json`。
- 四个 MOD 按注释前文本检查运动语句，再逐窗口对照原行、工具和工件标识。以车身为 C、外轴零位为 B0、工件为 O、法兰为 F。沿用名义的 T_C_O = I 及各站 T_C_B0。程序从旧法兰目标右乘旧工具矩阵恢复工艺 TCP，再左乘 T_C_B0 与原工艺路径核对。各模型只改变 T_F_TCP，求新法兰目标用工艺 TCP 右乘其逆矩阵。外轴范围沿用各站 RAPID 观测区间。
- OpenCASCADE 从安装端圆心建立 STEP 相对坐标，顺序检查 480 至 528 号面。490、501、513 起始的三组曲面均有四片同心 R10 球面、两片同轴 R6.25 圆柱及平面。正轴指向球冠，x 轴由两侧平面质心连线在轴法面内的投影确定，y = z × x。几何顶点取球心加 10 mm 轴向向量。比较每组 9 个局部曲面质心到基准组的最近邻 RMS，再用独立 OBJ 顶点核对。面号只适用于本批哈希匹配的 STEP 和解析顺序。
- 局部基 Bᵢ、顶点 pᵢ 和 TCP 变换的具体矩阵存于私有 `cad/design.json`、`roll/design.json`、`uniform/design.json`。用 B₀ᵀ 将整枪转入名义法兰系，平移使第一个顶点落在 590 mm 参考点。该配准吸收了约 10.58 mm 的横向偏心及约 0.24 mm 的轴向差。三组喷嘴共用同一个刚体。CAD 轴线、球面与平面的关系来自实物数模，头号映射、零号头锚定、钟向和喷嘴至工艺参考点的距离属于假设。
- 以 RAPID 记录外轴固定求解，按 0°、90°、180°、270° 的可达点数选择钟向。另用轴 1、4、6 含合法整圈的 floor(q / 90°) 联合匹配作诊断。直接使用名义轴符号时，三组分别匹配 6/392、0/54、1/89。该近似未处理 cfx，也未标定轴零位。符号试验只用于诊断，规划保持原轴定义。参见 [ABB RAPID 技术参考 confdata](https://library.e.abb.com/public/b227fcd260204c4dbeb8a58f8002fe64/Rapid_instructions.pdf#page=1562) 和 [诊断表](../results/aggregate/v53/quadrant_diagnostics.csv)。

## 模型选择与计算口径

1. 对 11 个窗口的端点、中点及历史瓶颈做 22 组筛选，包含 ±15°、±30° 的 X/Y 轴旋转、旋转同时带动平移以及偏心平移等控制。排序先考虑历史成功窗口被排除数、阻塞数，再比较封顶到 50 mm 的最差和累计间距。每类取四种有差异的变换试解，再按试解净增数及损失选一个覆盖全组。该组只用解析候选，合计 79 次不同窗口与配置组合。
2. CAD 相对模型用记录外轴的可达性确定钟向，再规划两个斜头的全部 46 条。对其中两条历史退化窗口补测钟向和 10、20、30、50 mm 轴向工作距离。17 组候选先查两个退化窗口，均通过后继续检查另外四个窗口。30 和 50 mm 都通过六个试验窗口，按测试顺序先扩展 30 mm 至全部 28 条。入选模型对同类全部任务一致。
3. 对 5,796 个工艺参考节点，直接用 TCP 目标和工具逆变换确定整枪刚体，检查 8 个共用距离。先按相交窗口数、再按相交节点数、最后按较短距离排序。80 mm 在完整规划前确定。对 162 条从头生成候选并做全量回归。两种带距离假设的模型先按主链与回放通过数比较，同数时按加密命令上的整枪相交窗口数比较。模型筛选与回归使用同一批数据，统计属于样本内敏感性实验。
4. 使用 `abb_v2_capacity12_100k_seed0` 的 best_weights，K = 64、种子 1、40 步 TCP 位姿细化，复用官方 IKFlow、CppFlow 采样器和 JRL。沿用工业适配的物理关节 DP，随后固定所选外轴解析投影。50 s 用于候选生成与掩码检查的时间控制。表中秒数为各任务记录的规划时间，含失败首轮和后备求解，不含模型加载、独立审计与回放。并发运行时相加为累计耗时。
5. 后备方法在历史候选池中提取外轴分位数，结合记录外轴与范围网格，在瓶颈附近保留最多 16 个分散锚点，向两侧连续追踪，必要时使用分层 minimax DP。后备结果单列。每个工艺区间按位置线性插值、姿态 SLERP 构造参考并重新投影。原节点步长上限为外轴 20 mm、关节 7°，加密命令为 2 mm、0.5°，TCP 上限为 0.1 mm、0.1°。

## 独立验收与数据重用

- 历史 142 条逐一核对命令、参考、原节点与加密 FCL 查询及包含诊断的哈希，并在本轮实际重放。R11_W030 取自 V5.1。对四条存在二级采样映射的路径先还原父映射，再用子映射计算参考。新路径的两个采样层都经 FCL 源网格、显示 LOD、指定自碰撞对与源几何包含诊断。线性关节区间递归细分，主链对车身下界须大于 20 mm，指定自碰撞对下界须大于零，未决叶数须为零。
- Isaac Sim 在无重力和无驱动的运动学场景依次设置七轴，执行 app.update 后从 USD 读取世界法兰位姿。用完整的旋转矩阵和平移计算 TCP，保存每条的 `scene.usda`、`measurements.npz`、`tcp_errors.csv` 和 `validation.json`。汇总脚本独立重算误差并核对实测、命令、仿真脚本 SHA256。场景内工具线段标示名义偏移，整枪结论取自单独的 FCL 核查。使用已有的原生退出阻塞规避方式，所有输出同步写入后退出。
- 对历史 142 条和共用距离 162 条分别在同一枪体配准下做整枪对车身源网格及 LOD 区间诊断。历史结果是对原法兰运动追加同一枪体的回顾性检查。每段端点最小距离减去该段最大位移界的一半及 10⁻⁹ m，负值截为零。位移界含外轴平移及各旋转增量乘相应最大作用半径。无法判定 0 或 20 mm 时二分，深度上限 12。逐命令复查首个接触三角形，轴向范围按三角形三顶点相对工作喷嘴顶点投影计算。该范围不代表穿透深度。中间 CAD 方案只做命令点整枪相交检查。
- `passed` 表示主链几何与 TCP 回放共同通过。`gun_decision` 为独立的枪体表面间距结论，`over_20_mm` 代表区间下界大于 20 mm，`under_margin` 代表下界为正且存在不超过 20 mm 的实测点，`intersection` 为三角面相交，`uncertified` 为区间未决。整枪与机械臂内部、自身封闭构件包含、软管及轨道附件超出本轮枪体表面核查范围。

## 复现命令

本机从项目根目录运行下列命令，将生成的 input_audit.json 同步至服务器的相对路径。已有私有产物和环境是运行条件。

```powershell
python scripts/v53_input_audit.py 'E:\0-paper_projects\paper_out\2026.07.01工业机器人开发.zip\涂装工站' results/v52/tool_evidence.json results/v53/input_audit.json
```

服务器从 `industrial_cppflow` 目录执行。下列顺序可串行复现，规划与几何分片也可以并行。已有任务按配置和窗口恢复，若更改输入或工具矩阵，应使用独立实验目录。

```bash
export PYTHONPATH=src:scripts CUDA_VISIBLE_DEVICES=0 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1
P=envs/planning/bin/python
G=envs/geometry/bin/python
I=/mnt/sda/ubuntu/isaac-sim-development/isaac-sim/python.sh
V=results/v53
$G scripts/v53_heads.py
$G scripts/v53_screen.py
$P scripts/v53_model.py
$P scripts/v53_quadrants.py
$G scripts/v53_baseline.py
$I scripts/v53_isaac.py --queue $V/baseline_queue.json --session $V/baseline_isaac
for label in 45 75
do
    $P scripts/v53_plan.py --tool "$label"
    $P scripts/v53_cad_plan.py --tool "$label"
done
$P scripts/v53_cohort.py
$G scripts/v53_ablation.py
$P scripts/v53_roll.py
for shard in 0 1 2 3
do
    $G scripts/v53_verify.py "$shard" 4
    $G scripts/v53_verify.py "$shard" 4 --cad
done
for shard in 0 1 2
do
    $G scripts/v53_verify.py "$shard" 3 --roll
done
$G scripts/v53_queue.py
$G scripts/v53_queue.py --cad
$I scripts/v53_isaac.py --queue $V/queue.json --session $V/sensitivity_isaac
$I scripts/v53_isaac.py --queue $V/cad/queue.json --session $V/cad/isaac_session
$G scripts/v53_gun.py
$G scripts/v53_standoff.py
$P scripts/v53_uniform.py -1 4
for shard in 0 1 2 3
do
    $P scripts/v53_uniform.py "$shard" 4
done
$G scripts/v53_uniform_verify.py
$G scripts/v53_uniform_verify.py --baseline
$G scripts/v53_contacts.py
$G scripts/v53_queue.py --uniform --shards 1
$G scripts/v53_queue.py --roll --shards 3 --include-uniform
$I scripts/v53_isaac.py --queue $V/roll/queue.json --session $V/roll/isaac_session
$P scripts/v53_results.py
$P scripts/v53_integrity.py
$P scripts/v53_figures.py
```

本轮将已通过独立审计的共用距离任务加入正在运行的 roll 会话，配置名和任务名联合去重。单独的 uniform 队列使用同一锁和哈希检查，重复请求跳过已完成测量。早期筛查中 NumPy 布尔值序列化错误保留于 `screen.log`，修复后的完整筛查见 `screen_2.log`。未完成的场景目录会触发显式错误，须保存该目录后再按原配置恢复。最终汇总以完整模式运行。

完整回归运行 `RUN_UPSTREAM_TESTS=1 $P -m pytest tests -q`，25 项通过，两个依赖弃用警告见 `regression_full.log`。V5.2 清单中的 1,136 个历史文件逐个校验。Isaac 会话账本中共有 439 次不同配置与窗口的实际测量，分别为 142 次历史重放、63 次经验扰动、44 次相对模型、28 次单头偏移和 162 次共用偏移。另一个队列的 162 项哈希复核不重复计数。最终 162 条的两层主链 FCL 查询共 23,596 次，枪体表面查询另计。

私有归档分别用 `$P scripts/v53_private_archive.py baseline` 和 `$P scripts/v53_private_archive.py experiments` 生成。将 tar.zst 和 manifest.json 成对复制至本机 deliveries，按相同分卷名加 `--restore` 校验归档、路径、文件集合及逐文件 SHA256。公开统计见 [结果清单](../results/aggregate/v53/task_results.csv) 和 [独立核查](../results/aggregate/v53/verification.json)。
