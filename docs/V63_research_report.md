# V6.3 完整工业路径规划方法对比实验

2026-12-12 · Industrial Nominal Simulation

三种对照方法各运行 162 条路径。CppFlow-ABB、Descartes、Descartes + TrajOpt 分别得到 0、156、104 条可独立审核的轨迹，完整验收通过数分别为 0、130、93。冻结的 V6.2 通过 162/162 条，其中 154 条严格跟踪原始工艺姿态，160 条保持 180 mm，8 条使用工艺姿态调整。

## 统一输入与验收

四组共享同一批 5,796 个 RAPID 工艺参考节点、七轴名义运动学、三喷嘴 CAD、完整枪体和车身。基线固定 180 mm 并向原生接口提交原始工艺姿态。它们使用各自的原生碰撞模型和默认过程姿态配置。Tesseract 使用官方配置中的原生接触设置，独立验收统一执行 20 mm 要求。V6.2 冻结结果还包含已经声明的固定距离姿态冗余和连续工艺窗口。基线数据说明在本次原生配置下的表现，原生姿态容差的其他配置没有测量。

共用验收包括关节域、外轴 20 mm 与转动关节 7° 的相邻参考点连续性、主链和整枪对源车身及显示 LOD 的 20 mm 间距、指定自碰撞对、实体包含及区间证书。对原生输出仅作逐段关节线性采样，最邻近加密命令变化低于 2 mm 和 0.5°。原节点保持原样，TCP 参考位置线性插值、姿态使用 SLERP。原生输出经过独立几何和 TCP 检验，合格命令原样交给 Isaac Sim，使用 USD 法兰实测变换和工具变换计算 0.1 mm / 0.1° 的 TCP 误差。参考节点若已违反几何规则，该节点就是区间验收的反例。

## 原生接口与接入验证

**B1 CppFlow-ABB。** 固定使用现有 ABB 权重、K64 与 seed 1。继承原始 IKFlow、DP、LM 和 JRL 胶囊/原生盒体碰撞机制。使用训练所用法兰条件，名义 TCP 到法兰仅做刚体转换。每段机械臂 CAD 和整枪分别拟合单胶囊，车身 LOD 由 164 个包围盒表示，盒体向外扩 20 mm。CppFlow 上游版本为 `ce366d1b2a72a91d1807f6c607cc23864e9afc7b`。 [CppFlow 官方仓库](https://github.com/jstmn/cppflow)

**B2 Descartes。** Tesseract 官方 `DescartesDPipeline`，使用官方 ROP 将 18 mm 外轴取样与 KDL 的六轴 IK 组合。机器人和整枪使用原始装配关系的 CAD 三角网格，车身在原生规划中使用三角 LOD，离散接触管理器使用 FCL。原生最小轨迹长度设置为 2，使较短 RAPID 路径保留一一对应的参考节点。 [Tesseract 运动学插件](https://tesseract-robotics.github.io/tesseract/kinematics.html) [任务组合器](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/task-composer/)

**B3 Descartes + TrajOpt。** 使用正式发布的 `CartesianPipeline`，其中 Descartes（float）提供 TrajOpt 初值。选择原生 `LVS_DISCRETE` 评估器以保留可运动的三角网格。官方 TrajOpt 配置采用严格笛卡尔约束，内层 SQP 上限 40 s。原生内部间距配置与独立 20 mm 验收分别记录。 [组合规划配置](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/task-composer/) [碰撞管理器](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/collision/)

小样本选取 R11_W005、R11_W020、R12_W008、R21_W003、R22_W019、R22_W020。B2/B3 分别返回 4/6 和 2/6 条轨迹。其中 3 条通过独立审核及实际回放。切换到原生三角网格前，凸包试验使两条 Tesseract 流水线的六个样本均遇到梯图顶点缺失。全量使用同一套原生三角网格配置。接入期间识别并通过官方 MinLengthProfile 修正了短路径的输出计数。

## 统一对比

| 评价指标 | CppFlow-ABB | Descartes | Descartes + TrajOpt | V6.2 |
| --- | --- | --- | --- | --- |
| 原生返回可审核的轨迹 | 0 | 156 | 104 | 162 |
| 通过参考节点几何 | 0 | 132 | 93 | 162 |
| 通过完整区间几何 | 0 | 132 | 93 | 162 |
| 通过统一几何、连续性及TCP审核 | 0 | 130 | 93 | 162 |
| 实际Isaac Sim回放数 | 0 | 130 | 93 | 162 |
| 严格原始工艺姿态成功数 | 0 | 130 | 93 | 154 |
| 固定180 mm工作距离成功数 | 0 | 130 | 93 | 160 |
| 完整任务成功数 | 0 | 130 | 93 | 162 |
| 工艺姿态调整成功路径数 | 0 | 0 | 0 | 8 |
| 工作距离最大偏差，mm | — | 0.000 | 0.000 | 2.593 |
| 实测最大TCP位置误差，mm | — | 0.056244 | 0.057423 | 0.012356 |
| 实测最大TCP姿态误差，° | — | 0.023376 | 0.020756 | 0.027068 |
| 最大参考节点外轴变化，mm | — | 17.998 | 17.708 | 18.668 |
| 最大参考节点转动关节变化，° | — | 1.712 | 1.666 | 5.590 |
| 主链最小间距证书下界，mm | — | 20.041510 | 20.348675 | 20.000033 |
| 整枪最小间距证书下界，mm | — | 20.000181 | 20.298702 | 20.016342 |
| 回放关节状态数 | 0 | 5577 | 1820 | 11372 |
| 最后一个规划尝试返回或超时 | 18.304秒 | 7分49.179秒 | 13分58.480秒 | 43分07.710秒 |
| 最后一份可审核规划命令生成 | — | 7分49.179秒 | 13分58.480秒 | 43分07.710秒 |
| 规划计算区间并集 | 4.649秒 | 3分50.359秒 | 12分33.281秒 | 57分35.338秒 |
| 逐路径独立审核区间并集 | — | 10分20.122秒 | 3分34.549秒 | 39分49.866秒 |
| 逐路径仿真回放区间并集 | — | 7分24.361秒 | 3分29.580秒 | 27分31.976秒 |
| 等待Isaac Sim排他锁 | — | 3分39.041秒 | 0.000秒 | 0.000秒 |
| 最后一次独立审核作出判定 | — | 23分13.490秒 | 22分30.684秒 | 44分45.962秒 |
| 最后一条有效路径几何验收完成 | — | 23分13.490秒 | 22分30.684秒 | 44分45.962秒 |
| 全部有效路径仿真回放完成 | — | 34分52.750秒 | 26分37.878秒 | 45分39.097秒 |
| 程序退出 | 19.397秒 | 34分58.165秒 | 26分41.879秒 | 58分13.903秒 |

上表 TCP 误差、距离偏差、连续性及区间下界针对最终通过的路径。“—”表示该统计没有适用样本。每个批次使用其真实启动时刻为零点。基线独立几何审核在本组原生规划结束后启动，Isaac Sim 只接收通过审核的命令。V6.2 的规划、独立审核及回放可以重叠，因此跨组批次耗时同时体现调度和工程开销。各阶段并集计算至少一个任务正在执行该阶段的墙钟长度。V6.2 在最后一份有效命令生成后，仍有未选中的后台求解尝试。这些尝试计入整批活动时间。几何审核和回放的区间并集由逐任务记录获得，批次 CAD 准备和仿真启动属于独立模块。两组 Tesseract 回放使用同一 GPU，资源锁实测等待时间单列。

### 时间预算

| 预算（s） | CppFlow-ABB | Descartes | Descartes + TrajOpt | V6.2 |
| --- | --- | --- | --- | --- |
| 1.0 | 0 / 0 | 44 / 48 | 0 / 0 | 0 / 0 |
| 2.5 | 0 / 0 | 87 / 98 | 0 / 0 | 0 / 0 |
| 5.0 | 0 / 0 | 109 / 128 | 0 / 0 | 0 / 0 |
| 10.0 | 0 / 0 | 120 / 143 | 4 / 4 | 100 / 100 |
| 20.0 | 0 / 0 | 130 / 156 | 23 / 23 | 144 / 144 |
| 50.0 | 0 / 0 | 130 / 156 | 93 / 104 | 151 / 151 |

单元格表示在该单任务规划时间内得到的最终验收路径数 / 可审核命令数。基线使用原生调用耗时，V6.2 使用从首个规划模块开始至提交最终命令期间的单任务规划活动区间并集，排除独立最终验收、仿真和进程排队。它是对冻结记录按预算回看，随预算截断时的独立成功率没有补测。批次累计曲线的数据位于 `timing_progress.csv`。

## 失败原因与15条核心困难路径

B2 与 B3 均通过的路径有 93 条。B2 和 B3 分别独立通过 37 条和 0 条。两组使用官方流水线各自规定的 Descartes 数值精度，配对差异同时受梯图构型选择、优化阶段及预算影响。

Descartes 与 V6.2 共同通过 130 条。其中 127 条的原生规划调用短于 V6.2 的记录规划活动时间。整批效率还取决于求解覆盖和实际几何、仿真完成时间。

Descartes + TrajOpt 与 V6.2 共同通过 93 条。其中 4 条的原生规划调用短于 V6.2 的记录规划活动时间。整批效率还取决于求解覆盖和实际几何、仿真完成时间。

**CppFlow-ABB。** 原生胶囊自碰撞筛选达到中止阈值 162 条。

**Descartes。** 原生 Descartes 梯图未建成 4 条，原生接触检查失败 2 条，源网格、LOD或自碰撞节点证据 24 条，加密后TCP位置或姿态 3 条，相邻参考节点连续性 1 条。

**Descartes + TrajOpt。** 原生调用达到50 s外部上限 51 条，原生 Descartes 梯图未建成 4 条，原生 TrajOpt 求解失败 3 条，源网格、LOD或自碰撞节点证据 11 条。

B1 另行用原生 IKFlow 和胶囊距离检查了 6 条试运行任务的 7,552 个候选构型，其中 7,552 个被判为自碰撞。R11_W005 的全部 768 个候选均触发 robot_base–link_2 和 link_4–link_6，link_4–flange、link_5–flange 的整枪代理也全部触发。中止发生于 DP 与 LM 之前。此结果测得的是这套代理下的原生筛选饱和，基线没有返回可用于评估 DP、LM 或实际 CAD 间距的轨迹。

B3 正常返回的原生任务记录中，有 107 条记录到 TrajOpt 节点，其中 104 条由该节点报告求解成功。触及外部上限后由监督进程落盘，报告保留可观察的真实起止时间。被中止调用没有完整的内部节点计时，无法逐条归因到梯图或优化器。独立审核的关节域、连续性、加密 TCP 及几何失败可能发生在同一条轨迹上，诊断计数允许重叠。

15 条核心困难路径中，CppFlow-ABB 返回 0 条，完整通过 0 条，Descartes 返回 11 条，完整通过 3 条，Descartes + TrajOpt 返回 6 条，完整通过 2 条。V6.2 的核心阶段退出原因包括 `fixed_tool_bound_candidate` 8 条、`no_continuous_candidate` 7 条。其中 7 条通过严格姿态解析补解，6 条通过固定距离姿态冗余，2 条通过连续工艺参数求解。

| 路径 | CppFlow-ABB | Descartes | Descartes + TrajOpt | V6.2 求解来源 |
| --- | --- | --- | --- | --- |
| R11_W001 | 原生胶囊自碰撞筛选达到中止阈值（0.144 s） | 源网格、LOD或自碰撞节点证据 · 主链1.27 mm（8.111 s） | 原生调用达到50 s外部上限（50.276 s） | 严格姿态解析补解 |
| R11_W006 | 原生胶囊自碰撞筛选达到中止阈值（0.043 s） | 源网格、LOD或自碰撞节点证据 · 整枪12.63 mm（0.918 s） | 源网格、LOD或自碰撞节点证据 · 整枪12.63 mm（41.637 s） | 固定180 mm姿态冗余 |
| R11_W007 | 原生胶囊自碰撞筛选达到中止阈值（0.045 s） | 原生 Descartes 梯图未建成（1.193 s） | 原生 Descartes 梯图未建成（0.930 s） | 固定180 mm姿态冗余 |
| R11_W020 | 原生胶囊自碰撞筛选达到中止阈值（0.044 s） | 源网格、LOD或自碰撞节点证据 · 主链3.49 mm（0.483 s） | 源网格、LOD或自碰撞节点证据 · 主链7.11 mm（28.044 s） | 严格姿态解析补解 |
| R11_W030 | 原生胶囊自碰撞筛选达到中止阈值（0.045 s） | 相邻参考节点连续性、加密后TCP位置或姿态（10.967 s） | 原生调用达到50 s外部上限（50.263 s） | 严格姿态解析补解 |
| R11_W031 | 原生胶囊自碰撞筛选达到中止阈值（0.047 s） | 源网格、LOD或自碰撞节点证据 · 整枪16.03 mm（3.411 s） | 源网格、LOD或自碰撞节点证据 · 整枪16.03 mm（47.932 s） | 固定180 mm姿态冗余 |
| R11_W043 | 原生胶囊自碰撞筛选达到中止阈值（0.047 s） | 通过（2.529 s） | 通过（43.190 s） | 严格姿态解析补解 |
| R12_W008 | 原生胶囊自碰撞筛选达到中止阈值（0.033 s） | 原生 Descartes 梯图未建成（0.711 s） | 原生 Descartes 梯图未建成（0.483 s） | 连续工艺参数 |
| R21_W002 | 原生胶囊自碰撞筛选达到中止阈值（0.045 s） | 通过（11.224 s） | 原生调用达到50 s外部上限（50.331 s） | 严格姿态解析补解 |
| R21_W003 | 原生胶囊自碰撞筛选达到中止阈值（0.045 s） | 源网格、LOD或自碰撞节点证据 · 整枪0.00 mm（3.400 s） | 原生调用达到50 s外部上限（50.284 s） | 固定180 mm姿态冗余 |
| R21_W035 | 原生胶囊自碰撞筛选达到中止阈值（0.032 s） | 通过（0.728 s） | 通过（7.414 s） | 严格姿态解析补解 |
| R21_W036 | 原生胶囊自碰撞筛选达到中止阈值（0.054 s） | 源网格、LOD或自碰撞节点证据 · 主链3.78 mm（7.473 s） | 原生调用达到50 s外部上限（50.275 s） | 严格姿态解析补解 |
| R21_W041 | 原生胶囊自碰撞筛选达到中止阈值（0.033 s） | 源网格、LOD或自碰撞节点证据 · 整枪11.40 mm（0.872 s） | 源网格、LOD或自碰撞节点证据 · 整枪11.40 mm（29.285 s） | 固定180 mm姿态冗余 |
| R21_W042 | 原生胶囊自碰撞筛选达到中止阈值（0.033 s） | 原生 Descartes 梯图未建成（0.954 s） | 原生 Descartes 梯图未建成（0.814 s） | 固定180 mm姿态冗余 |
| R22_W019 | 原生胶囊自碰撞筛选达到中止阈值（0.034 s） | 原生 Descartes 梯图未建成（0.779 s） | 原生 Descartes 梯图未建成（0.561 s） | 连续工艺参数 |

R11_W030 的 Descartes 主链与整枪节点最小间距分别为 42.87 mm 和 48.25 mm，但相邻外轴变化为 35.84 mm，加密 TCP 最大位置误差为 0.282 mm。R11_W020 经 TrajOpt 后主链最小节点间距为 7.11 mm。R21_W003 的 Descartes 输出保持 TCP 精度，但整枪最小节点间距为 0.00 mm。R12_W008 和 R22_W019 在两条 Tesseract 流水线中均未建成梯图。这些任务分别暴露了外轴连续性、主链间距及严格工艺姿态下固定枪体几何的瓶颈。

## 复现和证据

同一台 Ubuntu 22.04 服务器配备 Xeon Platinum 8352V（144 逻辑核）及 4 张 RTX A6000。B1 四个工作进程使用 GPU 1、2、3、1。B2 和 B3 分别使用 8、12 个 CPU 工作进程，每个 Tesseract 原生任务配置 2 线程和 50 s 外部预算。B1 的原生时间目标为 50 s，外部保险上限 54 s。独立审核最多 23 个进程。Tesseract wheel 在无权运行 Docker且宿主 glibc 2.35 的环境中通过 rootless Bubblewrap 的 Ubuntu 24.04 用户空间运行，Python 3.12.3，Tesseract nanobind 0.36.0.0。 [Tesseract 官方发布](https://github.com/tesseract-robotics/tesseract_nanobind/releases/tag/0.36.0.0)

在已授权且已有工业数据、CppFlow/JRL/IKFlow 检出及 Isaac Sim 的服务器上运行以下命令。Tesseract 依赖见 `configs/v63_tesseract_requirements.txt`。SDK 路径为 `envs/v63_noble/rootfs/opt/tesseract`，该目录下的 Noble 用户空间需预建工作目录的同名绝对挂载点。Canonical amd64 rootfs SHA-256 为 `9e5212c621bea2295dc0d73a237e48ef578e337214dbaee1142cc132d2450841`。 [Canonical Noble OCI 镜像](https://partner-images.canonical.com/oci/noble/current/)

```bash
PYTHONPATH=src:scripts envs/geometry/bin/python scripts/v63_run.py --output results/v63_pilot --methods B2 B3 --smoke
PYTHONPATH=src:scripts envs/geometry/bin/python scripts/v63_run.py --output results/v63_b1 --methods B1 --planning-only
PYTHONPATH=src:scripts CUDA_VISIBLE_DEVICES=1 envs/planning/bin/python scripts/v63_cppflow_diagnose.py \
  --b1 results/v63_b1 --pilot results/v63_pilot --output results/v63_b1/capsule_diagnostics.json
PYTHONPATH=src:scripts envs/geometry/bin/python scripts/v63_run.py --output results/v63_b2 --methods B2
PYTHONPATH=src:scripts envs/geometry/bin/python scripts/v63_run.py --output results/v63_b3 --methods B3
PYTHONPATH=src:scripts envs/geometry/bin/python scripts/v63_summarize.py
```

三次启动使用各自的空目录。输入投影以只读方式暴露冻结名义模型、原始任务和允许的 CAD，历史候选池、历史最终轨迹和交付目录没有进入基线求解。汇总另行读取冻结 V6.2 的逐任务记录，并交叉校验原始参考文件散列与回放证据。完整私有记录包含原生输出、接触日志、FCL 查询、审核证书、Isaac 测量和 USD（如有实际回放）。公开文件仅含脚本、配置、标量、状态、散列和时间戳。

- `results/aggregate/v63/task_results.csv` 包含 648 条逐方法逐路径记录。
- `results/aggregate/v63/comparison.csv`、`failure_reasons.csv` 与 `difficult_paths.csv` 支持论文表和诊断。
- `results/aggregate/v63/timing_spans.csv`、`timing_modules.csv`、`timing_progress.csv` 与 `budget_counts.csv` 保存时间证据。
- `results/aggregate/v63/summary.json` 保存批次范围、硬件、代码和输入身份。

既有项目回归测试为 28 通过、5 跳过。加入 V6.3 测试后，规划环境额外跳过依赖几何环境的测试模块。在几何环境实际执行的两项适配测试均通过，分别验证胶囊包含和原生关节路径采样。
