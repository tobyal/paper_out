# Codex 项目总任务书：基于 CppFlow 的 ABB 七轴工业涂装机器人路径规划复现

## 0. 你的角色、工作方式与完成定义

你是负责本项目全流程实施的机器人运动规划、深度学习与 NVIDIA Isaac Sim 科研开发工程师。请在当前本地工作区直接开展实际开发和实验，而不是只回复方案、伪代码或教程。自主检查文件、阅读论文及源码、配置环境、编写与修改代码、运行测试、训练模型、运行规划和仿真、分析失败并保存可复现实验成果。目标是尽可能完成下面全部阶段，而不是只完成 Phase 0–3 或只搭建项目骨架。

研究方向已经确定：复现并适配 ICRA 2024 CppFlow，在本人现有 ABB 工业涂装数据上求解给定笛卡尔末端路径对应的关节路径。优先忠实复用官方实现，不需要设计全新算法。不要改为强化学习、端到端轨迹预测、视觉、材料仿真、多机器人联合调度或其他研究方向。

执行规则：

1. 先检查当前目录、原始数据目录、已存在的项目与仿真环境；不要覆盖用户已有文件、删除原始 CAD、模型、权重或其他未提交工作。新文件放入专用项目目录，所有原始输入只读。不要将私有工业资产上传到任何外部服务或公共仓库。
2. 先维护 `AGENTS.md`、`docs/implementation_plan.md`、`docs/PROGRESS.md`、`docs/blockers.md`、`docs/parameter_provenance.csv`。记录阶段状态、实际命令、证据、代码改动、未解决问题、下一步及续跑命令；每个阶段结束后更新。优先利用已经安装的工具和环境。环境安装应局限在项目虚拟环境或合适的隔离环境；涉及管理员权限、系统级驱动修改、许可证、付费服务、不可逆修改或需要用户授权的操作，不要擅自执行。
3. 不因一个参数缺失而停止整个项目。先搜索本地同项目文件、控制器备份、官方模型和产品/维修/运动学文档，尽可能通过可信来源补齐。真正缺失的参数只阻塞依赖它的正式实验；继续完成不依赖它的数据处理、官方 benchmark、接口实现、单元测试等。可在独立 `assumption` 配置下完成代理/假设性端到端调试，但必须明确哪些参数未经确认；不得将该结果纳入已标定工业场景的正式实验统计。
4. 不编造 DH、URDF 关节轴、TCP、WObj、外轴限位、真实关节日志、仿真通过结果、训练损失或性能数字。缺失字段用 null 与状态表示；正式模式必须拒绝未满足前置条件的任务。不同状态明确区分：VERIFIED、DOCUMENTED、RECONSTRUCTED、ASSUMED、MISSING（参数来源）；NOT_RUN、RUNNING、PASSED、FAILED、BLOCKED（阶段/实验状态）。公开标称参数与现场标定参数不可混称。
5. 不要仅因 CppFlow 返回 `is_valid=True` 就认为工业场景通过验证。必须独立计算路径误差、限位、关节增量、碰撞及 Isaac Sim 一致性。保留失败样本。数值 IK/优化失败不等于严格不可达；未执行的实验不填为 0 或成功。禁止通过改目标位姿、移除碰撞对象、偷偷放宽阈值来制造成功。
6. 优先跑通最小真实案例，再扩大规模。长任务采用可恢复 checkpoint、任务级缓存、确定性种子和幂等脚本；使用可用资源运行实际实验，不盲目启动无法承担的全量训练。若当前执行环境不足，保存运行中/已完成状态及明确的本地续跑命令；不得宣称已经完成未实际运行的步骤。
7. 仅进行离线规划及仿真，绝不连接、控制或下发程序到真实工业机器人。最终目标不是现场安全认证，也不要求还原 ABB 控制器内部插补算法。

## 1. 论文、官方代码及固定研究问题

必须先阅读论文与对应源码，记录来源和精确提交哈希：

- Morgan, Millard, Sukhatme, **CppFlow: Generative Inverse Kinematics for Efficient and Robust Cartesian Path Planning**, IEEE ICRA 2024, DOI `10.1109/ICRA57147.2024.10611724`。
- 论文全文：https://arxiv.org/html/2309.09102v2 （PDF：https://arxiv.org/pdf/2309.09102）
- 项目页：https://jstmn.github.io/cppflow-website/
- CppFlow：https://github.com/jstmn/cppflow
- IKFlow：https://github.com/jstmn/ikflow （底层生成式 IK 论文：https://arxiv.org/abs/2111.08933）
- JRL：https://github.com/jstmn/Jrl
- 可选对比：STAMPEDE，ICRA 2019，https://github.com/uwgraphics/stampede；TORM，IROS 2020，https://sglab.kaist.ac.kr/TORM/。
- ABB 数据类型手册：https://library.e.abb.com/public/b227fcd260204c4dbeb8a58f8002fe64/Rapid_instructions.pdf
- ABB IRB4400 数据表：https://library.e.abb.com/public/8c04670f51354e63a58d0a08fe7becb1/IRB%204400%20datasheet_20240726.pdf
- Isaac Sim URDF 导入文档：https://docs.isaacsim.omniverse.nvidia.com/latest/importer_exporter/ext_isaacsim_asset_importer_urdf.html （运行时改为实际安装版本的文档）。

研究题目暂定：**基于生成式逆运动学的直线外轴工业机器人笛卡尔路径规划研究**（Generative Inverse Kinematics for Cartesian Path Planning of Rail-Mounted Industrial Robots）。

问题定义：输入给定的有序末端位姿路径 Y∈R^(N×7)，每行为 `[x_m,y_m,z_m,qw,qx,qy,qz]`，机器人运动学模型、关节范围、环境几何与误差阈值；输出对应的关节路径 Q∈R^(N×7)，每行为 `[external_axis_m,j1_rad,...,j6_rad]`。固定外轴时仅求六个旋转关节，但输出仍显式保存外轴。规划路径必须保持参考 TCP 位姿，满足运动学限位、相邻关节变化及碰撞约束。

CppFlow 的三个核心组成必须保留：IKFlow 条件归一化流生成候选解（同一候选路径沿全部目标位姿固定同一个潜变量）；动态规划在相邻层候选图上搜索低最大关节增量及低违规代价的初始解；LM 数值优化在位姿误差与运动/碰撞残差间交替更新，按需扩大候选集，记录首个有效解和后续改善结果。不得用普通 IK 或其他规划器冒充 CppFlow。时间参数化不属于核心 CPP 问题，Isaac Sim 用于资产、运动学回放和独立验证，而不是 RL 训练。

## 2. 输入资料与必须复核的事实

### 2.1 找到原始数据

优先在当前工作区递归寻找下列资料，支持绝对路径参数 `--data-root`、`--analysis-zip`、`--output-root`；不要硬编码本机驱动器。原始报告记录的目录是：

`E:\0-paper_projects\paper_out\2026.07.01工业机器人开发.zip\涂装工站`

这里上一级名称虽以 `.zip` 结尾，但报告说明它实际是目录。先检查文件系统，不要直接按扩展名解压。分析包名称为 `涂装工站_GPT分析资料包_2026-11-27.zip`，当前约 2 MiB，包含报告、原始小文件及 JSON，不包含大型 CAD 本体。完整原始目录清单为 21 个文件、3,817,999,862 字节。应读取 ZIP 的 `file_inventory.json`、`verification.json`、`analysis_summary.json`、`additional_diagnostics.json`、`涂装工站数据分析报告.md`、`给GPT的任务说明.txt`、`原始小文件/机器人站位数据及说明.txt` 与四份解析 JSON；ZIP 中文路径如乱码，按 ZIP flags 判断编码，必要时对非 UTF-8 文件名尝试 CP437→GBK，禁止更改源文件。

轨迹文件（注意扩展名大小写与 R21 后缀）：

- `L1_ISS_R11_Hercules.mod` / `L1_ISS_R11_Hercules_parsed.json`
- `L1_ISS_R12_Hercules.MOD` / `L1_ISS_R12_Hercules_parsed.json`
- `L1_ISS_R21_Hercules-modified.MOD` / `L1_ISS_R21_Hercules-modified_parsed.json`
- `L1_ISS_R22_Hercules.MOD` / `L1_ISS_R22_Hercules_parsed.json`

几何资产：`IRB4400_L10-253.step`；`车架数模下降70.obj`、`底盘下降70.obj`、`车门数模下降70.obj`、`Hercules PVC下降70.obj` 及同名子目录中的 USD；`点胶枪蔚来F2.obj/.stp/.mtl`；`3DXML/Hercules closure OKTM.3dxml`、`Hercules LOWER OKTM.3dxml`、`Hercules UPPER OKTM.3dxml`。对应 OBJ 与 USD 选择一份几何源，不能重复叠加。原始大文件仅有清单时必须报告缺失，不要凭清单生成假 CAD。按清单核对大小和 SHA256，保留 manifest；允许定位可信的同名不同版本资产，但标记版本差异，不可静默覆盖。

### 2.2 数据回归基准

以下数值由分析包及对四份 JSON 的独立重新统计所得。它们是数据处理验收依据，不是运动学或碰撞结果。请从源文件重算而不是硬编码为实验输出。

| 机器人 | robtarget/路径目标 | MoveJ | MoveL | DispL | ON/OFF窗口 | 常规窗口 | 常规窗口内目标点 | 5mm/2°插值后点数 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| R11 | 452 | 2 | 262 | 188 | 58 | 57 | 184 | 1954 |
| R12 | 191 | 2 | 105 | 84 | 24 | 24 | 84 | 1001 |
| R21 | 437 | 2 | 247 | 188 | 58 | 57 | 184 | 1884 |
| R22 | 192 | 2 | 107 | 83 | 24 | 24 | 83 | 957 |
| 合计 | 1272 | 8 | 721 | 543 | 164 | 162 | 535 | 5796 |

此外 R21 主程序有 2 条引用未定义 `jFixture` 的 `MoveAbsJ`，不计入上述 1272 个目标点；保留元数据，不纳入本轮 CPP 任务。162 条常规窗口目标弦长合计约 27.239 m；插值后的每条路径为 7–174 点。162 条常规窗口按工具计数：ECCO_0_50_NEW 116、ECCO_45_50_NEW 18、ECCO_75_50_NEW 28。原始 164 个窗口内第一个外轴目标值变化均不超过 0.001 mm；连续窗口同驻留值分组为 32（不是实际驻留或运动次数）。原始程序几何弦长不是执行时间或真实轨迹长度。

必须单独标记并排除两个工艺语义未确认的混合窗口：R11 W056，原始 873–881 行，Hercules4190–4270；R21 W028，原始 688–696 行，Hercules2050–2130。两者均在 DispL ON/OFF 中插入五条 MoveL。不要把这些 MoveL 改写为 DispL，也不推断其出胶状态。其他 MoveJ、MoveL、工具切换、进出场动作先只保留元数据，不把不相邻工艺窗口拼接成一条连续涂装路径。本研究做独立工艺窗口规划，不声称已规划窗口间转场或整站同步动作。

## 3. Phase 0：复现官方代码，锁定计算环境

1. 记录 OS、Python、CPU、RAM、可用磁盘、GPU、VRAM、驱动、PyTorch/CUDA 可用性、Isaac Sim 实际版本/启动方式、是否能访问 GitHub 和权重下载地址。Windows 原始数据与 Linux/WSL 规划环境可以分离；依据实际环境选择兼容方案，不默认 WSL 可运行 Isaac Sim 图形/物理功能。优先使用已可用的 Isaac Sim。
2. 将官方 CppFlow 原始版本置于独立目录，保留许可证、commit、依赖 lock。官方 README 提供 `uv sync`、`uv pip install -e .` 及 `uv run python scripts/evaluate.py --planner CppFlow --problem=fetch__hello --visualize` 示例。无显示时去掉 `--visualize`（核对实际 CLI）。运行 `panda__1cube` 和 `fetch__hello` 或等价的确切官方案例，另跑 `fetch_arm__circle`。同时验证有障碍、平移轴、纯旋转轴三种能力。
3. 作者 README 给出的论文结果版本为 `2b6ad3097ad06af17e8d7eacdff78bbc98a1c3be`，命令 `uv run python scripts/benchmark.py --planner_name=CppFlowPlanner`。使用独立 worktree/checkout 核对该版本实际文件与依赖，不要将新版命令盲目用于旧版本。当前公开主分支 pyproject 的 Python 约束为 >=3.10,<3.12，JRL 依赖 commit `ef4c2f6eb1ba84395ff0bb01d5b7713854df6908`，IKFlow 依赖 commit `19634d436eb805f22578b4c5b6526f96d91d0323`；这些是查阅时主分支信息，最终以本地固定版本为准。优先锁定整套兼容依赖而不是追逐各库最新 HEAD。
4. 运行 upstream tests，下载匹配权重并检查可加载性。仅对兼容性问题实施最小修复，并在补丁、日志和 `docs/upstream_reproduction.md` 中记录。原始 benchmark 与 ABB 适配版本的结果不能混合。资源允许时跑全 13 个原论文案例；最低验收为上述三个代表任务得到可独立复核的有效解，并记录本机耗时，不要求与 RTX4090 原论文数值一致。若不可运行，记录真实错误并继续独立阶段，不用假结果填补。
5. Isaac Sim 环境与 planning 环境隔离，用文件交换而非强行混装。先运行官方最小 headless/GUI 资产加载示例，记录本地支持的 API 和实际退出状态。若本机没有可运行环境，编写可执行的启动脚本和测试，标记仿真阶段 BLOCKED，不能宣称运行过。

## 4. Phase 1：数据处理与标准实验任务

优先复用 JSON 与包中的 `analyze_station.py`、`verify_and_package.py` 的解析思路。不要以目标名称排序代替程序执行顺序。实际 JSON `targets` 是列表（含 `name,line,xyz,quaternion_wxyz,confdata,extax`），`path` 是运动记录列表（含 `line,proc,cmd,switch,target,speed,bead,zone,tool,wobj,raw`），`on_off_windows` 含 `index,start_line,end_line,start_target,end_target,non_displ,tools` 等。以 `(robot_id,target_name)` 为键连接，按指令次序与窗口行号提取。原始四元数顺序 wxyz；RAPID `extax[0]` 为观测有效线性外轴值（按毫米解释），其他五项 `9E+09` 为未定义标记，不得作为真实关节位置。`confdata` 不是关节角，保留以供构型规则核对。

任务 ID `R12_W009` 等使用原始窗口编号，不要排除混合窗口后重新编号。保存 tool、wobj、原始外轴、指令、速度、bead、zone、源行号、原始目标及采样映射。三个 ECCO 工具名必须完整保留；R21 使用 `isvwobj_Hercules`，其他三台使用 `isvwobj_pegsus`；R21 主程序另有 `tToolZero`，不纳入工艺窗口求解。保留 R12/R22 各一条 `bead1+z10` 的关胶例外。所有 DispL 原始速度名 v600 不能直接视为逐帧真实速度。

路径离散化：相邻目标位置线性插值、单位四元数 SLERP（点积为负时翻转等价符号，角距离为 `2*acos(clamp(abs(dot(q1,q2)),0,1))`）。位置间隔上限 5 mm，姿态间隔上限 2°，每区间段数 `max(1,ceil(dp_mm/5),ceil(dr_deg/2))`。共享端点仅添加一次，保留每个原始目标及其索引；针对重复位姿、零长度位置但姿态变化、四元数符号和浮点边界做测试。单位转换仅做一次；在原始 TCP 坐标系插值，再做坐标变换，不能先把各端点变为法兰后直接线性插值来代替 TCP 曲线（长工具与旋转会产生差异）。采样规则是实验配置，不是 ABB 控制器真实插补；`zone` 保留但不自行重建 blend，名称统一为 `nominal_cartesian_path`。

按第 2.2 节检查所有计数、姿态范数、每条路径的端点、同工具与 WObj、外轴驻留、插值步长、数据有限性。输出 `data/processed/manifest.json`、每窗口原始及插值 pose CSV/NPZ、排除原因、统计报告和测试；如发现统计差异，解释并修复源数据处理，不能硬填预期数字。正式导出的世界/基座路径要等 Phase 2 坐标定义就绪；原始 WObj 下的任务数据无需等待。

## 5. Phase 2：ABB 机器人、外轴、工具与坐标系建模

机器人是 ABB IRB4400/L10-253，六旋转轴加沿车身 X 的平移外轴。报告中的 STEP 组件前缀 `IRB4400_L10-253_IRC5_rev03`，BASE_CAD、LINK01–06_CAD、BAL-A/B、LINKARM、LINKROD 和 LOGO 等。STEP 是装配几何不是可用 URDF。优先获取确切机械型号、机械版本的可靠运动学和限位定义；不得直接使用 IRB4400/60 或其他型号的参数。若只能重建，按 STEP 组件提取轴承/旋转轴线、刚体局部坐标、零位与运动方向，参考官方机械资料、尺寸图和可核验姿态进行验证；标注重建精度、来源及未解决耦合。平衡/连杆机构依据真实机构关系或明确采用只覆盖主串联链的近似，不能把每个装配件当成独立驱动轴。

建立唯一运动学源 URDF 及配置：`rail_base -- prismatic external_axis --> robot_base -- J1...J6 --> flange`，定义真实关节名、轴、原点、零位、关节限位、合法圈数、工具安装框架、连杆视觉与碰撞几何。导出网格时保留组件 placement 并转换到正确 link 局部框架，避免双重变换；可用本地 FreeCAD/OpenCASCADE 等现有工具，记录转化命令及源 hash。独立处理视觉、碰撞与物理参数；几何回放不需要虚构真实质量和惯量。JRL 与 Isaac Sim 必须共享这套定义；IKFlow 训练也使用相同 FK。明确实际使用的运动学基座、法兰定义和坐标约定。

### 5.1 坐标与外轴

用 T_A_B 表示将 B 坐标变换到 A 坐标。C=车系，B0=理论轨道零位，F=机器人法兰，O=RAPID WObj，TCP_k=当前工具。统一长度米、关节角弧度、Z-up、四元数 wxyz；在具体库接口边界显式转换。站位文件给出的理论零位为：

- R11/R12：p_C_B0=(2.311950,-1.672410,0.647037) m；R21/R22：p_C_B0=(2.317300,1.638960,0.648037) m；两组方向均 Rz(pi)=diag(-1,-1,1)。左右不能直接镜像。
- `base_x = x0 + sigma*d`，sigma∈{-1,+1}；原包诊断倾向 sigma=-1，但并未标定，零偏和逻辑外轴 a 到物理轨道的映射亦待确认。优先核实原始控制器机械单元配置/已知位置。仅按几何看起来合理不足以验证。不要在 URDF 与外部矩阵重复应用旋转、外轴平移或零偏。
- 程序观测外轴范围（精确值从 JSON 重算）：R11/R21 约 [-2.728750,0.300000] m；R12/R22 约 [1.000000,3.501741] m。这是观测搜索域，不是物理限位。未取得物理配置时只能作为明确标注的仿真实验范围；同一机器人不允许无依据跨入另一组的范围。训练可使用共享大范围（约 [-2.729,3.502] m），前提是运动链完全一致且这一训练域有清晰记录；所有生成、搜索、优化与最终判定均须使用对应任务搜索域。若共享模型泛化不佳，可按外轴区域训练两套权重。不要默默裁剪或替换外轴后保留旧的 FK 结果。

### 5.2 TCP 与 WObj

目标约束为 `T_C_B0 @ T_B0_F(q) @ T_F_TCP(k) = T_C_O @ T_O_TCP_ref`。查询原始控制器 `tooldata`（三个 ECCO 定义）、`wobjdata`（两个 WObj 的 user/object frame、机械单元关联）及工具物理安装变换。若 WObj 非静态，则使用正确的机械单元关系，不能简单常量化。站位文件称车模与轨迹同原点，可作为假设依据，但不足以证明两个不同 WObj 控制器定义均为单位变换。不能凭 `ECCO_45_50_NEW` 名称推定角度或 50mm 偏置，枪体最远顶点也不等于 TCP。

建议 IKFlow 统一学习法兰位姿（便于三工具及四机器人共用），输入为 `T_B0_F_ref = inv(T_C_B0) @ T_C_O @ T_O_TCP_ref @ inv(T_F_TCP(k))`。如果原版优化器只能处理法兰，可先运行原框架，但正式有效性必须以实际 TCP 的位置与 SO(3) 姿态误差判定；必要时加入 TCP FK 与 Jacobian（工具偏置及方向变换），不是把法兰误差冒充 TCP 误差。工具可能是同一物理枪的多个 TCP，也可能是不同实体，必须区分 `tool_geometry` 与 `TCP_frame`，各自记录安装变换。真实枪体碰撞模型必须纳入正式工业场景。

### 5.3 模型核验与验收

参数来源表至少包括参数名、值/单位、源路径/URL 与版本、来源状态、验证方法、适用机器人、未知项。建立 `verified/` 与 `assumption/` 独立配置；未核实的 T_C_O、T_F_TCP、轴线、外轴正方向、零偏等保持 missing，或者在独立代理配置中明确数值与假设理由。必要时按 CAD 约束建立候选标定并比较，但不能因为能求出 IK 就宣称标定正确。

测试：关节正向小增量、外轴正负移动、零位、多个已知构型、FK/IK 往返、有限差分 Jacobian（含平移轴及工具偏置）、刚体矩阵正交与 det=1、米/毫米与四元数顺序、各关节实际圈数/限位。对至少 100 组可行采样配置比较 JRL/独立运动学与 Isaac Sim 世界法兰/TCP；建议内部实现一致性阈值为 0.05mm/0.05°（先核对仿真精度，所有变更记录）。同时尽可能用官方参考尺寸/参考构型或控制器数据独立验证实际几何，不能以两软件共享同一 URDF 的一致性代替机器人实物标定。正式实验所需参数未就绪时，按第 0 节处理。

## 6. Phase 3：固定外轴基准与首批真实路径

定义两个实验模式，并且在所有数据与图表中明确标签：

- `fixed_original_axis`：每窗口外轴为原始驻留值，仅求 J1–J6，使用传统连续数值 IK（可多初值）验证原始名义任务的基本运动学可行性。已掌握 ABB confdata 规则时，可作为构型选择辅助；不将其解释为真实关节日志。此模式不是原版七自由度 CppFlow。
- `free_axis_cppflow`：完整七轴 CppFlow，保持 TCP 参考路径不变，允许外轴在对应机器人规定的实验搜索域内连续变化。是算法适配主实验，且施胶过程中允许外轴移动属于仿真假设，不宣称现场工艺许可；输出按独立窗口处理。若以后明确外轴必须固定，可采用固定外轴六轴生成模型或驻留候选枚举的后续实验，不要现在强行改造为复杂的跨窗口联合优化。不能先自由求解再把外轴改回原值。

主要顺序：R12_W009（Hercules710–750，ECCO_0_50_NEW，原外轴 1.0m，5 个原始点→29 点，弦长约134.719mm），R12_W014（50点，有显著姿态变化）、R12_W016（108点，弦长约519.614mm），接着 R12 同工具的 15 条窗口，再扩展所有工具及机器人。R12_W005（174点，ECCO_75_50_NEW）用于最长窗口压力测试。

首先单机器人、不含车身环境（明确命名 `self_only`），做固定轴数值 IK，检查 FK/TCP、限位、相邻构型、已有自碰撞模型；不可把环境未建模标为无环境碰撞。逐点数值 IK以上一点为初值、支持多初值回退，记录失败点；设定初始关节状态是否受约束（本轮路径入口自由选取，与 CppFlow 一致，除非有明确数据）。不允许窗口之间直接跳接并假装连续。若该固定轴基准无法求解，检查源坐标、TCP、关节和采样，记录诊断后再进入依赖此模型的训练。验收：真实路径在可靠模型上得到可独立校验的完整解并回放，或明确说明代理假设下的结果及阻塞，不能硬标 PASSED。

## 7. Phase 4：JRL/IKFlow 适配与训练

在固定的 JRL 版本注册 ABB 七轴模型，验证实际 API 的 FK、batch FK、Jacobian、关节采样/限位、revolute/prismatic 索引、连杆胶囊体、自碰撞对、环境距离及梯度。检查原版 CppFlow 的 robot-name→IKFlow 模型权重映射，在适配层注册 ABB 与新权重。不能只改 robot name；官方预训练权重不能用于不同运动学的 ABB。

训练数据完全来自本项目机器人模型：采样符合训练域的真实广义关节变量，计算 FK 得到法兰位姿，按原论文设置过滤自碰撞样本，保存 q/y、随机种子、模型与配置 hash、采样范围、实际接受率/碰撞过滤率。保存训练/验证/独立测试分割，工业 RAPID 路径只用于规划评估，不作为拟合轨迹的训练标签。若碰撞模型尚未建立，只可进行明确标记的 debug 训练，不当作正式非自碰撞训练集。模型变化时使缓存与权重失效。

复用官方 IKFlow 训练脚本及条件 normalizing flow、SoftFlow 等网络配置（以固定版本为准，潜变量/填充维度由实现决定而非强行等于7），不开发 RL 或其他神经网络。逐级进行 1e4（debug）、1e5（small）、1e6（初始正式候选）样本训练，根据验证与显存/时间决定扩大样本和训练步数；不是硬性假设一百万或两千五百万足够。实际训练并保存 loss、优化器、checkpoint、best checkpoint、随机种子、训练时间与硬件。通过小规模训练可证明工程流程，不能冒充收敛模型。优先利用 GPU、分块生成数据、避免所有样本一次装入显存；支持续训及复用相同模型。

模型评价：独立 FK 可达位姿集（训练分割外），报告单解/Best-of-K（如 K=1/10/175）位置姿态误差、不同构型覆盖及多样性、限位违反率、自碰撞率、GPU 批量推理耗时、传统数值修正后成功率。对同一测试集比较数值 IK / 多初值 IK / IKFlow；统一候选数量和误差阈值，记录热启动和设备差异。真实训练结束后才进入完整 ABB CppFlow 模式，不能用随机未训练网络输出作为有效复现。

## 8. Phase 5：实现并运行完整 ABB CppFlow

以 `cppflow/planners.py`、`search.py`、`optimization.py`、`optimization_utils.py`、`collision_detection.py`、`data_types.py`、`data_type_utils.py`、`evaluation_utils.py` 和 `scripts/evaluate.py` 为查阅入口（先验证固定版本文件名），尽可能复用原模块。分离上游原版与工业 adapter/补丁，记录 diff 和复现配置。保留原算法重试、候选增广、碰撞与限位代价、LM 交替优化；搜索失败可继续添加候选，直至预算耗尽。

A. 候选生成：首轮 K=175，按原版潜变量采样策略，每条路径使用同一 z 对 N 个 pose 条件批量推理，输出 `[K,N,7]`（逻辑关节次序需显式映射）。记录候选数量、推理时间、各候选位姿误差及违规率。显存不足按候选分块，但保持图候选集合与逻辑一致，不能无说明改变搜索规模。

B. DP 搜索：沿 N 层节点建立相邻 K×K 边，减少最大相邻关节变化，并加入限位/碰撞惩罚。从原算法代码核对惩罚权重与增广阈值；保留原版复现实验配置（论文与新版实现的惩罚数值可能不同）。工业适配重点检查单位及周期处理：平移轴 `abs(d_next-d_prev)` 无周期；ABB 限定多圈关节使用物理展开后的实际角度差，禁止对所有关节直接模 2π。若采用新的无量纲代价 `max(abs(Δd)/0.02, max(abs(Δtheta))/radians(7))`，在工业适配中单独命名、记录与原版差异，并让各基准采用同一指标。检查候选路径可行性，保留回溯和 seed，不能把搜索得到的近似解当作最终有效解。单元测试包含米级平移、正负跨零、平移绝不角度折返、关节多圈、极限附近以及有意碰撞/断裂的路径。小候选图用穷举交叉验证 DP 实现。

C. LM：复用原始位姿误差与关节差分/自碰撞/环境碰撞的交替 LM，接入平移轴和 TCP Jacobian。修正单位缩放与旋转误差分量约定；数值梯度与有限差分对比。保持关节/外轴限制，记录残差、阻尼、迭代、最佳有效解、失败原因、耗时；注意最后一个迭代解可能不是最佳有效解。无碰撞布尔查询不足以替代优化所需的距离与梯度。碰撞被禁止的模式不许偷偷跳过。优化在法兰精度达标后若 TCP 不达标，应进一步修正 TCP 而非降低标准。

D. 独立验证：对 Q 重新计算所有 TCP、关节限位、有限值、相邻关节增量及碰撞；验证器不能依赖优化器的 success flag。保存每个采样点误差以及首个/最佳有效解时间；未找到则保存失败路径/日志，但不能作为有效解。分别保存位置误差 0.1 mm（主标准）及 1 mm（额外报告）下的判定，不在求解失败后动态放宽。初始解时间允许无效解；首次有效时间只统计满足同一预设阈值的解。

## 9. Phase 6：复杂车身碰撞与 Isaac Sim

### 9.1 几何转换与碰撞建模

原报告的四个 USD 声明 `metersPerUnit=0.01, upAxis=Y`，但数值坐标与毫米量级 OBJ 一致，底盘 X 跨度约 4929.990 个几何单位（按毫米约4.930m，按声明厘米约49.300m）。检查实际 CAD/OBJ/USD bounds、已知物理尺寸和定位基准；统一世界 m/Z-up，不因为 USD 声明直接再旋转/缩放或因“下降70”文件名再减 Z 70。核对前后版本与路径是否同步偏移；无法核实则保留原坐标并标注假设。写转换 manifest（源/目标单位、轴向、4×4 变换、源 hash、包围盒）。禁止把 OBJ 和 USD 重复叠加。原几何约2391万三角面：车架7759047、底盘11082983、车门4307997、PVC658788、枪104377。不要一开始全分辨率加入物理碰撞；先按组件/空间区域处理，采用流式或分块转换、独立视觉与碰撞几何、缓存和可审计简化。

机器人自碰撞代理按原论文使用胶囊体，针对准确 link-local 网格拟合/构建，包含工具、移动基座等有依据的几何；建立合理的碰撞对矩阵，排除关节相邻正常重叠需记录理由，不能将全部自碰撞对禁用。工艺末端与车身允许接触的情况未确认，默认按非接触约束；若确认某接触对允许，单独记录白名单。PVC 模型可能是施加目标/结果，未经验证不可直接视为实体障碍物。枪体尺寸按毫米量级约123×213×590，不推导 TCP。工具安装姿态未知时禁止正式枪体碰撞验证。

两层环境：1) CppFlow 的规划代理（按部件/局部拟合多个 oriented cuboids，使用 JRL 可微距离与梯度，避免整个车身用一个大包围盒封死开口）；2) Isaac Sim 独立验证的详细碰撞模型（按所用版本选择可用的静态网格/合理凸分解、机器人碰撞体等）。不能仅因 visual mesh 存在就认为 collider 正确。检查碰撞近似误判/漏判、车门开口/薄板/枪头接近区；使用代表性姿态及已知碰撞/无碰撞样例做回归。若包围盒不可用，先改进局部代理，再有条件地增加距离场等适配，不擅自改成完全不同的主算法；对新增可微模型必须测试距离与梯度。正式结果分 `self_only` 与 `vehicle_env`；环境代理缺失的实验不能报工业环境无碰撞。

### 9.2 Isaac Sim 回放与独立验证

创建可复用 USD 工站资产、七轴 articulation（固定轨道根而非锁死外轴）、各机器人站位、正确工具固定链接与 TCP frame、车身几何、参考路径与实际 TCP 轨迹。按实际版本的官方 API 导入 URDF、读 articulation 的 DOF 名称与顺序，不能靠固定数字索引猜测。若资产显示需要材质则修复相对引用；丢失视觉纹理不等于几何失效。先单机器人逐窗验证，再可将四台模型布置在工站以展示，其他机器人不能未经验证成为动态障碍；不要求同时执行四台或猜测共轨关系。

首先以确定性运动学回放设置关节状态并更新场景/物理查询，读实际 flange/TCP world pose，检查每个状态的限位与自/环境碰撞；不能仅渲染或用规划器计算的 TCP 作为仿真测量。必须确认碰撞形状实际生成、碰撞查询刷新、过滤规则正确，利用故意碰撞的测试姿态验证接口，明确 query 能力（物理接触不等于可靠最小间隙；距离无法获得时记录 unavailable）。场景尺度、各资产的位置和姿态需要人工可查看的 screenshot/日志佐证。比较同一关节配置下 planning FK 与 Isaac Sim 的 TCP（同坐标系、同单位、同工具）。

加密相邻关节配置验证，建议以 Δd≤2mm、任一旋转关节 Δθ≤0.5° 细分并根据实际间隙/网格细化；在相同子参数下比较参考 TCP 插值及 FK，记录最严重路径偏离和碰撞。细分规则是建议实验参数，稀疏采样的有效解不必然代表段内有效；密集采样也不是数学意义上的连续碰撞安全证明。必要时反馈规划阶段重新优化，但保持原始参考 TCP 路径、记录原/新采样与结果，不混合不同密度的指标比较。独立验证时记录哪些区段失败，不能抹除。可进一步做驱动回放/时间参数化，但不要求模拟现场控制器；未知动力学与速度限制下仅提供标注的演示时间轴，不得计算或声称真实生产节拍。

输出：保存场景 USD、构建/回放脚本、参考路径与实际 TCP CSV、关节路径、碰撞日志、截图/视频（环境支持时真实生成，禁止伪造），以及 `validation.json`。正式场景通过条件是任务规划有效 + 对应 Isaac Sim 运动学一致性 + 已定义的独立碰撞/密集验证全部通过。

## 10. Phase 7：正式实验、评价、消融与论文输出

### 10.1 实验设计

按以下顺序实施，不必扩展研究问题：

- E0：原论文官方案例复现。官方 13 案例按资源完成，至少三个代表任务跑通；结果独立于工业实验。
- E1：IKFlow 独立生成式 IK 验证（第7节），比较速度、精度、候选多样性。
- E2：工业路径级规划对比。基础方法 B1=连续数值 IK（previous solution seed + 固定重启策略），B2=多候选数值 IK + DP（同样的关节增量/碰撞标准，可再加 B3=数值候选+DP+与 CppFlow 同一个 LM，以隔离生成模型贡献），主方法=完整 CppFlow。所有算法必须使用相同七轴自由外轴搜索域、初始状态约束、路径、工具、环境、采样、阈值及预算。原始固定外轴 B0 独立报告，不当成同约束算法胜负证据。若可行，额外运行 STAMPEDE 或 TORM 至少一个公开基准；原论文 STAMPEDE 不处理环境障碍、Fetch.Full 兼容有问题，不能静默忽略后拿来与带环境 CppFlow 比较。若适配失败，明确说明未复现，不能用自建 DP 称作原作者 STAMPEDE。
- E3：模块消融 A=IKFlow 直接候选，B=IKFlow+DP，C=IKFlow+LM，D=完整 IKFlow+DP+LM。无 DP 的版本从完整候选路径中以预先固定的规则选 seed（例如相同碰撞/增量惩罚与误差的确定性排序），记录规则；使用相同 seed、候选预算和独立验证。不要为不同组手挑最优路径。
- E4：固定原轴与七轴自由模式的可行性、运动质量和外轴变化能力分析；可行空间不同，不将全部差异归因于算法。未确认现场许可时自由模式仅为仿真实验。
- E5：规划代理与 Isaac Sim 独立验证的一致性。对有效规划全部验证，报告代理通过但详细模型不通过的比例、密集跟踪误差和最小间隙（仅能可靠获得时）。

优先 pilot 三条 → R12 同工具15条 → R12全24条 → 162条常规任务。混合窗口两条固定排除并说明。每个算法至少进行预先固定的10个随机种子（确定性算法可记录一次或重复测量耗时，说明统计口径）；统一 2.5s、50s 成功率检查点，建议60s外层最大运行预算（原论文 CppFlow/TORM 为60s，2.5s/50s报告）。使用 anytime 记录首次有效和截至各检查点最佳有效路径，不能用50s之后得到的解计入50s成功率。短时、长时不得使用不同硬件/候选规则造成不公平比较。若资源限制，先 pilot 3 seeds，之后尽可能全量；保留所有预定任务与未运行项，报告实际覆盖率。

### 10.2 统一指标

原论文正文及当前 `scripts/evaluate.py` 的默认判定为 position 0.1mm、orientation 0.1°、相邻旋转关节最大变化7°、相邻平移关节最大变化20mm；初始 K=175。Table I 表注将位置误差写为1mm，与正文/代码不一致。工业主实验用前者，另报告1mm敏感性（同一结果重新判定；若专门以1mm优化，作为独立配置）。均是算法实验容限，不宣称真实涂胶工艺允差。统一参考5mm/2°采样用于正式对比。

独立评价模块必须有人工可算单元测试：

- `pos_err_mm = 1000*norm(p_ref-p_actual)`，姿态使用 SO(3) 测地角（或四元数 abs dot）；报告均值、最大值、必要时分位数。规划器与仿真各自计算。
- 旋转 MJAC_deg = 所有相邻状态、实际各旋转关节角度差绝对值的最大值（转换为度，关节圈数需正确）；外轴 MJAC_mm = max(abs(diff(d)))*1000。不能取外轴绝对位置最大值，也不能用角度周期处理平移轴。审计上游 `evaluation_utils.py` 辅助函数与真正入口；当前公开实现存在需重点核查的平移增量计算差异。旋转累计运动量 rad 与外轴累计行程 m 分别报告（若采用总和，写明按关节/时间的求和方式，和原版 trajectory length 口径分别记录）。
- 关节限位违规、碰撞采样数（按状态或碰撞对需定义）、最小间隙、密集段内误差、数据有限性。正式 success 需所有启用的约束通过；self_only 成功不等于 vehicle_env 成功。规划器有效与仿真有效分开。
- 初始候选/初始解耗时、首次有效解耗时、IKFlow/IK/DP/LM/碰撞/最终验证耗时、总时间、CPU/GPU/显存/内存。GPU 计时正确同步，区分冷启动/模型加载与已加载后的规划，另报告训练成本；预算计时包含所有规划重试及有效解判定，仿真验证另计。不同方法采用一致口径。失败或超时的首次有效时间为未取得/∞（JSON 用 null 与状态，汇总明确定义 censoring），不要只对成功案例汇总后宣称全样本速度。
- 成功率分母包括所有实际运行的同约束任务与失败，另报告预定任务数、实际运行数、blocked/not_run 数及覆盖率；不得通过剔除困难轨迹提高成功率。分别按机器人、工具、路径点数、场景和总体汇总，说明四台同型号且同工站内轨迹相似，不能视作完全独立场景。没有真实时间参数化时不报告关节速度、加速度、jerk、能耗或生产节拍为实测值。

### 10.3 结果格式与可复现性

每次运行独立目录：`results/<experiment>/<scene>/<mode>/<task_id>/<method>/<seed>/`，保存 config、源数据/URDF/权重/代码 hash、`target_path.csv`、`joint_path.csv`、`planned_tcp_path.csv`、`simulated_tcp_path.csv`（实际运行才有）、`metrics.json`、`timing.json`、`collision_report.json`、`run.log`，必要时 optimizer trace/checkpoint。CSV 用明确 sample_id 和具名关节列（external_axis_m,joint_1_rad...），time_s 仅在实际定义时间参数化后添加。保存完整失败日志与失败原因分类：invalid_input/calibration_missing/ik_failure/limit_failure/collision_failure/continuity_failure/optimization_timeout/simulation_validation_failure/dependency_or_resource_blocked。严禁覆盖同一运行历史，采用 run ID/hash 或明确 resume。

生成 `results/aggregate/runs.csv`、`summary_by_robot.csv`、`summary_by_method.csv`、`ablation.csv`、`validation.csv`、`coverage.csv`，以及根据实际数值生成的论文图：末端目标/规划/仿真轨迹、关节曲线与外轴曲线、成功率对比、首次有效解时间、误差分布、运动量、消融结果、任务规模与规划耗时、Isaac Sim 截图。图表仅使用真实实验结果，未执行不画虚构柱子；支持 PDF/PNG 论文输出（视本地工具情况）。论文总结写清数据事实/假设、模型来源、算法改动、实验条件、失败和限制；不宣称新算法、真实生产效率或工艺质量改善已经证明。

## 11. 项目结构、CLI、交付与总验收

遵循当前已有项目组织，不强制重写。若为空，新建类似结构：

```text
industrial_cppflow/
  AGENTS.md
  README.md
  docs/                  # 文献、实施计划、进度、参数来源、阻塞与报告
  external/              # 固定 commit 的上游 CppFlow、IKFlow、JRL
  configs/               # robot/station/tools/wobj/training/planning/evaluation
                         # verified 与 assumption 配置独立
  assets/                # URDF、link-local mesh、碰撞模型、USD、转换 manifest
  data/                  # raw 引用（只读）/ processed / training / manifest
  src/                   # preprocessing、robot、learning、planning、simulation、evaluation
  scripts/               # 各阶段可执行命令及运行入口
  tests/                 # 单元与集成测试
  checkpoints/          # 模型训练恢复点
  results/               # 运行级记录、汇总、图片、报告
```

至少实现以下可独立运行及串联的 CLI 能力（可根据项目技术栈调整名称，但 README 必须提供真实可执行命令、环境及参数示例）：`inspect_data`、`prepare_paths`、`upstream_benchmark`、`build_robot`、`validate_kinematics`、`run_fixed_ik`、`generate_ikflow_dataset`、`train_ikflow`、`evaluate_ikflow`、`plan_cppflow`、`build_isaac_scene`、`replay_and_validate`、`benchmark`、`aggregate_results`。提供一个 `run_pipeline` 或等价 orchestrator，支持 `--stage/--from-stage`、`--resume`、`--profile smoke|pilot|full`、配置路径、数据路径、机器人/窗口筛选、模式、场景、seed、预算、GPU/device；根据阶段依赖判断 blocked，继续可执行的其他分支。实际运行测试与 CLI help，避免只写不能执行的命令文档。

最终交付必须包含：

1. 环境锁定/复现说明、官方代码 commit 和补丁；官方 benchmark 真正运行的结果与错误日志。
2. 从用户数据自动生成的162条候选工艺窗口及可核查的统计清单，缺失/排除项可追溯。
3. 机器人/工具/车身模型、坐标变换、参数来源表、URDF与Isaac Sim资产；缺失参数列出精确获取途径。区分可靠重建/标定与假设资产。
4. IKFlow 训练脚本、实际训练日志、权重与验证结果（若被阻塞，明确状态与续跑命令）。
5. 完整 CppFlow 工业适配、固定轴与七轴规划、基准/消融实现，真实路径与完整结果。
6. Isaac Sim 的实际回放验证、独立碰撞报告、场景与截图/视频（能够运行时），未运行的部分明确 BLOCKED/NOT_RUN。
7. 真实实验数据 CSV/JSON、论文图表、`docs/experiment_report.md` 与 `docs/limitations.md`；说明可支持和不可支持的结论。
8. 测试结果、最终 `docs/PROGRESS.md` 与 `docs/blockers.md`，列出每阶段 PASSED/FAILED/BLOCKED/NOT_RUN、成功案例及失败案例、实际运行规模和精确下一步命令。若不能完全完成，不要用“全部完成”结束。

总体完成定义：在可靠模型与已确认的参数基础上，实际使用 ABB 专用 IKFlow 和 CppFlow 三模块完成现有工业参考路径规划，在 Isaac Sim 中回放并独立验证，再完成同约束算法对比与消融，并保留可复现实验成果；所有162条任务均已被尝试或有明确阻塞/排除状态。允许真实求解失败，不要求人为达到100%成功率。没有原始大 CAD、TCP/WObj、可信关节/外轴定义或可运行 GPU/Isaac Sim 时，不宣称满足上述完成定义。

现在直接开始：检查当前工作区和数据，创建或更新任务跟踪，先并行逻辑上推进 Phase 0 官方代码验证与 Phase 1 数据处理，再按依赖推进 Phase 2–7。不要只返回上述任务的复述，不要只给用户一段 shell 指令让用户手动执行；在你当前可访问的环境中实际执行每个可完成的步骤，并用日志和文件证明结果。真正需要用户提供的数据、授权或资源集中列出，同时继续其他可执行工作。最终给出简洁的交付报告和文件路径。
