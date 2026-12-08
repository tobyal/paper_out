"""Build the V5 report from finalized, saved scalar evidence."""
import csv
from collections import Counter
from v5_common import *
P=ROOT/'results/aggregate/v5'
def rows(name):
    with (P/(name+'.csv')).open() as f:return list(csv.DictReader(f))
def mdtable(data,columns):
    header='| '+' | '.join(title for key,title in columns)+' |\n| '+' | '.join('---' for _ in columns)+' |\n'
    return header+'\n'.join('| '+' | '.join(str(row[key]) for key,title in columns)+' |' for row in data)
s=read(P/'summary.json');assert s['status']=='COMPLETED_WITH_MODEL_SCOPE_LIMITS'
precision=read(OUT/'supplements/command_precision_a/validation/R21_W002/dense/dense_validation.json')
tasks=rows('task_results');attempts=rows('all_attempts');diagnostics=rows('attempt_diagnostics');timings=rows('planning_timing')
failed=[r for r in tasks if r['final_status']!='PASSED'];flags=Counter()
for task in failed:
    for row in diagnostics:
        if row['task']==task['task']:flags.update(set(filter(None,row['failure_flags'].split(';'))))
failed_table=[dict(task=r['task'],flags='; '.join(sorted({flag for d in diagnostics if d['task']==r['task'] for flag in d['failure_flags'].split(';') if flag}))) for r in failed]
versions=[]
for version in sorted({r['version'] for r in attempts}):
    rr=[r for r in attempts if r['version']==version]
    versions.append(dict(version=version,attempts=len(rr),reused_initial=sum(r['initial_historical_reuse']=='True' for r in rr),geometry=sum(r['independent_geometry_passed']=='True' for r in rr),
        simulated=sum(r['simulated']=='True' for r in rr),isaac_pass=sum(r['simulation_passed']=='True' for r in rr),final=s['final_version_counts'].get(version,0)))
report=f'''# V5 全量工业涂胶路径规划与仿真验证

日期：2026-12-09。范围：Industrial Nominal Simulation，单机器人、独立工艺窗口。基于 `5e5215e` 及 V4.2，历史图表、权重和实验结果保持不变。

## 1. 真实结果与接受口径

全部 **162 条**原始 RAPID 窗口均进入实验；核验复用 33 条，新增 129 条，没有按原运动学成功记录筛选。主配置初始离散 mesh-on 成功 **{s['initial_success']}/162**。经 20 mm 候选重选、补充求解、独立几何核验及实际 Isaac 回放，最终 **{s['final_simulation_passed']}/162（{s['final_simulation_passed']/162:.2%}）**通过，**{s['final_failures']} 条**未通过。最终路径共 **{s['final_command_states']:,} 个加密命令状态**。

按最终候选来源分开统计：Flow 路径 **{s['final_candidate_source_counts'].get('flow',0)} 条**，数值救援路径 **{s['final_candidate_source_counts'].get('numeric',0)} 条**。总通过数是完整求解/救援流程的结果，不等同于单一 CppFlow 方法的成功数；后续加密目标细化继承并保留候选来源标签。

最终最大实测 TCP 位置误差 **{s['final_position_max_mm']:.9f} mm**、姿态误差 **{s['final_rotation_max_deg']:.9f}°**。均以原工艺 TCP 的插值目标为参考，独立 FK 预检和 Isaac 测量均须通过 0.1 mm / 0.1°；不以拟合后的实际 FK 轨迹作为目标。失败及修正前测量保留，重复尝试不增加独立任务分母。

最终加密路径的源表面采样最小距离为 **{s['dense_source_sampled_min_mm']:.6f} mm**，保守区间下界最低为 **{s['dense_source_interval_lower_mm']:.6f} mm**；显示 LOD 对应为 **{s['dense_lod_sampled_min_mm']:.6f} / {s['dense_lod_interval_lower_mm']:.6f} mm**。指定自碰撞对的采样最小距离/区间下界为 **{s['dense_self_sampled_min_mm']:.6f} / {s['dense_self_interval_lower_mm']:.6f} mm**。

{mdtable(s['per_robot'],[('robot','机器人'),('population','全部窗口'),('initial_success','初始离散成功'),('primary_geometry_passed','主配置几何通过'),('final_simulation_passed','最终通过'),('final_flow_passed','Flow'),('final_numeric_rescue_passed','数值救援'),('final_command_states','最终命令状态')])}

## 2. 配置、模型与计时

复用 V2 IKFlow 权重、官方 CppFlow 的生成候选/DP/LM、JRL、1P+6R 名义模型、590 mm TCP 变换及原工业 CAD。主配置 K64、TCP 细化 40 次、seed 1、初始接受预算 50 s。初始失败或 20 mm 不满足的路径使用原候选池，另给 50 s 筛选/DP/必要 TCP 优化预算。初始、缓存重选、补充生成与加密目标修正分别计时。

50 s 是接受截止；原实现的不可中断候选生成或一次查询可能造成实际耗时超过截止，超时结果不作为预算内成功。几何加载、离线审计、包含诊断、渲染和仿真不混入在线求解耗时；包含初始化与 IO 的实际阶段墙钟时间另见 [stage_runtime.csv](../results/aggregate/v5/stage_runtime.csv)，并行阶段不可直接相加当作总历时。共享服务器上运行，耗时是该运行环境的观测值，不代表专用硬件性能。旧 33 条初始及旧四条重选耗时是历史测量，未伪装为本轮新计时。

困难任务按单列配置 K175/80、seed 1、初始/缓存各 50 s 运行；仍未通过时才采用已有数值候选网格规划救援。数值救援属于失败子集，不能据此宣称全量数值方法的公平优劣。无新网络训练、无新随机种子搜索、无改动工艺目标或放宽阈值。

{mdtable(versions,[('version','尝试组'),('attempts','任务数'),('reused_initial','复用历史初始'),('geometry','独立几何通过'),('simulated','实际回放'),('isaac_pass','该次 Isaac 通过'),('final','最终采用')])}

数值救援复用 R12_W023/W024 的已有 K175/80、seed 1、50 s 输出与候选池，并继续按本轮 20 mm 流程检查；不重复计算已保存初始失败，其历史初始耗时在时间表中单列。

主配置选择分类：`{json.dumps(s['primary_selections'],ensure_ascii=False)}`。其中 V4.2 四条修正直接复用其已验证结果；其原小间距路径仍进入初始敏感性统计。各任务全部耗时见 [planning_timing.csv](../results/aggregate/v5/planning_timing.csv) 和 [all_attempts.csv](../results/aggregate/v5/all_attempts.csv)。

## 3. 全量几何与间距敏感性

所有 162 条初始输出均保存并检查，包括失败输出。最终间距要求为源 CAD 与实际显示 LOD 均严格满足 20 mm；自碰撞检查沿用指定非相邻连杆对。独立 FCL 对保存节点及线性关节插值细分状态查询，用现有机器人位移界证明区间下界。另做双向连通分量包含诊断，开放网格歧义只在全部分量顶点的分离平面证据成立时排除。

表中“接受”同时要求初始规划成功、几何/区间和包含通过；几何通过而运动学失败的输出不会回填成功。距离的采样最小值与保守区间下界分别保存，不把两者混称为精确连续最小值。

{mdtable(rows('clearance_sensitivity'),[('nominal_environment_margin_mm','间距 mm'),('accepted','初始综合接受 /162'),('geometry_only_certified','仅几何通过'),('observed_surface_or_margin_violation','观测到表面/间距违反'),('interval_not_certified_without_observed_violation','无反例但区间未证明')])}

失败路径可能有大幅关节突变，精确区间审计耗时较长。保存原长时间运行及中断日志；后续离线审计设 600 s /4,096 查询上限，耗尽后无法证明的区间标为未决并拒绝接受。这个上限与在线 50 s 分开。审计器复用已经查询到的全路径阈值反例，减少已失败阈值的重复细分；没有放宽任何阈值。原 V4.2 文件保持不变。四组保护/预算控制及五组反例复用控制保存在私有结果，合成控制不当作工业结果。

R11_W030 原失败输出的最小源距离约 0.960 mm，且关节突变显著；600 s 审计留下未决区间，没有将未决伪称真实穿透或几何通过。每条原路径的节点/区间相交次数、源/LOD 分歧和下界见 [initial_geometry_audit.csv](../results/aggregate/v5/initial_geometry_audit.csv)。

## 4. Isaac 实际运动学验证

按外轴最大 2 mm、旋转关节最大 0.5° 加密。每份最终加密命令与独立几何查询同源；Isaac 实际调用 articulation 设置关节，更新后从 USD 法兰世界变换计算 TCP。保存命令、原参考 TCP、测量 TCP、误差 CSV/曲线、每任务 USD、代表视频及哈希。测量是模拟器位姿输出；保存 q 是指令值，不声称读取了真实编码器或完成动力学跟踪。

关闭重力和驱动用于运动学回放；不验证碰撞响应力、速度/加速度、控制跟踪、窗口间过渡或多机器人协调。代表视频按每台机器人最终通过路径中命令状态最多者选择，保留完整几何，视频播放帧率只用于展示，不代表工艺节拍。视频和几何素材仅存授权服务器/本机。

R11_W058、R21_W055 初次独立加密 TCP 位置误差分别约 0.100866、0.257004 mm；R21_W055 初次 Isaac 实测约 0.256767 mm。原失败不覆盖。使用已有路径对加密原目标做额外 80 次官方姿态 LM 后，两条分别以 454、62 个命令通过，实测约 0.003757、0.003899 mm。完整多次测量见 [simulation_attempts.csv](../results/aggregate/v5/simulation_attempts.csv)。

补充 Flow 的 R11_W020、R21_W030 初次回放分别约 0.160437、0.192586 mm；同样保持原目标并额外细化后，以 51、641 个命令通过，实测约 0.002012、0.006187 mm。

最终指令检查另发现数值救援 R21_W002 的 float32 加密舍入使外轴步长达到 2.000093460 mm。该次虽通过 TCP/几何检查，仍不作为最终路径。保留原规划 q 和目标，仅按量化后的实际 float32 指令检查步长并自适应增加细分，将 496 个状态改为 {precision['dense_samples']} 个；新最大步长 {precision['measured_external_step_mm']:.9f} mm、{precision['measured_joint_step_deg']:.9f}°。新命令重新做完整独立几何和实际回放；没有放宽 2 mm/0.5°，没有额外规划或神经训练。该修正独立存为 `command_precision_a`，候选来源仍为数值救援。

本轮共保存 {s['all_simulation_attempts']} 次规划版本回放、{s['all_attempted_command_states']:,} 个版本命令状态；这一数字包含失败/修正前尝试，与最终独立窗口及最终命令状态数分开。额外代表视频复演另存，不计入此表。

## 5. 未通过任务与结论

下面列出每个最终未通过窗口在实际尝试中出现的诊断标记；同一任务可能同时存在候选不足、位姿、连续性或几何问题，标记是运行证据，不是“无解”的数学证明。全部 162 条初始诊断见 [initial_diagnostics.csv](../results/aggregate/v5/initial_diagnostics.csv)；完整逐次字段、缺候选节点数、误差和步长见 [attempt_diagnostics.csv](../results/aggregate/v5/attempt_diagnostics.csv)。

{mdtable(failed_table,[('task','未通过窗口'),('flags','实际诊断')]) if failed_table else '本轮没有最终未通过窗口。'}

V5 证据支持当前名义机器人及已建模车身范围内、更广任务覆盖的几何规划与虚拟调试闭环。不能由成功率证明 CppFlow 优于全部方法，也不能把数值救援贡献归为 Flow 本身。未通过任务保持在 162 分母中。

模型仍缺完整枪体、管线、实体轨道、辅助机构与其他工装；CAD 存在开放/非流形分量，缺现场标定。20 mm 是名义几何要求，不是生产安全裕量；区间结论只覆盖指定线性 q 插值与已建模几何。Verified Industrial 与该名义研究继续分开。

## 6. 复现与交付

完整任务表：[task_results.csv](../results/aggregate/v5/task_results.csv)。最终私有路径选择、原目标/命令/测量哈希在 `results/v5/final_selection.json`；源/权重/冻结图表复核、参考链核验和每阶段日志均保存在 `results/v5`。公开仓库只提交代码、报告、标量及不含工业几何的科学图。

恢复入口：`v5_initial_queue.py`、`v5_collect.py`、`v5_reselect_ready.py`、`v5_validate_worker.py`、`v5_containment.py`、`v5_rescue_coordinator.py`、`v5_finish_dense_rescues.py`、`v5_combined_simulation_queue.py` 和 `v5_isaac_batch.py`。进度由 `v5_status.py` 查看；完成项输入/产物 SHA256 一致才复用。日志保留实际参数、PID、退出码与中断记录，运行顺序见 [V5_experiment_notes.md](V5_experiment_notes.md)。原始资产、既有环境、权重和拓扑缓存是授权本机/服务器的私有依赖。

25 项项目测试通过；另保存四组保护/预算控制和五组反例复用控制。来源核验覆盖 481 份固定输入/历史产物、21 个原始文件、三个干净官方代码树及既有模型。`verify_v5_references.py` 核对原始目标到仿真测量的链条，`verify_v5_geometry.py` 逐项核对同一关节命令、查询哈希、零相交和全部区间的无缝覆盖。

最终重建：`PYTHONPATH=src envs/planning/bin/python scripts/analyze_v5.py --final`，再运行 `verify_v5_references.py`、`verify_v5_geometry.py`、`v5_figures.py` 和 `v5_write_report.py`。私人增量归档由 `package_v5.py` 生成并逐文件 SHA256 核验；不得将归档、CAD、路径、USD、视频公开上传。

![V5 全量覆盖](../results/aggregate/v5/V5_coverage.png)
![V5 间距敏感性](../results/aggregate/v5/V5_clearance_sensitivity.png)
![V5 TCP 验证](../results/aggregate/v5/V5_tcp_validation.png)
'''
(ROOT/'docs/V5_research_report.md').write_text(report,encoding='utf-8')
print('V5 REPORT WRITTEN',s['final_simulation_passed'],s['final_failures'])
