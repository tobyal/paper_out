"""Generate public-safe V2 statistics from saved runs, never from expected outcomes."""
from pathlib import Path
import csv,json,collections,math
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from industrial_cppflow.io import read_json,write_json,sha256

ROOT=Path('results/industrial_nominal');OUT=Path('results/aggregate/industrial_nominal_v2')

def main():
    OUT.mkdir(parents=True,exist_ok=True);stats={};lines=['# V2 名义工业实验报告','',
        '范围：真实 RAPID 路径 + 名义机器人/工站模型。所有表中成功仅表示声明的运动学范围；不能等同于无碰撞、现场标定或实际涂装成功。旧报告保留为历史证据。','',
        '## 可达性与工具假设','',
        '每条原始窗口只筛查首/中/末三个采样点，128 个随机初值、60 步位姿 LM。有限预算失败不是不可达证明。','',
        '| 全局工具偏移 | 三点全部找到解的窗口 | 总窗口数 |','|---|---:|---:|']
    reach=[]
    for scenario in ['flange_proxy','tool_offset_0.3','tool_offset_0.59']:
        f=ROOT/'reachability'/scenario/'screen.json'
        if not f.exists():continue
        d=read_json(f);success=sum(t['all_screened_poses_reached'] for t in d['tasks'])
        reach.append({'scenario':scenario,'successes':success,'tasks':len(d['tasks'])})
        lines.append(f'| {scenario} | {success} | {len(d["tasks"])} |')
    stats['reachability_screen']=reach
    lines+=['','零偏移是法兰代理；0.3/0.59 m 是统一名义敏感性场景，均不是实测 TCP。未逐路径拟合坐标。','',
        '## 模型诊断与真实训练','',
        '| 模型/快照 | 原始采样平均位置误差 mm | 平均姿态误差 ° | 越限比例 |','|---|---:|---:|---:|']
    flows=[]
    for name in ['100k','capacity12_step10100','capacity12_20k']:
        f=ROOT/'flow_diagnostics'/name/'diagnostics.json'
        if not f.exists():continue
        d=read_json(f)['splits']['test'];row=dict(model=name,**d);flows.append(row)
        lines.append(f'| {name} | {d["raw_position_mean_mm"]:.3f} | {d["raw_rotation_mean_deg"]:.3f} | {d["out_of_limits_fraction"]:.3f} |')
    stats['flow_diagnostics']=flows
    lines+=['','以上使用相同 1000 个 heldout 标签和诊断采样种子，未做 LM；10100 步项为 latest 快照，其余为验证 NLL 最优权重。12 块模型完成 20,000 步真实训练，原始精度仍未验收。缓存/FK/单位/wxyz/正反向可逆检查未发现约定错误；模型容量和更多更新改善位置误差，却没有解决大姿态误差，不能靠较低 NLL 宣布模型收敛。','']
    ev=ROOT/'flow_evaluation/capacity12_20k/run002/metrics.json'
    if ev.exists():
        stats['heldout_evaluation']=read_json(ev)
        lines+=['完整 heldout K=1/10/175 原始流、流+位姿 LM、均匀采样+同一 LM 的候选覆盖和时间保存在对应评估结果；LM 后覆盖率不能作为原始网络精度。','']
    lines+=['## 原始路径模块对比','',
        '目的抽样：R12_W001（首个 R12 窗口）、R12_W009（原优先任务/失败对照）、R12_W016（较长窗口）。K=175、单轮、阻尼 0.001、种子 0/1/2；验收仍为 0.1 mm/0.1°/7°/20 mm。各组分母为实际已保存运行数。','',
        '| 实验组 | 任务 | 方法 | 成功/运行 |','|---|---|---|---:|']
    groups=[]
    for suite in ['ablation_old100k','ablation_capacity12','rail_ablation_old100k']:
        buckets=collections.defaultdict(list)
        for f in sorted((ROOT/suite).rglob('metrics.json')):
            m=read_json(f);buckets[(m.get('task_id'),m.get('method'))].append(m)
        for (task,method),runs in sorted(buckets.items()):
            n=len(runs);passed=sum(r['success'] for r in runs)
            # Wilson interval describes these repeated seeds only, not the 162-task population.
            z=1.96;phat=passed/n;den=1+z*z/n;mid=(phat+z*z/(2*n))/den
            half=z*math.sqrt(phat*(1-phat)/n+z*z/(4*n*n))/den
            groups.append({'suite':suite,'task_id':task,'method':method,'runs':n,'successes':passed,
                'wilson_seed_interval':[mid-half,mid+half],
                'rail_mode':'fixed_original' if suite=='rail_ablation_old100k' or method=='B0_fixed' else 'free_7dof'})
            lines.append(f'| {suite} | {task} | {method} | {passed}/{n} |')
    stats['controlled_groups']=groups
    lines+=['','样本量很小，附带 Wilson 区间只描述这些种子，不外推总体；未进行事后成功率筛选。B0 与自由七轴方法同时改变了算法与自由度，外轴作用应优先看同一 CppFlow 的固定/自由对照。各运行记录权重、输入、源代码和适配器哈希。共享服务器存在同时运行的计算任务，计时属于先导结果，不作为隔离环境的性能结论。','',
        '## LM 阻尼敏感性','',
        '| 阻尼 | R12_W001 运动学通过 | 首次有效解秒 |','|---:|---|---:|']
    damping=[]
    paths=[ROOT/'pilot/flange_proxy/R12_W001/CppFlow/0/run001/metrics.json']+sorted((ROOT/'damping_sensitivity/R12_W001').rglob('metrics.json'))
    for f in paths:
        if not f.exists():continue
        m=read_json(f);row={'damping':m.get('lm_damping',1e-6),'success':m['success'],'first_valid_seconds':m['first_valid_seconds']};damping.append(row)
        lines.append(f'| {row["damping"]:g} | {row["success"]} | {row["first_valid_seconds"] if row["first_valid_seconds"] is not None else "—"} |')
    stats['damping_sensitivity']=damping
    lines+=['','原始 DP 种子连续，但默认 LM 发生大步跳变；增大阻尼保留了官方 IKFlow、DP 和交替 LM，没有把普通数值 IK 标为 CppFlow。','',
        '## Isaac Sim 回放与独立碰撞检查','',
        '| 任务/场景 | 加密点数 | 最大目标位置误差 mm | 最大姿态误差 ° | 位姿通过 |','|---|---:|---:|---:|---|']
    sims=[]
    for task,scenario,run in [('R12_W001','damping_0.001','run002'),('R12_W009','tool_offset_0.59','run002')]:
        f=ROOT/'isaac_replay'/task/scenario/run/'validation.json'
        if not f.exists():continue
        m=read_json(f);pos=m.get('nominal_tcp_position_max_mm',m['target_position_max_mm']);rot=m.get('nominal_tcp_rotation_max_deg',m['target_rotation_max_deg'])
        row={'task_id':task,'scenario':scenario,'sample_count':m['sample_count'],'target_position_max_mm':pos,'target_rotation_max_deg':rot,
            'pose_status':m.get('nominal_tcp_pose_status',m['dense_target_pose_status']),'collision_validated':False}
        sims.append(row);lines.append(f'| {task}/{scenario} | {m["sample_count"]} | {pos:.6f} | {rot:.6f} | {row["pose_status"]} |')
        vf=f.parents[1]/'source_vehicle_validation'/'validation.json'
        if vf.exists():
            v=read_json(vf);row['source_vehicle_checked']=v['checked_sample_count'];row['source_vehicle_colliding_states']=v['colliding_states']
        sf=f.parents[1]/'detailed_mesh_audit'/'audit.json'
        if sf.exists():
            v=read_json(sf);row['source_self_checked']=v.get('path_sample_count');row['source_self_colliding_states']=v.get('path_colliding_states')
            row['source_self_min_distance_m']=v.get('path_min_mesh_distance_m')
    stats['simulation']=sims
    lines+=['','仿真通过只针对运动学位姿。机器人主链自碰撞、车体碰撞、未知枪体安装和轨道分别记录：','']
    for row in sims:
        if 'source_vehicle_checked' in row:
            lines.append(f'- {row["task_id"]}/{row["scenario"]}：源车体三角网格实际检查 {row["source_vehicle_checked"]} 点，其中 {row["source_vehicle_colliding_states"]} 点检测到机器人主链与车体相交。')
        if row.get('source_self_checked'):
            lines.append(f'- {row["task_id"]}/{row["scenario"]}：主链源网格自碰撞检查 {row["source_self_checked"]} 点，{row["source_self_colliding_states"]} 点相交；非相邻连杆最小离散间隙 {row["source_self_min_distance_m"]*1000:.4f} mm。')
    lines+=['- 胶囊代理误报与真实车体相交是不同问题。零位/腕部扫描/首条路径的逐对网格审计验证了 FK 与查询一致性，未删除碰撞对。',
        '- PhysX overlap_mesh 的凸近似仍报告腕部重叠；未将它当成详细网格真值。',
        '- 工站为名义视觉放置；枪体安装、物理轨道和辅助平衡机构尚未完整验证。当前无整站无碰撞结论，也没有现场验证结论。',
        '- 已保存真实 USD、截图、逐点测量、视频帧与日志；视频播放帧率不是机器人执行速度。','',
        '## 恢复与剩余验收','',
        '早期先导运行期间适配代码仍在开发，旧配置中的源哈希是在运行结束时记录，不能对所有旧运行保证精确的进程内代码快照。现已改为启动时保存实现副本及哈希；发表级对比应冻结提交后重跑。表中数值是实际先导观测，不是严格控制版本的最终论文结论。',
        '', 'Isaac 6.0.1 出现过原生退出阶段死锁，位姿文件已保存但进程失败。流水线现使用明确记录的 batch-exit：等待截图完成、同步保存测量与 USD 后退出自身进程，跳过有问题的 Kit 清理；历史失败日志保留。',
        '', '代码提交 `2b46e1d` 冻结后，另行完整执行 R12_W009、0.59 m 名义工具偏移的任务变换→CppFlow→加密→Isaac→汇总，进程全部正常返回；实现副本和哈希保存在每个运行目录。该集成验证不是 117 次先导对比的冻结版本重跑。',
        '', '恢复该冻结集成结果：`envs/planning/bin/python scripts/run_pipeline.py --scope industrial_nominal --stage 2 5 6 7 --window R12_W009 --tool-length-m 0.59 --lm-damping 0.001 --gpu 1 --output-root results/industrial_nominal/frozen_integration --resume`。训练和实验各自保留检查点及独立输出目录；失败不覆盖。',
        '', '仍需完成：原始 IKFlow 精度验收；可靠碰撞距离/梯度及车辆避碰规划；更广且预先定义的任务覆盖；工具安装和动态仿真的额外验证。Verified Industrial 的现场参数缺失保持原状。当前不能宣称 Phase 0–7 全项目验收完成。','']
    write_json(OUT/'research_summary.json',stats)
    Path('docs/v2_experiment_report.md').write_text('\n'.join(lines),encoding='utf-8')
    fig,axs=plt.subplots(1,3,figsize=(13,3.7),constrained_layout=True)
    axs[0].bar([r['scenario'].replace('tool_offset_','').replace('flange_proxy','0 m') for r in reach],[r['successes'] for r in reach],color='#337a99')
    axs[0].set(title='Three-pose reachability screen',ylabel='Windows reached / 162',ylim=(0,162))
    axs[1].bar(range(len(flows)),[r['raw_position_mean_mm'] for r in flows],color='#337a99');axs[1].set_xticks(range(len(flows)),['6 blocks\n10k','12 blocks\n10.1k','12 blocks\n20k'][:len(flows)])
    axs[1].set(title='Raw flow: position',ylabel='Mean error (mm)')
    axs[2].bar(range(len(flows)),[r['raw_rotation_mean_deg'] for r in flows],color='#a65d45');axs[2].set_xticks(range(len(flows)),['6 blocks\n10k','12 blocks\n10.1k','12 blocks\n20k'][:len(flows)])
    axs[2].set(title='Raw flow: orientation',ylabel='Mean error (degrees)')
    fig.savefig(OUT/'v2_diagnostics.png',dpi=180);fig.savefig(OUT/'v2_diagnostics.pdf');plt.close(fig)
    print('Generated V2 report from',sum(r['runs'] for r in groups),'controlled runs',flush=True)

if __name__=='__main__':main()
