"""Render the failure study from saved scalar evidence and V5.1 receipts."""
import csv
from v5_common import ROOT,read

def main():
    pub=ROOT/'results/aggregate/v51'
    s=read(pub/'summary.json')
    def rows(name):
        with (pub/(name+'.csv')).open() as f:return list(csv.DictReader(f))
    tasks=rows('tasks')
    r=s['step_ratio_by_pool']
    lines=['# V5.1　21 条未通过工艺路径的定向补充实验','',
        '2026-12-09 · Industrial Nominal Simulation · ABB IRB4400/L10 与直线外轴 · 独立工艺窗口。V5 原始结果固定于 fc229b4。','',
        f"在 V5 全部 21 条失败路径中，R11_W030 新增通过完整验收。13 条在当前工具与车身几何下有腕部间距冲突的构型无关证据。另 7 条在选定的困难节点穷尽本次离散采样仍有间距缺口，连续构型空间尚未排除。原 V5 为 141/162。计入单列的混合候选救援，累计 {s['cumulative_with_supplement']}/162（87.65%），剩余 20 条。",'',
        '## 逐路径定位','',
        '节点按保存的工艺目标从 0 编号。“空节点”指三池合并后在该节点找不到同时满足位姿、关节限位及 20 mm 几何筛选的构型。“腕部冲突”给出整个窗口中至少有多少个目标节点能建立保守上界。只要一个必经节点的最好可能间距也小于 20 mm，这条原路径就无法整条通过。','',
        '| 工艺窗口 | 空节点 / 全节点 | 腕部冲突节点 | 实际瓶颈及补求空间 |','|---|---:|---:|---|']
    parts={'frame':'车架','lower':'底盘','doors':'车门','source':'源网格','lod':'显示网格'}
    for t in tasks:
        task=t['task'];j=t['witness_node'];cl=t['classification']
        if cl=='nominal_wrist_constraint_conflict':
            obs=t['witness_obstacle'].split('/')
            what=t['witness_link']+' 与'+parts[obs[1]]+parts[obs[0]] if len(obs)==2 else 'link_5 扫过全部腕部滚转角后与车身'
            detail=f"节点 {j}，{what}的最短距离上界 {float(t['upper_mm']):.3f} mm。当前约束下排除补解。"
        elif cl=='validated_hybrid_cached_rescue':
            detail='逐节点均有候选。三池联合后步长可接续，原工艺参考加密细化及实际回放通过。'
        else:
            link,kind,car=t['most_frequent_first_pair'].split('/')
            lo=float(t['sample_max_lower_mm']);hi=float(t['sample_max_upper_mm'])
            metric=f'{lo:.4f} mm' if lo>0 else f'不超过 {hi:.5f} mm'
            detail=f"节点 {j}，固定外轴逆解 {t['grid_candidates']} 个，20 mm 通过 0。最常首先触发 {link}–{parts[car]}（{t['first_pair_count']} 个）。连同缓存候选，实测最佳间距{metric}。"
        lines.append(f"| {task} | {t['clear_gaps']} / {t['nodes']} | {t['wrist_impossible_nodes']} | {detail} |")
    lines+=['','全部记录覆盖 835 个原工艺目标节点。3 条路径即使在联合池中也有位姿候选缺口，分别为 R11_W008 的节点 0、R11_W031 的 0–2、R21_W003 的 0–1；这三条另有独立腕部证据。历史候选掩码均完成，未发现 50 s 截止导致的未查节点。源网格离散筛选中，所有已通过位姿与限位的候选均未记录指定自碰撞对阳性。节点碰撞、间距不足、连续性超限和区间未证分别记录。','',
        '## R11_W030 的救援经过','',
        f"以相邻外轴位移 / 20 mm 和各转轴角差 / 7° 的最大值为边代价。动态规划在相邻节点的全部有效构型之间搜索，使全路径最大的归一化步长最小。1 表示恰好达到允许的最大变化。K64 Flow、K175 Flow、K175 数值三个单池的最优值分别为 {r['flow64']:.3f}、{r['flow175']:.3f}、{r['numeric175']:.3f}，两套 Flow 合并仍为 {r['flow_only_union']:.3f}。加入数值池后为 {r['all_pools']:.4f}。合并链的 115 个原节点中，8 来自 K64 Flow、5 来自 K175 Flow、102 来自 K175 数值，每个节点均已回配原候选数组。此搜索只证明缓存图里的节点连续性，后续另查原 CAD 和区间。",'',
        '原始 443 状态线性插值的最大 TCP 位置误差为 0.202973 mm。80 次官方姿态 LM 降低了位姿误差，但产生 2.105117 mm / 0.519299° 的相邻指令变化，仍被拒绝。把每个原区段的细分数加倍，按相同原 TCP 位置插值及姿态球插值重新细化，采用 885 状态版本。所有中间命令、参考和未通过的尝试均已保存。','',
        f"最终最大外轴 / 转轴步长为 {s['max_rail_step_mm']:.6f} mm / {s['max_joint_step_deg']:.6f}°。原节点和实际命令的源网格、显示 LOD、指定自碰撞对、线性关节区间及包含诊断均通过。加密命令的源网格采样最小间距为 {s['source_sampled_min_mm']:.6f} mm，源 / LOD 的区间下界为 {s['source_interval_lower_mm']:.6f} / {s['lod_interval_lower_mm']:.6f} mm，自碰撞对下界为 {s['self_interval_lower_mm']:.6f} mm。实际 Isaac Sim 读取法兰位姿，按同一 590 mm TCP 换算，与原参考相比的最大误差为 {s['isaac_position_max_mm']:.9f} mm / {s['isaac_orientation_max_deg']:.9f}°。",'',
        '## 如何判定构型无关的腕部冲突','',
        '名义 URDF 将 link_6 刚性连接到法兰。给定原工艺 TCP 和固定工具变换，link_6 网格的目标位姿随之确定。对每个目标用独立 FCL 分别计算它与源车身和显示 LOD 各三件网格的表面距离。设 r 为网格顶点到 TCP 的最大半径。任一被验收的实际位姿使表面点的移动不超过 0.1 mm 加 2r·sin(0.1°/2)。因此，目标处的最小距离加该位移界及数值余量，就是所有合格位姿所能达到的最短间距的上界；link_6 的总附加量约为 1.190 mm。','',
        '对 link_5，按 URDF 的腕部同心轴覆盖完整一周；取各滚转角下最小表面距离的最大值，再加相邻角样本间的最大点位移和位姿容差。表中 R21_W015 在节点 1 的 link_5 上界是较紧证据；其节点 0 单靠 link_6 也有 17.651 mm 的上界。13 条冲突路径各自至少有一个 link_6 单独即可排除的节点。上述上界适用于当前网格、名义工具及原目标。以历史 FCL 独立保存的 '+str(s['wrist_crosscheck_states'])+' 个达标位姿状态对照验证了坐标系与距离界的一致性。','',
        '## 仍有搜索空间的七条','',
        '每条取 20 mm 空节点区段的中间节点，先使用缓存的有效外轴坐标，再加入覆盖该任务外轴范围的均匀网格，最大间隔 10 mm。依据名义 URDF 求腕心、肩肘和 XYX 腕部分支，每个测试姿态均由独立 Klampt FK 回算 TCP 并检查原限位。测试保留同一几何的代表绕转，属于针对单节点的数值诊断。连续外轴、特殊奇异分支及容差内全部位姿尚未穷尽。原始数据和采样求解均未使用新权重。','',
        '共检查 4,794 个网格逆解，全部在被试节点被拒绝。“最常首先触发”取自原碰撞检查的短路顺序，同一构型可能还有其他碰撞对。表中最佳采样间距另用源及显示网格全连杆最短距离求得，同时排除指定自碰撞。计算时对低于已知最佳值的样本用距离查询剪枝，上界与实测下界之差至多 0.00001 mm。该量只表示这个节点本次已测构型的表现。','',
        '四条部分覆盖路径还各给一次 50 s 预算，从空段邻近的有效构型出发，用原官方姿态 LM 向原目标投影，再合并候选搜索。R11_W009、R11_W043、R21_W015、R21_W044 分别实测投影 160、222、216、176 行种子；原缺口均仍存在。超出截止的收尾耗时列在尝试表。','',
        '## 复算及证据索引','',
        '[逐路径标量](../results/aggregate/v51/tasks.csv) · [逐节点覆盖](../results/aggregate/v51/nodes.csv) · [三组候选池](../results/aggregate/v51/pools.csv) · [外轴分支及接触对](../results/aggregate/v51/rail_probe.csv) · [邻近种子细化](../results/aggregate/v51/anchor_trials.csv) · [最终测量及哈希](../results/aggregate/v51/summary.json)。','',
        '在授权服务器项目根目录设置 PYTHONPATH=src。使用 planning 环境运行 v51_cached_graph.py 和 v51_try_paths.py（direct R11_W030；anchor 加上上述四个任务）。geometry 环境运行 v51_rigid_wrist.py。planning 环境依次执行 v51_crosscheck.py、v51_rail_probe.py、v51_gap_distance.py，以及 v51_commands.py R11_W030 results/v51/graph/R11_W030/minimax_chain.npz。geometry 环境执行 v51_validate.py R11_W030。用 Isaac 自带 python.sh 运行 scripts/v5_isaac_batch.py --queue results/v51/validation/R11_W030/queue.json --session results/v51/isaac_session，再以 planning 环境执行 v51_evidence.py 和 v51_report.py。所有脚本位于 scripts/，应在独立副本中做从头复算。','',
        '私有候选、关节命令、查询、USD、测量和日志位于 results/v51/。已按冻结清单校验 V5 原有结果文件 '+str(s['v5_hash_check']['verified'])+' 个。本轮解释和新增统计另存 results/aggregate/v51/。']
    unresolved=sorted((t for t in tasks if t['classification']=='sampled_gap_no_global_certificate'),key=lambda t:-float(t['sample_max_lower_mm']))
    layers=rows('nodes')
    zero_counts=[next(r['source_zero_clear'] for r in layers if r['task']==t and int(r['node'])==j) for t,j in [('R11_W009',23),('R21_W044',22)]]
    lines.insert(lines.index('## R11_W030 的救援经过'),f"三池联合后，16 条路径所有节点均缺 20 mm 候选，4 条有局部空段，1 条每个节点均有候选。R11_W009 第 23 节点和 R21_W044 第 22 节点分别有 {zero_counts[0]}、{zero_counts[1]} 个构型通过原始源网格零间距筛选，20 mm 源/显示联合筛选均剩 0 个。这里是间距要求造成的缺口，不能把这两个数字都解释为表面穿透。\n")
    ranking='按已测瓶颈到 20 mm 的差距，最接近者为 '+ '、'.join(t['task']+'（最佳 '+format(float(t['sample_max_lower_mm']),'.3f')+' mm）' for t in unresolved[:2])+'。它们优先适合做外轴局部区间和姿态容差边界核查。其余路径的瓶颈有更大的几何缺口，单纯增加同分布随机候选的优先级较低。这个排序以各自一个必经节点为依据。'
    fine=rows('fine_rail')
    details='；'.join(f"{x['task']} 第 {x['node']} 节点，{x['rail_positions']} 个外轴位置，{x['checked']} 个有效逆解，联合前次采样的最佳间距 {float(x['best_including_prior_mm']):.6f} mm" for x in fine)
    lines.insert(lines.index('## 复算及证据索引'),ranking+'\n\n对上述两个最近窗口，已把各自整个外轴范围再加密至最大 1 mm，仍使用原目标和限位。'+details+'。两次都完成全网格核查，20 mm 合格数均为 0。R11_W009 的间距缺口最小，可优先做连续外轴界定；R21_W044 虽居第二，实际缺口明显更大。见 [1 mm 复查](../results/aggregate/v51/fine_rail.csv)。\n')
    lines.extend(['','补充复算顺序为 planning 环境的 v51_gap_distance.py、v51_fine_rail.py、v51_controls.py，再生成公开汇总。24 组小图的瓶颈值经穷举比对，75 个非奇异缓存构型经固定外轴逆解往返检验，均通过。'])
    (ROOT/'docs/V51_failure_report.md').write_text('\n'.join(lines)+'\n',encoding='utf-8')
if __name__=='__main__':main()
