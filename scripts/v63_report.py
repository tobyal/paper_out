"""Render the comparison report from the measured V6.3 CSV and JSON files."""
from collections import Counter
import csv

from v5_common import ROOT, read


PUBLIC = ROOT/"results/aggregate/v63"
LABELS = {"B1":"CppFlow-ABB","B2":"Descartes","B3":"Descartes + TrajOpt","Ours":"V6.2"}
METRICS = (
    ("原生返回可审核的轨迹","native_usable",str),
    ("通过参考节点几何","node_geometry_pass",str),
    ("通过完整区间几何","interval_geometry_pass",str),
    ("通过统一几何、连续性及TCP审核","geometry_passed",str),
    ("实际Isaac Sim回放数","simulated",str),
    ("严格原始工艺姿态成功数","strict",str),
    ("固定180 mm工作距离成功数","fixed180",str),
    ("完整任务成功数","full",str),
    ("工艺姿态调整成功路径数","adjusted",str),
    ("工作距离最大偏差，mm","distance_max_delta_mm",lambda x:f"{x:.3f}"),
    ("实测最大TCP位置误差，mm","isaac_position_mm",lambda x:f"{x:.6f}"),
    ("实测最大TCP姿态误差，°","isaac_rotation_deg",lambda x:f"{x:.6f}"),
    ("最大参考节点外轴变化，mm","rail_step_mm",lambda x:f"{x:.3f}"),
    ("最大参考节点转动关节变化，°","joint_step_deg",lambda x:f"{x:.3f}"),
    ("主链最小间距证书下界，mm","arm_lower_mm",lambda x:f"{x:.6f}"),
    ("整枪最小间距证书下界，mm","gun_lower_mm",lambda x:f"{x:.6f}"),
    ("回放关节状态数","states",str),
    ("最后一个规划尝试返回或超时","last_attempt_s",None),
    ("最后一份可审核规划命令生成","last_command_s",None),
    ("规划计算区间并集","compute_union_s",None),
    ("逐路径独立审核区间并集","audit_union_s",None),
    ("逐路径仿真回放区间并集","replay_union_s",None),
    ("等待Isaac Sim排他锁","isaac_lock_wait_s",None),
    ("最后一次独立审核作出判定","last_audit_decision_s",None),
    ("最后一条有效路径几何验收完成","last_geometry_s",None),
    ("全部有效路径仿真回放完成","last_replay_s",None),
    ("程序退出","exit_s",None),
)
REASONS = {
    "native_self_capsule_saturation":"原生胶囊自碰撞筛选达到中止阈值",
    "native_environment_saturation":"原生障碍物代理筛选达到中止阈值",
    "native_descartes_graph":"原生 Descartes 梯图未建成",
    "native_contact_check":"原生接触检查失败",
    "native_trajopt":"原生 TrajOpt 求解失败",
    "native_no_path":"官方流水线未返回轨迹",
    "timeout":"原生调用达到50 s外部上限",
    "interface_error":"原生运行期接口异常",
    "native_output_mapping":"原生输出无法逐参考节点对应",
    "native_assertion":"原生规划器其他断言",
    "joint_limits":"关节域",
    "reference_continuity":"相邻参考节点连续性",
    "dense_tcp_tracking":"加密后TCP位置或姿态",
    "mesh_nodes":"源网格、LOD或自碰撞节点证据",
    "mesh_interval":"完整区间距离或证书",
    "isaac_tcp":"实际 Isaac Sim TCP 误差",
    "no_native_output":"无可审核的原生输出",
}


def csv_rows(name):
    with (PUBLIC/name).open(newline="") as f:
        return list(csv.DictReader(f))


def wall(x):
    if x is None:
        return "—"
    minutes,seconds=divmod(x,60)
    return f"{int(minutes)}分{seconds:06.3f}秒" if minutes else f"{seconds:.3f}秒"


def table(keys, rows):
    return ["| "+" | ".join(keys)+" |",
            "| "+" | ".join("---" for _ in keys)+" |",
            *["| "+" | ".join(str(x) for x in row)+" |" for row in rows]]


def show(r,key,fmt):
    x=r.get(key)
    return "—" if x is None else fmt(x)


def report():
    summary=read(PUBLIC/"summary.json")
    methods=summary["methods"]
    b1,b2,b3,ours=methods
    counts=csv_rows("failure_reasons.csv")
    difficult=csv_rows("difficult_paths.csv")
    budgets=csv_rows("budget_counts.csv")
    run=summary["run_provenance"]
    pilot={}
    for method in ("B2","B3"):
        pilot[method]=[read(p) for p in (ROOT/"results"/"v63_pilot"/method/"tasks").glob("*/result.json")]
    caps=csv_rows("cppflow_capsule_diagnostics.csv")
    same={x["task"]:(int(x["sampled"]),int(x["any_self_hit"])) for x in caps}
    hard_lookup={(r["method"],r["task"]):r for r in difficult}
    lines=["# V6.3 完整工业路径规划方法对比实验","",
       "2026-12-12 · Industrial Nominal Simulation","",
       f"三种对照方法各运行 162 条路径。CppFlow-ABB、Descartes、Descartes + TrajOpt 分别得到 "
       f"{b1['native_usable']}、{b2['native_usable']}、{b3['native_usable']} 条可独立审核的轨迹，"
       f"完整验收通过数分别为 {b1['full']}、{b2['full']}、{b3['full']}。"
       f"冻结的 V6.2 通过 {ours['full']}/162 条，其中 {ours['strict']} 条严格跟踪原始工艺姿态，"
       f"{ours['fixed180']} 条保持 180 mm，8 条使用工艺姿态调整。","",
       "## 统一输入与验收","",
       "四组共享同一批 5,796 个 RAPID 工艺参考节点、七轴名义运动学、三喷嘴 CAD、完整枪体和车身。"
       "基线固定 180 mm 并向原生接口提交原始工艺姿态。它们使用各自的原生碰撞模型和默认过程姿态配置。"
       "Tesseract 使用官方配置中的原生接触设置，独立验收统一执行 20 mm 要求。"
       "V6.2 冻结结果还包含已经声明的固定距离姿态冗余和连续工艺窗口。"
       "基线数据说明在本次原生配置下的表现，原生姿态容差的其他配置没有测量。","",
       "共用验收包括关节域、外轴 20 mm 与转动关节 7° 的相邻参考点连续性、主链和整枪对源车身及显示 "
       "LOD 的 20 mm 间距、指定自碰撞对、实体包含及区间证书。"
       "对原生输出仅作逐段关节线性采样，最邻近加密命令变化低于 2 mm 和 0.5°。"
       "原节点保持原样，TCP 参考位置线性插值、姿态使用 SLERP。"
       "原生输出经过独立几何和 TCP 检验，合格命令原样交给 Isaac Sim，使用 USD 法兰实测变换和工具变换计算 "
       "0.1 mm / 0.1° 的 TCP 误差。参考节点若已违反几何规则，该节点就是区间验收的反例。","",
       "## 原生接口与接入验证","",
       "**B1 CppFlow-ABB。** 固定使用现有 ABB 权重、K64 与 seed 1。"
       "继承原始 IKFlow、DP、LM 和 JRL 胶囊/原生盒体碰撞机制。"
       "使用训练所用法兰条件，名义 TCP 到法兰仅做刚体转换。"
       "每段机械臂 CAD 和整枪分别拟合单胶囊，车身 LOD 由 164 个包围盒表示，盒体向外扩 20 mm。"
       "CppFlow 上游版本为 `ce366d1b2a72a91d1807f6c607cc23864e9afc7b`。"
       " [CppFlow 官方仓库](https://github.com/jstmn/cppflow)","",
       "**B2 Descartes。** Tesseract 官方 `DescartesDPipeline`，使用官方 ROP 将 18 mm 外轴取样与 KDL 的六轴 IK 组合。"
       "机器人和整枪使用原始装配关系的 CAD 三角网格，车身在原生规划中使用三角 LOD，离散接触管理器使用 FCL。"
       "原生最小轨迹长度设置为 2，使较短 RAPID 路径保留一一对应的参考节点。"
       " [Tesseract 运动学插件](https://tesseract-robotics.github.io/tesseract/kinematics.html)"
       " [任务组合器](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/task-composer/)","",
       "**B3 Descartes + TrajOpt。** 使用正式发布的 `CartesianPipeline`，其中 Descartes（float）提供 TrajOpt 初值。"
       "选择原生 `LVS_DISCRETE` 评估器以保留可运动的三角网格。官方 TrajOpt 配置采用严格笛卡尔约束，"
       "内层 SQP 上限 40 s。原生内部间距配置与独立 20 mm 验收分别记录。"
       " [组合规划配置](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/task-composer/)"
       " [碰撞管理器](https://tesseract-robotics.github.io/tesseract_nanobind/user-guide/collision/)","",
       f"小样本选取 R11_W005、R11_W020、R12_W008、R21_W003、R22_W019、R22_W020。"
       f"B2/B3 分别返回 {sum(r['status']=='returned' for r in pilot['B2'])}/6 和 "
       f"{sum(r['status']=='returned' for r in pilot['B3'])}/6 条轨迹。"
       f"其中 {sum(bool(read(p)['isaac_pass']) for p in (ROOT/'results/v63_pilot').glob('B?/tasks/*/simulation.json'))} 条通过独立审核及实际回放。"
       "切换到原生三角网格前，凸包试验使两条 Tesseract 流水线的六个样本均遇到梯图顶点缺失。"
       "全量使用同一套原生三角网格配置。接入期间识别并通过官方 MinLengthProfile 修正了短路径的输出计数。","",
       "## 统一对比","",
       *table(["评价指标",*(LABELS[r["method"]] for r in methods)],
              [[title,*(show(r,k,fmt or wall) for r in methods)] for title,k,fmt in METRICS]),"",
       "上表 TCP 误差、距离偏差、连续性及区间下界针对最终通过的路径。"
       "“—”表示该统计没有适用样本。每个批次使用其真实启动时刻为零点。"
       "基线独立几何审核在本组原生规划结束后启动，Isaac Sim 只接收通过审核的命令。"
       "V6.2 的规划、独立审核及回放可以重叠，因此跨组批次耗时同时体现调度和工程开销。"
       "各阶段并集计算至少一个任务正在执行该阶段的墙钟长度。V6.2 在最后一份有效命令生成后，仍有未选中的后台求解尝试。"
       "这些尝试计入整批活动时间。"
       "几何审核和回放的区间并集由逐任务记录获得，批次 CAD 准备和仿真启动属于独立模块。"
       "两组 Tesseract 回放使用同一 GPU，资源锁实测等待时间单列。","",
       "### 时间预算","",
       *table(["预算（s）",*(LABELS[m] for m in LABELS)],
              [[b,*[next(f"{r['accepted']} / {r['native_returned']}" for r in budgets
                         if float(r["budget_s"])==b and r["method"]==m) for m in LABELS]]
               for b in sorted({float(r["budget_s"]) for r in budgets})]),"",
       "单元格表示在该单任务规划时间内得到的最终验收路径数 / 可审核命令数。"
       "基线使用原生调用耗时，V6.2 使用从首个规划模块开始至提交最终命令期间的单任务规划活动区间并集，排除独立最终验收、"
       "仿真和进程排队。它是对冻结记录按预算回看，随预算截断时的独立成功率没有补测。"
       "批次累计曲线的数据位于 `timing_progress.csv`。","",
       "## 失败原因与15条核心困难路径",""]
    task_rows=csv_rows("task_results.csv")
    accepted={m:{r["task"]:float(r["planning_active_s"]) for r in task_rows
                 if r["method"]==m and r["accepted"]=="True"}
              for m in LABELS}
    each=set(accepted["B2"]) & set(accepted["B3"])
    lines.extend([f"B2 与 B3 均通过的路径有 {len(each)} 条。B2 和 B3 分别独立通过 "
                  f"{len(accepted['B2'])-len(each)} 条和 {len(accepted['B3'])-len(each)} 条。"
                  "两组使用官方流水线各自规定的 Descartes 数值精度，配对差异同时受梯图构型选择、"
                  "优化阶段及预算影响。",""])
    for m in ("B2","B3"):
        common=set(accepted[m]) & set(accepted["Ours"])
        if common:
            faster=sum(accepted[m][t]<accepted["Ours"][t] for t in common)
            lines.extend([f"{LABELS[m]} 与 V6.2 共同通过 {len(common)} 条。其中 {faster} 条的原生规划调用"
                          "短于 V6.2 的记录规划活动时间。整批效率还取决于求解覆盖和实际几何、仿真完成时间。",""])
    for method,x in zip(LABELS,methods):
        native=[r for r in counts if r["method"]==method and r["stage"]=="baseline_failure"]
        accepted=[r for r in counts if r["method"]==method and r["stage"]=="acceptance_failure"
                  and r["reason"]!="no_native_output"]
        detail=[f"{REASONS.get(r['reason'],r['reason'])} {r['count']} 条" for r in native+accepted]
        if detail:
            lines.extend([f"**{LABELS[method]}。** "+"，".join(detail)+"。", ""])
    lines.extend([
        f"B1 另行用原生 IKFlow 和胶囊距离检查了 6 条试运行任务的 {sum(n for n,_ in same.values()):,} 个候选构型，"
        f"其中 {sum(n for _,n in same.values()):,} 个被判为自碰撞。"
        "R11_W005 的全部 768 个候选均触发 robot_base–link_2 和 link_4–link_6，"
        "link_4–flange、link_5–flange 的整枪代理也全部触发。"
        "中止发生于 DP 与 LM 之前。此结果测得的是这套代理下的原生筛选饱和，"
        "基线没有返回可用于评估 DP、LM 或实际 CAD 间距的轨迹。","",
        f"B3 正常返回的原生任务记录中，有 {b3['native_trajopt_seen']} 条记录到 TrajOpt 节点，"
        f"其中 {b3['native_trajopt_ok']} 条由该节点报告求解成功。"
        "触及外部上限后由监督进程落盘，报告保留可观察的真实起止时间。"
        "被中止调用没有完整的内部节点计时，无法逐条归因到梯图或优化器。"
        "独立审核的关节域、连续性、加密 TCP 及几何失败可能发生在同一条轨迹上，诊断计数允许重叠。","",
    ])
    core=Counter(v[1] for v in summary["difficult_tasks"].values())
    methods_hard="，".join(f"{LABELS[m['method']]} 返回 {m['hard_native_usable']} 条，完整通过 {m['hard_full']} 条"
                        for m in methods[:3])
    lines.extend([f"15 条核心困难路径中，{methods_hard}。V6.2 的核心阶段退出原因包括 "
                  +"、".join(f"`{k}` {v} 条" for k,v in core.most_common())
                  +"。其中 7 条通过严格姿态解析补解，6 条通过固定距离姿态冗余，2 条通过连续工艺参数求解。",""])
    def hard_result(r):
        note=r["baseline_failure"] or r["acceptance_failure"] or ("通过" if r["accepted"]=="True" else r["native_status"])
        reason="、".join(REASONS.get(k,k) for k in note.split(";"))
        if "mesh_nodes" in note and r["node_arm_margin_mm"] and r["node_gun_margin_mm"]:
            arm,gun=float(r["node_arm_margin_mm"]),float(r["node_gun_margin_mm"])
            failed=[f"{label}{d:.2f} mm" for label,d in (("主链",arm),("整枪",gun)) if d<=20.]
            if failed:
                reason+=" · "+"/".join(failed)
        t=r["planning_active_s"]
        return f"{reason}（{float(t):.3f} s）" if t else reason
    lines.extend(table(["路径","CppFlow-ABB","Descartes","Descartes + TrajOpt","V6.2 求解来源"],
              [[t,*[hard_result(hard_lookup[m,t]) for m in ("B1","B2","B3")],
                {"2":"严格姿态解析补解","3":"固定180 mm姿态冗余","4":"连续工艺参数"}[summary["difficult_tasks"][t][0]]]
               for t in sorted(summary["difficult_tasks"])]))
    case_b2=hard_lookup["B2","R11_W030"]
    overlap=hard_lookup["B2","R21_W003"]
    along=hard_lookup["B3","R11_W020"]
    lines.extend(["",
       f"R11_W030 的 Descartes 主链与整枪节点最小间距分别为 "
       f"{float(case_b2['node_arm_margin_mm']):.2f} mm 和 {float(case_b2['node_gun_margin_mm']):.2f} mm，"
       f"但相邻外轴变化为 {float(case_b2['rail_step_mm']):.2f} mm，"
       f"加密 TCP 最大位置误差为 {float(case_b2['dense_position_mm']):.3f} mm。"
       f"R11_W020 经 TrajOpt 后主链最小节点间距为 {float(along['node_arm_margin_mm']):.2f} mm。"
       f"R21_W003 的 Descartes 输出保持 TCP 精度，但整枪最小节点间距为 "
       f"{float(overlap['node_gun_margin_mm']):.2f} mm。"
       "R12_W008 和 R22_W019 在两条 Tesseract 流水线中均未建成梯图。"
       "这些任务分别暴露了外轴连续性、主链间距及严格工艺姿态下固定枪体几何的瓶颈。","",
       "## 复现和证据","",
       "同一台 Ubuntu 22.04 服务器配备 Xeon Platinum 8352V（144 逻辑核）及 4 张 RTX A6000。"
       "B1 四个工作进程使用 GPU 1、2、3、1。B2 和 B3 分别使用 8、12 个 CPU 工作进程，"
       "每个 Tesseract 原生任务配置 2 线程和 50 s 外部预算。B1 的原生时间目标为 50 s，外部保险上限 54 s。"
       "独立审核最多 23 个进程。"
       "Tesseract wheel 在无权运行 Docker且宿主 glibc 2.35 的环境中通过 rootless Bubblewrap 的 Ubuntu 24.04 "
       "用户空间运行，Python 3.12.3，Tesseract nanobind 0.36.0.0。"
       " [Tesseract 官方发布](https://github.com/tesseract-robotics/tesseract_nanobind/releases/tag/0.36.0.0)","",
       "在已授权且已有工业数据、CppFlow/JRL/IKFlow 检出及 Isaac Sim 的服务器上运行以下命令。"
       "Tesseract 依赖见 `configs/v63_tesseract_requirements.txt`。"
       "SDK 路径为 `envs/v63_noble/rootfs/opt/tesseract`，该目录下的 Noble 用户空间需预建工作目录的同名绝对挂载点。"
       "Canonical amd64 rootfs SHA-256 为 `9e5212c621bea2295dc0d73a237e48ef578e337214dbaee1142cc132d2450841`。"
       " [Canonical Noble OCI 镜像](https://partner-images.canonical.com/oci/noble/current/)","",
       "```bash",
       "PYTHONPATH=src:scripts envs/geometry/bin/python scripts/v63_run.py --output results/v63_pilot --methods B2 B3 --smoke",
       "PYTHONPATH=src:scripts envs/geometry/bin/python scripts/v63_run.py --output results/v63_b1 --methods B1 --planning-only",
       "PYTHONPATH=src:scripts CUDA_VISIBLE_DEVICES=1 envs/planning/bin/python scripts/v63_cppflow_diagnose.py \\",
       "  --b1 results/v63_b1 --pilot results/v63_pilot --output results/v63_b1/capsule_diagnostics.json",
       "PYTHONPATH=src:scripts envs/geometry/bin/python scripts/v63_run.py --output results/v63_b2 --methods B2",
       "PYTHONPATH=src:scripts envs/geometry/bin/python scripts/v63_run.py --output results/v63_b3 --methods B3",
       "PYTHONPATH=src:scripts envs/geometry/bin/python scripts/v63_summarize.py",
       "```","",
       "三次启动使用各自的空目录。输入投影以只读方式暴露冻结名义模型、原始任务和允许的 CAD，"
       "历史候选池、历史最终轨迹和交付目录没有进入基线求解。"
       "汇总另行读取冻结 V6.2 的逐任务记录，并交叉校验原始参考文件散列与回放证据。"
       "完整私有记录包含原生输出、接触日志、FCL 查询、审核证书、Isaac 测量和 USD（如有实际回放）。"
       "公开文件仅含脚本、配置、标量、状态、散列和时间戳。","",
       "- `results/aggregate/v63/task_results.csv` 包含 648 条逐方法逐路径记录。",
       "- `results/aggregate/v63/comparison.csv`、`failure_reasons.csv` 与 `difficult_paths.csv` 支持论文表和诊断。",
       "- `results/aggregate/v63/timing_spans.csv`、`timing_modules.csv`、`timing_progress.csv` 与 `budget_counts.csv` 保存时间证据。",
       "- `results/aggregate/v63/summary.json` 保存批次范围、硬件、代码和输入身份。","",
       "既有项目回归测试为 28 通过、5 跳过。加入 V6.3 测试后，规划环境额外跳过依赖几何环境的测试模块。"
       "在几何环境实际执行的两项适配测试均通过，分别验证胶囊包含和原生关节路径采样。","",
    ])
    target=ROOT/"docs/V63_research_report.md"
    target.write_text("\n".join(lines),encoding="utf-8")


if __name__=="__main__":
    report()
