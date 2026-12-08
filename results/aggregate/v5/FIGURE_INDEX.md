# V5 论文补充图表

数据日期：2026-12-09。全部 162 条独立工艺窗口进入实验；141 条最终通过，21 条失败保留。图由 `scripts/v5_figures.py` 从保存汇总及实际 Isaac 测量生成，PNG 为 600 dpi，另有 PDF/SVG。前版冻结图表保持不变。

| 图 | 内容和分母 | 文件 |
| --- | --- | --- |
| V5_coverage | 各机器人初始离散成功、主配置 20 mm 几何通过、最终几何及仿真通过。最终包括 137 条 Flow 与 4 条数值救援，不能全归为单一 CppFlow 成功。 | [PNG](V5_coverage.png) / [PDF](V5_coverage.pdf) / [SVG](V5_coverage.svg) |
| V5_clearance_sensitivity | 全部 162 条初始路径在 0/5/10/20 mm 下综合接受 136/135/134/125 条；未通过规划的输出不回填为成功。 | [PNG](V5_clearance_sensitivity.png) / [PDF](V5_clearance_sensitivity.pdf) / [SVG](V5_clearance_sensitivity.svg) |
| V5_tcp_validation | 141 条最终路径的实际 Isaac 最大 TCP 误差及命令状态数；红线为 0.1 mm/0.1°。10,622 为最终状态总数。 | [PNG](V5_tcp_validation.png) / [PDF](V5_tcp_validation.pdf) / [SVG](V5_tcp_validation.svg) |

完整表：[任务结果](task_results.csv)、[各机器人](robot_results.csv)、[间距敏感性](clearance_sensitivity.csv)、[逐次尝试](all_attempts.csv)、[初始诊断](initial_diagnostics.csv)、[逐次诊断](attempt_diagnostics.csv)、[初始几何审计](initial_geometry_audit.csv)、[在线耗时](planning_timing.csv)、[阶段实际耗时](stage_runtime.csv)、[146 次版本回放](simulation_attempts.csv)。

各阶段耗时边界和实际失败解释见 [研究报告](../../../docs/V5_research_report.md)。数值救援是困难子集的额外求解，不能作为全量算法公平对比。横轴命令状态序号/数量不是生产时间；视频 10 fps 仅用于显示。

141 份逐任务误差曲线位于私有 `results/v5/error_curves`。每台机器人选最终状态数最多的路径进行代表复演：R11_W050、R12_W005、R21_W030、R22_W008；实际 MP4、USD、命令、参考与测量仅存授权服务器/本机。公开目录不含 CAD 或派生工业几何。

三张公开 PNG 已逐图检查。四个视频完成全帧解码计数、首/中/末帧目视核对，未声称逐帧人工审阅。证据核验摘要见 [verification.json](verification.json)。名义 20 mm 不是现场安全裕量，验证范围不包含动力学、多机器人或窗口间过渡。
