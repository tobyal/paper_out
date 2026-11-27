# 当前进度：V3 Industrial Nominal Simulation

2026-11-28：当前以 V3 为准。规划实现已冻结并推送 `research/v3`，提交 `9aef1b1`。R12 seed 0 探索已完成：V2 21/24、分块 DP 21/24、TCP 21/24、有界 SO(3) 22/24、修复数值连续基线 20/24。独立成对网格实验 21/24→22/24；W005 同一加密 q 的 Klampt、FCL、Isaac 验证已完成。23 项测试通过。

实际运行：NLL 继续训练至 100k；FK 一致性扩展训练 10k；冻结 CppFlow 全 162 条 seed 1。数值全 162 条初批受 GPU1 外部负载影响，已保留并排除最终对比；同卡串行重跑排在 CppFlow 确认批之后。不要重复启动已有训练或并发争用同一卡。详见 [V3 报告](V3_research_report.md)及 [协议](V3_experiment_protocol.md)。执行中状态与完整私有证据在 `results/v3/`、`checkpoints/abb_v3_*`。

V3 恢复使用原冻结目录 `results/v3/code_confirm` 和原参数运行 `scripts/v3_batch.py --resume`，脚本核对模型、任务、代码哈希。训练各自 `--resume`，不要改写 V2 目录。公开汇总入口为 `scripts/aggregate_v3.py`；它分开列队列、失败、未完成及资源排除，不合并为总成功率。

## V2 历史记录

更新时间：2026-11-28。用户已明确采用 V2，当前尚未完成项目全部验收。最新结果见 `v2_experiment_report.md`。

| Phase | 当前状态 | 已保存的真实工作 |
|---|---|---|
| 0 环境/上游 | 已有证据复用 | 固定官方提交、150 次上游运行及原测试失败保留 |
| 1 数据 | 已执行 | 162 个原始窗口；三种统一工具偏移场景；每场景 162×3 点真实可达性筛查 |
| 2 名义模型 | 先导可用 | 工站理论零位、显式变换、各机器人外轴域；跨库及 Isaac FK 检查 |
| 3 数值基线 | 已执行先导 | 原始路径固定/自由轴数值 IK；保留失败，不冒充 CppFlow |
| 4 IKFlow | 已训练，未验收 | 100k 数据、12 块模型 20,000 步；约定诊断及 heldout K=1/10/175 评估 |
| 5 CppFlow | 名义先导闭环 | 官方流采样→DP→交替 LM；三任务/三种子模块、外轴和阻尼对照 |
| 6 Isaac | 位姿通过，碰撞未验收 | R12_W001 法兰代理 98 点；R12_W009 全局 0.59 m 名义偏移 151 点；源网格/PhysX 分开记录 |
| 7 统计/报告 | 先导统计 | 所有运行、失败、协议、CSV/JSON、真实图表与报告 |

必须保留的限制：原始网络姿态误差仍大；零工具偏移 R12_W001 与源车体网格相交；没有整站无碰撞或现场标定结论。最终数字以 V2 报告和 `results/aggregate/industrial_nominal_v2/research_summary.json` 为准。

恢复命令：

```bash
envs/planning/bin/python scripts/run_pipeline.py --scope industrial_nominal --stage 2 5 6 7 --window R12_W001 --lm-damping 0.001 --gpu 1 --output-root results/industrial_nominal/pipeline_batch --resume
envs/planning/bin/python scripts/benchmark_nominal.py --checkpoint-root checkpoints/abb_v2_capacity12_100k_seed0 --output-root results/industrial_nominal/ablation_capacity12 --methods A_flow B_flow_DP C_flow_LM CppFlow --resume
envs/planning/bin/python scripts/aggregate_nominal.py
envs/planning/bin/python scripts/write_v2_report.py
```

Isaac 使用 GPU0，项目回放通过文件锁串行，避免共用安装缓存的并发问题。保留原生退出超时日志，并明确记录 batch-exit 绕过 Kit 清理的方式，位姿通过不能掩盖进程失败。原始资产、私有站位配置、权重和完整数据只存本机/服务器；Git 发布代码及汇总报告。

## V1 历史记录（以下不是当前名义实验状态）

更新时间：2026-11-27T23:55:47+08:00。本地镜像与远程执行路径见 README。

| Phase | 正式状态 | 已执行的真实工作 |
|---|---|---|
| 0 环境/上游 | PARTIAL | 150 次当前版运行；3 个论文版本原案例；保留原测试失败 |
| 1 数据预处理 | PASSED | 21 资产 hash；162 窗口、535 原目标、5796 采样点；2 窗口明确排除 |
| 2 机器人 | BLOCKED | 名义 URDF/CAD；100 组跨库 FK；Jacobian 修复及测试；现场标定缺失 |
| 3 固定轴基线 | BLOCKED | 合成固定/自由数值基线已运行；真实任务缺 TCP/WObj/外轴标定 |
| 4 IKFlow | BLOCKED | 两轮真实调试训练和 heldout 评估；未碰撞过滤/收敛验收 |
| 5 工业 CppFlow | BLOCKED | 真实三模块调试、基线/消融；正式任务级坐标/搜索域/碰撞尚未完成 |
| 6 Isaac Sim | BLOCKED | 七轴实测 FK、79 点加密回放、实际 collider 查询；碰撞验收不通过 |
| 7 统计/论文 | PARTIAL | 全部任务账本、真实 CSV/图表/报告；正式工业实验运行数 0 |

当前项目测试 17 passed；上游失败未隐藏。正式项目完成标志为 false。

恢复入口：`envs/planning/bin/python -m industrial_cppflow.cli run_pipeline --from-stage 1 --profile full --resume --gpu 2`。已完成训练请求使用原步数+`--resume`会跳过，不重复计算。各独立实际入口见 README。

详见 experiment_report.md、blockers.md、limitations.md。所有研究数据/原始工站资产均仅保存在用户本机和指定服务器，未公开上传。
