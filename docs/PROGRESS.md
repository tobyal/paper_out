# 当前进度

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
