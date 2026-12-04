**表4 原网格配置性能（seed 1，计时不含新增间距修正及独立审计）**

| 原网格方法 | 通过数/33 | 共同成功 TTV 中位数/s |
| --- | --- | --- |
| 生成式规划＋事后检查 | 26/33 | — |
| 生成式规划＋网格反馈 | 31/33 | 1.696 |
| 数值候选＋网格反馈 | 31/33 | 2.402 |

数据来源：`results/paper_final_v3/E4_pass_rates.csv`；`results/paper_final_v3/E4_paired_runtime.csv`；`results/aggregate/v4/collision_tasks.csv`。
