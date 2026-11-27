# 实验交付报告

生成时间：2026-11-27T23:55:47+08:00。主执行目录：`ubuntuA6000:/mnt/sda/ubuntu/lkx/papers/paper_out/industrial_cppflow`。

**研究方向未改变，正式工业验收尚未完成。** 已执行真实复现、训练、规划联调和 Isaac 回放；现有资料不足以可靠完成 162 条现场轨迹的坐标/工具/碰撞验收。正式工业求解次数为 0，不能将以下合成结果计入工业成功率。

## 原始数据与正式任务覆盖

21 个原始资产的本地/远程 SHA256 一致。独立解析四个 RAPID 模块并与分析包交叉核对：162 条常规工艺窗口，535 个原始工艺目标，5796 个 5mm/2° 采样点，总弦长 27.239335509m。R11_W056、R21_W028 因混合工艺语义明确排除，未重新编号。

`results/industrial/task_status.csv` 登记全部 162 条任务；`planned_runs.csv` 登记 25920 个预定组合，全部因缺标定而 BLOCKED，不能把这些条目报成已经运行。pilot 顺序保留 R12_W009、R12_W014、R12_W016，再扩展 R12 和全量。

## 官方复现

| 集合 | 实际运行 | 独立通过 | 独立失败 |
|---|---:|---:|---:|
| official_standard | 130 | 102 | 28 |
| legacy_rot_yz | 20 | 19 | 1 |

标准集合为当前官方 13 案例×10 种子，另保留旧 rot_yz 变体。每次都有目标/关节/FK 路径、碰撞复核、配置、计时和日志。失败条件计数（可重叠）：{'self_collision': 4, 'limits': 7, 'environment_collision': 22}。`upstream_failures.csv` 单独列出限位超出量，保留严格判定，不暗中放宽浮点边界。

另在 Python3.8.19/PyTorch2.3.0 环境直接执行论文提交版本的 panda__1cube、fetch__hello、fetch_arm__circle，原日志在 `results/E0/paper_original`；这些日志中的上游有效标志未冒充本项目独立完整验收。

上游当前版原测试：11 passed / 9 failed / 4 collection errors；论文提交版：13 passed / 4 failed / 3 collection errors。当前项目测试：17 passed。所有失败原日志保留。

最初部分 E0 计时受到同 GPU 的 Isaac 检查干扰；wrapper 首解时间是返回解加独立验证的保守时间。不能把这些数据直接当作论文级速度优势。

## 模型、训练及独立 IK

基于 ABB 文档和原始 STEP 得到明确标注假设的七轴 URDF，导出七个 link-local STL。100 组 NumPy/JRL/Klampt FK 一致；发现并修复 JRL 末端固定法兰导致的 Jacobian 错位，修正后最大元素差约 4.5e-7。它们不证明现场标定正确。

| 真实训练运行 | 步数 | 训练秒数 | 最佳验证 NLL |
|---|---:|---:|---:|
| abb_debug_100k_seed0 | 10000 | 762.084 | -14.843042 |
| abb_debug_10k_seed0 | 2000 | 86.945 | -11.454856 |

官方 IKFlow/SoftFlow 网络真实训练，保存权重、优化器/调度器/RNG、数据和损失。采用 6 blocks、512 宽度、8 维 latent；各有 1k 验证和 1k 独立测试。当前未碰撞过滤、未收敛验收。100k 运行的原始 flow 输出未达到主精度标准，不应宣布训练完成。

独立评估比较 raw flow、flow+官方 pose LM、uniform+相同 LM，各使用 K=1/10/175；详见 `results/aggregate/e1_heldout.csv`。同目标可行率与候选可行率分开报告，数值细化的贡献不归给网络。K=175 时至少一个可行候选并不意味着全部候选有效，更不意味着路径连续或无碰撞。

## CppFlow 适配与合成对比

复用官方同路径潜变量、IKFlow、原 DP 递推与交替 LM，保留限位/碰撞惩罚和增广入口。工业差分不对外轴或有界多圈关节模 2π；保留上游 5 rad/m 平移缩放。独立检查每个 LM 解并保留预算内最佳有效解。B0/B1 普通数值 IK 与 CppFlow 分开实现、命名和统计。

以下每套为 3 条**合成 FK 路径**×3 个固定种子、K=175 单轮受控消融，碰撞显式关闭，非正式工业实验。B0 固定轴搜索空间不同。

| 权重/数据组 | 方法 | 通过/实际运行 |
|---|---|---:|
| ablation_100k | A_flow | 0/9 |
| ablation_100k | B0_fixed | 9/9 |
| ablation_100k | B1_numeric | 9/9 |
| ablation_100k | B2_numeric_DP | 0/9 |
| ablation_100k | B3_numeric_DP_LM | 9/9 |
| ablation_100k | B_flow_DP | 0/9 |
| ablation_100k | C_flow_LM | 2/9 |
| ablation_100k | CppFlow | 2/9 |
| ablation_10k | A_flow | 0/9 |
| ablation_10k | B0_fixed | 9/9 |
| ablation_10k | B1_numeric | 9/9 |
| ablation_10k | B2_numeric_DP | 0/9 |
| ablation_10k | B3_numeric_DP_LM | 9/9 |
| ablation_10k | B_flow_DP | 0/9 |
| ablation_10k | C_flow_LM | 5/9 |
| ablation_10k | CppFlow | 1/9 |

所有失败保留。100k 组 fixture2/B3/seed2 有一次重新运行，用于恢复与历史比较一致的 RNG 初始化；run001 保留，汇总选 run002，未按成功与否挑选。其余汇总同样选择同实验/任务/方法/种子的最新 run ID，完整历史在 runs.csv。

## 实际 Isaac Sim 与碰撞结果

已在实际 Isaac Sim 6.0.1-rc.7 导入七轴 articulation，修复空轨道根导致外轴被错误固定的导入连接。100 组配置的独立实测法兰最大位置差 0.004361mm。

一条通过运动学判定的合成 CppFlow 路径由 50 点加密为 79 点（外轴≤2mm、转轴≤0.5°），实际读取 articulation world pose：与规划 FK 最大位置差 0.002148948mm；相对目标插值最大位置误差 0.021643679mm、姿态误差 0.001401719°。**位姿一致通过，不等于场景验收通过。**

已实际发现 7 个 collider mesh，PhysX 凸近似 overlap 查询在 79/79 个状态检测到非相邻重叠，因此不能报告这条路径碰撞验证通过。查询是凸近似，最小间隙 unavailable。单胶囊和 84 个多胶囊代理的假阳性也过高，均未验收；没有禁用这些碰撞对来换取成功。

独立接口回归已实际验证：已知重叠命中、远离不命中、移动后旧位置清空和新位置命中。车架/底盘/车门/PVC/枪体均已从 OBJ 转换，保存源 hash、包围盒、单位假设和 LOD/局部代理候选；车身实际场景截图已保存。视觉资产不等于可靠 collider。

## 交付与下一步

主要证据：`results/aggregate/*.csv`、PNG/PDF 图、`checkpoints/*`、`results/isaac_replay`、`results/isaac_station`、`assets`、`results/environment`。完整复现命令见 README；参数/环境/代码/权重 hash 在 manifest 与 provenance 中。训练恢复和数据恢复实际测试过。

最需要补充的是四台机器人和外轴的完整控制器备份，以及三个 ECCO 工具的标定/安装记录。补齐后仍需正式模型核验、任务级坐标与外轴域接入、碰撞代理改进、碰撞过滤训练和完整工业 E2–E5。详细限制见 `limitations.md`，缺失参数见 `blockers.md`。**不能将本次交付称为全部 Phase 0–7 完成。**
