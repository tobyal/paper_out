# 4.3 实验一　面向工业机器人运动链的生成模型训练有效性

**主要结论**　针对 ABB IRB4400/L10 与直线外轴组成的七自由度名义运动链进行 FK 合成数据训练后，IKFlow 更容易提供可由 LM 细化到验收精度的候选。K=1 时，Ours 的目标成功率为 70.5%，高于 Numerical 的 45.3% 和 Untrained 的 38.0%。K=175 时，各组已覆盖至少 999 个目标，此时有效候选数量最能体现训练差异。

## 结果表

每组用相同 1,000 个独立 FK 法兰目标。目标成功率为至少有 1 个有效逆解的目标数除以 1,000。候选有效率为 LM 后的有效候选数除以 1,000 × K，所有失败候选均保留在分母内。

| K | 方法 | 成功目标 / 总目标 | 目标成功率 | 有效候选 / 全部候选 | 候选有效率 | 每目标平均有效候选 |
|---:|---|---:|---:|---:|---:|---:|
| 1 | Numerical | 453 / 1,000 | 45.3% | 453 / 1,000 | 45.30% | 0.453 |
| 1 | Untrained | 380 / 1,000 | 38.0% | 380 / 1,000 | 38.00% | 0.380 |
| 1 | **Ours** | **705 / 1,000** | **70.5%** | **705 / 1,000** | **70.50%** | **0.705** |
| 10 | Numerical | 959 / 1,000 | 95.9% | 4,320 / 10,000 | 43.20% | 4.320 |
| 10 | Untrained | 944 / 1,000 | 94.4% | 3,710 / 10,000 | 37.10% | 3.710 |
| 10 | **Ours** | **997 / 1,000** | **99.7%** | **7,148 / 10,000** | **71.48%** | **7.148** |
| 175 | Numerical | 1,000 / 1,000 | 100.0% | 76,578 / 175,000 | 43.76% | 76.578 |
| 175 | Untrained | 999 / 1,000 | 99.9% | 63,917 / 175,000 | 36.52% | 63.917 |
| 175 | **Ours** | **1,000 / 1,000** | **100.0%** | **126,160 / 175,000** | **72.09%** | **126.160** |

[完整 CSV](../results/aggregate/sec43_exp1/training_effectiveness.csv) · [逐目标计数 CSV](../results/aggregate/sec43_exp1/valid_counts_by_target.csv) · [配对差异 CSV](../results/aggregate/sec43_exp1/paired_candidate_gains.csv)

## 对比图

![图 4(a) 不同候选数量下的目标成功率](../results/aggregate/sec43_exp1/Fig04a_target_success.png)

**图 4(a)　不同候选数量下的目标成功率。** 每个 K 值均使用同一批 1,000 个目标。[PDF](../results/aggregate/sec43_exp1/Fig04a_target_success.pdf) · [SVG](../results/aggregate/sec43_exp1/Fig04a_target_success.svg)

![图 4(b) 不同候选数量下的候选有效率](../results/aggregate/sec43_exp1/Fig04b_candidate_validity.png)

**图 4(b)　不同候选数量下的候选有效率。** 所有初值均执行相同的 15 次 LM。[PDF](../results/aggregate/sec43_exp1/Fig04b_candidate_validity.pdf) · [SVG](../results/aggregate/sec43_exp1/Fig04b_candidate_validity.svg)

## 有效冗余构型获取能力

K=1 时两个指标相等。Ours 相比同结构的 Untrained 提高 32.5 个百分点，相比均匀随机初值提高 25.2 个百分点。未训练网络在三个 K 下的候选有效率均低于均匀采样，说明此次观察到的优势依赖对目标运动链的训练。

K=10 时，Ours 相比 Numerical 多覆盖 38 个目标，却多获得 2,828 个有效候选。K=175 时，两者都覆盖 1,000 个目标，但 Ours 的候选有效率高 28.33 个百分点，总计多获得 49,582 个有效候选。与 Untrained 相比，Ours 高 35.57 个百分点，多获得 62,243 个有效候选。

按同一目标比较 K=175 的有效候选数，Ours 对 Numerical 有 993 个目标更多、2 个相同、5 个更少，对 Untrained 则在全部 1,000 个目标上更多。因此，增加的有效候选广泛分布在测试目标中。平均每个目标可供后续选择的有效候选从 76.578 个或 63.917 个增加到 126.160 个。

本实验按采样槽位计数，没有对相近关节解聚类或识别不同 IK 分支。上述证据支持相同采样预算下获取更多有效候选，不能直接推断独立逆解分支数量、无碰撞解数量或整条工业路径的成功率。结论限定在本次权重、种子及名义运动链。

## 权重来源与验收

- **Numerical** 直接复用 V3 的 `uniform_pose_LM`，初值在各关节限位内均匀采样。
- **Untrained** 原训练目录未保存第 0 步快照。沿用上轮按 `scripts/train_ikflow.py` 和实际训练清单重建的 seed 0 初始权重，网络与 Ours 一致，含 12 个 Glow 耦合块、隐藏宽度 512、8 维潜变量和 0.001 的 SoftFlow 噪声尺度。重建时两次初始化张量哈希相同，严格加载成功，优化更新次数为 0。来源为 `results/sec43_ikflow/seed0_init/best_weights.pkl`。不能与未保存的原始第 0 步快照进行逐字节比对。
- **Ours** 直接复用 V3 确认实验中 `abb_v2_capacity12_100k_seed0/best_weights.pkl` 的 `IKFlow_pose_LM` 记录。该模型训练使用 100,000 个目标运动链 FK 合成样本。

本次只用原版 `scripts/evaluate_ikflow.py` 在 NVIDIA RTX A6000 上重新运行 Untrained。V3 确认集的生成种子为 20261129，评测种子为 20261127。测试集与训练、验证及原测试分割之间的关节数组和位姿数组均无完全相同的行。所有组采用 15 次 LM、分块大小 4096 与相同的限位内缩量 10⁻⁶。依据 Klampt FK 计算法兰误差，要求位置误差 ≤ 0.1 mm、姿态误差 ≤ 0.1°，所有关节均在限位内。

逐一复核九组 LM 后的位姿误差、关节限位和有效掩码，合计 558,000 个候选。Untrained 的三个 K 各自生成的细化前、后数组与上轮六份对应记录逐元素一致。V3 两组的数组摘要与冻结记录一致。权重、数据、评测脚本及九组数组的 SHA-256 见 [provenance.json](../results/aggregate/sec43_exp1/provenance.json)。

## 复现

在授权服务器项目根目录执行下列命令。第一条脚本检测到已有输出时保留该输出，统计脚本复核归档。重绘两图仅需汇总 CSV、NumPy 和 Matplotlib。

```bash
CUDA_VISIBLE_DEVICES=3 bash scripts/sec43_exp1_run.sh
PYTHONPATH=src:scripts envs/planning/bin/python scripts/sec43_exp1_results.py
envs/paper/bin/python scripts/sec43_exp1_figures.py
```

新实验原始记录在 `results/sec43_exp1/`，统计与图件在 `results/aggregate/sec43_exp1/`。旧版综合图和本轮两幅单目标图分别保存，图号沿用论文的图 4 子图编号。
