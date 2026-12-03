# V4.2 小范围碰撞研究记录

2026-12-04 用户要求在 V4.1 和碰撞专项核查基础上，复用已有 33 条任务，定位实际相交与漏检，必要时修正模型/检测并评估间距约束。保留 V4.1，不训练网络、不重跑 162 条运动学实验。工业资产及私有派生数据继续留在授权本机/服务器。

起点为 Git `bba86cf`。既有专项核查的 mesh-off 确有 link_4/frame 相交；对应图示 mesh-on 采样节点未见表面相交。但完全包含、全 33 条路径及节点间运动尚未完整检查。因此先检查 seed 1 的 33 条 Flow mesh-on 及同任务 33 条数值 mesh-on 保存结果，包含原失败，源路径按 V4 汇总哈希核对。

预先选定环境间距 0/5/10/20 mm 做保存路径敏感性统计，20 mm 为拟评价的 V4.2 名义算法间距，不代表真实安全裕量或 CAD 精度界。源网格与当前显示 LOD 分别检查，机器人自相交维持非相邻对；不挪动、隐藏或修补原几何。必要时仅重选已有候选并执行原 DP/LM，记录复用计算和新增计算，不能称为同机重新测得的完整求解时间。

节点间使用线性关节插值。各连杆点位移上界由关节变化、URDF 下游平移长度和实际网格顶点最大半径给出；自碰撞对去除共同祖先刚体运动。距离减去区间最大位移，若不能确认则二分，深度上限仍不确定则不通过。此为浮点计算下的所建模表面间距检查，不替代现场或全工站认证。额外对连通分量做双向五射线包含诊断；开放/非流形分量和歧义明确保留，不把车厢开口填成实体。

新证据在 `results/v42`，公开标量汇总另存 `results/aggregate/v42`。旧图、旧路径、失败及 V4.1 表格均不覆盖。

完成记录：Flow/数值 66 份原保存路径均已核查，Flow 四条低于 20 mm 的路径（R12_W002/W018/W019、R22_W024）复用原池重规划，其余直接复用。最终两方法均 31/33；W023/W024 保留失败。新四条共 238 个加密状态的 FCL/包含/Isaac 验证通过。详见 `V42_collision_report.md` 和 `results/aggregate/v42/summary.json`。

首次 R22 精确距离区间验收在 50 s 新增预算内超时，保留 `replan20` 与 `code_initial`；阈值查询版 `replan20_fast` 接受相同 q，约 7.64 s。R12_W018/W019 在 `replan20_remaining`。第一次包含运行的拼写错误及副本留在 `containment_numeric`、`code_containment_a`，最终使用 `containment_numeric_b`。两处开放网格射线歧义另存 `containment_resolutions.json`，由完整分量的支撑平面分离证明排除，未修改原射线记录。

复现/恢复入口（远程项目根目录；已有成功产物应先复用）：

```bash
PYTHONPATH=src envs/geometry/bin/python scripts/v42_audit.py --method flow --output results/v42/audit_flow
PYTHONPATH=src envs/geometry/bin/python scripts/v42_audit.py --method numeric --output results/v42/audit_numeric
# 新条件或新实现使用新的输出目录；原始全部三角面查询和包含诊断有较高离线成本。
CUDA_VISIBLE_DEVICES=3 OMP_NUM_THREADS=4 PYTHONPATH=src envs/planning/bin/python scripts/v42_replan.py --keys flow_R12_W002 flow_R22_W024 --output results/v42/replan20_fast
CUDA_VISIBLE_DEVICES=2 OMP_NUM_THREADS=4 PYTHONPATH=src envs/planning/bin/python scripts/v42_replan.py --keys flow_R12_W018 flow_R12_W019 --output results/v42/replan20_remaining
PYTHONPATH=src envs/planning/bin/python scripts/analyze_v42.py
```

脚本和数据身份保存在各目录 manifest/summary/metrics 中；包含需已有专项拓扑缓存。初始 source/LOD 几何加载、独立精确审计、包含和 Isaac 初始化不计为缓存候选修复的在线时间，原日志完整保留。Isaac 完成项恢复检查实际跳过四例，账本 SHA256 前后一致。
