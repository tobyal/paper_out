# 上游复用与工业修正

上游源文件没有直接打补丁。固定 commit、环境冻结、模型 hash 和工作树状态见 `results/environment/provenance.json`。主版本与论文提交版分离安装。

实际复用：IKFlowSolver 和官方条件流结构；IkfLitModel.ml_loss_fn 的 SoftFlow 训练；CppFlow Planner 潜变量/候选生成；原 DP 递推和 100/1000 惩罚；官方交替 LM、位姿残差和碰撞距离梯度接口；JRL FK、Klampt、胶囊距离内核。数值 IK 只用于具名 baseline/细化，没有冒充 CppFlow。

适配范围：

- `robot.py` 使用 link FK 保留末端固定法兰之前的真实关节坐标系，修正上游最后关节 Jacobian。未修改 FK 的物理参数来匹配验证结果。
- `upstream_adapter.py` 临时绑定差分语义：平移无周期，ABB 有界多圈关节保留物理差值，结束后恢复上游符号。DP 的平移缩放仍为原版 5 rad/m。`search.py` 另有阈值归一化实验实现，未偷偷替代本轮 DP。
- 限位 clamp 向内留 1e-6 的数值余量，以避免 float32 向外舍入；独立验证依然使用原限位，没有放宽判定。
- 每轮 LM 实测独立 Klampt FK、物理增量和限位；在显式启用碰撞的分支还查源网格。记录首次有效和最佳有效路径，超过预算的解不进入预算成功率。
- `collision.py` 只扩展多胶囊的 link 变换映射，距离与梯度仍调用 JRL 内核。当前代理假阳性严重，标为未验收。没有用禁用所有自碰撞对来伪造通过。
- 明确标注的 kinematics_debug 分支关闭碰撞，所有产物 industrial_success=false。正式配置门禁不允许将此模式当作工业验收。

确认的上游问题：当前版辅助函数将外轴绝对位置当成增量；原 DP 对所有关节模 2π；优化有效性检查没有完整限位检查；部分测试仍引用旧 API。直接上游 E0 保留原行为，独立复核负责揭示失败。

实验可追溯修正：E0 的 1mm 敏感性文件曾错误继承通用 vehicle_env 的 industrial_success 标志，已改为 false，所有原文件保存在 `.original.json`，数值未改，审计见 acceptance_scope_corrections.json。100k 消融的一个 B3 运行因数值入口去除无关模型加载而改变 RNG 初始化，已用历史一致初始化重跑为 run002，run001 未删除；所有方法统一按最新 run ID 汇总。

未完成事项：可信 TCP Jacobian/世界坐标的现场验证、各机器人正式外轴域接入、可用的完整碰撞代理、碰撞过滤训练、正式工业 anytime 比较与 STAMPEDE/TORM。当前训练循环是离线可恢复包装，不是对官方训练已收敛的声明。
