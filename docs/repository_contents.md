# Git 仓库范围

目标仓库：<https://github.com/tobyal/paper_out>。本仓库从用户指定的远程服务器提交，使用服务器已有 Git 身份和认证。

仓库包含项目源码、脚本、测试、配置、开发任务书、实验报告、进度/限制说明、汇总 CSV/JSON、论文图表，以及环境冻结和代表性测试记录。官方 CppFlow、IKFlow、JRL 的当前复现版与论文版通过六个固定 commit 的 Git 子模块引用，保留各上游许可证。

```bash
git clone --recurse-submodules https://github.com/tobyal/paper_out.git
cd paper_out
# 已经克隆但未取得上游代码时：
git submodule update --init --recursive
```

原始工业数据、处理后的实际工艺轨迹、CAD/网格/USD、训练数据和权重、运行环境、完整逐次运行目录及交付压缩包不提交到公开仓库。这些仍保存在服务器 `/mnt/sda/ubuntu/lkx/papers/paper_out/industrial_cppflow` 及已有本地镜像中。公开汇总表不意味着底层私有输入已公开；README 中依赖这些输入的命令应在具有原始资料的执行环境运行。

当前实验结论以 [V3 研究报告](V3_research_report.md)、[V3 协议](V3_experiment_protocol.md)和 [当前进度](PROGRESS.md)为准。V3 已完成原始工业路径的名义仿真实验；`experiment_report.md` 和 `v2_experiment_report.md` 保留前两轮历史判定。名义仿真不等于现场标定、完整工站安全或生产验收。发布代码不会改变任何实验判定。
