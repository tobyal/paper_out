# 中文期刊投稿图表冻结记录

日期：2026-12-04。依据用户采用的五章写作框架及8图任务书，V4.2研究数据不变。本轮仅合并、精简、重排已有图形和保存统计，下一阶段为论文撰写。

正文为8张图、5张表。图1合并原场景与运动学图；图2由230 mm高压缩至157 mm，保留两种分别评价的模式、两项贡献、保存池复用与失败不放行逻辑；图3保持原阶梯数据和布局，只移动2.5 s注释；图4与图8的6个格式文件逐字节复用。图5保留0–2.5 s的三项真实观测，首次成功后停止；图6只调整阈值和数值标注；图7采用R12_W005与R12_W002的两行同节点对照。

五表依次为数据集、162条运动学性能、44次共同成功优化质量、原33条网格性能、四条新路径仿真验证。原网格耗时未重命名为V4.2完整耗时；图6原节点区间下界与表5加密路径下界分开，R12_W018分别为99.562和104.585 mm。图8保留R11旧418状态和R22新144状态，不混用旧153状态。

8张图各有PDF、SVG、600 dpi PNG，共24个格式文件。所有PDF已渲染并逐页检查；字体嵌入、画布尺寸、SVG文字、PNG dpi、源文件和实际保存构型身份已核对。261份输入和48份V3原图文件哈希不变；5表已从保存清单/CSV核对。最初核验清单的自引用错误已修正，失败日志留在私有review目录，不涉及图像或实验数据修改。

- [正文图号、中文图注及来源](../results/paper_submission_8fig/FIGURE_INDEX.md)
- [五张正文表与CSV](../results/paper_submission_8fig/TABLE_INDEX.md)
- [完整历史图与补充证据](../results/paper_submission_8fig/SUPPLEMENTARY_INDEX.md)
- [冻结文件清单](../results/paper_submission_8fig/FREEZE_MANIFEST.json)

私有8页合订本为 `results/paper_submission_8fig_private/PAPER_SUBMISSION_8_FIGURES.pdf`，图1/7/8及完整来源清单保存在同一私有目录。本机 `paper/ori/main.md` 为五章写作入口，旧正文已备份，原16组图继续保留。文献创新性核对、英文摘要和正式期刊模板属于接下来的文字写作阶段。

复现与核验代码为 `scripts/paper_submission_8fig.py`、`scripts/verify_submission_8fig.py`、`scripts/package_submission_8fig.py`。冻结后默认直接使用成品；只有明确要求改图时才在新输出版本运行重建。没有训练、重新规划、增加实验、改变实际关节路径、修改几何、补造曲线或重渲染CAD。
