# P6 系统性离线实验

不修改生产选择、UI、求解器B、冻结标签或P2/P5参考产物。代码和所有新增折模型在独立目录；复用既有610谱快照和P5训练器，禁止打开集外输入。

在资源检查通过后串行执行：

```sh
src/arcaea/app/python.sh research/p6-systematic/reproduce.py
```

输出：`runs/p6-systematic/P6_REPORT.md`、`phase0_forensic_audit.md`、全套JSON/CSV、24折外层模型和内层模型。逐折缓存支持恢复；恢复仅用于中断，不自动重试优化失败。原始协议、补充边界协议及每个进程组记录同时保留。

原定A网格包含p=1零改动控制。若它最优，A3也是等价控制；另对最佳非平凡网格点做A3，并做整个A1/A2网格的joint Inner-CV。补充协议在补充拟合前写出。外层开发选型和bootstrap未做多重比较校正。

Ember若不在冻结610谱，只报告缺失，不能读取密封谱替代。视觉/技巧的“分值”指OOF定数贡献，不是UI雷达归一化刻度。高潮项是原爆发轴内部一个额外非负样条子项。非线性聚合展示原始ck；欧拉分解必须附epsilon余项，不能宣称平滑Lp一阶齐次。

分步运行：`forensic.py`，`run.py A`，`run.py nested`，`run.py supplement`，`run.py nested-density`，`run.py physical`，`run.py BC`，`run.py D`，`audit_models.py`，`p6_report.py`，`test_p6.py`。生产常规检查由`reproduce.py`最后串行执行，验证日志保留；公式入口只接受显式P6折模型，不进入生产路由。

每个新折用独立串行Python子进程，避免长进程中原生科学计算库的异常状态累积；失败即停，保留折日志，不自动重试。可用`reproduce.py --from-stage <阶段名>`在所有先前阶段通过后续跑。A3补充边界虽只有极小社区点估计收益，也按原准入规则核查其密度内置A2家族Inner-CV和D正反顺序；D若相对单B2没有区间明确的新增社区收益，优先简单的B2。
