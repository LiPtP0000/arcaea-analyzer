# P5 剪枝候选

纯离线开发实验；不写入模型选择、服务或前端。沿用P2的610张开发谱及3×8歌曲/版本家族分组。详细顺序、选型容差、定义和限制先写入 `runs/p5-pruned-candidate/protocol.json`，之后才拟合。

遵守WSL资源限制，单线程串行执行：

```sh
src/arcaea/app/python.sh research/p5-pruned-candidate/pruned.py
src/arcaea/app/python.sh research/p5-pruned-candidate/report.py
src/arcaea/app/python.sh research/p5-pruned-candidate/validate.py
```

`intensity.py`仅新增绝对并行耦合强度。复用P4物理特征及P3训练器，移除dynamic Bonus、旧role_split及kinematic，撤回视觉sqrt。视觉列集合沿用P4 burst-only（scroll/occlusion），不顺带引入额外视觉特征。每折重新拟合瞬时门槛、尺度和节点。288个折模型完整保存；同特征配置仍分别保留对照名称，不能视为独立重复证据。

`final-candidate.json`是OOF结果包；`selection.json`指向所选24个折模型，未生成或切换生产模型。报告完整列出156张社区、454张仅官方谱的OOF预测与残差、十项支撑、全部对决以及两张完整Top20。

开发集选型不是独立确认；bootstrap未校正模型搜索。软件通过与八轴非零均不能证明物理尺度有效。
