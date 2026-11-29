# 模型 A：十项需求体系开发实验

这是独立研究入口，不接入当前模型选择、服务启动或线上八维 UI。源代码留在本目录，逐谱特征、模型、24 折预测、JSON/CSV 和报告写入 `runs/p3-axis-rebuild/`。

需要已完成的本机 P2 研究数据：`runs/p2-xray-joint/`、`runs/a-from-b-20261128/` 及其引用的 610 张开发谱冻结 B/视觉缓存。当前入口有意复用 P2 的冻结拟合依赖，不能拿到任意语料上直接训练。没有这些本机研究输入时不要把它作为产品测试或服务依赖。

先遵守 WSL 资源检查；所有步骤用项目 Python 包装器，串行执行：

```sh
src/arcaea/app/python.sh research/ten-domain-rebuild/rebuild.py extract
src/arcaea/app/python.sh research/ten-domain-rebuild/micro.py
src/arcaea/app/python.sh research/ten-domain-rebuild/rebuild.py fit
src/arcaea/app/python.sh research/ten-domain-rebuild/followup.py
src/arcaea/app/python.sh research/ten-domain-rebuild/refine.py
src/arcaea/app/python.sh research/ten-domain-rebuild/refine.py --boundary
src/arcaea/app/python.sh research/ten-domain-rebuild/verify.py
src/arcaea/app/python.sh research/ten-domain-rebuild/test_rebuild.py
src/arcaea/app/python.sh research/ten-domain-rebuild/report.py
```

`protocol.json` 是初轮扫描；`followup-protocol.json`、`refinement-protocol.json` 分别记录看到前一轮结果后声明的追加探索。不得把开发集扫描写成独立确认性检验。折模型可续跑，原协议发生变化时必须换实验目录，不能用旧缓存覆盖新配置。

外置综合密度归组输入率与双指占用两个物量子项；外置 Bonus 的瞬时与动态子项单列拟合或明确合并。其余为爆发、耐力、纯定位、技巧、Arc 控制、协调、节奏、视觉。所有项只经非负单调分段曲线相加；均衡采用软约束，不强制八轴等权。尺度、节点、稀疏门槛只由训练折计算。

`verify.py` 重新计算全量 B/视觉特征与帧缓存，并检查歌曲组、贡献对账、镜像、时间平移、独立 AFF 坐标及数值约束。已完成且特征未变时可用 `--models-only` 补验追加折，复用本次全量复现证据；算法变了必须完整重验。

`report.py` 输出指标和 3,000 次配对歌曲组 bootstrap 区间、相邻步骤消融、十组支撑、底层子项支撑、Top 15 四组、标志谱和 Pareto 图。零跨度与整轴常数分别报告，避免稀疏 Bonus 的 P95 为零掩盖少数真实非零样本。

所有开发硬闸门通过之前，不改 `models/active.json`、发布模型、八维图表或外置指标界面。根公式目录仅增加显式研究条目，默认路由不变。即使软件检查通过，也不能据此宣称人类技巧或多指需求已获得独立有效性证据。
