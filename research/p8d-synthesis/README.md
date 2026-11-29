# P8D 发布适配

本次发布采用本机已完成 P8D 实验的终审选型：M18-dual 特征、分段线性样条及 L-all-cal-2x-d0.40 归一化 pseudo-Huber 损失。完整实验报告保留在本机 `runs/p8d-synthesis/P8D_REPORT.md`。

`src/arcaea/model/p8d_fit.py` 保留该实验的目标函数、官方衰减校准和 KKT 检查。`src/arcaea/app/prepare_p8d.py` 读取已冻结 P5/P6/P8D 特征，固定已选规格，在610张开发谱上重新拟合一次。它不重新选型、不运行 B、不读取118张排除谱，也不自动更改 `models/active.json`。

```sh
src/arcaea/app/python.sh src/arcaea/app/prepare_p8d.py --version <新模型ID>
```

准备后审阅模型与本机冻结快照；显式选择模型后运行 `./analyzer pages --export-data` 导出公开页面快照。常数、尺度、节点、系数和雷达分位均写入所选模型，运行路径不固定版本号。

开发 OOF 指标不是全量重拟合准确率，也不是独立封存集确认。发布保留这一局限；`publicationEligible: false` 不因软件检查而改成科学有效性结论。

新模型只保证全谱项贡献对账。谱段保留原 B 的 Source/contact/judgment 证据，逐段贡献尚未分配，不沿用旧 A 的段落分数。
