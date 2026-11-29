# 双手解耦、节奏与纯轨迹 Arc 开发实验

沿用 P2 的610张开发谱及3 seeds×8 folds歌曲/版本家族分组。只用冻结的 B 接触/染色记录、既有视觉特征和开发谱根 timing 时钟。标签仅进入训练折损失与事后评价。新增子项定义见 `physical.py`；所有经验尺度、节点和Bonus门槛仍只在训练折拟合。

产物位于 `runs/p4-decoupling/`。不接入模型选择、服务或前端；没有本机冻结研究输入时，不作为产品测试前置条件。

遵守 WSL 资源检查后，串行执行：

```sh
src/arcaea/app/python.sh research/p4-decoupling/experiment.py extract
src/arcaea/app/python.sh research/p4-decoupling/experiment.py fit
src/arcaea/app/python.sh research/p4-decoupling/report.py
src/arcaea/app/python.sh research/p4-decoupling/test_physical.py
node --single-threaded research/p4-decoupling/verify_formulas.mjs
npm test
npm run test:research
npm run check:formulas
```

`experiment.py`复用上一轮拟合器，但拆开Arc特征、爆发/视觉sqrt及上段斜率惩罚。扫描协议先于拟合保存；参数变化应换目录。Bonus保留两个非负子项，合组常数折和子项常数折同时报告，避免瞬时项掩盖动态项失效。

本次保留两次中间证据：`runs/p4-pulse-proxy/`（未使用真实 timing 的局部脉冲诊断，未跑完，不参与最终比较），以及 `runs/p4-before-accent-neutrality/`（真实 timing，但未扣除均匀细分弱拍基准）。后者触发均匀重音与Arc采样边界两项机制负例修正，原因记录在最终目录 `amendment.json`；`recompute_rhythm.py` 是这一次修正的可复现入口。它保留旧目录，仅复用没有新版节奏和修复Arc的折；其余折全部重拟合。这些都是开发探索，不是独立确认性结果。

`test_physical.py`包含规整交替、均匀连打/均匀加重细分、休止过滤、异构Hold与点按、单手负例、镜像和时间平移；并检查每折训练尺度/节点、Bonus训练隔离、批量不变性、全量OOF贡献还原、非负单调性与独立AFF坐标隔离。

根 AFF timing 可能含滚速变拍，不能直接当作听觉重音真值。125ms接触采样和B路径插值也有限制。研究报告必须保留失败消融、区间与逐谱退步；软件测试通过不代表物理尺度已验证。
