# P7A 只读审计脚本

报告位于 `runs/p7a-solver-b-audit/`，主报告已列复现命令、口径和文件索引。

- `audit.py`：冻结610谱动作、三桶、单音流、物量/峰率/精确占用与15切片。
- `technique_audit.py`：复现已有B2-rate输入，分解技巧尾部几何；不拟合。
- `export_source_slices.py`：同窗原始物件和持续carry-in对账。
- `source_index.py`：当前源码函数/评分表达式位置与规则内容副本，无哈希。
- `verify_aff.py`：610份AFF原目标语义复验（含仓库外符号链接），核对源时刻/末时刻及非Sky位置。
- `report.py`：从产物渲染报告，保留本次用户提供的Designant交互/RLRL人工说明。
- `test_audit.py` / `verify.py`：定义检查和全库产物/写边界/既有文件元数据验证。

用 `python3 -B`、`OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1` 串行运行。脚本审计钩子拒绝专属目录之外的写打开，不导入训练入口，不调用求解器，不写已有共享缓存。所有“受限”是沿用B此前姿态的条件诊断，不是全局不可避免性结论。

首轮独立AFF扫描曾误把原语句序号当Source.sourceIndex，断言立即失败；修正为按真实canonical_events内容序映射后，610谱逐项对账。P3整数微秒中点与P6实数中点的最大几何差约1e−8，几何比对容差显式设1e−6；最终门控标量仍按1e−8核对既有缓存。未发生OOM或无响应，所有重跑均在前次进程已退出后串行启动。
