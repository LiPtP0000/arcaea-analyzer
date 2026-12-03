# Sprint 2A Step 2A.1 验证记录

日期：2026-12-01。对比基线为本次修改前工作区的现有 build/current 引擎；源码工作区原有未提交修改未回退。两次四谱运行均使用 `--jobs 4 --threads-per-job 1` 和默认时间预算。时间受墙钟预算和并发调度影响，不能视为确定性性能保证。

## 验证

- `cmake --build build/native -j 4`：通过。
- `cmake --build build/current -j 4`：通过。
- `ctest --test-dir build/current --output-on-failure`：1/1 通过，包含新增 shiki、occupancy 授权和 dual-arc 证书回归。
- `PYTHONPATH=src pytest -q tests/execution/test_schedule.py tests/execution/test_corpus_runner_parallel.py`：43/43 通过（原 40 项加 3 项新回归）。
- model：16/16 通过。
- `npm test` 的 product 套件：两项测试类初始化因沙箱 socket 权限被拒绝而报错；单独 research 套件同样有一项 Unix socket 连接被拒绝，其余三项通过。没有申请或绕过权限。
- 四谱 runner 正常完成 4/4，无运行异常；退出码 1 表示未满足软件验收，并非全部清红线。

## 四谱对比

所有箭头均为修改前 → 修改后；seconds 是单谱全流程墙钟时间，externalRepair 单独列出。

| 谱面 | redLineClear | issues | pkC | seconds | externalRepair 秒 | fingerPolicy accepted / scope |
|---|---|---:|---:|---:|---:|---|
| testify:beyond | false → false | 138 → 145 | 4 → 4 | 58.33 → 30.39 | 29.42 → 0.00 | False / True → False / True |
| yourbestnightmare:beyond | false → false | 30 → 27 | 2 → 4 | 52.54 → 32.67 | 25.70 → 6.55 | False / True → False / True |
| heavensdoor:beyond | false → false | 9 → 56 | 4 → 2 | 50.36 → 51.91 | 23.41 → 25.37 | False / True → False / True |
| stasis:future | false → false | 12 → 37 | 2 → 2 | 48.12 → 19.33 | 20.73 → 0.00 | False / True → False / True |

## fingerPolicy 与限制

| 谱面 | Source scope | 同手几何 | E007 手分配 | 最终 accepted | 证书窗口旁路 |
|---|---|---|---|---|---|
| testify:beyond | True | True | False | False | True；窗口内 E001=124 |
| yourbestnightmare:beyond | True | True | True | False | False；窗口内 E001=— |
| heavensdoor:beyond | True | True | False | False | False；窗口内 E001=— |
| stasis:future | True | True | True | False | True；窗口内 E001=31 |

- 四谱均未清红线，不能据软件测试通过宣布模型或布局有效。testify、heavensdoor、stasis 的问题数较基线上升。
- testify 与 stasis 命中证书窗口旁路，externalRepair 接近 0；yourbestnightmare 使用一次快速验证；heavensdoor 未命中旁路/快速验证条件，外部修复仍约 25 秒。
- Search failure 仍不是多指必要性证据。额外触点必须由 Source 证书及 quota 授权，ergonomic 额外触点仅限拇指；未获接纳的多指候选保留为诊断。
- shiki 使用 margin.spatialRadiusFraction 的 0.90 inset，合并信息记录在 fingerPolicy.shikiMacroCells。
- single-hand-dual-arc 证书登记父证书、局部窗口、Source、连续分离上界、ownerLimitPerColor=1 和局部 E007 豁免资格；全局 E007 规则未放宽，当前 carrier 仍按 Arc 颜色选择合法手。
- historicalContacts=false、frozenOutputFallback=false、legacyEndpointDiagnostics=false 保持不变；没有 Git 写命令，没有修改 models/、冻结 P13 产物或前端代码。
- 四谱临时产物 `/tmp/mf-smoke` 在汇总后删除。
