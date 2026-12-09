# GitHub Pages 静态分析站点

目标地址：`https://liptp0000.github.io/arcaea-analyzer/`。

页面直接加载随站点发布的分析快照，无需连接面板、隧道或运行中的本机后端。本机关机后仍可搜索、筛选、查看预测、雷达图、敏感度趋势、逐段解释、带手序的 2D 谱面和公式。上传新 AFF 并现场分析仍使用本机服务。

## 更新本机分析数据

```sh
./analyzer pages --export-data
npm run check:pages
```

导出读取 `models/active.json` 选择的模型和冻结产物，以及 `config/frontend-a.json` 指向的本机曲库数据库。数据库以只读方式打开。2D 谱面使用 `config/app.json` 指向的原生解析器和已冻结的回放。缺少解析器时可运行 `./analyzer build`。只更新页面资源时运行 `npm run build:pages`，复用已导出的数据。

`public/pages-data/` 是允许公开并随源码提交的展示快照，包含：

- 模型参数、公式、曲库、分组趋势和导出时间。
- 各谱面的预测 JSON 与压缩的逐段解释 `.json.gz`，切换谱面时按需加载；浏览器通过 `DecompressionStream` 解压。
- 各谱面和模式的压缩绘图数据，包含可下载的谱面几何、节拍与手序标注。进入谱面视图附近时加载。
- 缺失值保留为 null，预测与逐段贡献继续使用现有模型的对账检查。

不复制原始 AFF、数据库、完整 runs 或 runtime 目录。本机产物路径在导出时移除。公开站点的 JSON 和压缩解释均可下载；停止本机服务不会撤回已发布的快照。页面显示的是导出时间对应的结果，更新后需要重新导出、提交并部署。

导出串行执行，在 `public/.pages-data-staging/` 完成后才替换公开快照；失败保留 staging 供排查。确认导出进程已退出后，将失败 staging 移到本机 runtime 目录，再修复并重试。

### 用双视图验收批次更新预测

将 `run_dir` 设为已完成的全库求解目录。用已验收的实际接触重新提取谱面负荷，再使用 `config/frontend-a.json` 选择的单调换算器计算定数。

```sh
src/arcaea/app/python.sh research/selected-plan/stage.py "$run_dir" --output "$run_dir/model-inputs"
src/arcaea/app/python.sh research/selected-plan/score.py "$run_dir/model-inputs/inputs.json" "$run_dir/predictions.json"
```

将 `executionInputs` 指向本次 `inputs.json`，将 `executionAnalysis.predictions` 指向同一批次的预测文件，再导出静态数据。换算器沿用已训练的参数。原谱和异象都有各自的手序和预测，官方差值只为原谱显示。AFF 独立需求指数和冻结模型的雷达图沿用各自的数据。

## 自动部署

将源码及 `public/pages-data/` 推送到 `main` 或 `publish` 分支。工作流使用系统 Python 构建 `dist/pages/`，无需模型运行环境。它检查快照所列文件齐全，缺失时失败；按白名单复制前端和公开分析数据，更新生成的 `gh-pages` 分支并部署。不要把整个工作区作为发布目录。

`dist/pages/` 仍是忽略的可重建产物。资源和数据地址均支持项目子路径，页面从静态文件读取预测和解释。

## 检查

```sh
PYTHONPATH=src python3 -m unittest tests.app.test_independent_frontend -q
npm run check:pages
npm run check:pages-publish
npm test
```

Pages 浏览器测试只提供打包后的文件，无需本机服务或网关；检查预测、压缩解释、筛选、深链接、公式、手机布局以及缺失数据的错误提示。

## 独立只读分享

`./analyzer share` 仍可单独用于临时 AI 访问，和静态网站无关。它需要运行中的本机服务，默认只监听环回地址，分享到期或停止进程后失效。静态站点不使用该入口。

## 谱段负荷时间线

时间线显示触键频率与双手位移强度两条线，分别按本曲所绘制的 2 秒窗口最大值归一到 100%。触键频率按去重后的实际接触开始次数 / 秒计算，持续判定不重复计数。平均手指占用和判定密度仅在悬停详情中显示，不进入排名。

位移使用冻结手序的接触路径坐标：在各手路径节点的时刻，对同手同时接触的位置取算术平均，得到手部接触中心；相邻中心直线连接，计算欧氏距离。包含 Arc 持续移动，也包含松手后的换位；空档距离在前后节点之间匀速分摊，不推断首个接触之前的位置。多指接触中心只是手部移动的近似，不能视为真实手腕轨迹或物理厘米。

#1、#2、#3 按 6 秒窗口的触键率和位移率分别除以上述本曲最大值（上限 100%），再各取一半相加排名。每 500 毫秒生成候选，选出的窗口之间至少隔 6 秒。某项全曲为零时，该项归一值记为零，仍保留两项各半权重；短曲或无负荷时允许不足三个窗口。这些展示指标不进入整曲估计、八项负荷或 AFF 独立需求指数。
