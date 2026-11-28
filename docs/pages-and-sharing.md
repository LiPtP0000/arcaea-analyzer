# GitHub Pages 静态分析站点

目标地址：`https://liptp0000.github.io/arcaea-analyzer/`。

页面直接加载随站点发布的分析快照，无需连接面板、隧道或运行中的本机后端。本机关机后仍可搜索、筛选、查看预测、雷达图、敏感度趋势、逐段解释和公式。上传新 AFF 并现场分析仍使用本机服务。

## 更新本机分析数据

```sh
./analyzer pages --export-data
npm run check:pages
```

导出读取 `models/active.json` 选择的模型和冻结产物，以及 `config/frontend-a.json` 指向的本机曲库数据库。数据库以只读方式打开；不训练、不运行 B，也不改变当前生产模型。只更新页面资源时运行 `npm run build:pages`，复用已导出的数据。

`public/pages-data/` 是允许公开并随源码提交的展示快照，包含：

- 模型参数、公式、曲库、分组趋势和导出时间。
- 各谱面的预测 JSON 与压缩的逐段解释 `.json.gz`，切换谱面时按需加载；浏览器通过 `DecompressionStream` 解压。
- 缺失值保留为 null，预测与逐段贡献继续使用现有模型的对账检查。

不复制原始 AFF、数据库、完整 runs 或 runtime 目录。本机产物路径在导出时移除。公开站点的 JSON 和压缩解释均可下载；停止本机服务不会撤回已发布的快照。页面显示的是导出时间对应的结果，更新后需要重新导出、提交并部署。

导出串行执行，在 `public/.pages-data-staging/` 完成后才替换公开快照；失败保留 staging 供排查。确认导出进程已退出后，将失败 staging 移到本机 runtime 目录，再修复并重试。

## 自动部署

将源码及 `public/pages-data/` 推送到 `main` 或 `publish` 分支。工作流使用系统 Python 构建 `dist/pages/`，无需模型运行环境。它检查快照所列文件齐全，缺失时失败；按白名单复制前端和公开分析数据，更新生成的 `gh-pages` 分支并部署。不要把整个工作区作为发布目录。

`dist/pages/` 仍是忽略的可重建产物。资源和数据地址均支持项目子路径，预测及解释的下载链接指向静态文件。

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
