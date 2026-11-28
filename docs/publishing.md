# 推送源码与部署前端

公开仓库建议命名为 `liptp0000/arcaea-analyzer`，对应项目 Pages 地址
`https://liptp0000.github.io/arcaea-analyzer/`。

## 上传边界

上传源码、测试、前端静态资产、公式、规则、应用配置、模型参数，以及使用文档和 benchmark 源 CSV。
`AGENTS.md`、`SESSION.md` 等 AI 指令/会话文件、内部接续进度记录，本机曲库与标注、原始逐谱调试 JSON、构建中间结果、运行目录、数据库、
生成报告、凭据和编辑器状态都由 `.gitignore` 排除。本地文件仍保留。
`models/` 中的 JSON 是项目模型参数，`config/` 中的 JSON 是应用配置，二者有意随源码公开；
另有 `public/pages-data/` 展示快照，按用户选择随源码公开；原始逐谱调试数据仍留本机。

本机现有 Git 历史包含 AI 会话记录和构建产物，因此本次发布采用独立的 `publish` 分支，
从当前源码创建一个没有父提交的起点。原 detached HEAD 由本地 `local-before-publish` 分支保留，
原来的 `master` 和另一个 worktree 不变。本机工作目录中的研究源码改动也包含在这个源码快照中。

## 只推送源码分支

日常停留在 `publish` 源码分支：

```sh
cd /home/liptp/sjq/arcaea-analyzer-model-next
git switch publish
git push origin publish
```

已配置的 origin 指向 `liptp0000/arcaea-analyzer`。新克隆可设置自己的 origin。
只推送源码分支，不使用 `--all` 或 `--mirror`，避免把本地旧历史一起上传。

在仓库 Settings → Pages 中将 Source 设为 **GitHub Actions**，仅需设置一次。
不要再选 Deploy from a branch；机器人推送 `gh-pages` 不会触发那种部署。
如果首次运行因 Pages 未启用失败，设置完成后重跑 Actions 工作流。

## 自动生成 gh-pages 并部署

推送 `publish` 或 `main` 后，工作流依次执行：

1. 使用系统 Python 构建 `dist/pages/`，使用已提交的公开分析快照，不依赖本机 Conda 或运行中的后端。
2. 检查前端文件白名单，通过 Git 推送创建或更新 `gh-pages` 分支，只提交完整的本次产物。旧文件从新树中移除。
3. 上传 `dist/pages/`，直接通过 Pages Actions 部署网站。

`gh-pages` 的根目录包含 `index.html`、`formulas.html`、`a/`、`vendor/`、`pages-data/`、`.nojekyll` 和自动生成的 `.gitignore`。
生成分支的忽略规则默认排除所有文件，只允许前端文件、字体和公开分析快照，防止切换到该分支后误加本地数据。
它包含展示所需的模型和分析 JSON，不包含开发文档、后端源码、原始 AFF、数据库、凭据或 AI 指令文件。

不需要本地创建、切换、合并或 push `gh-pages`。它由工作流生成和维护；修改界面应回到源码分支。
不要向生成分支手写文件；下一次构建会替换整个文件树。
分支更新使用内置 `GITHUB_TOKEN`，不需要自己创建 PAT。
同一工作流随后直接部署产物，因此不依赖机器人提交触发另一个 Pages 构建。
若分支规则限制 GitHub Actions 写入 `gh-pages`，该步骤会明确失败，需要在仓库中调整对应规则。

工作流也能从 Actions 页面手动运行，选择 `publish` 或 `main` 源码分支。
本地运行 `npm run build:pages` 仅用于预览，`dist/` 继续由源码分支的 `.gitignore` 排除。

前端自动读取随站点发布的分析快照。更新本机结果时先运行 `./analyzer pages --export-data`，再提交 `public/pages-data/`。
操作见 [Pages 与分享说明](pages-and-sharing.md)。

## 本地数据与复现

源码克隆可以直接构建 Pages 前端。运行完整分析/研究需要自己准备 `data/`、对应冻结快照以及本机后端，
这些文件不随 push 分发。已有工作区不移动、不删除这些文件，服务仍使用原路径。
本机专属解释器路径可通过 `ANALYZER_PYTHON` 指定；GitHub Pages 工作流不调用该启动器。
