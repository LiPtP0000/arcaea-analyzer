# 推送源码与部署前端

公开仓库建议命名为 `liptp0000/arcaea-analyzer`，对应项目 Pages 地址
`https://liptp0000.github.io/arcaea-analyzer/`。

## 上传边界

上传源码、测试、前端静态资产、公式、规则、应用配置、模型参数，以及使用文档和 benchmark 源 CSV。
`AGENTS.md`、`SESSION.md` 等 AI 指令/会话文件、内部接续进度记录，本机曲库与标注、逐谱 JSON、构建中间结果、运行目录、数据库、
生成报告、凭据和编辑器状态都由 `.gitignore` 排除。本地文件仍保留。
`models/` 中的 JSON 是项目模型参数，`config/` 中的 JSON 是应用配置，二者有意随源码公开；
它们不是本机临时 GET 网关所控制的逐谱调试数据。

本机现有 Git 历史包含 AI 会话记录和构建产物，因此本次发布采用独立的 `publish` 分支，
从当前源码创建一个没有父提交的起点。原 detached HEAD 由本地 `local-before-publish` 分支保留，
原来的 `master` 和另一个 worktree 不变。本机工作目录中的研究源码改动也包含在这个源码快照中。

## 你来 push

在 GitHub 创建空的 `arcaea-analyzer` 仓库（不额外初始化 README），然后在当前工作区执行：

```sh
cd /home/liptp/sjq/arcaea-analyzer-model-next
git branch --show-current
# 应显示 publish
git remote add origin git@github.com:liptp0000/arcaea-analyzer.git
git push -u origin publish:main
```

如果已有 origin，用 `git remote set-url origin ...` 设置正确地址。
只推送 `publish:main`；不要使用 `--all` 或 `--mirror`，否则会把保留的本地旧历史一起上传。
已有远端 main 时先检查远端内容并按需整合，不强制覆盖。

推送后打开 GitHub 仓库的 Settings → Pages，将 Source 设为 **GitHub Actions**。
首次推送若因未启用 Pages 而失败，设置完成后在 Actions 中重跑部署工作流。
工作流也可手动运行；后续推送到远端 `main` 或 `publish` 会自动部署。

## 直接发布已构建的界面

本地 `gh-pages` 分支只包含已构建的前端，根目录直接有 `index.html`、`formulas.html`、`a/` 和 `vendor/`。
它使用当前 8796 服务的主页、公式页、脚本和样式，只做 Pages 子路径与临时接口连接适配，没有 README 首页或开发文档。

```sh
git push -u origin gh-pages
```

然后在 Settings → Pages 选择 **Deploy from a branch → gh-pages → / (root)**。
这是直接部署界面的一种方式。若改用 GitHub Actions，则使用源码分支；工作流同时监听 `main` 和 `publish`。
两种发布方式选择其一。前端的数据仍需连接你启动的只读分享接口。

## Pages 只发布前端

工作流使用系统 Python，直接调用标准库前端打包模块，不依赖本机 Conda、模型或原始数据。
上传路径固定为 `dist/pages`，不会把整个仓库根目录作为网站发布。
本地也可以运行 `npm run build:pages`，但生成目录不提交到源码分支。

前端不会自动开放本机数据。临时 JSON GET 分享仍需显式执行 `./analyzer share` 并配置 HTTPS 隧道。
分享范围、过期及关闭方式见 [Pages 与分享说明](pages-and-sharing.md)。

## 本地数据与复现

源码克隆可以直接构建 Pages 前端。运行完整分析/研究需要自己准备 `data/`、对应冻结快照以及本机后端，
这些文件不随 push 分发。已有工作区不移动、不删除这些文件，服务仍使用原路径。
本机专属解释器路径可通过 `ANALYZER_PYTHON` 指定；GitHub Pages 工作流不调用该启动器。
