# GitHub Pages 前端与临时 JSON 分享

前端目标地址：`https://liptp0000.github.io/arcaea-analyzer/`。
这里托管浏览器资源；模型推理和解释仍由本机服务完成。GitHub Pages 不运行 Python/C++ API。

## 工作区边界

- `web/independent-a/`：当前主页、公式页、连接逻辑；本机与 Pages 共用。
- `src/arcaea/app/pages.py`：按明确文件清单打包前端。
- `src/arcaea/app/sharing.py`：独立、默认不启动的只读 JSON 网关。
- `dist/pages/`：可重建的 Pages 发布目录，已忽略，不含模型、JSON 数据、数据库、AFF、runs 或 runtime。
- `models/`：参数随源码维护，但不进入 Pages 产物。`data/`、`runs/`、`runtime/`：仅留本机，不推送。不要把整个仓库当作 Pages 发布目录。

发布整理保留本机数据，当前研究源码包含在发布快照中；不改变当前模型选择或本机服务。

## 自动部署（推荐）

将源码推送到 `liptp0000/arcaea-analyzer` 仓库的 `publish` 或 `main` 分支，并在仓库 Settings → Pages 中选择 GitHub Actions。
`.github/workflows/pages.yml` 使用系统 Python 按文件清单构建，自动创建/更新 `gh-pages` 分支并直接部署 `dist/pages/`。
生成分支含自动生成的 `.gitignore`，无需在本地切换或手动 push。
它不启动分析服务、分享网关或隧道，也不发布仓库内的模型参数与配置。
完整推送命令见 [发布说明](publishing.md)。

## 准备前端

```sh
npm run build:pages
```

将 `dist/pages/` **目录内的内容**发布到 `liptp0000.github.io` 仓库的 `arcaea-analyzer/` 目录，
或发布到仓库名为 `arcaea-analyzer` 的项目 Pages 根目录。两种方式均对应目标路径；不要再嵌套一层 `pages/`。
所有资源和页面导航使用相对路径，KaTeX 也在包内。发布时仅复制这个生成目录。

本地构建只生成文件，不自动推送或更改已有站点。
Pages 打开后先显示连接栏，不自动请求数据，不把本机地址写入发布产物。

## 手动开启分享

先让本机分析服务正常运行（已运行时无需重复启动）：

```sh
./analyzer serve --port 8796
```

在另一个终端显式启动网关：

```sh
./analyzer share --port 8797 --minutes 60
```

网关只监听 `127.0.0.1:8797`，默认上游为 `http://127.0.0.1:8796`。
终端会打印新的 `/share/随机串` 路径。每次启动都更换随机串，最长可设 1440 分钟。

用你已有的 HTTPS 隧道或反向代理，**只转发 8797**。不要转发 8796、18796 或整个工作区。
例如，已安装 cloudflared 时可在另一个终端执行：

```sh
cloudflared tunnel --url http://127.0.0.1:8797
```

当前环境未安装 cloudflared；网关不会安装隧道、自动开放防火墙或创建公网域名。
如使用反向代理，禁用该入口的缓存，保留完整 `/share/随机串/...` 路径。

将终端打印的路径拼到 HTTPS 隧道域名后，填入前端连接栏：

```text
https://临时域名/share/随机串
```

点“连接只读接口”后，页面读取该分享进程提供的数据；“复制 AI 入口”复制可交给网页版 AI 的 index.json 链接。地址只保存在当前标签页的 sessionStorage，
不写入网页 URL 或 Git；“断开本页连接”只清除本页连接，**不会停止网关**。
公式页需点一次连接按钮。公开模式隐藏本机管理、原分析页和 AFF 上传/下载。

## 给网页版 AI 的入口

把下列地址交给支持联网读取 URL 的 AI：

```text
https://临时域名/share/随机串/index.json
```

入口列出以下 GET 路径；预测和解释需要 `?id=谱面ID`，ID 从 charts 中选择：

- `api/a/model`：当前选中模型及参数。
- `api/a/formulas`：当前公式和参数说明。
- `api/a/charts`：曲库元数据和可用范围。
- `api/a/trends`：分组敏感度趋势。
- `api/a/predict?id=...`：单谱预测、原始特征、缺失值、贡献和局部敏感度。
- `api/a/explain?id=...`：逐段贡献、来源/接触/判定 ID 与质量说明；移除本机产物路径。

例如向 AI 说明：“先读取 index.json，再读取 charts；选取指定谱面的 predict 与 explain，
对照 formulas 分析。缺失特征保持 unknown，不把插补值当作实测；模型贡献不等于因果权重。”
有些网页版 AI 无法读取任意 URL 或较大的 JSON，此入口不能保证所有产品都支持。
JSON 中 `/api/a/...` 链接按入口的分享前缀访问，不能直接用临时域名根路径。

网关只允许 GET/HEAD，不转发 Cookie、Authorization 或客户端 Host；其他 API、AFF、任意文件和写请求都被拒绝。
CORS 仅允许 `https://liptp0000.github.io`，无需 Cookie；无 Origin 的 AI/命令行也能直接 GET。
CORS 不是访问密码；持有完整随机链接的人都能在开启期间读取这六类数据。
每次最多两个上游请求，单响应最多 64 MiB，上游等待最多 120 秒。

## 关闭

在 `analyzer share` 终端按 Ctrl+C，或对这个进程发 SIGTERM；同时停止本次隧道。
网关到期后返回 410，不再读取上游。重新启动产生新地址，旧地址不可继续使用。
响应要求 `no-store`，但已被 AI、浏览器或第三方保存的数据无法撤回。
不要把 JSON 复制进 Pages 或公开 Git 历史，否则停止网关不能撤回这些副本。

## 检查

```sh
npm test
npm run build:pages
PYTHONPATH=src python3 -m unittest tests.app.test_independent_frontend -v
```

传输测试使用临时端口和合成上游，不写生产数据库，也不训练或运行 B 搜索。

已有本机分析服务和 `build/browser-tools` 下 Playwright/Chromium 时，可运行 `npm run check:pages`。
它在浏览器中模拟目标 HTTPS 来源和子路径，并访问本机临时网关，不创建公网隧道；退出时清理网关及浏览器。
