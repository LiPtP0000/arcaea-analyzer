# Arcaea Analyzer

源码、前端、公式与模型参数在 Git 中维护；本机曲库、标注、逐谱调试数据和运行产物不上传。
GitHub Pages 部署到 `https://liptp0000.github.io/arcaea-analyzer/`，只发布 `dist/pages/` 中的浏览器资源。
首次推送和 Pages 配置见 [发布说明](docs/publishing.md)。研究与完整本机服务需要另行准备本地数据和冻结快照；源码克隆不包含这些数据。

An English CLI for AFF judgments, joint finger scheduling, independent demand measurements and explicit model calibration. The execution stage reads AFF and design rules only: no official constants, human annotations, chart identity rules or calibrated difficulty heads.

完整操作说明见 [A 与 B CLI 使用手册](docs/cli-manual.md)；当前协调项的逐层计算与对照见 [协调项说明](docs/coordination.md)。

```sh
./analyzer build
./analyzer rules
./analyzer judgment inspect --file /path/chart.aff --output runs/judgment.json
./analyzer execution solve --file /path/chart.aff --output runs/plan.json
./analyzer execution check --file /path/chart.aff --plan runs/plan.json
./analyzer execution repair --file /path/chart.aff --plan runs/plan.json --output runs/repaired.json
./analyzer execution complete --file /path/chart.aff --plan runs/plan.json --output runs/completed.json
./analyzer execution roles --file /path/chart.aff --plan runs/plan.json --output runs/roles.json
./analyzer execution handoffs --file /path/chart.aff --plan runs/plan.json --output runs/handoffs.json
./analyzer execution entries --file /path/chart.aff --plan runs/plan.json --output runs/entries.json
./analyzer execution legalize --file /path/chart.aff --plan runs/plan.json --output runs/legalized.json
./analyzer execution optimize --file /path/chart.aff --plan runs/plan.json --output runs/optimized.json
./analyzer execution polish --file /path/chart.aff --plan runs/plan.json --output runs/polished.json
./analyzer execution alternatives --file /path/chart.aff --plan runs/plan.json --output runs/alternatives.json
./analyzer execution explain --file /path/chart.aff --plan runs/plan.json --output runs/explanation.json
./analyzer demands extract --file /path/chart.aff --plan runs/plan.json
./analyzer run --file /path/chart.aff --output runs/example
./analyzer run --resume runs/example
./analyzer execution audit --run runs/example --output runs/audit.json --details runs/audit-details
./analyzer execution recover-inputs --file chart.aff --plan PLAN.json --output RECOVERED.json
./analyzer execution positions --file chart.aff --plan PLAN.json --output POSITIONED.json
./analyzer execution export --run runs/example --output runs/interface-new --solver-snapshot /path/frozen-solver
./analyzer test --suite all
```

`build` uses `clang++` with two build jobs in `build/current`; use `./analyzer build -j1` when resources are limited. GCC is no longer supported. On WSL, read the local runtime-guard skill and check memory, swap, cgroup and disk budgets before a build or corpus run. Each native pipeline worker has an owned process group, a timeout and a 128 MiB file limit. A failed worker remains an error row; unsupported or unresolved charts stay in the denominator.

The core library and native tests precompile the shared JSON header. When installed, `ccache` uses a checkout-local cache in `build/ccache`, limited to 512 MiB. Use `./analyzer build --target analyzer-engine` to build just the engine and its dependencies; the default build includes every target. Release optimization and strict floating-point options are preserved.

Exit codes: `0` valid, `1` unresolved/unsupported, `2` usage or runtime error, `130` interrupted. JSON output retains source and contact witnesses. `--help` is available at each command level.

`execution check` independently recomputes actual consumption, judgments, finger admission and current execution work from the supplied contacts. Supplied reports, costs and source counts are never trusted. `execution repair` proposes bounded path and release changes, preserves old hits and margins, and records rejected attempts. Gray release with ordered color reentry needs 81 independent timing replays; protected same-path refresh needs nine and an actual protected-up event. Remaining failures stay unresolved.

`execution roles` optimizes index-hand roles only at common idle boundaries, keeping nominal no-roll packets and overlapping controls together. It preserves every original path and input time and independently replays the same ledger and dye history. The report includes changed contacts and before/after work and tail pressure. Dye-order ambiguity returns an unresolved exit code even when the nominal replay covers every judgment.

Two offline role experiments are disabled by default: `search.roleOptimization.frozenCertifiedExtras.enabled` freezes freshly certified extra contacts and their actual consumption while optimizing base indices; `search.roleOptimization.globalOrientation.enabled` retains both initial hand orientations and sustained-posture alternatives under the same beam/work/pressure budgets. Exact same-hand span/coordination checks protect extra-finger boundaries. Raw dimensioned convenience measures are exported separately from W and game legality. These switches require independent corpus, explanation and reference validation; they do not promote a candidate to accepted B.

`execution complete` repairs missing fresh inputs on an index-only automatic plan using independent three-to-five-down necessity certificates. It preserves every old hit, tries short auxiliary presses in strict thumb > middle > ring order. Full consumption, margin, color, capacity and actual certificate checks decide admission. The bounded search records unresolved and unattempted packets. It also runs inside `solve`; it never authorizes extra fingers merely because movement is difficult.

`execution alternatives` leaves the selected contacts and work unchanged. It proposes compact recipes for a complete three-event repetition, then independently verifies a stable alternating execution of the whole source under nine timing variants. Later checks reverify every recipe against the current contacts. Explanations can use an accepted counterexample to distinguish selected repetition from unavoidable repetition; longer or partial runs remain unresolved. These alternatives are separate executions, without a claim that they can all be combined.

`execution handoffs` can select at most one such verified index transfer when it improves the existing tail-pressure/work objective within the fixed work allowance. It preserves all source hits, margins, dye and contact limits. The solve finalizer uses the same pass when enabled in the execution deck. Its report records the selected nine-phase evidence and before/after work; it does not claim a global optimum.

`execution entries` couples a deferred continuous entry with global index-role optimisation. `execution legalize` can recover a missing Hold or constant-Arc score through a bounded detour inside an existing contact. Both validate all nine endpoint variants after the final role map. `execution optimize` compares these structural alternatives and pure role optimisation from the same input, using one original work allowance. It records each phase and selects at most one experimental structural change per lineage. The new families are disabled by default and can be enabled in an offline execution profile.

`execution polish` can widen an existing detour's motion bridges while retaining its target plateau, contact times and hand roles. It requires lower bridge speed, nonincreasing work, the existing tail tolerance and nine full-source endpoint replays. Speed is reported in analyzer coordinate units per second, without a hard physical speed limit or new learned cost weight. This optional final polish is disabled by default.

Replay repair can also recover a missing continuous judgment in an actually idle index interval. It uses the complete Source contact windows, preserves real neighboring contact episodes, and verifies nine independent start/end changes. Only one such episode can be applied per repair call. The report retains every unrecovered obligation and records nominal and timing rejections.

Use `execution solve --file chart.aff --diagnostic-timings --output plan.json` to write stage timings to stderr while keeping the plan unchanged. Timings separate source necessity, candidate generation, replay, repairs and final role/position optimization.

`execution audit` reads the saved artifacts without fitting or rerunning search. It reports every configured row, including pending and failed inputs; distinguishes a two-index witness, certified necessary chord and unresolved two-index search; and saves source/hand/contact/path explanations. Its computed checks and the separate substantive B acceptance remain explicit. Model fitting/evaluation requires a run with completed B acceptance. The earlier ReAct checkpoint is `runs/react-20261126/checkpoint.json`; its timing is historical.

`execution export` freshly reconstructs Source and replays actual contacts, producing standalone JudgmentSet, ExecutionPlan, raw execution measurements, quality dimensions and full segment explanations. It keeps pending inputs in the denominator and leaves B acceptance, A integration and calibrated demand recomputation explicitly unfinished. The copied `replay.py` runs the frozen engine on an exported chart without the repository or artifact database. New independent B experiments and checkpoints are recorded in `runs/b-execution-20261126/`; the earlier ReAct timing remains historical.

## Organization

- `src/arcaea/{aff,judgment,execution,demands,model,app,common}/`: code by processing stage; C++ headers live with their implementations. Python uses the same package boundaries.
- `rules/{judgment,execution,techniques}.json`: executable J/E/T rule definitions and parameters. Generated listing: [design rules](docs/design-rules.md).
- `web/`, `vendor/`: browser UI and third-party assets/native dependencies.
- `config/`: application, model, calibration, conversion, environment and test-suite settings.
- `data/corpus.json`: AFF identities and paths, without labels. `data/index.sqlite3`: corpus/artifact/run index. `data/cache/<stage>/*.json.gz`: shared phase artifacts.
- `data/execution-seeds.json`: recovered chart-to-plan references from SQLite dependencies, run manifests and named historical plans, plus historical legal records and blueprint references. Rebuild from the repository root with `PYTHONPATH=src /usr/bin/python3 -m arcaea.execution.seed_index`. This index is retained for historical diagnostics only. The current corpus runner never loads it or falls back to old contacts; it solves each AFF and independently checks only that fresh lineage. Resume is limited to the same run with identical inputs and rules.
- `data/reference/`: retained labels, review data and older display assets, separate from execution inputs.
- `runs/<id>/manifest.json`: configuration, input list, statuses and shared artifact references. A run records its data directory; resume restores the saved inputs and settings.

When implementation behavior changes without a rule parameter changing, update the affected rule deck's `implementationRevision` and describe the changed mechanism before running a candidate. Phase cache keys include the complete rule definitions and downstream dependencies. Freeze candidate rules with its binary. Do not use `--fresh` to overwrite an old candidate's shared artifact keys after a behavior change; assign the new semantic revision first.
- `models/<id>/model.json`, `models/active.json`: bundles and the selection pointer.
- `tests/<stage>/`: stage-owned checks; exact suite membership in `config/tests.json`.

See [architecture](docs/architecture.md), [judgment sources](docs/execution-judgment-source-audit.md), [execution reference tuning](docs/execution-adriunk-tuning.md), [training protocol](docs/training.md).

## Existing deployment

`./analyzer serve --deployment current --port 8796` reads the selected model. An independent A selection serves frozen-A predictions, contributions, formulas and segment traces at the main frontend while preserving the original analysis and annotation backend at `/legacy.html`. See [A frontend deployment](docs/independent-a-frontend.md) for coverage, APIs and operation. Native selections use the preserved deployment in `runtime/candidate-preview/`. New `judgment/2` and `execution/2` facts still require a matching recalibrated native model; they are never silently substituted for frozen A inputs.

Historical experiments were archived outside this repository at `/home/liptp/sjq/arcaea-analyzer-archive/20261126-before-repair/`. The archive includes the complete pre-repair working tree, not only tracked files. The migration map records retired entrypoints and their destinations.

## GitHub Pages 与临时 JSON 分享

运行 `npm run build:pages` 生成可发布到 `https://liptp0000.github.io/arcaea-analyzer/` 的 `dist/pages/`。
JSON 默认不公开；需要时运行 `./analyzer share --minutes 60`，只将它的 8797 端口接入 HTTPS 隧道，
再把随机分享地址填入前端。Ctrl+C 停止分享；本机管理接口始终不经过分享网关。
具体发布、AI GET 入口和关闭方式见 [Pages 与分享说明](docs/pages-and-sharing.md)。
