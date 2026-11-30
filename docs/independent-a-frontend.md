# Frozen A frontend

`./analyzer serve --port 8796` reads `models/active.json`. A selected
`independent-a-model/1` bundle starts the independent A HTTP adapter; its
`deployment.json` points to the frozen snapshot. No model version is selected
inside application code. Other native deployments use their configured engine.

The A adapter serves `web/independent-a/` at `/` and `/formulas.html`. Its model,
formulas, training scales, imputation values and nonnegative spline coefficients
come from the selected snapshot. It uses the snapshot's verified English CLI
predictor, with the original full-feature contract for segment explanations.
The formula catalog and `config/formulas.json` remain the formula sources; this
deployment changes transport and display, not demand definitions or coefficients.

## Input and coverage

The selected candidate is P13-R2-RouteB, fitted on the original 610 development
charts. The snapshot includes all 728 frozen inputs and normal/anomaly previews
for the four configured optional charts. The historical 118 charts were excluded
from fitting and have already been opened; their audit is not new blind evidence.
Deployment reuses measured physical inputs and Route B replay ledgers without
training or execution search.

`outerCalibration` stores the centered softplus anchors, temperature and two
signed coefficients. Python and browser inference apply this curve after the
nonnegative spline energy. Contributions allocate `F(U)-F(0)` proportionally to
the spline terms, with `F(0)` as the displayed intercept; local sensitivities use
the curve derivative. The AFF coordinate remains the separate frozen input
coordinate. Reference contribution quantiles use only the 610 training inputs.
The formula page reads the same selected parameters, actual-hit safe-release
Aim definition and robust community/official training objective.

The deployment snapshot is local under `runs/p13-release-candidate/frontend`;
the selected model JSON and exported `public/pages-data/` are committed. Source
clones can build Pages from the public snapshot without those local inputs.

`POST /api/a/predict` accepts a `chartId`, an exact frozen `aff` upload (content
IDs are lookup keys only), or an explicit `features` object. Unknown AFFs return
422 rather than being analyzed with an unregistered B version. Feature-object
requests support point inference beyond the lookup corpus, but cannot claim
segment or execution evidence. Missing required keys fail; measured unknowns
must be explicit null. Unknown physical requirements are displayed as unknown;
their predictor terms use the training-only population values in the model.

## APIs

- `/api/a/model`, `/api/a/formulas`: selected A bundle and frozen formula catalog.
- `/api/a/charts`: original library metadata plus frozen-A availability.
- `/api/a/predict?id=CHART_ID`: prediction, null-preserving features, contributions,
  quality, and trace/download links.
- `/api/a/explain?id=CHART_ID`: exact contribution ledger, all segments, Source,
  contact and judgment IDs, and frozen artifact locations. One explanation is
  computed at a time; four complete explanations may be cached.
- `/api/a/chart?id=CHART_ID`: frozen AFF.
- `/api/a/chart-preview?id=CHART_ID&mode=normal`: display geometry and actual
  replay finger assignments for the selected chart and mode. The adapter uses
  the configured native AFF parser and the same projection as the Pages export.
- `/api/v1/health`: A model/feature version plus preserved-backend health/version.

`config/frontend-a.json` describes the preserved backend, started as an owned
child on loopback 18796. Its original source, model selection, corpus and SQLite
state remain in `runtime/candidate-preview/`. Its API paths are proxied unchanged;
in particular `/api/model` describes the **legacy** model, whereas `/api/a/model`
describes the selected A model. Annotation and management APIs remain owned by
that original backend. Existing analysis, previews and arbitrary AFF processing
are available at `/legacy.html`, with an explicit original-model banner.
`/legacy-formulas.html` retains the original formula page.

The main page links to original analysis instead of relabeling its old scores.
The new formula page shows all demand definitions and live spline parameters.
The frontend reports model terms rather than calling them causal skill weights
or deriving an independent AFF index from the final score. Original sensitivity
and AFF-index views remain on the original analysis page.

## Operation and checks

The existing user unit `arcaea-analyzer-8796.service` starts the CLI. Stopping it
cleans up the adapter and its preserved-backend child through its control group.
No native build or B formula/search change is needed to deploy A.

To stage without stopping the live service:

```sh
./src/arcaea/app/python.sh src/arcaea/app/independent_frontend.py \
  --snapshot SNAPSHOT_DIRECTORY --port 18896 --upstream http://127.0.0.1:8796
ANALYZER_FRONTEND_URL=http://127.0.0.1:18896 \
  node --single-threaded src/arcaea/app/independent_frontend_browser.mjs
```

`npm run check:browser` detects the selected independent format and runs the A
browser checks against the deployed service. `npm run check:formulas` validates
the selected candidate's equations. Native tests use an explicit native family
fixture when A is selected, keeping native protocol tests separate from the A
input contract.

The deployment directory under `runs/` stores previous selection and unit text,
a preserved executable, API/browser results, screenshots and a rollback command.
Neither deployment tests nor candidate development results establish a fresh
independent accuracy or human-validity claim.
